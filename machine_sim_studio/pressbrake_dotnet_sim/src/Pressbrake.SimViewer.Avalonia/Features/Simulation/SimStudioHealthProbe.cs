using System.Diagnostics;
using System.Net.Http;

namespace Pressbrake.Hmi.Avalonia.Features.Simulation;

public readonly record struct SimStudioProbeResult(bool IsReachable, string StatusCode, long ElapsedMs);

public interface ISimStudioHealthProbe
{
    Task<SimStudioProbeResult> ProbeAsync(ExternalSimStudioConfig config, CancellationToken ct = default);
}

/// <summary>
/// Non-blocking health probe targeting GET /api/pressbrake/health (with fallback
/// to GET /api/machines) under a strict 400 ms hard timeout.
/// </summary>
public sealed class SimStudioHealthProbe : ISimStudioHealthProbe, IDisposable
{
    public const int DefaultTimeoutMs = 400;

    private readonly HttpClient _http;
    private readonly bool _ownsClient;
    private readonly int _timeoutMs;

    public SimStudioHealthProbe(HttpMessageHandler? handler = null, int timeoutMs = DefaultTimeoutMs)
    {
        _timeoutMs = Math.Clamp(timeoutMs, 50, 2_000);
        _ownsClient = handler is null;
        _http = handler is null
            ? new HttpClient { Timeout = TimeSpan.FromMilliseconds(_timeoutMs) }
            : new HttpClient(handler, disposeHandler: false) { Timeout = TimeSpan.FromMilliseconds(_timeoutMs) };
    }

    public async Task<SimStudioProbeResult> ProbeAsync(ExternalSimStudioConfig config, CancellationToken ct = default)
    {
        ArgumentNullException.ThrowIfNull(config);
        if (!config.Enabled || config.BaseUri is null)
            return new(false, "SIM_STUDIO_DISABLED", 0);
        if (!config.HardwareAuthorized && !ExternalSimStudioConfig.IsLoopbackHost(config.BaseUri.Host))
            return new(false, "HARDWARE_TRANSPORT_FORBIDDEN", 0);

        var sw = Stopwatch.StartNew();
        using var timeoutCts = CancellationTokenSource.CreateLinkedTokenSource(ct);
        timeoutCts.CancelAfter(_timeoutMs);

        bool timedOut = false;
        try
        {
            using var resp = await _http.GetAsync(config.BuildHealthUri(), timeoutCts.Token).ConfigureAwait(false);
            if (resp.IsSuccessStatusCode)
                return new(true, "SIM_STUDIO_ONLINE", sw.ElapsedMilliseconds);
        }
        catch (OperationCanceledException) when (!ct.IsCancellationRequested)
        {
            return new(false, "SIM_STUDIO_TIMEOUT", sw.ElapsedMilliseconds);
        }
        catch (HttpRequestException)
        {
            // Fall through to legacy /api/machines check only if budget remains
        }

        if (timeoutCts.IsCancellationRequested)
            return new(false, "SIM_STUDIO_TIMEOUT", sw.ElapsedMilliseconds);

        try
        {
            using var fallback = await _http
                .GetAsync(config.BuildMachinesFallbackUri(), timeoutCts.Token)
                .ConfigureAwait(false);
            if (fallback.IsSuccessStatusCode)
                return new(true, "SIM_STUDIO_ONLINE_LEGACY", sw.ElapsedMilliseconds);
        }
        catch (OperationCanceledException) when (!ct.IsCancellationRequested)
        {
            timedOut = true;
        }
        catch (HttpRequestException)
        {
        }

        return new(false, timedOut ? "SIM_STUDIO_TIMEOUT" : "SIM_STUDIO_OFFLINE", sw.ElapsedMilliseconds);
    }

    public void Dispose()
    {
        if (_ownsClient) _http.Dispose();
    }
}
