using System.Net.Http;
using System.Net.WebSockets;
using System.Text;
using System.Text.Json;
using Pressbrake.Hmi.Avalonia.Features.Simulation;

namespace Pressbrake.Hmi.Avalonia.Rendering;

/// <summary>
/// Loopback-only HTTP + WebSocket streaming client that loads scene-bundle + binary link meshes
/// and receives live 60 Hz SimStateFrame JSON and &lt;= 20 Hz 0x01 binary E22 workpiece frames.
/// </summary>
public sealed class NativeSimStreamClient : IDisposable
{
    public const int MaxWsFrameBytes = 16 * 1024 * 1024;
    private static readonly int[] BackoffMs = [500, 1000, 2000, 5000];

    private readonly ExternalSimStudioConfig _config;
    private readonly NativePressbrakeSceneStore _store;
    private readonly HttpClient _http;
    private readonly bool _ownsHttp;
    private readonly Func<Uri, CancellationToken, Task<WebSocket>> _wsFactory;
    private readonly long _maxBundleGpuBytes;
    private readonly SemaphoreSlim _sendLock = new(1, 1);

    private CancellationTokenSource? _runCts;
    private Task? _runTask;
    private WebSocket? _activeWs;
    private int _disposed;

    public NativeSimStreamClient(
        ExternalSimStudioConfig config,
        NativePressbrakeSceneStore store,
        HttpMessageHandler? httpHandler = null,
        Func<Uri, CancellationToken, Task<WebSocket>>? wsFactory = null,
        long maxBundleGpuBytes = GpuResourceBudget.MaxGpuResourceSizeBytes)
    {
        _config = config ?? throw new ArgumentNullException(nameof(config));
        _store = store ?? throw new ArgumentNullException(nameof(store));
        _maxBundleGpuBytes = Math.Clamp(maxBundleGpuBytes, 1024L, GpuResourceBudget.MaxGpuResourceSizeBytes);
        _ownsHttp = httpHandler is null;
        _http = httpHandler is null
            ? new HttpClient { Timeout = TimeSpan.FromSeconds(5) }
            : new HttpClient(httpHandler, disposeHandler: false) { Timeout = TimeSpan.FromSeconds(5) };
        _wsFactory = wsFactory ?? ConnectDefaultWebSocketAsync;
    }

    public bool IsConnected { get; private set; }
    public bool IsBundleLoaded { get; private set; }
    public string Status { get; private set; } = "DISCONNECTED";
    public string? LastErrorCode { get; private set; }
    public event Action<string>? StatusChanged;

    public async Task<bool> LoadSceneBundleAsync(CancellationToken ct = default)
    {
        if (!ValidateLoopback(out Uri? baseUri)) return false;
        string machineId = ExternalSimStudioConfig.SanitizeMachineId(_config.MachineVariantId);
        Uri bundleUri = new(baseUri!, $"/api/pressbrake/machines/{Uri.EscapeDataString(machineId)}/scene-bundle");
        using var resp = await _http.GetAsync(bundleUri, ct).ConfigureAwait(false);
        if (!resp.IsSuccessStatusCode)
        {
            SetStatus("ERROR", $"BUNDLE_HTTP_{(int)resp.StatusCode}");
            return false;
        }

        string json = await resp.Content.ReadAsStringAsync(ct).ConfigureAwait(false);
        using var doc = JsonDocument.Parse(json);
        var links = _store.ApplySceneBundle(doc.RootElement);
        long cumulativeGpu = 0;

        foreach (var (linkId, meshUrl) in links)
        {
            ct.ThrowIfCancellationRequested();
            if (string.IsNullOrWhiteSpace(meshUrl) || !meshUrl.StartsWith("/", StringComparison.Ordinal))
                continue;
            Uri meshUri = new(baseUri!, meshUrl);
            if (!ExternalSimStudioConfig.IsLoopbackHost(meshUri.Host))
            {
                SetStatus("ERROR", "HARDWARE_TRANSPORT_FORBIDDEN");
                return false;
            }
            using var meshResp = await _http.GetAsync(meshUri, ct).ConfigureAwait(false);
            if (!meshResp.IsSuccessStatusCode) continue;
            byte[] bytes = await meshResp.Content.ReadAsByteArrayAsync(ct).ConfigureAwait(false);
            long remaining = _maxBundleGpuBytes - cumulativeGpu;
            if (remaining <= 0)
            {
                SetStatus("ERROR", "GPU_MEMORY_BUDGET_EXCEEDED");
                return false;
            }
            var decoded = SimMeshBinaryCodec.TryDecode(bytes, remaining);
            if (!decoded.Ok || decoded.Mesh is null)
            {
                if (decoded.ErrorCode == "GPU_MEMORY_BUDGET_EXCEEDED")
                {
                    SetStatus("ERROR", "GPU_MEMORY_BUDGET_EXCEEDED");
                    return false;
                }
                continue;
            }
            cumulativeGpu += decoded.Mesh.EstimatedGpuBytes;
            _store.SetLinkMesh(linkId, decoded.Mesh);
        }

        IsBundleLoaded = _store.HasRenderableLinks;
        SetStatus(IsBundleLoaded ? "BUNDLE_LOADED" : "EMPTY_BUNDLE", null);
        return IsBundleLoaded;
    }

    public void StartStreaming(CancellationToken externalCt = default)
    {
        if (Volatile.Read(ref _disposed) != 0 || _runTask is not null) return;
        if (!ValidateLoopback(out _)) return;
        _runCts = CancellationTokenSource.CreateLinkedTokenSource(externalCt);
        _runTask = Task.Run(() => RunLoopAsync(_runCts.Token));
    }

    public async Task StopStreamingAsync()
    {
        var cts = Interlocked.Exchange(ref _runCts, null);
        var task = Interlocked.Exchange(ref _runTask, null);
        if (cts is not null) { try { cts.Cancel(); } catch { } cts.Dispose(); }
        if (task is not null) { try { await task.ConfigureAwait(false); } catch { } }
        IsConnected = false;
        SetStatus("DISCONNECTED", null);
    }

    public async Task<bool> SendCommandAsync(
        string action, IReadOnlyDictionary<string, object?>? extra = null, CancellationToken ct = default)
    {
        var ws = Volatile.Read(ref _activeWs);
        if (ws is null || ws.State != WebSocketState.Open) return false;
        var payload = new Dictionary<string, object?>(StringComparer.Ordinal) { ["cmd"] = action };
        if (extra is not null)
            foreach (var kv in extra) payload[kv.Key] = kv.Value;

        byte[] data = JsonSerializer.SerializeToUtf8Bytes(payload);
        await _sendLock.WaitAsync(ct).ConfigureAwait(false);
        try
        {
            if (ws.State != WebSocketState.Open) return false;
            await ws.SendAsync(data, WebSocketMessageType.Text, true, ct).ConfigureAwait(false);
            return true;
        }
        catch { return false; }
        finally { _sendLock.Release(); }
    }

    private async Task RunLoopAsync(CancellationToken ct)
    {
        int attempt = 0;
        while (!ct.IsCancellationRequested)
        {
            try
            {
                SetStatus("CONNECTING", null);
                if (!IsBundleLoaded) await LoadSceneBundleAsync(ct).ConfigureAwait(false);
                Uri wsUri = BuildSimWebSocketUri();
                using WebSocket ws = await _wsFactory(wsUri, ct).ConfigureAwait(false);
                Volatile.Write(ref _activeWs, ws);
                IsConnected = true;
                attempt = 0;
                SetStatus("STREAMING", null);

                await SendCommandAsync("select_machine",
                    new Dictionary<string, object?> { ["machine_id"] = _config.MachineVariantId }, ct)
                    .ConfigureAwait(false);
                await ReceiveLoopAsync(ws, ct).ConfigureAwait(false);
            }
            catch (OperationCanceledException) when (ct.IsCancellationRequested)
            {
                break;
            }
            catch (Exception ex)
            {
                IsConnected = false;
                SetStatus("RECONNECTING", ex.GetType().Name);
                int delay = BackoffMs[Math.Min(attempt++, BackoffMs.Length - 1)];
                try { await Task.Delay(delay, ct).ConfigureAwait(false); } catch { break; }
            }
            finally
            {
                Volatile.Write(ref _activeWs, null);
                IsConnected = false;
            }
        }
    }

    private async Task ReceiveLoopAsync(WebSocket ws, CancellationToken ct)
    {
        byte[] chunk = new byte[65536];
        using var ms = new MemoryStream(65536);
        while (ws.State == WebSocketState.Open && !ct.IsCancellationRequested)
        {
            ms.SetLength(0);
            WebSocketReceiveResult res;
            do
            {
                res = await ws.ReceiveAsync(chunk, ct).ConfigureAwait(false);
                if (res.MessageType == WebSocketMessageType.Close) return;
                if (ms.Length + res.Count > MaxWsFrameBytes)
                    throw new InvalidOperationException("WS_FRAME_EXCEEDS_CAP");
                ms.Write(chunk, 0, res.Count);
            }
            while (!res.EndOfMessage);

            var span = ms.GetBuffer().AsSpan(0, (int)ms.Length);
            if (res.MessageType == WebSocketMessageType.Binary)
            {
                var decoded = SimMeshBinaryCodec.TryDecode(span, _maxBundleGpuBytes);
                if (decoded.Ok && decoded.Mesh is not null)
                    _store.UpdateWorkpieceMesh(decoded.Mesh);
            }
            else if (res.MessageType == WebSocketMessageType.Text && span.Length > 0)
            {
                using var doc = JsonDocument.Parse(Encoding.UTF8.GetString(span));
                if (doc.RootElement.ValueKind == JsonValueKind.Object)
                    _store.ApplySimStateFrame(doc.RootElement);
            }
        }
    }

    public Uri BuildSimWebSocketUri()
    {
        var baseUri = _config.BaseUri!;
        string safeId = ExternalSimStudioConfig.SanitizeMachineId(_config.MachineVariantId);
        var ub = new UriBuilder(baseUri)
        {
            Scheme = baseUri.Scheme.Equals("https", StringComparison.OrdinalIgnoreCase) ? "wss" : "ws",
            Path = "/ws/sim",
            Query = $"machine_id={Uri.EscapeDataString(safeId)}",
        };
        return ub.Uri;
    }

    private bool ValidateLoopback(out Uri? baseUri)
    {
        baseUri = _config.BaseUri;
        if (!_config.Enabled || baseUri is null)
        {
            SetStatus("DISABLED", "SIM_STUDIO_DISABLED");
            return false;
        }
        if (!_config.HardwareAuthorized && !ExternalSimStudioConfig.IsLoopbackHost(baseUri.Host))
        {
            SetStatus("ERROR", "HARDWARE_TRANSPORT_FORBIDDEN");
            return false;
        }
        return true;
    }

    private void SetStatus(string status, string? error)
    {
        Status = status;
        LastErrorCode = error;
        StatusChanged?.Invoke(status);
    }

    private static async Task<WebSocket> ConnectDefaultWebSocketAsync(Uri uri, CancellationToken ct)
    {
        var ws = new ClientWebSocket();
        await ws.ConnectAsync(uri, ct).ConfigureAwait(false);
        return ws;
    }

    public void Dispose()
    {
        if (Interlocked.Exchange(ref _disposed, 1) != 0) return;
        try { _runCts?.Cancel(); } catch { }
        _runCts?.Dispose();
        _sendLock.Dispose();
        if (_ownsHttp) _http.Dispose();
    }
}
