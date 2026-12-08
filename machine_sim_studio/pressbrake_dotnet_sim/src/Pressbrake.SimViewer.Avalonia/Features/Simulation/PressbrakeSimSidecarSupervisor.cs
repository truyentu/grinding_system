using System.Diagnostics;

namespace Pressbrake.Hmi.Avalonia.Features.Simulation;

public interface IManagedSidecarProcess : IDisposable
{
    int Pid { get; }
    bool HasExited { get; }
    void StopCleanly();
}

public readonly record struct SidecarStartResult(bool Ready, bool SpawnedBySupervisor, string StatusCode);

/// <summary>
/// Loopback-only supervisor that probes an existing Pressbrake sidecar (e.g. systemd)
/// before optionally spawning a local Pressbrake-only sidecar child process and stopping it
/// cleanly on HMI exit. Lives strictly in repo-hmi (0 Process.Start in repo-core/src).
/// </summary>
public sealed class PressbrakeSimSidecarSupervisor : IDisposable
{
    private static readonly string[] ForbiddenShellTokens = [";", "&&", "||", "|", "`", "$(", "\r", "\n"];

    private readonly ExternalSimStudioConfig _config;
    private readonly ISimStudioHealthProbe _probe;
    private readonly bool _ownsProbe;
    private readonly Func<string, string, IManagedSidecarProcess?> _starter;
    private readonly int _startupTimeoutMs;
    private readonly int _pollIntervalMs;
    private readonly object _sync = new();
    private IManagedSidecarProcess? _child;
    private int _disposed;

    public PressbrakeSimSidecarSupervisor(
        ExternalSimStudioConfig config,
        ISimStudioHealthProbe? probe = null,
        Func<string, string, IManagedSidecarProcess?>? processStarter = null,
        int startupTimeoutMs = 2500,
        int pollIntervalMs = 150)
    {
        _config = config ?? throw new ArgumentNullException(nameof(config));
        _ownsProbe = probe is null;
        _probe = probe ?? new SimStudioHealthProbe();
        _starter = processStarter ?? StartSystemProcess;
        _startupTimeoutMs = Math.Clamp(startupTimeoutMs, 100, 15_000);
        _pollIntervalMs = Math.Clamp(pollIntervalMs, 20, 1_000);
    }

    public bool HasRunningChild { get { lock (_sync) return _child is { HasExited: false }; } }
    public string LastStatusCode { get; private set; } = "IDLE";

    public async Task<SidecarStartResult> EnsureStartedAsync(CancellationToken ct = default)
    {
        if (Volatile.Read(ref _disposed) != 0)
            return Finish(false, false, "SUPERVISOR_DISPOSED");
        if (!_config.Enabled || _config.BaseUri is null)
            return Finish(false, false, "SIM_STUDIO_DISABLED");
        if (!_config.HardwareAuthorized && !ExternalSimStudioConfig.IsLoopbackHost(_config.BaseUri.Host))
            return Finish(false, false, "HARDWARE_TRANSPORT_FORBIDDEN");

        var initial = await _probe.ProbeAsync(_config, ct).ConfigureAwait(false);
        if (initial.IsReachable)
            return Finish(true, false, "SIDECAR_ALREADY_RUNNING");

        string? cmd = _config.SidecarCommand;
        if (string.IsNullOrWhiteSpace(cmd))
            return Finish(false, false, "SIDECAR_NOT_CONFIGURED");
        if (!TryParseCommand(cmd, out string fileName, out string arguments))
            return Finish(false, false, "SIDECAR_INVALID_COMMAND");

        IManagedSidecarProcess? proc;
        lock (_sync)
        {
            if (Volatile.Read(ref _disposed) != 0)
                return Finish(false, false, "SUPERVISOR_DISPOSED");
            if (_child is { HasExited: false })
                proc = _child;
            else
            {
                _child?.Dispose();
                _child = _starter(fileName, arguments);
                proc = _child;
            }
        }
        if (proc is null)
            return Finish(false, false, "SIDECAR_SPAWN_FAILED");

        var sw = Stopwatch.StartNew();
        while (sw.ElapsedMilliseconds < _startupTimeoutMs && !ct.IsCancellationRequested)
        {
            if (proc.HasExited)
                return Finish(false, true, "SIDECAR_EXITED_EARLY");
            var check = await _probe.ProbeAsync(_config, ct).ConfigureAwait(false);
            if (check.IsReachable)
                return Finish(true, true, "SIDECAR_STARTED");
            try { await Task.Delay(_pollIntervalMs, ct).ConfigureAwait(false); }
            catch (OperationCanceledException) { break; }
        }
        return Finish(false, true, "SIDECAR_START_TIMEOUT");
    }

    public void Stop()
    {
        IManagedSidecarProcess? toStop;
        lock (_sync) { toStop = _child; _child = null; }
        if (toStop is null) return;
        try { toStop.StopCleanly(); } catch { }
        try { toStop.Dispose(); } catch { }
        LastStatusCode = "SIDECAR_STOPPED";
    }

    public static bool TryParseCommand(string raw, out string fileName, out string arguments)
    {
        fileName = string.Empty;
        arguments = string.Empty;
        if (string.IsNullOrWhiteSpace(raw)) return false;
        string trimmed = raw.Trim();
        foreach (string bad in ForbiddenShellTokens)
            if (trimmed.Contains(bad, StringComparison.Ordinal)) return false;

        if (trimmed[0] == '"')
        {
            int endQuote = trimmed.IndexOf('"', 1);
            if (endQuote <= 1) return false;
            fileName = trimmed[1..endQuote].Trim();
            arguments = endQuote + 1 < trimmed.Length ? trimmed[(endQuote + 1)..].Trim() : string.Empty;
            return !string.IsNullOrWhiteSpace(fileName);
        }
        int sp = trimmed.IndexOf(' ');
        if (sp < 0) { fileName = trimmed; return true; }
        fileName = trimmed[..sp].Trim();
        arguments = trimmed[(sp + 1)..].Trim();
        return !string.IsNullOrWhiteSpace(fileName);
    }

    private SidecarStartResult Finish(bool ready, bool spawned, string code)
    {
        LastStatusCode = code;
        return new(ready, spawned, code);
    }

    private static IManagedSidecarProcess? StartSystemProcess(string fileName, string arguments)
    {
        try
        {
            var psi = new ProcessStartInfo
            {
                FileName = fileName,
                Arguments = arguments,
                UseShellExecute = false,
                CreateNoWindow = true,
            };
            var p = Process.Start(psi);
            return p is null ? null : new SystemManagedProcess(p);
        }
        catch { return null; }
    }

    private sealed class SystemManagedProcess(Process proc) : IManagedSidecarProcess
    {
        public int Pid => proc.Id;
        public bool HasExited { get { try { return proc.HasExited; } catch { return true; } } }

        public void StopCleanly()
        {
            try
            {
                if (!proc.HasExited)
                {
                    proc.Kill(entireProcessTree: true);
                    proc.WaitForExit(1500);
                }
            }
            catch { }
        }

        public void Dispose()
        {
            StopCleanly();
            try { proc.Dispose(); } catch { }
        }
    }

    public void Dispose()
    {
        if (Interlocked.Exchange(ref _disposed, 1) != 0) return;
        Stop();
        if (_ownsProbe && _probe is IDisposable d) d.Dispose();
    }
}
