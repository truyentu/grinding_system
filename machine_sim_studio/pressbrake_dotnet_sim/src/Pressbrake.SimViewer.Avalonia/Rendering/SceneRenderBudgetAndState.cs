namespace Pressbrake.Hmi.Avalonia.Rendering;

public readonly record struct SceneCameraState(double YawDeg = -32.0, double PitchDeg = 22.0, double Zoom = 1.0, double PanX = 0.0, double PanY = 0.0)
{
    public static SceneCameraState Default => new(-32.0, 22.0, 1.0, 0.0, 0.0);
}

public sealed class GpuResourceBudget
{
    public const long MaxGpuResourceSizeBytes = 128L * 1024 * 1024;
    private readonly object _sync = new();
    private long _allocated, _cap = MaxGpuResourceSizeBytes;

    public long AllocatedGpuBytes { get { lock (_sync) return _allocated; } }
    public long EffectiveBudgetCapBytes { get { lock (_sync) return _cap; } set { if (value <= 0 || value > MaxGpuResourceSizeBytes) throw new ArgumentOutOfRangeException(nameof(value)); lock (_sync) _cap = value; } }
    public bool TryReserve(long bytes) { if (bytes < 0) return false; lock (_sync) { if (bytes > _cap || _allocated > _cap - bytes) return false; _allocated += bytes; return true; } }
    public void Release(long bytes) { if (bytes <= 0) return; lock (_sync) _allocated = Math.Max(0L, _allocated - bytes); }
}

public sealed class OnDemandRenderGate
{
    public const long MinMovingFrameIntervalMs = 34;
    private readonly object _sync = new();
    private bool _rendered, _hasMovingSample;
    private long _lastRev, _lastMovingMs = -1_000, _count;
    private SceneCameraState _lastCam;
    private int _lastW, _lastH;
    private string _lastMode = string.Empty;

    public long RenderCount { get { lock (_sync) return _count; } }
    public long LastMovingRenderMonoMs { get { lock (_sync) return _lastMovingMs; } }
    public void Invalidate() { lock (_sync) _rendered = false; }

    public bool TryShouldRender(long? sceneRevision, SceneCameraState cam, int width, int height, string mode, bool anyAxisMoving, long nowMonoMs)
    {
        if (width <= 0 || height <= 0 || string.IsNullOrWhiteSpace(mode)) return false;
        lock (_sync)
        {
            long rev = sceneRevision ?? -1, dt = nowMonoMs - _lastMovingMs;
            bool changed = !_rendered || rev != _lastRev || cam != _lastCam || width != _lastW || height != _lastH || !string.Equals(mode, _lastMode, StringComparison.Ordinal);
            bool movingDue = anyAxisMoving && (!_hasMovingSample || (dt >= MinMovingFrameIntervalMs && dt * 30L >= 1_000L));
            if (!changed && !movingDue) return false;
            _rendered = true; _lastRev = rev; _lastCam = cam; _lastW = width; _lastH = height; _lastMode = mode;
            if (anyAxisMoving) { _hasMovingSample = true; _lastMovingMs = nowMonoMs; }
            _count++; return true;
        }
    }
}
