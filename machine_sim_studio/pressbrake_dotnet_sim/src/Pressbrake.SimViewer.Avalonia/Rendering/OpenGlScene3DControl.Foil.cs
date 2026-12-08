using System.Diagnostics;
using Avalonia.Controls;
using Avalonia.Threading;
using Silk.NET.OpenGL;

namespace Pressbrake.Hmi.Avalonia.Rendering;

/// <summary>
/// Foil Hinge Tree (<c>STEP-3D-U3</c>) OpenGL rendering hook on <see cref="OpenGlScene3DControl"/>.
/// Renders live articulated Foil meshes with CAD black outline edges, Tooling Focus, Ghost Upper Punch,
/// and swept-angle red collision highlights at 60 fps inside the existing GPU memory budget.
/// </summary>
public sealed partial class OpenGlScene3DControl
{
    private readonly FoilOpenGlRenderer _foilRenderer;
    private readonly List<Action<TimeSpan>> _pendingAnimCallbacks = new();
    private readonly Stopwatch _animClock = Stopwatch.StartNew();
    private bool _notifiedFirstGpuFrame, _pumpingAnimFrames;
    private long _lastFoilRenderKey = long.MinValue;
    private long _fpsLastSampleTs;
    private int _fpsFrameCount;

    public bool IsFoilRendererInitialized => _foilRenderer.IsInitialized;
    public double MeasuredFps { get; private set; }

    public void ScheduleAnimationFrame(Action<TimeSpan> callback)
    {
        if (Volatile.Read(ref _disposed) != 0) return;
        if (!IsGlInitialized || !IsVisible)
        {
            if (TopLevel.GetTopLevel(this) is { } tl) { tl.RequestAnimationFrame(callback); return; }
            Dispatcher.UIThread.Post(() => callback(_animClock.Elapsed), DispatcherPriority.Render);
            return;
        }
        if (!_pendingAnimCallbacks.Contains(callback)) _pendingAnimCallbacks.Add(callback);
        if (!_pumpingAnimFrames) RequestNextFrameRendering();
    }

    private void PumpScheduledAnimationFrames()
    {
        if (_pendingAnimCallbacks.Count == 0) return;
        _pumpingAnimFrames = true;
        try
        {
            var ts = _animClock.Elapsed;
            var batch = _pendingAnimCallbacks.ToArray();
            _pendingAnimCallbacks.Clear();
            foreach (var cb in batch) cb(ts);
        }
        finally { _pumpingAnimFrames = false; }
    }

    private void ContinueScheduledAnimationFrames()
    {
        if (_pendingAnimCallbacks.Count > 0 && Volatile.Read(ref _disposed) == 0 && IsVisible && IsGlInitialized)
            RequestNextFrameRendering();
    }

    private void FlushPendingAnimationCallbacksToFallback()
    {
        if (_pendingAnimCallbacks.Count == 0) return;
        Dispatcher.UIThread.Post(() =>
        {
            if (Volatile.Read(ref _disposed) != 0 || (VisualRoot is not null && IsVisible && IsGlInitialized) || _pendingAnimCallbacks.Count == 0)
                return;
            var batch = _pendingAnimCallbacks.ToArray();
            _pendingAnimCallbacks.Clear();
            var ts = _animClock.Elapsed;
            foreach (var cb in batch) cb(ts);
        }, DispatcherPriority.Background);
    }

    private void InitializeFoilRenderer(GL api, bool isGles) => _foilRenderer.Initialize(api, isGles);

    private bool TryRenderFoilFrame(GL api, int w, int h)
    {
        if (_nativeStore is not { HasActiveFoilFrame: true } ns || !_foilRenderer.IsInitialized)
            return false;
        var frame = ns.GetActiveFoilFrame();
        if (frame is null) return false;
        var snap = ns.GetSnapshot();
        bool focus = string.Equals(snap.CameraPreset, "TOOLING_FOCUS", StringComparison.OrdinalIgnoreCase);
        ReleaseAnalyticalOnly();
        if (_foilRenderer.Render(api, frame, _cam, w, h, snap.GhostUpperTool, focus, drawMachineContext: true))
        {
            ActiveTierCode = "FOIL_OPENGL_3D";
            RecordGpuFrameTiming();
            return true;
        }
        return false;
    }

    private void RecordGpuFrameTiming()
    {
        long now = Stopwatch.GetTimestamp();
        if (_fpsLastSampleTs == 0) { _fpsLastSampleTs = now; _fpsFrameCount = 1; return; }
        double elapsed = (now - _fpsLastSampleTs) / (double)Stopwatch.Frequency;
        if (elapsed > 1.5) { _fpsLastSampleTs = now; _fpsFrameCount = 1; return; }
        _fpsFrameCount++;
        if (elapsed >= 0.45)
        {
            MeasuredFps = Math.Round(_fpsFrameCount / elapsed, 1);
            _fpsLastSampleTs = now;
            _fpsFrameCount = 0;
        }
    }

    private void NotifyFirstGpuFrame()
    {
        if (_notifiedFirstGpuFrame) return;
        _notifiedFirstGpuFrame = true;
        Dispatcher.UIThread.Post(() => GpuFrameRendered?.Invoke());
    }

    private void OnNativeSceneChanged()
    {
        if (Volatile.Read(ref _disposed) != 0) return;
        if (_nativeStore is { HasActiveFoilFrame: true } ns)
        {
            var snap = ns.GetSnapshot();
            long key = HashCode.Combine(ns.FoilRevision, snap.GhostUpperTool, snap.CameraPreset);
            if (key == Interlocked.Exchange(ref _lastFoilRenderKey, key)) return;
        }
        _nativeBudgetDegraded = false;
        if (_pumpingAnimFrames) return;
        if (Dispatcher.UIThread.CheckAccess())
        { if (IsVisible && IsGlInitialized) RequestNextFrameRendering(); }
        else
            Dispatcher.UIThread.Post(() => { if (Volatile.Read(ref _disposed) == 0 && IsVisible && IsGlInitialized) RequestNextFrameRendering(); });
    }

    private void ReleaseFoilReservation() => _foilRenderer.ReleaseReservationDeferred();
    private void ReleaseFoilAll(GL? api) => _foilRenderer.ReleaseAll(api);
}
