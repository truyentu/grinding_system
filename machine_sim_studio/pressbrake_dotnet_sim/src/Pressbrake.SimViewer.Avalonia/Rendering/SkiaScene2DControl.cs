using System.Buffers;
using System.Runtime.InteropServices;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Media;
using Avalonia.Media.Imaging;
using Avalonia.Platform;
using Pressbrake.Contracts.Dto;

namespace Pressbrake.Hmi.Avalonia.Rendering;

public sealed class SkiaScene2DControl : Control, IDisposable
{
    private static readonly SolidColorBrush BgBrush = new(Color.FromRgb(18, 22, 30));
    private WriteableBitmap? _wb;
    private RenderSceneDto? _lastScene;
    private SceneCameraState _lastCam = SceneCameraState.Default;
    private bool _lastMoving, _hasInput;
    private long _wbBytes, _lastNowMs;
    private int _disposed;

    public SkiaScene2DControl(GpuResourceBudget? budget = null, OnDemandRenderGate? gate = null) { Name = "SkiaScene2DCanvas"; Budget = budget ?? new(); Gate = gate ?? new(); }
    public GpuResourceBudget Budget { get; }
    public OnDemandRenderGate Gate { get; }
    public WriteableBitmap? CurrentBitmap => _wb;
    public long RenderCount => Gate.RenderCount;

    public bool RefreshScene(RenderSceneDto? scene, SceneCameraState cam, bool anyAxisMoving, long nowMonoMs, int width = 640, int height = 400)
    {
        if (Volatile.Read(ref _disposed) != 0) return false;
        _lastScene = scene; _lastCam = cam; _lastMoving = anyAxisMoving; _lastNowMs = nowMonoMs; _hasInput = true;
        int w = Math.Clamp(Bounds.Width >= 32 ? (int)Bounds.Width : width, 16, 4096), h = Math.Clamp(Bounds.Height >= 32 ? (int)Bounds.Height : height, 16, 4096);
        if (!Gate.TryShouldRender(scene?.RenderSceneRevision, cam, w, h, "2D", anyAxisMoving, nowMonoMs)) return false;
        long bytes = checked((long)w * h * 4L);
        if (_wb is null || _wb.PixelSize.Width != w || _wb.PixelSize.Height != h)
        {
            ReleaseBitmapCore();
            if (!Budget.TryReserve(bytes)) { Gate.Invalidate(); return false; }
            try { _wb = new WriteableBitmap(new PixelSize(w, h), new Vector(96, 96), PixelFormat.Bgra8888, AlphaFormat.Premul); _wbBytes = bytes; }
            catch { Budget.Release(bytes); Gate.Invalidate(); throw; }
        }
        using var skBmp = SkiaScene2DRenderer.RenderToBitmap(scene, w, h, cam);
        using (var fb = _wb.Lock())
        {
            nint srcBase = skBmp.GetPixels(), dstBase = fb.Address;
            int rowLen = w * 4, srcStride = skBmp.RowBytes, dstStride = fb.RowBytes;
            if (srcBase == nint.Zero || dstBase == nint.Zero || srcStride < rowLen || dstStride < rowLen) return false;
            byte[] buf = ArrayPool<byte>.Shared.Rent(rowLen);
            try { for (int y = 0; y < h; y++) { Marshal.Copy(srcBase + (nint)y * srcStride, buf, 0, rowLen); Marshal.Copy(buf, 0, dstBase + (nint)y * dstStride, rowLen); } }
            finally { ArrayPool<byte>.Shared.Return(buf); }
        }
        InvalidateVisual(); return true;
    }

    protected override void OnSizeChanged(SizeChangedEventArgs e) { base.OnSizeChanged(e); if (_hasInput && Bounds.Width >= 32 && Bounds.Height >= 32) RefreshScene(_lastScene, _lastCam, _lastMoving, _lastNowMs, (int)Bounds.Width, (int)Bounds.Height); }

    public override void Render(DrawingContext context)
    {
        var rect = new Rect(0, 0, Bounds.Width > 0 ? Bounds.Width : (_wb?.PixelSize.Width ?? 640), Bounds.Height > 0 ? Bounds.Height : (_wb?.PixelSize.Height ?? 400));
        context.FillRectangle(BgBrush, rect); if (_wb is not null) context.DrawImage(_wb, rect);
    }

    protected override void OnDetachedFromVisualTree(VisualTreeAttachmentEventArgs e) { base.OnDetachedFromVisualTree(e); ReleaseReservation(); }
    public void ReleaseReservation() { ReleaseBitmapCore(); Gate.Invalidate(); }
    private void ReleaseBitmapCore() { _wb?.Dispose(); _wb = null; Budget.Release(Interlocked.Exchange(ref _wbBytes, 0L)); }
    public void Dispose() { if (Interlocked.Exchange(ref _disposed, 1) == 0) ReleaseReservation(); }
}
