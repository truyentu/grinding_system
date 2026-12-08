using System.Numerics;
using System.Runtime.CompilerServices;
using Avalonia;
using Avalonia.OpenGL;
using Avalonia.OpenGL.Controls;
using Avalonia.Threading;
using Pressbrake.Contracts.Dto;
using Silk.NET.OpenGL;

namespace Pressbrake.Hmi.Avalonia.Rendering;

public sealed partial class OpenGlScene3DControl : OpenGlControlBase, IDisposable
{
    private GL? _gl;
    private uint _program, _vao, _vbo, _ebo, _indexCount;
    private int _mvpLoc = -1, _disposed;
    private long _uploadedRev = long.MinValue, _reservedBytes, _fboReservedBytes;
    private RenderSceneDto? _scene;
    private SceneCameraState _cam = SceneCameraState.Default;
    private NativePressbrakeSceneStore? _nativeStore;
    private readonly PressbrakeGlMeshRenderer _nativeRenderer;
    private bool _nativeBudgetDegraded;

    public OpenGlScene3DControl(GpuResourceBudget? budget = null, OnDemandRenderGate? gate = null)
    { Name = "OpenGlScene3DViewport"; Budget = budget ?? new(); Gate = gate ?? new(); _nativeRenderer = new(Budget); _foilRenderer = new(Budget); }
    public GpuResourceBudget Budget { get; }
    public OnDemandRenderGate Gate { get; }
    public NativePressbrakeSceneStore? NativeStore => _nativeStore;
    public SceneCameraState Camera => _cam;
    public bool SimulateGlInitFailure { get; set; }
    public bool ForceSoftware2DFallback { get; set; }
    public bool IsGlInitialized { get; private set; }
    public bool IsNativeRendererInitialized => _nativeRenderer.IsInitialized;
    public bool HasPendingNativeBufferReset => _nativeRenderer.HasPendingBufferReset;
    public string ActiveTierCode { get; private set; } = "ANALYTICAL_INTERNAL_3D";
    public string? FallbackReasonCode { get; private set; }
    public event Action<string>? FallbackTriggered;
    public event Action? GpuFrameRendered;

    public void SetCamera(SceneCameraState cam)
    { _cam = cam; Gate.Invalidate(); if (Volatile.Read(ref _disposed) == 0 && IsVisible && IsGlInitialized) RequestNextFrameRendering(); }

    public long EstimateHudGpuBytes()
    {
        if (Budget.AllocatedGpuBytes > 0) return Budget.AllocatedGpuBytes;
        if (_nativeStore is not { HasRenderableLinks: true } ns || _nativeBudgetDegraded) return 0L;
        double sc = VisualRoot?.RenderScaling ?? 1.0;
        int w = Bounds.Width >= 16 ? (int)Math.Round(Bounds.Width * sc) : 640;
        int h = Bounds.Height >= 16 ? (int)Math.Round(Bounds.Height * sc) : 400;
        long fboBytes = Budget.EffectiveBudgetCapBytes >= 16 * 1024 * 1024 ? (long)w * h * 8L : 0L;
        PressbrakeGlMeshRenderer.TryValidateBudgetForSnapshot(ns.GetSnapshot(), Budget.EffectiveBudgetCapBytes, out long meshBytes);
        return Math.Min(Budget.EffectiveBudgetCapBytes, meshBytes + fboBytes);
    }

    public void AttachNativeStore(NativePressbrakeSceneStore? store)
    {
        if (ReferenceEquals(_nativeStore, store)) return;
        if (_nativeStore is not null) _nativeStore.SceneChanged -= OnNativeSceneChanged;
        _nativeStore = store;
        _nativeBudgetDegraded = false;
        if (_nativeStore is not null) _nativeStore.SceneChanged += OnNativeSceneChanged;
        Gate.Invalidate();
    }

    public void SyncScene(RenderSceneDto? scene, SceneCameraState cam, bool anyAxisMoving, long nowMonoMs)
    {
        if (Volatile.Read(ref _disposed) != 0) return;
        _scene = scene;
        _cam = cam;
        if (SimulateGlInitFailure || ForceSoftware2DFallback) { TriggerFallback("GL_CONTEXT_UNAVAILABLE"); return; }

        bool useNative = false;
        long effectiveRev = scene?.RenderSceneRevision ?? -1;
        if (_nativeStore is { HasRenderableLinks: true } ns && !_nativeBudgetDegraded)
        {
            var snap = ns.GetSnapshot();
            if (PressbrakeGlMeshRenderer.TryValidateBudgetForSnapshot(snap, Budget.EffectiveBudgetCapBytes, out _))
            {
                useNative = true;
                ActiveTierCode = "NATIVE_SIDECAR_3D";
                effectiveRev = HashCode.Combine(effectiveRev, snap.SceneRevision, snap.MeshRevision);
            }
            else _nativeBudgetDegraded = true;
        }
        if (!useNative)
        {
            ActiveTierCode = "ANALYTICAL_INTERNAL_3D";
            if (Mesh3DBufferBuilder.BuildTriangulatedBuffers(scene, Budget.EffectiveBudgetCapBytes).BudgetExceeded)
            { TriggerFallback("GPU_MEMORY_BUDGET_EXCEEDED"); return; }
        }
        int w = Bounds.Width >= 16 ? (int)Bounds.Width : 640, h = Bounds.Height >= 16 ? (int)Bounds.Height : 400;
        if (Gate.TryShouldRender(effectiveRev, cam, w, h, "3D", anyAxisMoving, nowMonoMs)) RequestNextFrameRendering();
        ScheduleMissingGlProbe();
    }
    protected override void OnAttachedToVisualTree(VisualTreeAttachmentEventArgs e)
    { base.OnAttachedToVisualTree(e); ScheduleMissingGlProbe(); }
    protected override void OnDetachedFromVisualTree(VisualTreeAttachmentEventArgs e)
    { base.OnDetachedFromVisualTree(e); FlushPendingAnimationCallbacksToFallback(); ReleaseReservation(); }

    protected override void OnOpenGlInit(GlInterface gl)
    {
        if (SimulateGlInitFailure || ForceSoftware2DFallback) { TriggerFallback("GL_CONTEXT_UNAVAILABLE"); return; }
        uint vs = 0, fs = 0;
        try
        {
            var api = GL.GetApi(gl.GetProcAddress);
            _gl = api;
            bool isGles = gl.ContextInfo.Version.Type == GlProfileType.OpenGLES;
            string hdr = isGles ? "#version 300 es\nprecision mediump float;\n" : "#version 330 core\n";
            try
            {
                vs = Compile(api, ShaderType.VertexShader, hdr +
                    "layout(location=0) in vec3 aPos; layout(location=1) in vec3 aNorm; " +
                    "layout(location=2) in vec3 aCol; uniform mat4 uMvp; out vec3 vCol; " +
                    "void main(){ float l = 0.35 + 0.65 * abs(aNorm.z * 0.6 + aNorm.y * 0.8); " +
                    "vCol = aCol * l; gl_Position = uMvp * vec4(aPos, 1.0); }");
                fs = Compile(api, ShaderType.FragmentShader, hdr +
                    "in vec3 vCol; out vec4 FragColor; void main(){ FragColor = vec4(vCol, 1.0); }");
                _program = api.CreateProgram();
                api.AttachShader(_program, vs); api.AttachShader(_program, fs); api.LinkProgram(_program);
            }
            finally { if (vs != 0) api.DeleteShader(vs); if (fs != 0) api.DeleteShader(fs); }
            api.GetProgram(_program, ProgramPropertyARB.LinkStatus, out int ok);
            if (ok == 0) throw new InvalidOperationException("GL_SHADER_LINK_FAILED");

            _mvpLoc = api.GetUniformLocation(_program, "uMvp");
            _vao = api.GenVertexArray(); _vbo = api.GenBuffer(); _ebo = api.GenBuffer();
            api.BindVertexArray(_vao);
            api.BindBuffer(BufferTargetARB.ArrayBuffer, _vbo);
            api.BindBuffer(BufferTargetARB.ElementArrayBuffer, _ebo);
            uint stride = 9 * sizeof(float);
            api.EnableVertexAttribArray(0); api.VertexAttribPointer(0, 3, GLEnum.Float, false, stride, 0);
            api.EnableVertexAttribArray(1); api.VertexAttribPointer(1, 3, GLEnum.Float, false, stride, 3 * sizeof(float));
            api.EnableVertexAttribArray(2); api.VertexAttribPointer(2, 3, GLEnum.Float, false, stride, 6 * sizeof(float));
            api.BindVertexArray(0);
            _nativeRenderer.Initialize(api, isGles);
            InitializeFoilRenderer(api, isGles);
            IsGlInitialized = true; _uploadedRev = long.MinValue;
        }
        catch { DeleteGlHandlesInContext(); TriggerFallback("GL_CONTEXT_UNAVAILABLE"); }
    }

    protected override void OnOpenGlRender(GlInterface gl, int fb)
    {
        if (!IsGlInitialized || _gl is not { } api) return;
        PumpScheduledAnimationFrames();
        double sc = VisualRoot?.RenderScaling ?? 1.0;
        int w = Math.Max(1, (int)Math.Round(Bounds.Width * sc)), h = Math.Max(1, (int)Math.Round(Bounds.Height * sc));
        api.BindFramebuffer(FramebufferTarget.Framebuffer, (uint)fb);
        api.Viewport(0, 0, (uint)w, (uint)h);
        api.Enable(EnableCap.DepthTest);
        api.ClearColor(0.07f, 0.09f, 0.12f, 1.0f);
        api.Clear(ClearBufferMask.ColorBufferBit | ClearBufferMask.DepthBufferBit);
        SyncFboSurfaceBudget(w, h);

        if (TryRenderFoilFrame(api, w, h)) { NotifyFirstGpuFrame(); ContinueScheduledAnimationFrames(); return; }
        if (_nativeStore is { HasRenderableLinks: true } ns && !_nativeBudgetDegraded && _nativeRenderer.IsInitialized)
        {
            ReleaseAnalyticalOnly();
            if (_nativeRenderer.Render(api, ns.GetSnapshot(), _cam, w, h))
            {
                ActiveTierCode = "NATIVE_SIDECAR_3D";
                NotifyFirstGpuFrame();
                ContinueScheduledAnimationFrames();
                return;
            }
            _nativeBudgetDegraded = true;
        }
        RenderAnalytical(api, w, h);
        NotifyFirstGpuFrame();
        ContinueScheduledAnimationFrames();
    }

    protected override void OnOpenGlDeinit(GlInterface gl) => DeleteGlHandlesInContext();
    protected override void OnOpenGlLost() => HandleContextLost();
    public void HandleContextLost() { ClearHandlesWithoutContext(); TriggerFallback("GL_CONTEXT_UNAVAILABLE"); }
    public void ReleaseReservation()
    { ReleaseAnalyticalOnly(); Budget.Release(Interlocked.Exchange(ref _fboReservedBytes, 0L)); _nativeRenderer.ReleaseReservationDeferred(); ReleaseFoilReservation(); Gate.Invalidate(); }
    private void SyncFboSurfaceBudget(int w, int h)
    {
        long want = Budget.EffectiveBudgetCapBytes >= 16 * 1024 * 1024 ? (long)w * h * 8L : 0L, cur = Volatile.Read(ref _fboReservedBytes);
        if (want == cur) return;
        if (cur > 0) Budget.Release(Interlocked.Exchange(ref _fboReservedBytes, 0L));
        if (want > 0 && Budget.TryReserve(want)) Interlocked.Exchange(ref _fboReservedBytes, want);
    }

    private void RenderAnalytical(GL api, int w, int h)
    {
        ActiveTierCode = "ANALYTICAL_INTERNAL_3D";
        long rev = _scene?.RenderSceneRevision ?? -1;
        if (_uploadedRev != rev)
        {
            var built = Mesh3DBufferBuilder.BuildTriangulatedBuffers(_scene, Budget.EffectiveBudgetCapBytes);
            ReleaseAnalyticalOnly();
            if (built.BudgetExceeded || !Budget.TryReserve(built.EstimatedGpuBytes))
            { DeleteGlHandlesInContext(); TriggerFallback("GPU_MEMORY_BUDGET_EXCEEDED"); return; }
            _reservedBytes = built.EstimatedGpuBytes;
            api.BindVertexArray(_vao); api.BindBuffer(BufferTargetARB.ArrayBuffer, _vbo);
            api.BufferData<float>(BufferTargetARB.ArrayBuffer, (nuint)(built.Vertices.Length * sizeof(float)), built.Vertices.AsSpan(), BufferUsageARB.StaticDraw);
            api.BindBuffer(BufferTargetARB.ElementArrayBuffer, _ebo);
            api.BufferData<uint>(BufferTargetARB.ElementArrayBuffer, (nuint)(built.Indices.Length * sizeof(uint)), built.Indices.AsSpan(), BufferUsageARB.StaticDraw);
            api.BindVertexArray(0); _indexCount = (uint)built.Indices.Length; _uploadedRev = rev;
        }
        if (_indexCount == 0 || _program == 0) return;
        float yaw = (float)(_cam.YawDeg * Math.PI / 180.0), pitch = (float)(Math.Clamp(_cam.PitchDeg, -85.0, 85.0) * Math.PI / 180.0);
        float zoom = (float)Math.Clamp(_cam.Zoom, 0.25, 8.0), aspect = Math.Max(0.2f, (float)w / h);
        float px = (float)((SkiaScene2DRenderer.IsValidMm(_cam.PanX) ? _cam.PanX : 0.0) * 0.005);
        float py = (float)((SkiaScene2DRenderer.IsValidMm(_cam.PanY) ? _cam.PanY : 0.0) * 0.005);
        var mvp = Matrix4x4.CreateFromYawPitchRoll(yaw, pitch, 0f) * Matrix4x4.CreateScale(zoom / aspect, zoom, -0.5f) * Matrix4x4.CreateTranslation(px, py, 0f);
        Span<float> mat = [
            mvp.M11, mvp.M12, mvp.M13, mvp.M14, mvp.M21, mvp.M22, mvp.M23, mvp.M24,
            mvp.M31, mvp.M32, mvp.M33, mvp.M34, mvp.M41, mvp.M42, mvp.M43, mvp.M44];
        api.UseProgram(_program);
        if (_mvpLoc >= 0) api.UniformMatrix4(_mvpLoc, 1, false, (ReadOnlySpan<float>)mat);
        api.BindVertexArray(_vao);
        api.DrawElements(PrimitiveType.Triangles, _indexCount, DrawElementsType.UnsignedInt, in Unsafe.NullRef<byte>());
        api.BindVertexArray(0);
    }

    private void ReleaseAnalyticalOnly() { Budget.Release(Interlocked.Exchange(ref _reservedBytes, 0L)); _uploadedRev = long.MinValue; _indexCount = 0; }

    private void ScheduleMissingGlProbe()
    {
        if (!IsVisible || VisualRoot is null || IsGlInitialized || FallbackReasonCode is not null) return;
        Dispatcher.UIThread.Post(() =>
        {
            if (Volatile.Read(ref _disposed) == 0 && IsVisible && VisualRoot is not null && !IsGlInitialized && FallbackReasonCode is null)
                TriggerFallback("GL_CONTEXT_UNAVAILABLE");
        }, DispatcherPriority.Background);
    }

    private static uint Compile(GL api, ShaderType type, string src)
    {
        uint s = api.CreateShader(type); api.ShaderSource(s, src); api.CompileShader(s);
        api.GetShader(s, ShaderParameterName.CompileStatus, out int ok);
        if (ok != 0) return s;
        api.DeleteShader(s); throw new InvalidOperationException("GL_SHADER_COMPILE_FAILED");
    }

    private void TriggerFallback(string code) { ReleaseReservation(); ActiveTierCode = "FALLBACK_2D"; FallbackReasonCode = code; FallbackTriggered?.Invoke(code); }

    private void ClearHandlesWithoutContext()
    {
        _nativeRenderer.ReleaseAll(null); ReleaseFoilAll(null); Budget.Release(Interlocked.Exchange(ref _fboReservedBytes, 0L));
        _gl = null; _vao = _vbo = _ebo = _program = 0; IsGlInitialized = false;
        ReleaseAnalyticalOnly(); Gate.Invalidate();
    }

    private void DeleteGlHandlesInContext()
    {
        try
        {
            if (_gl is { } api)
            {
                _nativeRenderer.ReleaseAll(api);
                ReleaseFoilAll(api);
                if (_vao != 0) api.DeleteVertexArray(_vao);
                if (_vbo != 0) api.DeleteBuffer(_vbo);
                if (_ebo != 0) api.DeleteBuffer(_ebo);
                if (_program != 0) api.DeleteProgram(_program);
                api.Dispose();
            }
        }
        catch { }
        ClearHandlesWithoutContext();
    }
    public void Dispose()
    {
        if (Interlocked.Exchange(ref _disposed, 1) != 0) return;
        if (_nativeStore is not null) _nativeStore.SceneChanged -= OnNativeSceneChanged;
        ClearHandlesWithoutContext();
    }
}
