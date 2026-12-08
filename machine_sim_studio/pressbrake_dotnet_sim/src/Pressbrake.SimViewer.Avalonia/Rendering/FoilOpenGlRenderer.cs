using System.Numerics;
using System.Runtime.CompilerServices;
using Silk.NET.OpenGL;

namespace Pressbrake.Hmi.Avalonia.Rendering;

/// <summary>
/// Direct OpenGL 3.3 Core / OpenGL ES 3.0 renderer for articulated 3D <c>FoilHingeTreeDto</c>
/// (<c>STEP-3D-U3 + CAM-U5</c>): renders lit sheet metal, black CAD outline edges, <c>#FF6D00/#00BFA5</c>
/// crease ribbons, V-die, real hollow <c>C-Feature</c> Gooseneck + <c>Horn</c> upper punch, backgauge fingers,
/// and red swept-angle collision highlights.
/// </summary>
public sealed partial class FoilOpenGlRenderer
{
    private static readonly Vector3 SheetGoldCol = new(0.84f, 0.67f, 0.44f);
    private static readonly Vector3 SheetColRed = new(0.95f, 0.16f, 0.14f);
    private static readonly Vector3 CadBlackCol = new(0.06f, 0.08f, 0.11f);
    private static readonly Vector3 ActiveCreaseCol = new(1.00f, 0.43f, 0.00f);
    private static readonly Vector3 DoneCreaseCol = new(0.00f, 0.75f, 0.65f);
    private static readonly Vector3 DieSteelCol = new(0.30f, 0.36f, 0.44f);
    private static readonly Vector3 PunchSteelCol = new(0.48f, 0.55f, 0.65f);
    private static readonly Vector3 HornSteelCol = new(0.36f, 0.62f, 0.68f);
    private static readonly Vector3 BackgaugeOrange = new(0.92f, 0.38f, 0.08f);
    private static readonly Vector3 BackgaugeRetractAmber = new(0.98f, 0.72f, 0.12f);
    private static readonly Vector3 TableBlueCol = new(0.18f, 0.31f, 0.49f);

    private readonly GpuResourceBudget _budget;
    private uint _triProgram, _lineProgram, _dynVao, _dynVbo, _dynEbo, _lineVao, _lineVbo;
    private int _triMvpLoc = -1, _triColLoc = -1, _triAlphaLoc = -1, _lineMvpLoc = -1, _lineColLoc = -1;
    private long _reservedBytes;
    private Matrix4x4 _baseVp = Matrix4x4.Identity;
    private const long DynamicScratchBudgetBytes = 512 * 1024;

    public FoilOpenGlRenderer(GpuResourceBudget budget) =>
        _budget = budget ?? throw new ArgumentNullException(nameof(budget));

    public bool IsInitialized => _triProgram != 0 && _lineProgram != 0;

    public void Initialize(GL api, bool isGles)
    {
        string hdr = isGles ? "#version 300 es\nprecision mediump float;\n" : "#version 330 core\n";
        _triProgram = Link(api,
            hdr + "layout(location=0) in vec3 aPos; layout(location=1) in vec3 aNorm; uniform mat4 uMvp; out vec3 vN;" +
            "void main(){ vN = normalize(aNorm); gl_Position = uMvp * vec4(aPos, 1.0); }",
            hdr + "in vec3 vN; uniform vec3 uColor; uniform float uAlpha; out vec4 FragColor;" +
            "void main(){ vec3 n = normalize(vN); float l = 0.30 + 0.52*abs(dot(n, normalize(vec3(0.4,0.85,0.45))))" +
            " + 0.24*max(dot(n, normalize(vec3(-0.6,0.3,-0.5))), 0.0); FragColor = vec4(clamp(uColor*l, 0.0, 1.0), uAlpha); }");
        _lineProgram = Link(api,
            hdr + "layout(location=0) in vec3 aPos; uniform mat4 uMvp; void main(){ gl_Position = uMvp * vec4(aPos, 1.0); }",
            hdr + "uniform vec3 uColor; out vec4 FragColor; void main(){ FragColor = vec4(uColor, 1.0); }");

        _triMvpLoc = api.GetUniformLocation(_triProgram, "uMvp");
        _triColLoc = api.GetUniformLocation(_triProgram, "uColor");
        _triAlphaLoc = api.GetUniformLocation(_triProgram, "uAlpha");
        _lineMvpLoc = api.GetUniformLocation(_lineProgram, "uMvp");
        _lineColLoc = api.GetUniformLocation(_lineProgram, "uColor");

        _dynVao = api.GenVertexArray(); _dynVbo = api.GenBuffer(); _dynEbo = api.GenBuffer();
        api.BindVertexArray(_dynVao);
        api.BindBuffer(BufferTargetARB.ArrayBuffer, _dynVbo);
        api.BindBuffer(BufferTargetARB.ElementArrayBuffer, _dynEbo);
        api.EnableVertexAttribArray(0); api.VertexAttribPointer(0, 3, GLEnum.Float, false, 6 * sizeof(float), 0);
        api.EnableVertexAttribArray(1); api.VertexAttribPointer(1, 3, GLEnum.Float, false, 6 * sizeof(float), 3 * sizeof(float));

        _lineVao = api.GenVertexArray(); _lineVbo = api.GenBuffer();
        api.BindVertexArray(_lineVao);
        api.BindBuffer(BufferTargetARB.ArrayBuffer, _lineVbo);
        api.EnableVertexAttribArray(0); api.VertexAttribPointer(0, 3, GLEnum.Float, false, 3 * sizeof(float), 0);
        api.BindVertexArray(0);
        InitializeStaticToolingGpuBuffers(api);
    }

    public bool Render(
        GL api, FoilHingeKinematicsClient.FoilRenderFrame frame, SceneCameraState cam,
        int w, int h, bool ghostUpperTool, bool toolingFocus, bool drawMachineContext)
    {
        if (!IsInitialized) return false;
        if (_reservedBytes == 0 && _budget.TryReserve(DynamicScratchBudgetBytes))
            _reservedBytes = DynamicScratchBudgetBytes;

        BuildFoilCamera(frame, cam, w, h, toolingFocus, out var vp);
        _baseVp = vp;
        Span<float> vpArr = stackalloc float[16];
        WriteMat4(vp, vpArr);

        api.Enable(EnableCap.DepthTest);
        api.DepthFunc(DepthFunction.Less);
        api.Enable(EnableCap.PolygonOffsetFill);
        api.PolygonOffset(1.0f, 1.0f);
        api.Disable(EnableCap.Blend);
        api.DepthMask(true);

        // 1. Opaque Pass: Lower Die, Table, Backgauge Fingers + Foil Flanges
        api.UseProgram(_triProgram);
        if (_triMvpLoc >= 0) api.UniformMatrix4(_triMvpLoc, 1, false, (ReadOnlySpan<float>)vpArr);

        float zc = (float)frame.StationCenterZMm;
        float spanZ = frame.StationLengthMm >= 20.0
            ? (float)frame.StationLengthMm
            : MathF.Max(220f, (frame.BoundsMax.Z - frame.BoundsMin.Z) + 120f);
        if (drawMachineContext)
            DrawLowerDieTableAndBackgauge(api, frame, zc, spanZ);

        // Restore identity model matrix after DrawBox/extruded transforms before drawing world-space flanges
        if (_triMvpLoc >= 0) api.UniformMatrix4(_triMvpLoc, 1, false, (ReadOnlySpan<float>)vpArr);
        foreach (var fl in frame.Flanges)
        {
            if (fl.InterleavedPosNorm.Length == 0 || fl.Indices.Length == 0) continue;
            var col = fl.IsColliding ? SheetColRed : SheetGoldCol;
            DrawTriangles(api, fl.InterleavedPosNorm, fl.Indices, col, 1.0f);
        }
        api.Disable(EnableCap.PolygonOffsetFill);

        // 2. Crisp Black CAD Outline Edges & 3D Crease Lines
        api.UseProgram(_lineProgram);
        if (_lineMvpLoc >= 0) api.UniformMatrix4(_lineMvpLoc, 1, false, (ReadOnlySpan<float>)vpArr);
        foreach (var fl in frame.Flanges)
            if (fl.CadEdgeLinesPos.Length >= 6)
                DrawLines(api, fl.CadEdgeLinesPos, fl.IsColliding ? SheetColRed : CadBlackCol);

        Span<float> creaseBuf = stackalloc float[6];
        foreach (var cr in frame.Creases)
        {
            creaseBuf[0] = cr.P0.X; creaseBuf[1] = cr.P0.Y + 0.5f; creaseBuf[2] = cr.P0.Z;
            creaseBuf[3] = cr.P1.X; creaseBuf[4] = cr.P1.Y + 0.5f; creaseBuf[5] = cr.P1.Z;
            var col = cr.IsActive ? (frame.HasCollision ? SheetColRed : ActiveCreaseCol) : (cr.IsCompleted ? DoneCreaseCol : CadBlackCol);
            DrawLinesSpan(api, creaseBuf, col);
        }

        // 3. Clean Single-Layer Translucent Pass (Depth-Only Prepass -> Lequal Blend: ZERO back-face ghosting!)
        api.UseProgram(_triProgram);
        if (_triMvpLoc >= 0) api.UniformMatrix4(_triMvpLoc, 1, false, (ReadOnlySpan<float>)vpArr);
        if (drawMachineContext)
        {
            api.Disable(EnableCap.Blend);
            api.ColorMask(false, false, false, false);
            api.DepthMask(true);
            api.DepthFunc(DepthFunction.Less);
            DrawUpperPunchAndRam(api, frame, zc, spanZ, ghostUpperTool);

            api.ColorMask(true, true, true, true);
            api.Enable(EnableCap.Blend);
            api.BlendFunc(BlendingFactor.SrcAlpha, BlendingFactor.OneMinusSrcAlpha);
            api.DepthMask(false);
            api.DepthFunc(DepthFunction.Lequal);
            DrawUpperPunchAndRam(api, frame, zc, spanZ, ghostUpperTool);
            api.DepthFunc(DepthFunction.Less);
        }
        else
        {
            api.Enable(EnableCap.Blend);
            api.BlendFunc(BlendingFactor.SrcAlpha, BlendingFactor.OneMinusSrcAlpha);
            api.DepthMask(false);
        }

        if (frame.HasCollision && frame.InterferenceMin is { } imn && frame.InterferenceMax is { } imx)
            DrawBox(api, imn - new Vector3(2f), imx + new Vector3(2f), SheetColRed, 0.52f);

        api.DepthFunc(DepthFunction.Less);
        api.DepthMask(true);
        api.Disable(EnableCap.Blend);
        api.BindVertexArray(0);
        return true;
    }

    private void DrawTriangles(GL api, float[] posNorm, uint[] indices, Vector3 col, float alpha)
    {
        if (_triColLoc >= 0) api.Uniform3(_triColLoc, col.X, col.Y, col.Z);
        if (_triAlphaLoc >= 0) api.Uniform1(_triAlphaLoc, alpha);
        api.BindVertexArray(_dynVao);
        api.BindBuffer(BufferTargetARB.ArrayBuffer, _dynVbo);
        api.BufferData<float>(BufferTargetARB.ArrayBuffer, (nuint)(posNorm.Length * sizeof(float)), posNorm.AsSpan(), BufferUsageARB.StreamDraw);
        api.BindBuffer(BufferTargetARB.ElementArrayBuffer, _dynEbo);
        api.BufferData<uint>(BufferTargetARB.ElementArrayBuffer, (nuint)(indices.Length * sizeof(uint)), indices.AsSpan(), BufferUsageARB.StreamDraw);
        api.DrawElements(PrimitiveType.Triangles, (uint)indices.Length, DrawElementsType.UnsignedInt, in Unsafe.NullRef<byte>());
    }

    private void DrawLines(GL api, float[] pts, Vector3 col) => DrawLinesSpan(api, pts.AsSpan(), col);

    private void DrawLinesSpan(GL api, ReadOnlySpan<float> pts, Vector3 col)
    {
        if (_lineColLoc >= 0) api.Uniform3(_lineColLoc, col.X, col.Y, col.Z);
        api.BindVertexArray(_lineVao);
        api.BindBuffer(BufferTargetARB.ArrayBuffer, _lineVbo);
        api.BufferData<float>(BufferTargetARB.ArrayBuffer, (nuint)(pts.Length * sizeof(float)), pts, BufferUsageARB.StreamDraw);
        api.DrawArrays(PrimitiveType.Lines, 0, (uint)(pts.Length / 3));
    }

    private void SetModelTransform(GL api, in Matrix4x4 model)
    {
        if (_triMvpLoc < 0) return;
        Span<float> arr = stackalloc float[16];
        WriteMat4(model * _baseVp, arr);
        api.UniformMatrix4(_triMvpLoc, 1, false, (ReadOnlySpan<float>)arr);
    }

    private static void BuildFoilCamera(
        FoilHingeKinematicsClient.FoilRenderFrame f, SceneCameraState cam, int w, int h, bool focus, out Matrix4x4 vp)
    {
        // Lock span & target Y across bend angles (0..180 deg) so camera NEVER breathes/jitters during stroke
        float span = f.CameraSpanMm > 10.0
            ? (float)f.CameraSpanMm
            : MathF.Max(160f, MathF.Max((f.BoundsMax - f.BoundsMin).X, MathF.Max((f.BoundsMax - f.BoundsMin).Y, (f.BoundsMax - f.BoundsMin).Z)));
        float zoom = (float)Math.Clamp(cam.Zoom, 0.35, 6.0) * (focus ? 1.45f : 1.0f);
        float dist = span * 1.95f / zoom;
        float yaw = (float)((cam.YawDeg + 20.0) * Math.PI / 180.0);
        float pitch = (float)(Math.Clamp(cam.PitchDeg, -80.0, 80.0) * Math.PI / 180.0);
        var tgt = new Vector3(0f, 24f, (float)f.StationCenterZMm);
        var eye = tgt + new Vector3(dist * MathF.Cos(pitch) * MathF.Sin(yaw), dist * MathF.Sin(pitch), dist * MathF.Cos(pitch) * MathF.Cos(yaw));
        var view = Matrix4x4.CreateLookAt(eye, tgt, Vector3.UnitY);
        float fl = 1f / MathF.Tan(MathF.PI / 7.5f), nf = 1f / (5f - 12000f);
        var proj = new Matrix4x4(fl / Math.Max(0.2f, (float)w / Math.Max(1, h)), 0, 0, 0, 0, fl, 0, 0, 0, 0, 12005f * nf, -1, 0, 0, 2f * 12000f * 5f * nf, 0);
        vp = view * proj;
    }

    private static void WriteMat4(in Matrix4x4 m, Span<float> d)
    {
        d[0] = m.M11; d[1] = m.M12; d[2] = m.M13; d[3] = m.M14; d[4] = m.M21; d[5] = m.M22; d[6] = m.M23; d[7] = m.M24;
        d[8] = m.M31; d[9] = m.M32; d[10] = m.M33; d[11] = m.M34; d[12] = m.M41; d[13] = m.M42; d[14] = m.M43; d[15] = m.M44;
    }

    private static uint Link(GL api, string vsSrc, string fsSrc)
    {
        uint vs = Compile(api, ShaderType.VertexShader, vsSrc), fs = Compile(api, ShaderType.FragmentShader, fsSrc);
        uint p = api.CreateProgram();
        api.AttachShader(p, vs); api.AttachShader(p, fs); api.LinkProgram(p);
        api.DeleteShader(vs); api.DeleteShader(fs);
        api.GetProgram(p, ProgramPropertyARB.LinkStatus, out int ok);
        if (ok == 0) { api.DeleteProgram(p); throw new InvalidOperationException("FOIL_GL_LINK_FAILED"); }
        return p;
    }

    private static uint Compile(GL api, ShaderType t, string s)
    {
        uint sh = api.CreateShader(t); api.ShaderSource(sh, s); api.CompileShader(sh);
        api.GetShader(sh, ShaderParameterName.CompileStatus, out int ok);
        if (ok != 0) return sh;
        api.DeleteShader(sh); throw new InvalidOperationException("FOIL_GL_COMPILE_FAILED");
    }

    public void ReleaseReservationDeferred()
    {
        long r = Interlocked.Exchange(ref _reservedBytes, 0L);
        if (r > 0) _budget.Release(r);
    }

    public void ReleaseAll(GL? api)
    {
        if (api is not null)
        {
            ReleaseToolingGpuBuffers(api);
            if (_dynVao != 0) api.DeleteVertexArray(_dynVao);
            if (_dynVbo != 0) api.DeleteBuffer(_dynVbo);
            if (_dynEbo != 0) api.DeleteBuffer(_dynEbo);
            if (_lineVao != 0) api.DeleteVertexArray(_lineVao);
            if (_lineVbo != 0) api.DeleteBuffer(_lineVbo);
            if (_triProgram != 0) api.DeleteProgram(_triProgram);
            if (_lineProgram != 0) api.DeleteProgram(_lineProgram);
        }
        _dynVao = _dynVbo = _dynEbo = _lineVao = _lineVbo = _triProgram = _lineProgram = 0;
        if (api is null) ReleaseToolingGpuBuffers(null);
        ReleaseReservationDeferred();
    }
}
