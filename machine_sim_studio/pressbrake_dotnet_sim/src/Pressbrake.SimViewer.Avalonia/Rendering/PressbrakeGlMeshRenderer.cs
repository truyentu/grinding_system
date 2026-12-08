using System.Numerics;
using System.Runtime.CompilerServices;
using Silk.NET.OpenGL;

namespace Pressbrake.Hmi.Avalonia.Rendering;

/// <summary>
/// Two-pass OpenGL 3.3 Core / OpenGL ES 3.0 renderer for Pressbrake E01..E28 meshes:
/// Pass 1 opaque (floor grid + solid links + 3D UP-03 crease highlights) and Pass 2 translucent
/// (XRAY_GHOST hoods/guards + Ghost Upper Tool E13/E14 + AOPD laser box), capped by GpuResourceBudget.
/// </summary>
public sealed partial class PressbrakeGlMeshRenderer
{
    private sealed class LinkGpuSlot
    {
        public uint Vao, Vbo, Ebo, IndexCount;
        public long MeshVersion = -1, ReservedBytes;
    }

    private const long FloorGridBytes = 4096;
    private static readonly Vector3 CriticalCol = new(0.95f, 0.16f, 0.14f);
    private static readonly Vector3 WarningCol = new(0.96f, 0.68f, 0.12f);
    private static readonly Vector3 AopdArmedCol = new(0.10f, 0.84f, 0.96f);
    private static readonly Vector3 AopdTripCol = new(0.98f, 0.14f, 0.14f);
    private static readonly Vector3 GridCol = new(0.24f, 0.30f, 0.36f);
    private static readonly Vector3 ActiveCreaseCol = new(1.26f, 0.54f, 0.0f);
    private static readonly Vector3 DoneCreaseCol = new(0.0f, 0.95f, 0.82f);

    private readonly GpuResourceBudget _budget;
    private readonly Dictionary<string, LinkGpuSlot> _slots = new(StringComparer.Ordinal);
    private uint _program, _gridVao, _gridVbo, _gridVertCount;
    private int _mvpLoc = -1, _modelLoc = -1, _normLoc = -1, _colorLoc = -1, _alphaLoc = -1;
    private long _gridReserved;
    private bool _pendingBufferReset;

    public PressbrakeGlMeshRenderer(GpuResourceBudget budget) =>
        _budget = budget ?? throw new ArgumentNullException(nameof(budget));

    public bool IsInitialized => _program != 0;
    public bool HasPendingBufferReset => _pendingBufferReset;
    public long TotalReservedBytes { get; private set; }

    public static bool TryValidateBudgetForSnapshot(
        NativeSceneSnapshot snapshot, long capBytes, out long requiredBytes)
    {
        requiredBytes = FloorGridBytes;
        if (capBytes <= 0) return false;
        try
        {
            foreach (var link in snapshot.Links)
                if (link.Mesh is { IndexCount: > 0 } m)
                    requiredBytes = checked(requiredBytes + m.EstimatedGpuBytes);
            return requiredBytes <= capBytes;
        }
        catch (OverflowException) { requiredBytes = long.MaxValue; return false; }
    }

    public void Initialize(GL api, bool isOpenGlEs)
    {
        string hdr = isOpenGlEs ? "#version 300 es\nprecision mediump float;\n" : "#version 330 core\n";
        string vsSrc = hdr +
            "layout(location=0) in vec3 aPos; layout(location=1) in vec3 aNorm;\n" +
            "uniform mat4 uMvp; uniform mat4 uModel; uniform mat3 uNormalMat; out vec3 vNorm;\n" +
            "void main(){ vNorm = normalize(uNormalMat * aNorm); gl_Position = uMvp * vec4(aPos, 1.0); }\n";
        string fsSrc = hdr +
            "in vec3 vNorm; uniform vec3 uColor; uniform float uAlpha; out vec4 FragColor;\n" +
            "void main(){ vec3 n = normalize(vNorm);\n" +
            "  float k = max(dot(n, normalize(vec3(0.45,0.80,0.55))), 0.0);\n" +
            "  float f = max(dot(n, normalize(vec3(-0.60,0.35,-0.45))), 0.0) * 0.42;\n" +
            "  FragColor = vec4(clamp(uColor * (0.24 + 0.66*k + 0.35*f), 0.0, 1.0), uAlpha); }\n";
        uint vs = 0, fs = 0;
        try
        {
            vs = CompileShader(api, ShaderType.VertexShader, vsSrc);
            fs = CompileShader(api, ShaderType.FragmentShader, fsSrc);
            _program = api.CreateProgram();
            api.AttachShader(_program, vs); api.AttachShader(_program, fs); api.LinkProgram(_program);
        }
        finally { if (vs != 0) api.DeleteShader(vs); if (fs != 0) api.DeleteShader(fs); }
        api.GetProgram(_program, ProgramPropertyARB.LinkStatus, out int ok);
        if (ok == 0) throw new InvalidOperationException("NATIVE_GL_SHADER_LINK_FAILED");
        _mvpLoc = api.GetUniformLocation(_program, "uMvp");
        _modelLoc = api.GetUniformLocation(_program, "uModel");
        _normLoc = api.GetUniformLocation(_program, "uNormalMat");
        _colorLoc = api.GetUniformLocation(_program, "uColor");
        _alphaLoc = api.GetUniformLocation(_program, "uAlpha");
        InitFloorGrid(api);
    }

    public bool Render(GL api, NativeSceneSnapshot snap, SceneCameraState cam, int width, int height)
    {
        if (_program == 0) return false;
        if (_pendingBufferReset) ReleaseBuffersOnly(api);
        if (!SyncGpuBuffers(api, snap)) return false;
        if (_gridVao == 0) InitFloorGrid(api);
        BuildCameraMatrices(snap.Envelope, cam, width, height, out var view, out var proj);
        var vp = view * proj;
        api.UseProgram(_program);

        api.Disable(EnableCap.Blend); api.DepthMask(true);
        DrawFloorGrid(api, vp, snap.Envelope);
        foreach (var link in snap.Links)
            if (link.IsVisible && !link.IsTranslucent)
                DrawLink(api, link, vp, ResolveColor(link, snap.State.GuardTripped), 1.0f);
        if (snap.CreaseHighlight) DrawCreaseRibbons(api, vp, snap);

        api.Enable(EnableCap.Blend);
        api.BlendFunc(BlendingFactor.SrcAlpha, BlendingFactor.OneMinusSrcAlpha);
        api.DepthMask(false);
        foreach (var link in snap.Links)
            if (link.IsVisible && link.IsTranslucent)
                DrawLink(api, link, vp, ResolveColor(link, snap.State.GuardTripped), link.Alpha);
        api.DepthMask(true); api.Disable(EnableCap.Blend); api.BindVertexArray(0);
        return true;
    }

    public void ReleaseReservationDeferred()
    {
        long sum = _gridReserved; _gridReserved = 0;
        foreach (var s in _slots.Values) { sum += s.ReservedBytes; s.ReservedBytes = 0; s.MeshVersion = -1; }
        if (sum > 0) _budget.Release(sum);
        TotalReservedBytes = 0; _pendingBufferReset = true;
    }

    public void ReleaseAll(GL? api)
    {
        ReleaseBuffersOnly(api);
        if (api is not null && _program != 0) api.DeleteProgram(_program);
        _program = 0;
    }

    private void ReleaseBuffersOnly(GL? api)
    {
        foreach (var slot in _slots.Values) ReleaseSlot(api, slot);
        _slots.Clear();
        if (api is not null)
        {
            if (_gridVao != 0) api.DeleteVertexArray(_gridVao);
            if (_gridVbo != 0) api.DeleteBuffer(_gridVbo);
        }
        if (_gridReserved > 0)
        {
            _budget.Release(_gridReserved);
            TotalReservedBytes = Math.Max(0L, TotalReservedBytes - _gridReserved);
            _gridReserved = 0;
        }
        _gridVao = _gridVbo = _gridVertCount = 0; _pendingBufferReset = false;
    }

    private bool SyncGpuBuffers(GL api, NativeSceneSnapshot snap)
    {
        var active = new HashSet<string>(snap.Links.Select(l => l.LinkId), StringComparer.Ordinal);
        foreach (string id in _slots.Keys.Where(k => !active.Contains(k)).ToList())
        { ReleaseSlot(api, _slots[id]); _slots.Remove(id); }

        foreach (var link in snap.Links)
        {
            if (link.Mesh is not { IndexCount: > 0 } mesh) continue;
            if (!_slots.TryGetValue(link.LinkId, out var slot)) _slots[link.LinkId] = slot = new();
            if (slot.MeshVersion == link.MeshVersion && slot.Vao != 0) continue;
            if (slot.ReservedBytes > 0)
            {
                _budget.Release(slot.ReservedBytes);
                TotalReservedBytes = Math.Max(0L, TotalReservedBytes - slot.ReservedBytes);
                slot.ReservedBytes = 0;
            }
            if (!_budget.TryReserve(mesh.EstimatedGpuBytes)) { ReleaseBuffersOnly(api); return false; }
            slot.ReservedBytes = mesh.EstimatedGpuBytes; TotalReservedBytes += mesh.EstimatedGpuBytes;

            if (slot.Vao == 0)
            {
                slot.Vao = api.GenVertexArray(); slot.Vbo = api.GenBuffer(); slot.Ebo = api.GenBuffer();
                api.BindVertexArray(slot.Vao);
                api.BindBuffer(BufferTargetARB.ArrayBuffer, slot.Vbo);
                api.BindBuffer(BufferTargetARB.ElementArrayBuffer, slot.Ebo);
                api.EnableVertexAttribArray(0);
                api.VertexAttribPointer(0, 3, GLEnum.Float, false, 6 * sizeof(float), 0);
                api.EnableVertexAttribArray(1);
                api.VertexAttribPointer(1, 3, GLEnum.Float, false, 6 * sizeof(float), 3 * sizeof(float));
            }
            else
            {
                api.BindVertexArray(slot.Vao);
                api.BindBuffer(BufferTargetARB.ArrayBuffer, slot.Vbo);
                api.BindBuffer(BufferTargetARB.ElementArrayBuffer, slot.Ebo);
            }
            api.BufferData<float>(BufferTargetARB.ArrayBuffer,
                (nuint)(mesh.InterleavedPosNorm.Length * sizeof(float)),
                mesh.InterleavedPosNorm.AsSpan(), BufferUsageARB.DynamicDraw);
            api.BufferData<uint>(BufferTargetARB.ElementArrayBuffer,
                (nuint)(mesh.Indices.Length * sizeof(uint)),
                mesh.Indices.AsSpan(), BufferUsageARB.DynamicDraw);
            api.BindVertexArray(0);
            slot.IndexCount = (uint)mesh.IndexCount; slot.MeshVersion = link.MeshVersion;
        }
        return true;
    }
}
