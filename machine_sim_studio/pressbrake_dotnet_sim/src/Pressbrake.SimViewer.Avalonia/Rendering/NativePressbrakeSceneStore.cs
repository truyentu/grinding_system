using System.Numerics;
using System.Text.Json;

namespace Pressbrake.Hmi.Avalonia.Rendering;

public enum CollisionSeverityKind { None = 0, Warning = 1, Critical = 2 }

public sealed record NativeSceneEnvelope(
    double BendingLengthMm, double MaxDaylightMm, double ThroatDepthMm,
    double ScrewCenterDistanceMm, double MaxStrokeMm)
{
    public static NativeSceneEnvelope Default { get; } = new(2500.0, 420.0, 400.0, 2150.0, 200.0);
}

public sealed record NativePressbrakeState(
    string SubPhase, string TriggerMode, string AutomationHandshake, int ActiveBendIndex, int CommittedBends,
    string HookerMode, string MotionSourceMode, bool GuardTripped,
    CollisionSeverityKind MaxCollision, string CollisionSummary)
{
    public static NativePressbrakeState Idle { get; } =
        new("IDLE", "MANUAL", "H0", 0, 0, "OFF", "OFFLINE_PREVIEW", false, CollisionSeverityKind.None, "CLEAR");
}

public sealed record NativeLinkRenderItem(
    string LinkId, string ElementCode, string VisibilityGroup, string DefaultVisibility, string MeshUrl,
    Vector3 BaseColorRgb, float Alpha, bool IsTranslucent, bool IsVisible, CollisionSeverityKind Collision,
    Matrix4x4 WorldMatrix, Vector3 Scale, DecodedBinaryMesh? Mesh, long MeshVersion);

public sealed record NativeSceneSnapshot(
    string MachineId, string SchemaVersion, long SceneRevision, long MeshRevision,
    NativeSceneEnvelope Envelope, NativePressbrakeState State, string CameraPreset, bool XrayVisible,
    IReadOnlyList<NativeLinkRenderItem> Links, bool GhostUpperTool = false, bool CreaseHighlight = false);

/// <summary>
/// Thread-safe scene store holding E01..E28 static link meshes, dynamic E22 workpiece mesh,
/// live 4x4 link transforms, collision severities, camera presets, and pressbrake HUD state.
/// </summary>
public sealed partial class NativePressbrakeSceneStore
{
    private sealed class LinkSlot
    {
        public string LinkId = "", ElementCode = "", VisibilityGroup = "STRUCTURE";
        public string DefaultVisibility = "SOLID", MeshUrl = "";
        public Vector3 BaseColorRgb = new(0.62f, 0.66f, 0.70f);
        public float XrayAlpha = 1.0f;
        public Matrix4x4 WorldMatrix = Matrix4x4.Identity;
        public Vector3 Scale = Vector3.One;
        public DecodedBinaryMesh? Mesh;
        public long MeshVersion;
        public CollisionSeverityKind Collision;
        public bool? ExplicitVisibility;
    }

    private readonly object _sync = new();
    private readonly List<LinkSlot> _ordered = [];
    private readonly Dictionary<string, LinkSlot> _byId = new(StringComparer.Ordinal);
    private string _machineId = "electric_servo_pressbrake_7axis", _schemaVersion = "1.3.0";
    private string _workpieceLinkId = "E22_sheet_metal", _cameraPreset = "ISO_FRONT_RIGHT";
    private bool _xrayVisible = true, _ghostUpperTool, _creaseHighlight;
    private bool? _localGhostOverride, _localCreaseOverride;
    private long _sceneRev, _meshRev;
    private NativeSceneEnvelope _envelope = NativeSceneEnvelope.Default;
    private NativePressbrakeState _state = NativePressbrakeState.Idle;

    public event Action? SceneChanged;
    public long SceneRevision { get { lock (_sync) return _sceneRev; } }
    public string WorkpieceLinkId { get { lock (_sync) return _workpieceLinkId; } }
    public bool HasRenderableLinks
    {
        get { lock (_sync) return _ordered.Any(l => l.Mesh is { IndexCount: > 0 }); }
    }

    public IReadOnlyList<(string LinkId, string MeshUrl)> ApplySceneBundle(JsonElement root)
    {
        var toFetch = new List<(string, string)>();
        lock (_sync)
        {
            _ordered.Clear();
            _byId.Clear();
            _machineId = GetStr(root, "machineId", _machineId);
            _schemaVersion = GetStr(root, "schemaVersion", "1.3.0");
            _workpieceLinkId = GetStr(root, "workpieceLinkId", "E22_sheet_metal");
            if (root.TryGetProperty("runtimeOptions", out var ro) && ro.ValueKind == JsonValueKind.Object)
                _cameraPreset = GetStr(ro, "defaultCameraPreset", _cameraPreset);
            if (root.TryGetProperty("envelope", out var env) && env.ValueKind == JsonValueKind.Object)
                _envelope = new(
                    GetDbl(env, "bendingLengthMm", 2500.0), GetDbl(env, "maxDaylightMm", 420.0),
                    GetDbl(env, "throatDepthMm", 400.0), GetDbl(env, "screwCenterDistanceMm", 2150.0),
                    GetDbl(env, "maxStrokeMm", 200.0));
            if (root.TryGetProperty("links", out var links) && links.ValueKind == JsonValueKind.Array)
                foreach (var el in links.EnumerateArray())
                {
                    string lid = GetStr(el, "linkId", "");
                    if (string.IsNullOrWhiteSpace(lid)) continue;
                    var slot = new LinkSlot
                    {
                        LinkId = lid,
                        ElementCode = GetStr(el, "elementCode", ""),
                        VisibilityGroup = GetStr(el, "visibilityGroup", "STRUCTURE"),
                        DefaultVisibility = GetStr(el, "defaultVisibility", "SOLID"),
                        MeshUrl = GetStr(el, "meshUrl", ""),
                        XrayAlpha = (float)Math.Clamp(GetDbl(el, "xrayAlpha", 1.0), 0.05, 1.0),
                        BaseColorRgb = ReadVec3(el, "baseColorRgb", new(0.62f, 0.66f, 0.70f)),
                        WorldMatrix = ReadMat4(el, "initialMatrix4x4", Matrix4x4.Identity),
                        Scale = ReadVec3(el, "initialScale", Vector3.One),
                    };
                    _ordered.Add(slot);
                    _byId[lid] = slot;
                    if (!string.IsNullOrWhiteSpace(slot.MeshUrl)) toFetch.Add((lid, slot.MeshUrl));
                }
            _sceneRev++;
            _meshRev++;
        }
        SceneChanged?.Invoke();
        return toFetch;
    }

    public bool SetLinkMesh(string linkId, DecodedBinaryMesh mesh)
    {
        ArgumentNullException.ThrowIfNull(mesh);
        lock (_sync)
        {
            if (!_byId.TryGetValue(linkId, out var slot)) return false;
            slot.Mesh = mesh;
            slot.MeshVersion++;
            _meshRev++;
            _sceneRev++;
        }
        SceneChanged?.Invoke();
        return true;
    }

    public bool UpdateWorkpieceMesh(DecodedBinaryMesh mesh) => SetLinkMesh(WorkpieceLinkId, mesh);

    public void SetCollisionHighlight(string linkId, CollisionSeverityKind severity)
    {
        lock (_sync)
        {
            if (!_byId.TryGetValue(linkId, out var s)) return;
            s.Collision = severity;
            _sceneRev++;
        }
        SceneChanged?.Invoke();
    }

    public SceneCameraState SetCameraPreset(string preset)
    {
        string n = string.IsNullOrWhiteSpace(preset) ? "ISO_FRONT_RIGHT" : preset.Trim().ToUpperInvariant();
        lock (_sync) { _cameraPreset = n; _sceneRev++; }
        SceneChanged?.Invoke();
        return GetCameraForPreset(n);
    }

    public bool ToggleXray(bool? visible = null)
    {
        bool n;
        lock (_sync) { _xrayVisible = visible ?? !_xrayVisible; n = _xrayVisible; _sceneRev++; }
        SceneChanged?.Invoke();
        return n;
    }

    public bool ToggleGhostUpperTool(bool? enabled = null)
    {
        bool n;
        lock (_sync)
        {
            n = enabled ?? !_ghostUpperTool;
            _ghostUpperTool = n;
            _localGhostOverride = n;
            _sceneRev++;
        }
        SceneChanged?.Invoke();
        return n;
    }

    public bool ToggleCreaseHighlight(bool? enabled = null)
    {
        bool n;
        lock (_sync)
        {
            n = enabled ?? !_creaseHighlight;
            _creaseHighlight = n;
            _localCreaseOverride = n;
            _sceneRev++;
        }
        SceneChanged?.Invoke();
        return n;
    }

    public void SetMotionSourceMode(string mode)
    {
        lock (_sync) { _state = _state with { MotionSourceMode = mode }; _sceneRev++; }
        SceneChanged?.Invoke();
    }

    public void Clear()
    {
        lock (_sync)
        {
            _ordered.Clear();
            _byId.Clear();
            _state = NativePressbrakeState.Idle;
            _localGhostOverride = _localCreaseOverride = null;
            _sceneRev++;
            _meshRev++;
        }
        SceneChanged?.Invoke();
    }

    public NativeSceneSnapshot GetSnapshot()
    {
        lock (_sync)
        {
            var items = new NativeLinkRenderItem[_ordered.Count];
            for (int i = 0; i < _ordered.Count; i++)
            {
                var s = _ordered[i];
                bool ghost = s.DefaultVisibility.Equals("XRAY_GHOST", StringComparison.OrdinalIgnoreCase);
                bool ghostPunch = _ghostUpperTool && (s.ElementCode is "E13" or "E14"
                    || s.LinkId.Contains("punch", StringComparison.OrdinalIgnoreCase));
                bool aopd = s.LinkId.Equals("E12_aopd_laser_guard", StringComparison.OrdinalIgnoreCase);
                bool vis = s.ExplicitVisibility ?? (ghost
                    ? _xrayVisible
                    : !s.DefaultVisibility.Equals("HIDDEN", StringComparison.OrdinalIgnoreCase));
                float alpha = aopd
                    ? (_state.GuardTripped ? 0.55f : 0.25f)
                    : (ghostPunch ? 0.32f : (ghost ? s.XrayAlpha : 1.0f));
                items[i] = new(
                    s.LinkId, s.ElementCode, s.VisibilityGroup, s.DefaultVisibility, s.MeshUrl,
                    s.BaseColorRgb, alpha, ghost || ghostPunch || aopd, vis, s.Collision,
                    s.WorldMatrix, s.Scale, s.Mesh, s.MeshVersion);
            }
            return new(_machineId, _schemaVersion, _sceneRev, _meshRev, _envelope, _state,
                _cameraPreset, _xrayVisible, items, _ghostUpperTool, _creaseHighlight);
        }
    }

    public static SceneCameraState GetCameraForPreset(string preset) => preset.ToUpperInvariant() switch
    {
        "FRONT" => new(-90.0, 8.0, 1.05, 0.0, 0.0),
        "SIDE" => new(0.0, 8.0, 1.15, 0.0, 0.0),
        "REAR" => new(90.0, 12.0, 1.05, 0.0, 0.0),
        "TOP" => new(-90.0, 80.0, 1.05, 0.0, 0.0),
        "TOOLING_FOCUS" => new(-36.0, 14.0, 1.85, -75.0, -125.0),
        _ => new(-50.0, 18.0, 1.0, 0.0, 0.0),
    };
}
