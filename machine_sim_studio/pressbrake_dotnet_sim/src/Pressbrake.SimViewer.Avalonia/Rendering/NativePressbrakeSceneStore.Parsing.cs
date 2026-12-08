using System.Numerics;
using System.Text.Json;

namespace Pressbrake.Hmi.Avalonia.Rendering;

public sealed partial class NativePressbrakeSceneStore
{
    public void ApplySimStateFrame(JsonElement root)
    {
        lock (_sync)
        {
            if (root.TryGetProperty("link_matrices", out var mats) && mats.ValueKind == JsonValueKind.Object)
                foreach (var p in mats.EnumerateObject())
                    if (_byId.TryGetValue(p.Name, out var s) && TryParseMat4(p.Value, out var m)) s.WorldMatrix = m;
            if (root.TryGetProperty("link_scales", out var scales) && scales.ValueKind == JsonValueKind.Object)
                foreach (var p in scales.EnumerateObject())
                    if (_byId.TryGetValue(p.Name, out var s) && TryParseVec3(p.Value, out var sc)) s.Scale = sc;
            if (root.TryGetProperty("visibility_state", out var vis) && vis.ValueKind == JsonValueKind.Object)
                foreach (var p in vis.EnumerateObject())
                    if (_byId.TryGetValue(p.Name, out var s) && p.Value.ValueKind is JsonValueKind.True or JsonValueKind.False)
                        s.ExplicitVisibility = p.Value.GetBoolean();
            bool eventGuardTrip = ApplyCollisionsLocked(root);
            ApplyPressbrakeStateLocked(root, eventGuardTrip);
            _sceneRev++;
        }
        SceneChanged?.Invoke();
    }

    private bool ApplyCollisionsLocked(JsonElement root)
    {
        foreach (var s in _ordered) s.Collision = CollisionSeverityKind.None;
        CollisionSeverityKind maxSev = CollisionSeverityKind.None;
        int count = 0;
        bool guardTrip = false;
        if (root.TryGetProperty("events", out var topEvs) && topEvs.ValueKind == JsonValueKind.Array)
            ScanCollisionsLocked(topEvs, ref maxSev, ref count, ref guardTrip);
        else if (root.TryGetProperty("collision_report", out var rep) && rep.ValueKind == JsonValueKind.Object
            && rep.TryGetProperty("events", out var evs) && evs.ValueKind == JsonValueKind.Array)
            ScanCollisionsLocked(evs, ref maxSev, ref count, ref guardTrip);
        else if (root.TryGetProperty("collisions", out var cols) && cols.ValueKind == JsonValueKind.Array)
            ScanCollisionsLocked(cols, ref maxSev, ref count, ref guardTrip);
        string sum = count == 0 ? "CLEAR" : $"{count} {maxSev.ToString().ToUpperInvariant()}";
        _state = _state with { MaxCollision = maxSev, CollisionSummary = sum };
        return guardTrip;
    }

    private void ScanCollisionsLocked(
        JsonElement arr, ref CollisionSeverityKind maxSev, ref int count, ref bool guardTrip)
    {
        foreach (var ev in arr.EnumerateArray())
        {
            if (ev.ValueKind != JsonValueKind.Object) continue;
            string lvl = GetStr(ev, "level", GetStr(ev, "severity", ""));
            if (lvl.Equals("PROCESS", StringComparison.OrdinalIgnoreCase)) continue;
            bool isGuard = lvl.Equals("GUARD_TRIP", StringComparison.OrdinalIgnoreCase);
            if (isGuard) guardTrip = true;
            CollisionSeverityKind sev;
            if (isGuard || lvl.Contains("CRIT", StringComparison.OrdinalIgnoreCase))
                sev = CollisionSeverityKind.Critical;
            else if (lvl.Contains("WARN", StringComparison.OrdinalIgnoreCase)
                || lvl.Contains("ADV", StringComparison.OrdinalIgnoreCase))
                sev = CollisionSeverityKind.Warning;
            else continue;
            if (sev > maxSev) maxSev = sev;
            count++;
            MarkColLocked(GetStr(ev, "a", GetStr(ev, "link_a", "")), sev);
            MarkColLocked(GetStr(ev, "b", GetStr(ev, "link_b", "")), sev);
            MarkColLocked(GetStr(ev, "linkId", ""), sev);
        }
    }

    private void MarkColLocked(string id, CollisionSeverityKind sev)
    {
        if (!string.IsNullOrEmpty(id) && _byId.TryGetValue(id, out var s) && sev > s.Collision) s.Collision = sev;
    }

    private void ApplyPressbrakeStateLocked(JsonElement root, bool eventGuardTrip)
    {
        string rootPhase = GetStr(root, "cycle_phase", GetStr(root, "cyclePhase", ""));
        if (!root.TryGetProperty("pressbrake_state", out var ps) || ps.ValueKind != JsonValueKind.Object)
        {
            if (!string.IsNullOrWhiteSpace(rootPhase) && !rootPhase.Equals("None", StringComparison.OrdinalIgnoreCase))
                _state = _state with { SubPhase = rootPhase };
            if (eventGuardTrip) _state = _state with { GuardTripped = true };
            return;
        }
        string rawSub = GetStr(ps, "sub_phase", GetStr(ps, "subPhase", ""));
        bool emptySub = string.IsNullOrWhiteSpace(rawSub) || rawSub.Equals("None", StringComparison.OrdinalIgnoreCase);
        string sub = emptySub
            ? (!string.IsNullOrWhiteSpace(rootPhase) && !rootPhase.Equals("None", StringComparison.OrdinalIgnoreCase)
                ? rootPhase
                : _state.SubPhase)
            : rawSub;
        if (_localGhostOverride is bool gOv) _ghostUpperTool = gOv;
        else if (GetBool(ps, "ghost_upper_tool")) _ghostUpperTool = true;
        else if (ps.TryGetProperty("ghost_upper_tool", out var gv) && gv.ValueKind == JsonValueKind.False)
            _ghostUpperTool = false;

        if (_localCreaseOverride is bool cOv) _creaseHighlight = cOv;
        else if (GetBool(ps, "crease_highlight")) _creaseHighlight = true;
        else if (ps.TryGetProperty("crease_highlight", out var cv) && cv.ValueKind == JsonValueKind.False)
            _creaseHighlight = false;

        int activeIdx = GetInt(ps, "active_bend_index", GetInt(ps, "activeBendIndex", _state.ActiveBendIndex));
        int committed = ReadCommittedBends(ps, _state.CommittedBends);
        string hs = ReadHandshake(ps, _state.AutomationHandshake);
        if (sub.Equals("Completed", StringComparison.OrdinalIgnoreCase))
        {
            if (committed < Math.Max(1, activeIdx)) committed = Math.Max(1, activeIdx);
            if (hs == "H0") hs = "H3";
        }
        bool trip = eventGuardTrip || GetBool(ps, "aopd_blocked") || GetBool(ps, "aopd_tripped")
            || sub.Contains("GUARD_TRIP", StringComparison.OrdinalIgnoreCase);
        _state = _state with
        {
            SubPhase = sub,
            TriggerMode = GetStr(ps, "trigger_mode", GetStr(ps, "triggerMode", _state.TriggerMode)),
            AutomationHandshake = hs,
            ActiveBendIndex = activeIdx,
            CommittedBends = committed,
            HookerMode = GetStr(ps, "hooker_mode", GetStr(ps, "hookerMode", _state.HookerMode)),
            MotionSourceMode = GetStr(ps, "motion_source_mode", GetStr(ps, "motionSourceMode", _state.MotionSourceMode)),
            GuardTripped = trip,
        };
    }

    private static bool GetBool(JsonElement e, string k) =>
        e.TryGetProperty(k, out var v) && v.ValueKind == JsonValueKind.True;

    private static int ReadCommittedBends(JsonElement ps, int def)
    {
        if (!ps.TryGetProperty("committed_bends", out var v) && !ps.TryGetProperty("committedBends", out v))
            return def;
        return v.ValueKind == JsonValueKind.Array
            ? v.GetArrayLength()
            : (v.ValueKind == JsonValueKind.Number && v.TryGetInt32(out int n) ? n : def);
    }

    private static string ReadHandshake(JsonElement ps, string def)
    {
        if (!ps.TryGetProperty("automation_handshake", out var v) && !ps.TryGetProperty("automationHandshake", out v))
            return def;
        if (v.ValueKind == JsonValueKind.Null) return "H0";
        if (v.ValueKind == JsonValueKind.String) return v.GetString() ?? def;
        if (v.ValueKind != JsonValueKind.Object) return def;
        if (GetBool(v, "atBdcWaitRobotGrip") || GetBool(v, "at_bdc_wait_robot_grip") || GetBool(v, "cycleComplete"))
            return "H3";
        if (GetBool(v, "atPinchPointClamped") || GetBool(v, "at_pinch_point_clamped")) return "H2";
        if (GetBool(v, "partSeatedOnFingers") || GetBool(v, "part_seated_on_fingers")
            || GetBool(v, "readyToLoad") || GetBool(v, "ready_to_load")) return "H1";
        return "H0";
    }

    private static string GetStr(JsonElement e, string k, string d) =>
        e.TryGetProperty(k, out var v) && v.ValueKind == JsonValueKind.String ? v.GetString() ?? d : d;

    private static double GetDbl(JsonElement e, string k, double d) =>
        e.TryGetProperty(k, out var v) && v.ValueKind == JsonValueKind.Number
        && v.TryGetDouble(out double x) && double.IsFinite(x) ? x : d;

    private static int GetInt(JsonElement e, string k, int d) =>
        e.TryGetProperty(k, out var v) && v.ValueKind == JsonValueKind.Number && v.TryGetInt32(out int x) ? x : d;

    private static Vector3 ReadVec3(JsonElement e, string k, Vector3 d) =>
        e.TryGetProperty(k, out var v) && TryParseVec3(v, out var r) ? r : d;

    private static Matrix4x4 ReadMat4(JsonElement e, string k, Matrix4x4 d) =>
        e.TryGetProperty(k, out var v) && TryParseMat4(v, out var r) ? r : d;

    private static bool TryParseVec3(JsonElement v, out Vector3 res)
    {
        res = Vector3.One;
        if (v.ValueKind != JsonValueKind.Array || v.GetArrayLength() < 3) return false;
        float x = (float)v[0].GetDouble(), y = (float)v[1].GetDouble(), z = (float)v[2].GetDouble();
        if (!float.IsFinite(x) || !float.IsFinite(y) || !float.IsFinite(z)) return false;
        res = new(x, y, z);
        return true;
    }

    private static bool TryParseMat4(JsonElement v, out Matrix4x4 res)
    {
        res = Matrix4x4.Identity;
        if (v.ValueKind != JsonValueKind.Array || v.GetArrayLength() != 16) return false;
        Span<float> f = stackalloc float[16];
        for (int i = 0; i < 16; i++)
        {
            float x = (float)v[i].GetDouble();
            if (!float.IsFinite(x)) return false;
            f[i] = x;
        }
        res = new(
            f[0], f[1], f[2], f[3], f[4], f[5], f[6], f[7],
            f[8], f[9], f[10], f[11], f[12], f[13], f[14], f[15]);
        return true;
    }
}
