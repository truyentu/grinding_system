using System.Numerics;
using Pressbrake.Contracts.Dto;

namespace Pressbrake.Hmi.Avalonia.Rendering;

/// <summary>
/// Client-side 60 fps 3D Foil Hinge Tree kinematics, thin-plate mesh builder, CAD black outline
/// edge transformer, and swept-angle collision highlighter for OpenGL 3D (<c>DM04</c> / <c>DM06</c>).
/// Pure .NET 10 Owner IP (<c>Pressbrake.Contracts</c> only; zero GPL/LGPL).
/// </summary>
public static class FoilHingeKinematicsClient
{
    public sealed record FoilRenderFlange(
        int FlangeId,
        bool IsColliding,
        bool IsOnParentSide,
        float[] InterleavedPosNorm,
        uint[] Indices,
        float[] CadEdgeLinesPos);

    public sealed record FoilRenderCrease(
        string BendId,
        bool IsActive,
        bool IsCompleted,
        Vector3 P0,
        Vector3 P1);

    public sealed record FoilRenderFrame(
        string PartName,
        double ThicknessMm,
        string ActiveBendId,
        double ActiveAngleThetaDeg,
        double TargetAngleThetaDeg,
        bool HasCollision,
        string CollidingGroup,
        int? CollidingFlangeId,
        Vector3? InterferenceMin,
        Vector3? InterferenceMax,
        Vector3 BoundsMin,
        Vector3 BoundsMax,
        IReadOnlyList<FoilRenderFlange> Flanges,
        IReadOnlyList<FoilRenderCrease> Creases,
        double DieApexYMm,
        double StationCenterZMm,
        double PunchTipYMm,
        double PunchHeightMm,
        double DieOpeningVMm,
        double BackgaugeXMm,
        double BackgaugeRMm,
        double BackgaugeX2Mm = 0.0,
        double FingerZ1Mm = 0.0,
        double FingerZ2Mm = 0.0,
        bool RetractEnabled = false,
        string PunchShape = "STRAIGHT",
        bool PunchFlipped = false,
        IReadOnlyList<PunchCFeatureDto>? PunchCFeatures = null,
        bool HasLeftHorn = false,
        bool HasRightHorn = false,
        double HornClearanceMm = 0.0,
        double StationLengthMm = 0.0,
        FoilToolingRenderData? ToolingVisuals = null,
        double CameraSpanMm = 0.0);

    public static Dictionary<int, Matrix4x4> EvaluateFoldedMatrices(
        FoilHingeTreeDto tree, IReadOnlyDictionary<string, double> anglesThetaDeg)
    {
        var byParent = new Dictionary<int, List<FoilHingeJointDto>>();
        foreach (var h in tree.Hinges)
        {
            if (!byParent.TryGetValue(h.ParentFlangeId, out var list))
                byParent[h.ParentFlangeId] = list = [];
            list.Add(h);
        }
        var mats = new Dictionary<int, Matrix4x4>(tree.Flanges.Count) { [tree.RootFlangeId] = Matrix4x4.Identity };
        var q = new Queue<int>();
        q.Enqueue(tree.RootFlangeId);
        while (q.Count > 0)
        {
            int u = q.Dequeue();
            var mp = mats[u];
            if (!byParent.TryGetValue(u, out var kids)) continue;
            foreach (var h in kids)
            {
                if (mats.ContainsKey(h.ChildFlangeId)) continue;
                double ang = anglesThetaDeg.TryGetValue(h.BendId, out double v) ? v : 0.0;
                mats[h.ChildFlangeId] = BuildHingeRotation(h, ang) * mp;
                q.Enqueue(h.ChildFlangeId);
            }
        }
        foreach (var f in tree.Flanges) mats.TryAdd(f.FlangeId, Matrix4x4.Identity);
        return mats;
    }

    public static FoilRenderFrame BuildMachineReindexedFrame(
        FoilHingeTreeDto tree,
        string activeBendId,
        IReadOnlyDictionary<string, double> committedThetaDeg,
        double activeThetaDeg,
        double stationCenterZMm,
        bool flipPart,
        double backgaugeXMm,
        double backgaugeRMm,
        int? collidingFlangeId = null,
        string collidingGroup = "NONE",
        Vec3Dto? interferenceMin = null,
        Vec3Dto? interferenceMax = null,
        double dieOpeningVMm = 20.0,
        double punchHeightMm = 170.0,
        double? backgaugeX2Mm = null,
        double? fingerZ1Mm = null,
        double? fingerZ2Mm = null,
        bool retractEnabled = false,
        string punchShape = "STRAIGHT",
        bool punchFlipped = false,
        IReadOnlyList<PunchCFeatureDto>? punchCFeatures = null,
        bool hasLeftHorn = false,
        bool hasRightHorn = false,
        double hornClearanceMm = 0.0,
        double stationLengthMm = 0.0)
    {
        var activeH = tree.Hinges.FirstOrDefault(h => string.Equals(h.BendId, activeBendId, StringComparison.Ordinal))
            ?? (tree.Hinges.Count > 0 ? tree.Hinges[0] : null);
        double targetTheta = activeH?.TargetDeflectionThetaDeg ?? 90.0;
        double halfRad = Math.Clamp(activeThetaDeg, 0.0, 185.0) * 0.5 * (Math.PI / 180.0);
        double dieApexY = activeThetaDeg <= 0.5 ? 0.5 * tree.ThicknessMm : -2.0 * Math.Sin(halfRad);
        double punchTipY = dieApexY + tree.ThicknessMm / Math.Max(0.25, Math.Cos(halfRad));

        var preAngles = new Dictionary<string, double>(StringComparer.Ordinal);
        foreach (var kv in committedThetaDeg)
            if (activeH is null || !string.Equals(kv.Key, activeH.BendId, StringComparison.Ordinal))
                preAngles[kv.Key] = kv.Value;
        var baseMats = EvaluateFoldedMatrices(tree, preAngles);

        var childSide = activeH is not null ? CollectSubtree(tree, activeH.ChildFlangeId) : new HashSet<int>();
        Matrix4x4 tReindex = Matrix4x4.CreateTranslation(0f, (float)dieApexY, (float)stationCenterZMm);
        Matrix4x4 mChildBend = Matrix4x4.Identity, mParentBend = Matrix4x4.Identity;

        if (activeH is not null)
        {
            var mP = baseMats[activeH.ParentFlangeId];
            Vector3 orgPre = Vector3.Transform(ToV3(activeH.HingeOriginFlat), mP);
            Vector3 axPre = SafeNorm(Vector3.TransformNormal(ToV3(activeH.HingeAxisFlat), mP), Vector3.UnitY);
            Vector3 outPre = SafeNorm(Vector3.TransformNormal(ToV3(activeH.ParentOutwardDirFlat), mP), Vector3.UnitX);
            Vector3 normPre = SafeNorm(Vector3.TransformNormal(Vector3.UnitZ, mP), Vector3.UnitZ);

            // Pressbrake ram ALWAYS bends UP (+Y): for DOWN bends (DirectionSign < 0), flip sheet face-down (ey = -normPre)
            Vector3 ez = flipPart ? -axPre : axPre;
            Vector3 ey = activeH.DirectionSign >= 0 ? normPre : -normPre;
            Vector3 ex = SafeNorm(Vector3.Cross(ey, ez), outPre);
            if (Vector3.Dot(ex, outPre) * (flipPart ? -1f : 1f) < 0f)
            {
                ez = -ez;
                ex = SafeNorm(Vector3.Cross(ey, ez), outPre);
            }
            ey = SafeNorm(Vector3.Cross(ez, ex), Vector3.UnitY);
            var rot = new Matrix4x4(ex.X, ey.X, ez.X, 0, ex.Y, ey.Y, ez.Y, 0, ex.Z, ey.Z, ez.Z, 0, 0, 0, 0, 1);
            tReindex = Matrix4x4.CreateTranslation(-orgPre) * rot * Matrix4x4.CreateTranslation(0f, (float)dieApexY, (float)stationCenterZMm);

            Vector3 childOutW = Vector3.TransformNormal(outPre, rot);
            float childRotZ = (childOutW.X >= 0f ? 1f : -1f) * (float)halfRad;
            var toO = Matrix4x4.CreateTranslation(0f, -(float)dieApexY, 0f);
            var fmO = Matrix4x4.CreateTranslation(0f, (float)dieApexY, 0f);
            mChildBend = toO * Matrix4x4.CreateRotationZ(childRotZ) * fmO;
            mParentBend = toO * Matrix4x4.CreateRotationZ(-childRotZ) * fmO;
        }

        float halfT = (float)Math.Max(0.4, 0.5 * tree.ThicknessMm);
        var bMin = new Vector3(float.PositiveInfinity);
        var bMax = new Vector3(float.NegativeInfinity);
        var renderFlanges = new List<FoilRenderFlange>(tree.Flanges.Count);
        var flangeWorldMats = new Dictionary<int, Matrix4x4>(tree.Flanges.Count);

        foreach (var fl in tree.Flanges)
        {
            bool isChild = childSide.Contains(fl.FlangeId);
            Matrix4x4 wm = baseMats[fl.FlangeId] * tReindex * (isChild ? mChildBend : mParentBend);
            flangeWorldMats[fl.FlangeId] = wm;
            BuildExtrudedFlangeBuffers(fl, wm, halfT, out var posNorm, out var indices, out var edges, ref bMin, ref bMax);
            bool isCol = collidingFlangeId is int cid && cid == fl.FlangeId;
            renderFlanges.Add(new FoilRenderFlange(fl.FlangeId, isCol, !isChild, posNorm, indices, edges));
        }

        var creases = new List<FoilRenderCrease>(tree.Hinges.Count);
        foreach (var h in tree.Hinges)
        {
            var wm = flangeWorldMats.TryGetValue(h.ParentFlangeId, out var m) ? m : Matrix4x4.Identity;
            Vector3 o = ToV3(h.HingeOriginFlat), ax = SafeNorm(ToV3(h.HingeAxisFlat), Vector3.UnitY);
            float hl = (float)(0.5 * Math.Max(10.0, h.BendLengthMm));
            Vector3 p0 = Vector3.Transform(o - ax * hl, wm);
            Vector3 p1 = Vector3.Transform(o + ax * hl, wm);
            bool isAct = activeH is not null && string.Equals(h.BendId, activeH.BendId, StringComparison.Ordinal);
            bool isDone = committedThetaDeg.TryGetValue(h.BendId, out double ca) && Math.Abs(ca) > 1.0 && !isAct;
            creases.Add(new FoilRenderCrease(h.BendId, isAct, isDone, p0, p1));
        }

        if (!float.IsFinite(bMin.X)) { bMin = new(-100, -10, (float)stationCenterZMm - 100); bMax = new(100, 100, (float)stationCenterZMm + 100); }
        double camSpan = FoilToolingMeshCache.ComputeFlatReferenceSpanMm(tree, stationLengthMm);
        return new FoilRenderFrame(
            tree.PartName, tree.ThicknessMm, activeH?.BendId ?? "B1", activeThetaDeg, targetTheta,
            !string.Equals(collidingGroup, "NONE", StringComparison.OrdinalIgnoreCase), collidingGroup, collidingFlangeId,
            interferenceMin is null ? null : ToV3(interferenceMin),
            interferenceMax is null ? null : ToV3(interferenceMax),
            bMin, bMax, renderFlanges, creases, dieApexY, stationCenterZMm, punchTipY, punchHeightMm,
            dieOpeningVMm, backgaugeXMm, backgaugeRMm,
            backgaugeX2Mm ?? backgaugeXMm, fingerZ1Mm ?? 0.0, fingerZ2Mm ?? 0.0, retractEnabled,
            punchShape, punchFlipped, punchCFeatures, hasLeftHorn, hasRightHorn, hornClearanceMm, stationLengthMm, null, camSpan);
    }

    private static void BuildExtrudedFlangeBuffers(
        FoilFlangeNodeDto fl, Matrix4x4 wm, float halfT,
        out float[] posNorm, out uint[] indices, out float[] edgesPos,
        ref Vector3 bMin, ref Vector3 bMax)
    {
        int nV = fl.FlatVertices.Count;
        Vector3 nTop = SafeNorm(Vector3.TransformNormal(ToV3(fl.FlatNormal), wm), Vector3.UnitY);
        Vector3 nBot = -nTop;
        posNorm = new float[nV * 2 * 6];
        for (int i = 0; i < nV; i++)
        {
            Vector3 pMid = Vector3.Transform(ToV3(fl.FlatVertices[i]), wm);
            Vector3 pTop = pMid + nTop * halfT;
            Vector3 pBot = pMid - nTop * halfT;
            bMin = Vector3.Min(bMin, Vector3.Min(pTop, pBot));
            bMax = Vector3.Max(bMax, Vector3.Max(pTop, pBot));
            int o0 = i * 6, o1 = (nV + i) * 6;
            posNorm[o0] = pTop.X; posNorm[o0 + 1] = pTop.Y; posNorm[o0 + 2] = pTop.Z;
            posNorm[o0 + 3] = nTop.X; posNorm[o0 + 4] = nTop.Y; posNorm[o0 + 5] = nTop.Z;
            posNorm[o1] = pBot.X; posNorm[o1 + 1] = pBot.Y; posNorm[o1 + 2] = pBot.Z;
            posNorm[o1 + 3] = nBot.X; posNorm[o1 + 4] = nBot.Y; posNorm[o1 + 5] = nBot.Z;
        }
        int nIdx = fl.TriangleIndices.Count;
        indices = new uint[nIdx * 2];
        for (int i = 0; i + 2 < nIdx; i += 3)
        {
            uint a = (uint)fl.TriangleIndices[i], b = (uint)fl.TriangleIndices[i + 1], c = (uint)fl.TriangleIndices[i + 2];
            indices[i] = a; indices[i + 1] = b; indices[i + 2] = c;
            indices[nIdx + i] = (uint)nV + a; indices[nIdx + i + 1] = (uint)nV + c; indices[nIdx + i + 2] = (uint)nV + b;
        }

        // Top + bottom CAD black outline edges (pairs of 3D endpoints)
        int nE = fl.CadEdgeSegments.Count;
        edgesPos = new float[nE * 2 * 3];
        for (int i = 0; i < nE; i++)
        {
            Vector3 pm = Vector3.Transform(ToV3(fl.CadEdgeSegments[i]), wm);
            Vector3 pt = pm + nTop * (halfT + 0.12f), pb = pm - nTop * (halfT + 0.12f);
            int e0 = i * 3, e1 = (nE + i) * 3;
            edgesPos[e0] = pt.X; edgesPos[e0 + 1] = pt.Y; edgesPos[e0 + 2] = pt.Z;
            edgesPos[e1] = pb.X; edgesPos[e1 + 1] = pb.Y; edgesPos[e1 + 2] = pb.Z;
        }
    }

    private static Matrix4x4 BuildHingeRotation(FoilHingeJointDto h, double thetaDeg)
    {
        if (Math.Abs(thetaDeg) < 1e-6) return Matrix4x4.Identity;
        Vector3 org = ToV3(h.HingeOriginFlat), ax = SafeNorm(ToV3(h.HingeAxisFlat), Vector3.UnitY);
        Vector3 outD = SafeNorm(ToV3(h.ParentOutwardDirFlat), Vector3.UnitX);
        float sign = Vector3.Cross(ax, outD).Z >= 0f ? 1f : -1f;
        float rad = (float)(thetaDeg * (Math.PI / 180.0)) * (h.DirectionSign >= 0 ? 1f : -1f) * sign;
        return Matrix4x4.CreateTranslation(-org) * Matrix4x4.CreateFromAxisAngle(ax, rad) * Matrix4x4.CreateTranslation(org);
    }

    private static HashSet<int> CollectSubtree(FoilHingeTreeDto tree, int startId)
    {
        var set = new HashSet<int> { startId };
        var q = new Queue<int>(); q.Enqueue(startId);
        while (q.Count > 0)
        {
            int cur = q.Dequeue();
            foreach (var h in tree.Hinges) if (h.ParentFlangeId == cur && set.Add(h.ChildFlangeId)) q.Enqueue(h.ChildFlangeId);
        }
        return set;
    }

    public static Vector3 ToV3(Vec3Dto v) => new((float)v.X, (float)v.Y, (float)v.Z);
    private static Vector3 SafeNorm(Vector3 v, Vector3 fb) => v.LengthSquared() > 1e-8f ? Vector3.Normalize(v) : fb;
}
