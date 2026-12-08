using System.Numerics;
using Pressbrake.Contracts.Dto;

namespace Pressbrake.Simulation.Geometry;

/// <summary>
/// Pure .NET 10 3D Foil Hinge Tree kinematics solver (<c>kb/03</c>, <c>P16_Slyadnev2026</c>).
/// Computes exact rigid flange world matrices for arbitrary parallel &amp; non-parallel skew hinges
/// and performs active-bend Re-index alignment onto the pressbrake V-die centerline.
/// </summary>
public static class FoilKinematicsSolver
{
    public sealed record FoilWorldFlange(
        int FlangeId,
        bool IsOnParentSide,
        bool IsActiveAdjacent,
        Matrix4x4 WorldMatrix,
        Vector3[] WorldVertices,
        int[] TriangleIndices,
        Vector3[] WorldCadEdges);

    public sealed record ReindexedFoilPose(
        string ActiveBendId,
        double ActiveThetaDeg,
        int ActiveParentFlangeId,
        int ActiveChildFlangeId,
        IReadOnlyList<FoilWorldFlange> Flanges,
        Vector3 ActiveHingeStartWorld,
        Vector3 ActiveHingeEndWorld);

    /// <summary>
    /// Evaluate local-to-folded rigid matrices for every flange in the tree given current bend angles.
    /// Row-vector convention matching <see cref="System.Numerics.Matrix4x4"/> (<c>p' = Vector3.Transform(p, M)</c>).
    /// </summary>
    public static Dictionary<int, Matrix4x4> EvaluateFoldedMatrices(
        FoilHingeTreeDto tree,
        IReadOnlyDictionary<string, double> bendAnglesThetaDeg)
    {
        ArgumentNullException.ThrowIfNull(tree);
        var byParent = new Dictionary<int, List<FoilHingeJointDto>>();
        foreach (var h in tree.Hinges)
        {
            if (!byParent.TryGetValue(h.ParentFlangeId, out var list))
                byParent[h.ParentFlangeId] = list = [];
            list.Add(h);
        }

        var mats = new Dictionary<int, Matrix4x4>(tree.Flanges.Count)
        {
            [tree.RootFlangeId] = Matrix4x4.Identity,
        };
        var queue = new Queue<int>();
        queue.Enqueue(tree.RootFlangeId);
        while (queue.Count > 0)
        {
            int u = queue.Dequeue();
            var mParent = mats[u];
            if (!byParent.TryGetValue(u, out var children)) continue;
            foreach (var h in children)
            {
                if (mats.ContainsKey(h.ChildFlangeId)) continue;
                double thetaDeg = bendAnglesThetaDeg.TryGetValue(h.BendId, out double a) ? a : 0.0;
                Matrix4x4 localFold = BuildHingeRotationMatrix(h, thetaDeg);
                // Child point p_flat folds around hinge in parent's flat frame, then inherits parent's world fold!
                mats[h.ChildFlangeId] = localFold * mParent;
                queue.Enqueue(h.ChildFlangeId);
            }
        }
        foreach (var f in tree.Flanges)
            mats.TryAdd(f.FlangeId, Matrix4x4.Identity);
        return mats;
    }

    /// <summary>
    /// Re-index the partially folded Foil Hinge Tree so <paramref name="activeBendId"/> lies directly on
    /// the pressbrake V-die centerline (<c>X=0, Y=dieApexY, Z=stationCenterZ</c>) with symmetric
    /// air-bending kinematics (<c>±activeThetaDeg / 2</c> about the V-die Z-axis).
    /// </summary>
    public sealed record PreparedReindexContext(
        FoilHingeTreeDto Tree,
        FoilHingeJointDto ActiveHinge,
        Dictionary<int, Matrix4x4> BaseMats,
        HashSet<int> ChildSide,
        Vector3 OrgPre,
        Matrix4x4 RotToMachine,
        float ChildSideXSign);

    public static PreparedReindexContext PrepareReindex(
        FoilHingeTreeDto tree, string activeBendId, IReadOnlyDictionary<string, double> committedAnglesThetaDeg, bool flipPart)
    {
        var activeHinge = tree.Hinges.FirstOrDefault(h => string.Equals(h.BendId, activeBendId, StringComparison.Ordinal))
            ?? (tree.Hinges.Count > 0 ? tree.Hinges[0] : throw new InvalidOperationException("Foil tree has no hinges."));
        var preAngles = new Dictionary<string, double>(committedAnglesThetaDeg.Count, StringComparer.Ordinal);
        foreach (var kv in committedAnglesThetaDeg)
            if (!string.Equals(kv.Key, activeHinge.BendId, StringComparison.Ordinal)) preAngles[kv.Key] = kv.Value;
        var baseMats = EvaluateFoldedMatrices(tree, preAngles);
        var childSide = CollectSubtree(tree, activeHinge.ChildFlangeId);
        Matrix4x4 mParent = baseMats[activeHinge.ParentFlangeId];
        Vector3 orgPre = Vector3.Transform(ToV3(activeHinge.HingeOriginFlat), mParent);
        Vector3 axPre = SafeNorm(Vector3.TransformNormal(ToV3(activeHinge.HingeAxisFlat), mParent), Vector3.UnitY);
        Vector3 outPre = SafeNorm(Vector3.TransformNormal(ToV3(activeHinge.ParentOutwardDirFlat), mParent), Vector3.UnitX);
        Vector3 normPre = SafeNorm(Vector3.TransformNormal(Vector3.UnitZ, mParent), Vector3.UnitZ);
        Vector3 ez = flipPart ? -axPre : axPre;
        Vector3 ey = activeHinge.DirectionSign >= 0 ? normPre : -normPre;
        Vector3 ex = SafeNorm(Vector3.Cross(ey, ez), outPre);
        if (Vector3.Dot(ex, outPre) * (flipPart ? -1f : 1f) < 0f) { ez = -ez; ex = SafeNorm(Vector3.Cross(ey, ez), outPre); }
        ey = SafeNorm(Vector3.Cross(ez, ex), Vector3.UnitY);
        var rotToMachine = new Matrix4x4(ex.X, ey.X, ez.X, 0f, ex.Y, ey.Y, ez.Y, 0f, ex.Z, ey.Z, ez.Z, 0f, 0f, 0f, 0f, 1f);
        Vector3 childOutWorld = Vector3.TransformNormal(outPre, rotToMachine);
        return new(tree, activeHinge, baseMats, childSide, orgPre, rotToMachine, childOutWorld.X >= 0f ? 1f : -1f);
    }

    public static ReindexedFoilPose ComputePoseFromPrepared(
        PreparedReindexContext ctx, double activeThetaDeg, double stationCenterZMm, double dieApexYMm, bool includeCadEdges = true)
    {
        Matrix4x4 tReindex = Matrix4x4.CreateTranslation(-ctx.OrgPre) * ctx.RotToMachine
            * Matrix4x4.CreateTranslation(0f, (float)dieApexYMm, (float)stationCenterZMm);
        float halfRad = (float)(Math.Clamp(activeThetaDeg, 0.0, 185.0) * 0.5 * (Math.PI / 180.0));
        float childRotZ = ctx.ChildSideXSign * halfRad;
        Matrix4x4 mPivotToOrigin = Matrix4x4.CreateTranslation(0f, -(float)dieApexYMm, 0f);
        Matrix4x4 mPivotBack = Matrix4x4.CreateTranslation(0f, (float)dieApexYMm, 0f);
        Matrix4x4 mChildBend = mPivotToOrigin * Matrix4x4.CreateRotationZ(childRotZ) * mPivotBack;
        Matrix4x4 mParentBend = mPivotToOrigin * Matrix4x4.CreateRotationZ(-childRotZ) * mPivotBack;

        var worldFlanges = new List<FoilWorldFlange>(ctx.Tree.Flanges.Count);
        foreach (var fl in ctx.Tree.Flanges)
        {
            bool isChild = ctx.ChildSide.Contains(fl.FlangeId);
            Matrix4x4 worldM = ctx.BaseMats[fl.FlangeId] * tReindex * (isChild ? mChildBend : mParentBend);
            var wVerts = new Vector3[fl.FlatVertices.Count];
            for (int i = 0; i < fl.FlatVertices.Count; i++) wVerts[i] = Vector3.Transform(ToV3(fl.FlatVertices[i]), worldM);
            Vector3[] wEdges = [];
            if (includeCadEdges)
            {
                wEdges = new Vector3[fl.CadEdgeSegments.Count];
                for (int i = 0; i < fl.CadEdgeSegments.Count; i++) wEdges[i] = Vector3.Transform(ToV3(fl.CadEdgeSegments[i]), worldM);
            }
            bool isAdj = fl.FlangeId == ctx.ActiveHinge.ParentFlangeId || fl.FlangeId == ctx.ActiveHinge.ChildFlangeId;
            worldFlanges.Add(new FoilWorldFlange(fl.FlangeId, !isChild, isAdj, worldM, wVerts, [.. fl.TriangleIndices], wEdges));
        }
        float halfLen = (float)(0.5 * Math.Max(10.0, ctx.ActiveHinge.BendLengthMm));
        return new ReindexedFoilPose(
            ctx.ActiveHinge.BendId, activeThetaDeg, ctx.ActiveHinge.ParentFlangeId, ctx.ActiveHinge.ChildFlangeId,
            worldFlanges, new(0f, (float)dieApexYMm, (float)stationCenterZMm - halfLen), new(0f, (float)dieApexYMm, (float)stationCenterZMm + halfLen));
    }

    public static ReindexedFoilPose ComputeReindexedBendPose(
        FoilHingeTreeDto tree, string activeBendId, IReadOnlyDictionary<string, double> committedAnglesThetaDeg,
        double activeThetaDeg, double stationCenterZMm, double dieApexYMm, bool flipPart)
        => ComputePoseFromPrepared(PrepareReindex(tree, activeBendId, committedAnglesThetaDeg, flipPart), activeThetaDeg, stationCenterZMm, dieApexYMm, includeCadEdges: true);

    public static Matrix4x4 BuildHingeRotationMatrix(FoilHingeJointDto h, double thetaDeg)
    {
        if (Math.Abs(thetaDeg) < 1e-6) return Matrix4x4.Identity;
        Vector3 org = ToV3(h.HingeOriginFlat);
        Vector3 ax = SafeNorm(ToV3(h.HingeAxisFlat), Vector3.UnitY);
        Vector3 outDir = SafeNorm(ToV3(h.ParentOutwardDirFlat), Vector3.UnitX);
        // Right-hand sign so positive DirectionSign (+1 UP) lifts outDir toward +Z (flat normal)!
        Vector3 cross = Vector3.Cross(ax, outDir);
        float signAlign = cross.Z >= 0f ? 1f : -1f;
        float rad = (float)(thetaDeg * (Math.PI / 180.0)) * (h.DirectionSign >= 0 ? 1f : -1f) * signAlign;
        return Matrix4x4.CreateTranslation(-org)
            * Matrix4x4.CreateFromAxisAngle(ax, rad)
            * Matrix4x4.CreateTranslation(org);
    }

    private static HashSet<int> CollectSubtree(FoilHingeTreeDto tree, int startFlangeId)
    {
        var set = new HashSet<int> { startFlangeId };
        var q = new Queue<int>();
        q.Enqueue(startFlangeId);
        while (q.Count > 0)
        {
            int cur = q.Dequeue();
            foreach (var h in tree.Hinges)
                if (h.ParentFlangeId == cur && set.Add(h.ChildFlangeId))
                    q.Enqueue(h.ChildFlangeId);
        }
        return set;
    }

    private static Vector3 ToV3(Vec3Dto v) => new((float)v.X, (float)v.Y, (float)v.Z);

    private static Vector3 SafeNorm(Vector3 v, Vector3 fallback) =>
        v.LengthSquared() > 1e-8f ? Vector3.Normalize(v) : fallback;
}
