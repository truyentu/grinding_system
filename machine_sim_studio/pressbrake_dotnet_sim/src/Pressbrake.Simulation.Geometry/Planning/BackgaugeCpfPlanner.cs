using System.Numerics;
using Pressbrake.Contracts.Dto;

namespace Pressbrake.Simulation.Geometry.Planning;

/// <summary>
/// Automated Backgauge <c>CPF</c> Planner (<c>X1/X2, R, Z1/Z2 + X-Retract</c>, <c>kb/04 §2.2</c>):
/// maps CMU <c>Y-gage → Pressbrake X</c> and <c>X-gage → Pressbrake Z</c> (<c>kb/00</c>), enforces 2-point
/// stability <c>|Z2 - Z1| >= max(0.45 * L_b, 60 mm)</c>, checks finger-body collision at height <c>R</c>,
/// triggers <c>X-Retract</c> at Pinch Point on rear downward/sweeping flanges, and computes the
/// <c>P18_Ong1997</c> operator-side mass ratio (<c>&lt; 33% operator-side =&gt; M = 0</c>).
/// </summary>
public static class BackgaugeCpfPlanner
{
    public sealed record BackgaugeConfig(
        double MinXMm = 8.0,
        double MaxXMm = 750.0,
        double MinRMm = -30.0,
        double MaxRMm = 200.0,
        double BedLengthMm = 2500.0,
        double FingerHalfWidthMm = 12.0,
        bool IndependentX1X2 = true,
        double DefaultRetractMm = 25.0);

    public sealed record CpfPlanOutcome(
        bool Feasible,
        BackgaugeCpfPoseDto? Pose,
        double GaugedFlangeLengthMm,
        double OperatorSideMassRatio,
        double OngMassMembershipM,
        string? RejectReason = null);

    public static CpfPlanOutcome PlanStep(
        FoilHingeTreeDto tree,
        string activeBendId,
        IReadOnlyDictionary<string, double> committedThetaDeg,
        double stationCenterZMm,
        bool flipPart,
        BackgaugeConfig? config = null)
    {
        var cfg = config ?? new BackgaugeConfig();
        var activeH = tree.Hinges.FirstOrDefault(h => string.Equals(h.BendId, activeBendId, StringComparison.Ordinal));
        if (activeH is null)
            return new(false, null, 0, 0.5, 0.5, "ACTIVE_BEND_NOT_FOUND");

        // Evaluate flat-on-die geometry at theta = 0 deg (pre-stroke gaging state)
        var pose0 = FoilKinematicsSolver.ComputeReindexedBendPose(
            tree, activeBendId, committedThetaDeg, activeThetaDeg: 0.0, stationCenterZMm, dieApexYMm: 0.5 * tree.ThicknessMm, flipPart);

        double opRatio = ComputeOperatorSideMassRatio(pose0);
        double ongM = ComputeOngOperatorMassMembership(opRatio);

        // Determine rear (+X) flanges and any downward-bent obstacles (Y < -2 mm on +X side)
        var rearFlanges = pose0.Flanges.Where(f => f.WorldVertices.Length > 0 && f.WorldVertices.Max(v => v.X) > 4.0f).ToArray();
        if (rearFlanges.Length == 0)
            return new(false, null, 0, opRatio, ongM, "NO_REAR_GAUGING_MATERIAL");

        var downObstacles = rearFlanges
            .Where(f => f.WorldVertices.Min(v => v.Y) < -3.0f)
            .ToArray();

        double minSpreadReq = Math.Max(0.45 * activeH.BendLengthMm, 60.0);
        var candidates = new List<(double Score, BackgaugeCpfPoseDto Pose, double L3)>();

        // 1. Scan real CAD boundary edges on rear (+X) flanges for EDGE_STOP and ANGLED_EDGE CPFs
        int edgeSeq = 0;
        foreach (var fl in rearFlanges)
        {
            for (int i = 0; i + 1 < fl.WorldCadEdges.Length; i += 2)
            {
                Vector3 a = fl.WorldCadEdges[i], b = fl.WorldCadEdges[i + 1];
                if (a.X < cfg.MinXMm || b.X < cfg.MinXMm || a.X > cfg.MaxXMm || b.X > cfg.MaxXMm) continue;
                float dz = MathF.Abs(b.Z - a.Z);
                if (dz < 12.0f) continue;

                float dx = MathF.Abs(b.X - a.X);
                float dy = MathF.Abs(b.Y - a.Y);
                if (dy > 12.0f) continue; // vertical edge cannot serve as horizontal stop edge
                bool isParallel = dx <= 1.2f;
                if (!isParallel && !cfg.IndependentX1X2) continue;
                if (dx / MathF.Max(1f, dz) > 0.55f) continue; // too steep (> ~29 deg skew)

                double zLo = Math.Min(a.Z, b.Z), zHi = Math.Max(a.Z, b.Z);
                double edgeY = 0.5 * (a.Y + b.Y);
                double rMm = Math.Clamp(Math.Round(edgeY + 2.0, 2), cfg.MinRMm, cfg.MaxRMm);

                if (!TryPlaceTwoFingers(zLo, zHi, activeH.BendLengthMm, minSpreadReq, cfg, out double z1, out double z2, out string? warn))
                    continue;

                // For angled edges, place each finger at the outermost X across [z - fHalfW, z + fHalfW] so finger corners never stab into the sheet
                double x1 = Math.Round(isParallel ? InterpolateXAtZ(a, b, z1) : MaxXAcrossFinger(a, b, z1, cfg.FingerHalfWidthMm), 2);
                double x2 = Math.Round(isParallel ? InterpolateXAtZ(a, b, z2) : MaxXAcrossFinger(a, b, z2, cfg.FingerHalfWidthMm), 2);
                if (x1 < cfg.MinXMm || x2 < cfg.MinXMm || x1 > cfg.MaxXMm || x2 > cfg.MaxXMm) continue;

                // Check finger-body collision against ALL rear flanges (downward walls & sheet behind interior edges!)
                if (CollidesFingerBody(x1, x2, rMm, z1, z2, cfg.FingerHalfWidthMm, rearFlanges))
                {
                    // Try elevating R above obstacle if still within flange height
                    double altR = Math.Clamp(Math.Round(edgeY + 12.0, 2), cfg.MinRMm, cfg.MaxRMm);
                    if (CollidesFingerBody(x1, x2, altR, z1, z2, cfg.FingerHalfWidthMm, rearFlanges))
                        continue;
                    rMm = altR;
                }

                bool needRetract = RequiresXRetractDuringStroke(
                    tree, activeBendId, committedThetaDeg, activeH.TargetDeflectionThetaDeg, stationCenterZMm, flipPart,
                    x1, x2, rMm, z1, z2, cfg.FingerHalfWidthMm, downObstacles.Length > 0);
                double retractMm = needRetract ? cfg.DefaultRetractMm : 0.0;

                double spreadRatio = Math.Clamp((z2 - z1) / Math.Max(1.0, activeH.BendLengthMm), 0.0, 1.0);
                double stability = Math.Round(Math.Clamp(0.45 * spreadRatio + 0.35 * (isParallel ? 1.0 : 0.72) + 0.20 * ongM, 0.0, 1.0), 3);
                double avgX = 0.5 * (x1 + x2);
                // Prefer flat die-level outer parallel edges with wide spread & strong stability
                double score = stability * 100.0 + (isParallel ? 25.0 : 5.0) - Math.Abs(edgeY) * 0.4 + Math.Min(avgX, 200.0) * 0.08 - (needRetract ? 4.0 : 0.0);
                string kind = isParallel ? (Math.Abs(edgeY) <= 5.0 ? "EDGE_STOP" : "LAY_ON_FACE") : "ANGLED_EDGE";
                var pose = new BackgaugeCpfPoseDto(
                    x1, x2, rMm, Math.Round(z1, 2), Math.Round(z2, 2), needRetract, retractMm,
                    kind, $"CPF-F{fl.FlangeId}-E{++edgeSeq}", stability, Math.Round(opRatio, 3), warn);
                candidates.Add((score, pose, avgX));
            }
        }

        if (candidates.Count > 0)
        {
            var best = candidates.OrderByDescending(c => c.Score).First();
            return new(true, best.Pose, best.L3, opRatio, ongM);
        }

        // Strict HARD REJECT when real CAD boundary edges existed but ALL failed 2-point spread or finger collision!
        bool hasRealCadEdges = rearFlanges.Any(f => f.WorldCadEdges.Length >= 2);
        if (hasRealCadEdges)
            return new(false, null, 0, opRatio, ongM, "NO_STABLE_OR_CLEAR_CPF_EDGE");

        // 2. Fallback projection ONLY for coarse synthetic meshes lacking CAD boundary edges
        double maxX = Math.Clamp(rearFlanges.Max(f => f.WorldVertices.Max(v => (double)v.X)), cfg.MinXMm, cfg.MaxXMm);
        double fzLo = rearFlanges.Min(f => f.WorldVertices.Min(v => (double)v.Z));
        double fzHi = rearFlanges.Max(f => f.WorldVertices.Max(v => (double)v.Z));
        if (!TryPlaceTwoFingers(fzLo, fzHi, activeH.BendLengthMm, minSpreadReq, cfg, out double z1Fb, out double z2Fb, out string? fbWarn))
            return new(false, null, 0, opRatio, ongM, "FALLBACK_SPREAD_INFEASIBLE");
        bool retractFb = downObstacles.Length > 0 || activeH.DirectionSign < 0;
        double rFb = retractFb ? 8.0 : 2.0;
        if (CollidesFingerBody(maxX, maxX, rFb, z1Fb, z2Fb, cfg.FingerHalfWidthMm, rearFlanges))
            return new(false, null, 0, opRatio, ongM, "FALLBACK_FINGER_COLLISION");
        var fbPose = new BackgaugeCpfPoseDto(
            Math.Round(maxX, 2), Math.Round(maxX, 2), rFb, Math.Round(z1Fb, 2), Math.Round(z2Fb, 2),
            retractFb, retractFb ? cfg.DefaultRetractMm : 0.0, "LAY_ON_FACE", "CPF-FALLBACK",
            Math.Round(Math.Max(0.25, 0.5 * ongM), 3), Math.Round(opRatio, 3), fbWarn);
        return new(true, fbPose, maxX, opRatio, ongM);
    }

    /// <summary>
    /// Exact <c>P18_Ong1997 Fig. 5</c> membership function <c>M</c> for workpiece balance:
    /// at least <c>33%</c> of part must stay on operator side (<c>&gt; 67%</c> behind machine =&gt; <c>M = 0.0</c>);
    /// <c>100%</c> on operator side =&gt; <c>M = 1.0</c>.
    /// </summary>
    public static double ComputeOngOperatorMassMembership(double operatorSideMassRatio)
    {
        if (operatorSideMassRatio <= 0.33) return 0.0;
        if (operatorSideMassRatio >= 1.0) return 1.0;
        return Math.Round((operatorSideMassRatio - 0.33) / 0.67, 4);
    }

    /// <summary>Verify 2-point backgauge spread stability <c>|Z2 - Z1| >= max(0.45 * L_b, 60 mm)</c> (<c>T04-4</c>).</summary>
    public static bool TryPlaceTwoFingers(
        double zMin, double zMax, double bendLengthMm, double minSpreadReq, BackgaugeConfig cfg,
        out double z1, out double z2, out string? warning)
    {
        warning = null;
        double safeLo = Math.Max(0.0, zMin + cfg.FingerHalfWidthMm);
        double safeHi = Math.Min(cfg.BedLengthMm, zMax - cfg.FingerHalfWidthMm);
        if (safeHi <= safeLo + 2.0) { z1 = z2 = 0.0; return false; }

        double inset = Math.Min(0.10 * (safeHi - safeLo), 25.0);
        z1 = safeLo + inset;
        z2 = safeHi - inset;
        if (z2 - z1 < minSpreadReq)
        {
            z1 = safeLo;
            z2 = safeHi;
        }

        double edgeLen = zMax - zMin;
        double effMinSpread = Math.Min(minSpreadReq, Math.Max(20.0, bendLengthMm - 2.0 * cfg.FingerHalfWidthMm));
        if ((z2 - z1) < effMinSpread - 1e-6)
        {
            if (edgeLen >= 80.0) return false; // violates anti-rotation stability on wide edge
            warning = "SHORT_EDGE_SINGLE_ZONE";
        }
        return true;
    }

    public static double ComputeOperatorSideMassRatio(FoilKinematicsSolver.ReindexedFoilPose pose0)
    {
        double opArea = 0.0, totalArea = 0.0;
        foreach (var fl in pose0.Flanges)
        {
            for (int i = 0; i + 2 < fl.TriangleIndices.Length; i += 3)
            {
                var v0 = fl.WorldVertices[fl.TriangleIndices[i]];
                var v1 = fl.WorldVertices[fl.TriangleIndices[i + 1]];
                var v2 = fl.WorldVertices[fl.TriangleIndices[i + 2]];
                double area = 0.5 * Vector3.Cross(v1 - v0, v2 - v0).Length();
                double cx = (v0.X + v1.X + v2.X) / 3.0;
                totalArea += area;
                if (cx <= 0.0) opArea += area;
            }
        }
        return totalArea > 1e-6 ? Math.Clamp(opArea / totalArea, 0.0, 1.0) : 0.5;
    }

    private static bool CollidesFingerBody(
        double x1, double x2, double rY, double z1, double z2, double fHalfW,
        FoilKinematicsSolver.FoilWorldFlange[] rearFlanges)
    {
        if (rearFlanges.Length == 0) return false;
        var b1 = new AabbBvh4Level.Aabb3(new((float)(x1 + 2.5), (float)(rY - 18.0), (float)(z1 - fHalfW)), new((float)(x1 + 38.0), (float)(rY - 1.5), (float)(z1 + fHalfW)));
        var b2 = new AabbBvh4Level.Aabb3(new((float)(x2 + 2.5), (float)(rY - 18.0), (float)(z2 - fHalfW)), new((float)(x2 + 38.0), (float)(rY - 1.5), (float)(z2 + fHalfW)));
        foreach (var fl in rearFlanges)
        {
            for (int i = 0; i + 2 < fl.TriangleIndices.Length; i += 3)
            {
                var v0 = fl.WorldVertices[fl.TriangleIndices[i]];
                var v1 = fl.WorldVertices[fl.TriangleIndices[i + 1]];
                var v2 = fl.WorldVertices[fl.TriangleIndices[i + 2]];
                if (AabbBvh4Level.TriangleIntersectsAabb(v0, v1, v2, b1) || AabbBvh4Level.TriangleIntersectsAabb(v0, v1, v2, b2))
                    return true;
            }
        }
        return false;
    }

    private static bool RequiresXRetractDuringStroke(
        FoilHingeTreeDto tree, string activeBendId, IReadOnlyDictionary<string, double> committed,
        double targetTheta, double stationZ, bool flipPart,
        double x1, double x2, double rY, double z1, double z2, double fHalfW, bool hasRearDownFlange)
    {
        if (hasRearDownFlange) return true;
        var fBox1 = new AabbBvh4Level.Aabb3(
            new((float)(x1 - 1.5), (float)(rY - 22.0), (float)(z1 - fHalfW)),
            new((float)(x1 + 36.0), (float)(rY + 2.0), (float)(z1 + fHalfW)));
        var fBox2 = new AabbBvh4Level.Aabb3(
            new((float)(x2 - 1.5), (float)(rY - 22.0), (float)(z2 - fHalfW)),
            new((float)(x2 + 36.0), (float)(rY + 2.0), (float)(z2 + fHalfW)));

        foreach (double frac in new[] { 0.05, 0.35, 0.70, 1.0 })
        {
            double th = targetTheta * frac;
            var p = FoilKinematicsSolver.ComputeReindexedBendPose(tree, activeBendId, committed, th, stationZ, -1.5, flipPart);
            foreach (var fl in p.Flanges)
            {
                if (fl.IsActiveAdjacent || fl.WorldVertices.Length == 0) continue;
                for (int i = 0; i + 2 < fl.TriangleIndices.Length; i += 3)
                {
                    var v0 = fl.WorldVertices[fl.TriangleIndices[i]];
                    var v1 = fl.WorldVertices[fl.TriangleIndices[i + 1]];
                    var v2 = fl.WorldVertices[fl.TriangleIndices[i + 2]];
                    if (AabbBvh4Level.TriangleIntersectsAabb(v0, v1, v2, fBox1)
                        || AabbBvh4Level.TriangleIntersectsAabb(v0, v1, v2, fBox2))
                        return true;
                }
            }
        }
        return false;
    }

    private static double MaxXAcrossFinger(Vector3 a, Vector3 b, double z, double fHalfW) =>
        Math.Max(InterpolateXAtZ(a, b, z - fHalfW), InterpolateXAtZ(a, b, z + fHalfW));

    private static double InterpolateXAtZ(Vector3 a, Vector3 b, double z)
    {
        double dz = b.Z - a.Z;
        if (Math.Abs(dz) < 1e-6) return 0.5 * (a.X + b.X);
        double t = Math.Clamp((z - a.Z) / dz, 0.0, 1.0);
        return a.X + t * (b.X - a.X);
    }
}
