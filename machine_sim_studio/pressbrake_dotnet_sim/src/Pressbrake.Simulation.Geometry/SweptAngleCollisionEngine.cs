using System.Numerics;
using Pressbrake.Contracts.Dto;
using Pressbrake.Domain;
using Aabb3 = Pressbrake.Simulation.Geometry.AabbBvh4Level.Aabb3;

namespace Pressbrake.Simulation.Geometry;

/// <summary>
/// Commercial-grade hybrid 2D/3D Swept-Angle + Overbend collision &amp; Part Extraction engine (<c>kb/03</c>).
/// Routes parallel bends via fast 2D profile check (<c>P14_Salem2017</c>) and 3D multi-axis/skew parts
/// via 4-Level <c>AABB-BVH</c> (<c>P15_Prasanth2018</c>), checks all 6 machine groups + self-collision,
/// bisects exact stopping angle, tests Z-alignment shifts (<c>P37</c>), and verifies part extraction (<c>P20</c>).
/// </summary>
public static class SweptAngleCollisionEngine
{
    public sealed record SweptStepRequest(
        int StepIndex,
        string ActiveBendId,
        FoilHingeTreeDto FoilTree,
        IReadOnlyDictionary<string, double> CommittedAnglesThetaDeg,
        double TargetThetaDeg,
        double SpringbackOverbendDeg,
        MachineProfileState Profile,
        PunchSnapshot Punch,
        DieSnapshot Die,
        ToolStationSegmentDto Station,
        double BackgaugeX1Mm,
        double BackgaugeX2Mm,
        double BackgaugeRMm,
        double FingerZ1Mm,
        double FingerZ2Mm,
        bool FlipPart = false,
        double PenetrationDepthMm = 2.0,
        double OpenHeightMm = 380.0,
        double ThroatDepthMm = 400.0,
        bool Force3DBvh = false,
        ToolCatalogEntryDto? PunchCatalog = null,
        ToolCatalogEntryDto? DieCatalog = null,
        bool BackgaugeRetractEnabled = false,
        double BackgaugeRetractDistanceMm = 0.0,
        ToolHolderSpecDto? Holder = null,
        DieRiserSpecDto? DieRiser = null);

    public static CollisionDiagnosticDto EvaluateStep(SweptStepRequest req)
    {
        ArgumentNullException.ThrowIfNull(req);
        double targetTheta = Math.Clamp(req.TargetThetaDeg, 1.0, 180.0);
        double overbendTheta = Math.Clamp(targetTheta + Math.Max(0.0, req.SpringbackOverbendDeg), targetTheta, 185.0);
        string pathMode = req.FoilTree.AllBendsParallel && !req.Force3DBvh ? "FAST_2D_PARALLEL" : "BVH_3D_4LEVEL";

        // Build Z alignment candidates: Center, Left-aligned, Right-aligned inside station (P37 Fig. 7a)
        double stCenter = req.Station.ZStartMm + 0.5 * req.Station.LengthMm;
        double hingeLen = req.FoilTree.Hinges.FirstOrDefault(h => h.BendId == req.ActiveBendId)?.BendLengthMm ?? 100.0;
        double slack = Math.Max(0.0, 0.5 * (req.Station.LengthMm - hingeLen) - 4.0);
        double[] zCandidates = slack >= 10.0 ? [stCenter, stCenter - slack, stCenter + slack] : [stCenter];

        var prepCtx = FoilKinematicsSolver.PrepareReindex(req.FoilTree, req.ActiveBendId, req.CommittedAnglesThetaDeg, req.FlipPart);
        CollisionDiagnosticDto? bestDiag = null;
        foreach (double zPos in zCandidates)
        {
            var diag = EvaluateAtZAlignment(req, prepCtx, zPos, targetTheta, overbendTheta, pathMode);
            if (!diag.HasCollision) return diag;
            bestDiag ??= diag;
            if (diag.StopAngleThetaDeg > bestDiag.StopAngleThetaDeg) bestDiag = diag;
            // Retry Z shift when hit is against fixed frames or tool ends (P37 Fig. 7a Left/Center/Right alignment)
            if (diag.CollidingGroup is not ("FRAME" or "PUNCH" or "DIE" or "HOLDER")) break;
        }
        return bestDiag!;
    }

    private static CollisionDiagnosticDto EvaluateAtZAlignment(
        SweptStepRequest req, FoilKinematicsSolver.PreparedReindexContext prepCtx, double stationZMm, double targetTheta, double overbendTheta, string pathMode)
    {
        double[] samples = BuildSweptSamples(targetTheta, overbendTheta);
        double minClear = double.PositiveInfinity;
        double prevSafeAngle = 0.0;

        bool useFast2D = string.Equals(pathMode, "FAST_2D_PARALLEL", StringComparison.Ordinal);
        foreach (double theta in samples)
        {
            var hit = ProbeSingleAngle(req, prepCtx, stationZMm, theta, useFast2D);
            if (hit.MinClearanceMm < minClear) minClear = hit.MinClearanceMm;
            if (hit.HasCollision)
            {
                // Bisect [prevSafeAngle, theta] to pinpoint exact stopping collision angle (< 0.5 deg)
                double lo = prevSafeAngle, hi = theta;
                var refinedHit = hit;
                if (theta > prevSafeAngle + 0.5)
                {
                    for (int iter = 0; iter < 6; iter++)
                    {
                        double mid = 0.5 * (lo + hi);
                        var probe = ProbeSingleAngle(req, prepCtx, stationZMm, mid, useFast2D);
                        if (probe.HasCollision) { hi = mid; refinedHit = probe; }
                        else lo = mid;
                    }
                }
                string sugg = SuggestFix(refinedHit.Group, hi, targetTheta);
                string msg = BuildDiagnosticText(req.StepIndex, req.ActiveBendId, refinedHit.Group, refinedHit.FlangeId, hi, targetTheta, overbendTheta, sugg);
                return new CollisionDiagnosticDto(
                    req.StepIndex, req.ActiveBendId, true, pathMode, refinedHit.Group,
                    refinedHit.FlangeId >= 0 ? refinedHit.FlangeId : null,
                    Math.Round(hi, 2), Math.Round(targetTheta, 2), Math.Round(overbendTheta, 2),
                    Math.Round(refinedHit.MinClearanceMm, 3),
                    ToVec3OrNull(refinedHit.Interference.Min, refinedHit.Interference.IsValid),
                    ToVec3OrNull(refinedHit.Interference.Max, refinedHit.Interference.IsValid),
                    false, "COLLISION_BLOCKED", req.OpenHeightMm, sugg, msg);
            }
            prevSafeAngle = theta;
        }

        // Swept stroke clear! Now evaluate Part Extraction at final target angle (P20_Gupta1998, kb/03 §2.2)
        var (canExtract, extractMode, reqOpenH, trapBox) = CheckPartExtraction(req, stationZMm, targetTheta);
        if (!canExtract)
        {
            string msg = $"Step {req.StepIndex} ({req.ActiveBendId}): Part wraps punch & cannot extract ({extractMode}) — use segmented horn station.";
            return new CollisionDiagnosticDto(
                req.StepIndex, req.ActiveBendId, true, pathMode, "EXTRACTION", null,
                Math.Round(targetTheta, 2), Math.Round(targetTheta, 2), Math.Round(overbendTheta, 2),
                -1.0, ToVec3OrNull(trapBox.Min, trapBox.IsValid), ToVec3OrNull(trapBox.Max, trapBox.IsValid),
                false, extractMode, Math.Round(reqOpenH, 2), "USE_SEGMENTED_HORN_STATION", msg);
        }

        return new CollisionDiagnosticDto(
            req.StepIndex, req.ActiveBendId, false, pathMode, "NONE", null,
            Math.Round(overbendTheta, 2), Math.Round(targetTheta, 2), Math.Round(overbendTheta, 2),
            double.IsFinite(minClear) ? Math.Round(minClear, 3) : 99.0,
            null, null, true, extractMode, Math.Round(reqOpenH, 2), "CLEAR",
            $"Step {req.StepIndex} ({req.ActiveBendId}): Clear through {overbendTheta:F1}° (extract={extractMode}).");
    }

    private readonly record struct AngleProbeHit(bool HasCollision, string Group, int FlangeId, Aabb3 Interference, double MinClearanceMm);

    private static AngleProbeHit ProbeSingleAngle(
        SweptStepRequest req, FoilKinematicsSolver.PreparedReindexContext prepCtx, double stationZMm, double thetaDeg, bool useFast2D)
    {
        double halfRad = Math.Clamp(thetaDeg, 0.0, 179.0) * 0.5 * (Math.PI / 180.0);
        double dieApexY = thetaDeg <= 0.5 ? 0.5 * req.FoilTree.ThicknessMm : -Math.Max(0.0, req.PenetrationDepthMm) * Math.Sin(halfRad);
        var pose = FoilKinematicsSolver.ComputePoseFromPrepared(prepCtx, thetaDeg, stationZMm, dieApexY, includeCadEdges: false);
        double retractShift = req.BackgaugeRetractEnabled && thetaDeg > 0.5 ? Math.Max(20.0, req.BackgaugeRetractDistanceMm) : 0.0;
        var scene = PressbrakeMachineScene3D.Build(
            req.Profile, req.Punch, req.Die, req.Station, req.FoilTree.ThicknessMm, thetaDeg,
            req.BackgaugeX1Mm + retractShift, req.BackgaugeX2Mm + retractShift, req.BackgaugeRMm, req.FingerZ1Mm, req.FingerZ2Mm,
            req.PenetrationDepthMm, req.ThroatDepthMm, req.PunchCatalog, req.DieCatalog, holder: req.Holder, dieRiser: req.DieRiser);

        if (useFast2D)
        {
            var hit2d = Fast2DParallelCollisionProbe.Probe(pose, scene, req.FoilTree.ThicknessMm);
            return new(hit2d.HasCollision, hit2d.Group, hit2d.FlangeId, hit2d.Interference, hit2d.MinClearanceMm);
        }

        var bvh = AabbBvh4Level.Build(pose.Flanges, 0.5 * req.FoilTree.ThicknessMm);
        double minClear = double.PositiveInfinity;

        foreach (var obs in scene.Obstacles)
        {
            var res = bvh.QueryObstacle(obs.Bounds, scene.ActiveContactZone, obs.ExcludeAdjacentInContactZone);
            if (res.MinClearanceMm < minClear) minClear = res.MinClearanceMm;
            if (res.Hit) return new(true, obs.Group, res.FlangeId, res.InterferenceRegion, res.MinClearanceMm);
        }
        var selfHit = bvh.QuerySelfCollision((float)req.FoilTree.ThicknessMm);
        if (selfHit.Hit) return new(true, "SELF", selfHit.FlangeId, selfHit.InterferenceRegion, selfHit.MinClearanceMm);

        return new(false, "NONE", -1, Aabb3.Empty, minClear);
    }

    /// <summary>
    /// Evaluate Tier 1..3 Part Extraction (<c>P20_Gupta1998</c>, <c>kb/03 §2.2</c>):
    /// <c>DIE_CONTACT</c> / <c>PUNCH_CONTACT</c> → <c>Z_SLIDE_LEFT</c>/<c>Z_SLIDE_RIGHT</c> → <c>LOCKED_TRAP</c>.
    /// </summary>
    public static (bool CanExtract, string Mode, double RequiredOpenHeightMm, Aabb3 TrapRegion) CheckPartExtraction(
        SweptStepRequest req, double stationZMm, double targetThetaDeg)
    {
        double halfRad = Math.Clamp(targetThetaDeg, 0.0, 179.0) * 0.5 * (Math.PI / 180.0);
        double dieApexY = -Math.Max(0.0, req.PenetrationDepthMm) * Math.Sin(halfRad);
        var pose = FoilKinematicsSolver.ComputeReindexedBendPose(
            req.FoilTree, req.ActiveBendId, req.CommittedAnglesThetaDeg, targetThetaDeg, stationZMm, dieApexY, req.FlipPart);
        var scene = PressbrakeMachineScene3D.Build(
            req.Profile, req.Punch, req.Die, req.Station, req.FoilTree.ThicknessMm, targetThetaDeg,
            req.BackgaugeX1Mm, req.BackgaugeX2Mm, req.BackgaugeRMm, req.FingerZ1Mm, req.FingerZ2Mm,
            req.PenetrationDepthMm, req.ThroatDepthMm, req.PunchCatalog, req.DieCatalog, holder: req.Holder, dieRiser: req.DieRiser);
        var bvh = AabbBvh4Level.Build(pose.Flanges, 0.5 * req.FoilTree.ThicknessMm);
        // Measure required vertical daylight strictly within the upper-ram extraction footprint (|X| <= 55 mm),
        // NOT tips of long flat sheets sticking out into open air in front of the machine!
        double maxRamCorridorY = 0.0;
        foreach (var fn in bvh.FlangeNodes)
        {
            if (fn.IsActiveAdjacent) continue;
            if (fn.Bounds.Max.X >= -55f && fn.Bounds.Min.X <= 55f && fn.Bounds.Max.Y > maxRamCorridorY)
                maxRamCorridorY = fn.Bounds.Max.Y;
        }
        double reqOpen = Math.Max(40.0, maxRamCorridorY + 25.0);

        // Tier 1: Vertical drop clearance — test if non-adjacent return lips overhang the punch cross-section!
        // Punch lift corridor: X in [-punchHalfW, +punchHalfW], Y above punchTipY + 12
        var liftCorridor = new Aabb3(
            new((float)-(scene.PunchHalfWidthMm + 2.0), (float)(scene.PunchTipYMm + 12.0), (float)scene.StationZMinMm),
            new((float)(scene.PunchHalfWidthMm + 2.0), (float)(scene.PunchTipYMm + Math.Max(80.0, req.Punch.HeightMm) + 120.0), (float)scene.StationZMaxMm));

        bool wrappedLeft = false, wrappedRight = false;
        bool blockedSlideLeft = false, blockedSlideRight = false;
        var trapBox = Aabb3.Empty;
        double partZMin = bvh.RootBounds.IsValid ? bvh.RootBounds.Min.Z : stationZMm - 50.0;
        double partZMax = bvh.RootBounds.IsValid ? bvh.RootBounds.Max.Z : stationZMm + 50.0;

        foreach (var fn in bvh.FlangeNodes)
        {
            if (fn.IsActiveAdjacent) continue;
            var fb = fn.Bounds;
            if (fb.Max.Y <= scene.PunchTipYMm + 14.0) continue;
            // Overhang across punch vertical lift corridor (mouth narrower than punch width!)
            if (fb.Max.X > -(scene.PunchHalfWidthMm + 1.5) && fb.Min.X < (scene.PunchHalfWidthMm + 1.5)
                && fb.Max.Z > scene.StationZMinMm && fb.Min.Z < scene.StationZMaxMm)
            {
                if (fb.Center.X <= 0f) wrappedLeft = true; else wrappedRight = true;
                trapBox = trapBox.Merge(fb.Intersect(liftCorridor));
                // Check if an end wall closes the Z-slide corridor on -Z (left) or +Z (right)
                double zSpan = fb.Max.Z - fb.Min.Z;
                if (zSpan < 14.0 && fb.Min.Z <= partZMin + 15.0) blockedSlideRight = true; // left wall blocks sliding right past punch
                if (zSpan < 14.0 && fb.Max.Z >= partZMax - 15.0) blockedSlideLeft = true;  // right wall blocks sliding left past punch
            }
        }

        if (!(wrappedLeft && wrappedRight) && !trapBox.IsValid)
        {
            if (reqOpen <= req.OpenHeightMm) return (true, "DIE_CONTACT", reqOpen, Aabb3.Empty);
            return (false, "OPEN_HEIGHT_EXCEEDED", reqOpen, bvh.RootBounds);
        }

        // Tier 2: Wrapped around punch (C/Omega/4-wall return box) -> check ±Z slide off station ends!
        bool canSlideLeft = !blockedSlideLeft && (partZMin - scene.StationZMinMm) < Math.Max(40.0, req.Station.HornClearanceMm + 25.0)
            && (partZMin - (partZMax - partZMin)) > 0.0;
        bool canSlideRight = !blockedSlideRight && (scene.StationZMaxMm - partZMax) < Math.Max(40.0, req.Station.HornClearanceMm + 25.0)
            && (partZMax + (partZMax - partZMin)) < scene.BedLengthMm;

        if (canSlideLeft) return (true, "Z_SLIDE_LEFT", reqOpen, Aabb3.Empty);
        if (canSlideRight) return (true, "Z_SLIDE_RIGHT", reqOpen, Aabb3.Empty);

        // Tier 3: Locked completely around continuous punch!
        return (false, "LOCKED_TRAP", reqOpen, trapBox.IsValid ? trapBox : scene.PunchBodyBounds);
    }

    private static double[] BuildSweptSamples(double targetTheta, double overbendTheta)
    {
        var pts = new SortedSet<double> { 0.0, targetTheta, overbendTheta };
        foreach (double frac in new[] { 0.15, 0.30, 0.45, 0.60, 0.75, 0.90 })
            pts.Add(Math.Round(overbendTheta * frac, 3));
        return [.. pts];
    }

    private static string SuggestFix(string group, double stopAngle, double targetAngle) => group switch
    {
        "PUNCH" => stopAngle > targetAngle ? "REDUCE_OVERBEND_OR_GOOSENECK" : "USE_GOOSENECK_PUNCH",
        "HOLDER" => "USE_TALLER_PUNCH_OR_REMOVE_HOLDER",
        "RAM" => "SWAP_BEND_SEQUENCE",
        "DIE" or "TABLE" => "FLIP_PART_180",
        "BACKGAUGE" => "RETRACT_BACKGAUGE_X",
        "FRAME" => "SHIFT_STATION_Z",
        "SELF" => "SWAP_BEND_SEQUENCE",
        _ => "SWAP_BEND_SEQUENCE",
    };

    private static string BuildDiagnosticText(
        int stepIdx, string bendId, string group, int flangeId, double stopDeg, double tgtDeg, double ovDeg, string sugg)
    {
        string phase = stopDeg > tgtDeg + 0.1 ? $"overbend ({tgtDeg:F1}°→{ovDeg:F1}°)" : $"stroke ({stopDeg:F1}°/{tgtDeg:F1}°)";
        return $"Step {stepIdx} ({bendId}): Flange #{flangeId} hits {group} during {phase} — Fix: {sugg}.";
    }

    private static Vec3Dto? ToVec3OrNull(Vector3 v, bool valid) =>
        valid && float.IsFinite(v.X) && float.IsFinite(v.Y) && float.IsFinite(v.Z)
            ? new(Math.Round(v.X, 3), Math.Round(v.Y, 3), Math.Round(v.Z, 3))
            : null;
}
