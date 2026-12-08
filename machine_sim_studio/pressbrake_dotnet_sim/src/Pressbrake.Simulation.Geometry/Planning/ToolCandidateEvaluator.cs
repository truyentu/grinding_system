using Pressbrake.Contracts.Dto;
using Pressbrake.Domain;

namespace Pressbrake.Simulation.Geometry.Planning;

/// <summary>
/// Scores every punch or die in the 28+ tool catalog for a target bend step (<c>kb/08 §2.6</c>):
/// classifies candidates into Green (<c>SAFE_SAME_SETUP</c>), Yellow (<c>NEEDS_RISER_OR_NEW_SETUP</c>),
/// and Red (<c>BLOCKED</c>) with exact collision/load/flange/riser diagnostics and Top-3 suggestions.
/// </summary>
public static class ToolCandidateEvaluator
{
    public sealed record EvaluationRequest(
        string PartId,
        int StepNumber,
        string Kind,
        FoilHingeTreeDto FoilTree,
        string ActiveBendId,
        IReadOnlyDictionary<string, double> CommittedAnglesThetaDeg,
        double TargetThetaDeg,
        double BendLengthMm,
        double GaugedFlangeMm,
        double ThicknessMm,
        double MaterialUtsMpa,
        MachineProfileState Profile,
        ToolStationSegmentDto CurrentStation,
        ToolCatalogEntryDto CurrentPunch,
        ToolCatalogEntryDto CurrentDie,
        ToolingCatalog Catalog,
        double ReferenceShutHeightMm,
        double BackgaugeX1Mm,
        double BackgaugeX2Mm,
        double BackgaugeRMm,
        double FingerZ1Mm,
        double FingerZ2Mm,
        bool FlipPart = false,
        ToolHolderSpecDto? ActiveHolder = null,
        DieRiserSpecDto? ActiveRiser = null,
        bool BackgaugeRetractEnabled = false,
        double BackgaugeRetractDistanceMm = 0.0,
        double SpringbackOverbendDeg = 3.0);

    public static StepToolCandidatesResultDto Evaluate(EvaluationRequest req)
    {
        ArgumentNullException.ThrowIfNull(req);
        string kind = string.Equals(req.Kind, "DIE", StringComparison.OrdinalIgnoreCase) ? "DIE" : "PUNCH";
        string curId = kind == "DIE" ? req.CurrentDie.ToolId : req.CurrentPunch.ToolId;
        var candidates = kind == "DIE" ? req.Catalog.ListDies() : req.Catalog.ListPunches();
        var risers = req.Catalog.ListDieRisers();
        double holderH = req.ActiveHolder?.HeightMm ?? 0.0;
        double curRiserH = req.ActiveRiser?.HeightMm ?? 0.0;
        double targetBeta = Math.Clamp(180.0 - req.TargetThetaDeg, 10.0, 179.0);
        double loadedBeta = Math.Max(10.0, targetBeta - req.SpringbackOverbendDeg);

        var scored = new List<ToolCandidateScoreDto>(candidates.Count);
        foreach (var cand in candidates)
        {
            var punch = kind == "PUNCH" ? cand : req.CurrentPunch;
            var die = kind == "DIE" ? cand : req.CurrentDie;
            scored.Add(ScoreCandidate(req, cand, punch, die, kind, loadedBeta, holderH, curRiserH, risers));
        }

        var ordered = scored
            .OrderBy(StatusRank)
            .ThenByDescending(s => s.Score)
            .ThenBy(s => s.ToolId, StringComparer.Ordinal)
            .ToArray();

        var top3 = ordered
            .Where(s => s.Status != ToolCandidateScoreDto.StatusBlocked)
            .Take(3)
            .ToArray();
        if (top3.Length == 0)
            top3 = ordered.Take(3).ToArray();

        return new StepToolCandidatesResultDto(
            req.PartId, req.StepNumber, kind, curId, Math.Round(req.ReferenceShutHeightMm, 2), top3, ordered);
    }

    private static ToolCandidateScoreDto ScoreCandidate(
        EvaluationRequest req, ToolCatalogEntryDto cand, ToolCatalogEntryDto punch, ToolCatalogEntryDto die,
        string kind, double loadedBeta, double holderH, double curRiserH, IReadOnlyList<DieRiserSpecDto> risers)
    {
        double vOpen = die.DieOpeningVMm ?? 16.0;
        double airLoad = MultiStationZLayoutOptimizer.EstimateLoadKnPerM(
            req.MaterialUtsMpa, req.ThicknessMm, vOpen, Math.Max(10.0, req.BendLengthMm), out _);
        double mult = ToolingPhysicsRules.ResolveEffectiveTonnageMultiplier(punch, die);
        double effLoad = Math.Round(airLoad * mult, 1);
        double maxLoad = Math.Min(punch.MaxLoadKnPerM, die.MaxLoadKnPerM);
        if (req.ActiveHolder is { MaxLoadKnPerM: > 0 } ah) maxLoad = Math.Min(maxLoad, ah.MaxLoadKnPerM);

        double baseShut = ToolingPhysicsRules.ComputeCommonShutHeightMm(punch.WorkingHeightMm, holderH, die.WorkingHeightMm, 0.0);
        double curShut = baseShut + curRiserH;
        double shutDelta = Math.Round(curShut - req.ReferenceShutHeightMm, 2);

        // Determine target Die Riser BEFORE load & swept-collision checks so riser removal/addition is verified honestly!
        bool sameShut = ToolingPhysicsRules.AreShutHeightsCompatible(curShut, req.ReferenceShutHeightMm);
        bool canRemoveRiser = !sameShut && curRiserH > 0.5 && ToolingPhysicsRules.AreShutHeightsCompatible(baseShut, req.ReferenceShutHeightMm);
        DieRiserSpecDto? matchRiser = (sameShut || canRemoveRiser) ? null : ToolingPhysicsRules.FindMatchingRiser(req.ReferenceShutHeightMm, baseShut, risers);
        DieRiserSpecDto? evalRiser = canRemoveRiser ? null : (matchRiser ?? req.ActiveRiser);

        // 1. Hard technological locks: angle bottoming, tonnage overload (tool/holder/riser), Rolla-V thickness, min flange
        if (punch.TipAngleDeg >= loadedBeta)
            return Blocked(cand, kind, "PUNCH_ANGLE_COLLISION", $"α_p={punch.TipAngleDeg:F1}° >= β_load={loadedBeta:F1}°", "PUNCH", null, effLoad, maxLoad, shutDelta);
        if (die.TipAngleDeg >= loadedBeta)
            return Blocked(cand, kind, "DIE_BOTTOMING_INTERLOCK", $"α_d={die.TipAngleDeg:F1}° >= β_load={loadedBeta:F1}° (cần cối góc nhỏ hơn)", "DIE", null, effLoad, maxLoad, shutDelta);
        if (!ToolingPhysicsRules.IsRollaVThicknessAllowed(die, req.ThicknessMm, out double maxT))
            return Blocked(cand, kind, "ROLLA_V_THICKNESS_EXCEEDED", $"t={req.ThicknessMm:F1}mm > giới hạn Rolla-V {maxT:F1}mm", "DIE", null, effLoad, maxLoad, shutDelta);
        if (effLoad > maxLoad + 0.1)
            return Blocked(cand, kind, "TONNAGE_OVERLOAD_LOCK", $"Tải {effLoad:F0} kN/m ({mult:F1}×) > giới hạn {maxLoad:F0} kN/m", kind, null, effLoad, maxLoad, shutDelta);
        if (evalRiser is { MaxLoadKnPerM: > 0 } er)
        {
            maxLoad = Math.Min(maxLoad, er.MaxLoadKnPerM);
            if (effLoad > er.MaxLoadKnPerM + 0.1)
                return Blocked(cand, kind, "RISER_TONNAGE_OVERLOAD", $"Tải {effLoad:F0} kN/m > giới hạn {er.RiserId} ({er.MaxLoadKnPerM:F0} kN/m)", "DIE", null, effLoad, er.MaxLoadKnPerM, shutDelta);
        }
        double minFlange = ToolingPhysicsRules.ComputeMinOutsideFlangeMm(die, vOpen);
        if (req.GaugedFlangeMm > 1.0 && req.GaugedFlangeMm < minFlange - 0.1)
            return Blocked(cand, kind, "FLANGE_TOO_SHORT", $"Bích {req.GaugedFlangeMm:F1}mm < tối thiểu {minFlange:F1}mm", "DIE", null, effLoad, maxLoad, shutDelta);

        // 2. Swept-angle collision evaluation (try normal and flipped for gooseneck/horn/eccentric punches)
        bool[] flipTrials = kind == "PUNCH" && (punch.CFeatures.Count > 0 || Math.Abs(punch.Extended?.TipOffsetXMm ?? 0.0) > 0.1)
            ? [false, true]
            : [req.CurrentStation.FlippedOrientation];

        CollisionDiagnosticDto? bestDiag = null;
        bool bestFlip = flipTrials[0];
        foreach (bool flip in flipTrials)
        {
            double xShift = ToolingPhysicsRules.ComputeTipFlipDeltaXMm(punch.Extended?.TipOffsetXMm ?? 0.0, flip);
            var st = req.CurrentStation with
            {
                PunchId = punch.ToolId, DieId = die.ToolId, FlippedOrientation = flip,
                HornClearanceMm = punch.HasHornEndSegments ? Math.Max(22.0, req.CurrentStation.HornClearanceMm) : 0.0,
            };
            var diag = SweptAngleCollisionEngine.EvaluateStep(new SweptAngleCollisionEngine.SweptStepRequest(
                req.StepNumber, req.ActiveBendId, req.FoilTree, req.CommittedAnglesThetaDeg, req.TargetThetaDeg,
                req.SpringbackOverbendDeg, req.Profile, ToolingCatalog.ToPunchSnapshot(punch), ToolingCatalog.ToDieSnapshot(die),
                st, Math.Max(8.0, req.BackgaugeX1Mm + xShift), Math.Max(8.0, req.BackgaugeX2Mm + xShift),
                req.BackgaugeRMm, req.FingerZ1Mm, req.FingerZ2Mm, req.FlipPart,
                PunchCatalog: punch, DieCatalog: die,
                BackgaugeRetractEnabled: req.BackgaugeRetractEnabled,
                BackgaugeRetractDistanceMm: req.BackgaugeRetractDistanceMm,
                Holder: req.ActiveHolder, DieRiser: evalRiser));
            if (!diag.HasCollision) { bestDiag = diag; bestFlip = flip; break; }
            if (bestDiag is null || diag.StopAngleThetaDeg > bestDiag.StopAngleThetaDeg) { bestDiag = diag; bestFlip = flip; }
        }

        if (bestDiag is { HasCollision: true })
        {
            return Blocked(cand, kind, $"COLLISION_{bestDiag.CollidingGroup}",
                $"Đụng {bestDiag.CollidingGroup} @{bestDiag.StopAngleThetaDeg:F1}° ({bestDiag.SuggestionCode})",
                bestDiag.CollidingGroup, bestDiag.StopAngleThetaDeg, effLoad, maxLoad, shutDelta);
        }

        // 4. Collision-free & load-safe -> evaluate Clamping Standard, Common Shut-Height & Die Riser compatibility!
        bool clampOk = kind != "PUNCH" || ToolingPhysicsRules.IsHolderClampingCompatible(punch, req.ActiveHolder);
        double vt = vOpen / Math.Max(0.2, req.ThicknessMm);
        double vtBonus = vt is >= 6.0 and <= 12.0 ? 12.0 : 0.0;
        double loadMarginBonus = Math.Clamp((maxLoad - effLoad) / Math.Max(100.0, maxLoad) * 10.0, 0.0, 10.0);
        double shapeBonus = cand.CFeatures.Count > 0 ? 6.0 : (cand.Shape == "NARROW_DIE" ? 4.0 : 2.0);
        double score = Math.Round(60.0 + cand.ShopPreferenceScore * 20.0 + vtBonus + loadMarginBonus + shapeBonus
            + (sameShut && clampOk ? 15.0 : (matchRiser is not null || canRemoveRiser ? 6.0 : 0.0)) - (bestFlip ? 1.0 : 0.0), 2);

        if (!clampOk)
        {
            return new ToolCandidateScoreDto(
                cand.ToolId, cand.Name, kind, cand.Shape, ToolCandidateScoreDto.StatusNeedsRiserOrNewSetup, score,
                "HOLDER_STANDARD_MISMATCH", $"0 va chạm · Cần bầu kẹp {punch.Extended!.ClampingStandard} (khác {req.ActiveHolder!.ClampingStandard})",
                null, null, effLoad, maxLoad, cand.WorkingHeightMm, shutDelta, bestFlip, matchRiser?.RiserId, matchRiser?.HeightMm ?? 0.0, true, cand.ProfileContour2D);
        }

        if (sameShut)
        {
            string flipTag = bestFlip ? " (đảo chiều chày)" : "";
            return new ToolCandidateScoreDto(
                cand.ToolId, cand.Name, kind, cand.Shape, ToolCandidateScoreDto.StatusSafeSameSetup, score,
                "CLEAR_SAME_SETUP", $"An toàn 0 va chạm · Cùng Shut-H {curShut:F0}mm · {effLoad:F0}/{maxLoad:F0} kN/m{flipTag}",
                null, null, effLoad, maxLoad, cand.WorkingHeightMm, shutDelta, bestFlip, null, 0.0, false, cand.ProfileContour2D);
        }

        if (canRemoveRiser)
        {
            return new ToolCandidateScoreDto(
                cand.ToolId, cand.Name, kind, cand.Shape, ToolCandidateScoreDto.StatusNeedsRiserOrNewSetup, score,
                "REMOVE_DIE_RISER", $"0 va chạm · Bỏ đế nâng hiện tại để khớp Shut-H {req.ReferenceShutHeightMm:F0}mm",
                null, null, effLoad, maxLoad, cand.WorkingHeightMm, 0.0, bestFlip, "", 0.0, false, cand.ProfileContour2D);
        }

        if (matchRiser is not null)
        {
            return new ToolCandidateScoreDto(
                cand.ToolId, cand.Name, kind, cand.Shape, ToolCandidateScoreDto.StatusNeedsRiserOrNewSetup, score,
                "NEEDS_DIE_RISER", $"0 va chạm · Ghép {matchRiser.RiserId} (+{matchRiser.HeightMm:F0}mm) khớp Shut-H {req.ReferenceShutHeightMm:F0}mm",
                null, null, effLoad, Math.Min(maxLoad, matchRiser.MaxLoadKnPerM), cand.WorkingHeightMm, shutDelta, bestFlip, matchRiser.RiserId, matchRiser.HeightMm, false, cand.ProfileContour2D);
        }

        return new ToolCandidateScoreDto(
            cand.ToolId, cand.Name, kind, cand.Shape, ToolCandidateScoreDto.StatusNeedsRiserOrNewSetup, score,
            "NEEDS_NEW_SETUP", $"0 va chạm · Lệch Shut-H {shutDelta:+0.0;-0.0}mm → Tách Setup 2",
            null, null, effLoad, maxLoad, cand.WorkingHeightMm, shutDelta, bestFlip, null, 0.0, true, cand.ProfileContour2D);
    }

    private static ToolCandidateScoreDto Blocked(
        ToolCatalogEntryDto c, string kind, string code, string detail, string? colGrp, double? stopAng,
        double effLoad, double maxLoad, double shutDelta)
        => new(c.ToolId, c.Name, kind, c.Shape, ToolCandidateScoreDto.StatusBlocked, 0.0,
            code, detail, colGrp, stopAng, effLoad, maxLoad, c.WorkingHeightMm, shutDelta,
            false, null, 0.0, false, c.ProfileContour2D);

    private static int StatusRank(ToolCandidateScoreDto s) => s.Status switch
    {
        ToolCandidateScoreDto.StatusSafeSameSetup => 0,
        ToolCandidateScoreDto.StatusNeedsRiserOrNewSetup => 1,
        _ => 2,
    };
}
