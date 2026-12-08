using System.Diagnostics;
using Pressbrake.Contracts.Dto;
using Pressbrake.Domain;

namespace Pressbrake.Simulation.Geometry.Planning;

public static partial class BendSequencePlanner
{
    public sealed record ManualStepSpec(
        string BendId,
        int StationNumber,
        bool FlipPart);

    /// <summary>
    /// Evaluate a user-edited manual sequence (<c>Manual Override</c>: <c>Swap Step</c>, <c>Horizontal Mirror *1/*2</c>,
    /// station/tool reassignment) with instant swept-angle 3D collision, <c>CPF</c> backgauge + <c>X-Retract</c>,
    /// load <c>kN/m</c>, and <c>Common Shut-Height</c> verification.
    /// </summary>
    public static CamSequencePlanResultDto EvaluateManualPlan(
        PlanRequest req,
        IReadOnlyList<ManualStepSpec> manualSteps,
        IReadOnlyList<PlannedStationDto> stations)
    {
        var sw = Stopwatch.StartNew();
        var tree = req.FoilTree;
        var patterns = LocalCollisionPatternDetector.Analyze(tree);
        var bgCfg = (req.BackgaugeConfig ?? new BackgaugeCpfPlanner.BackgaugeConfig()) with { BedLengthMm = req.Profile.BedLengthMm };
        var byStNum = stations.ToDictionary(s => s.StationNumber);
        var committed = new Dictionary<string, double>(StringComparer.Ordinal);
        var steps = new List<PlannedBendStepDto>(manualSteps.Count);

        bool shutValid = stations.Count == 0 || stations.All(s => Math.Abs(s.ShutHeightMm - stations[0].ShutHeightMm) <= 0.15);
        double refShut = stations.Count > 0 ? stations[0].ShutHeightMm : 180.0;
        double dWalk = 0.0;
        int? prevStNum = null;
        string? prevBendId = null;
        bool? prevFlip = null;
        int? prevDir = null;

        string? failReason = shutValid ? null : "MISMATCHED_COMMON_SHUT_HEIGHT";
        double? failAngle = null;
        string? failHint = shutValid ? null : "Match punch+die shut-height across all stations or split into 2 setups.";

        for (int idx = 0; idx < manualSteps.Count; idx++)
        {
            var ms = manualSteps[idx];
            var h = tree.Hinges.FirstOrDefault(x => string.Equals(x.BendId, ms.BendId, StringComparison.Ordinal))
                ?? tree.Hinges[Math.Clamp(idx, 0, tree.Hinges.Count - 1)];
            var st = byStNum.TryGetValue(ms.StationNumber, out var foundSt) ? foundSt : stations[0];
            var pCat = req.Catalog.FindById(st.PunchId) ?? req.Catalog.ListPunches().First();
            var dCat = req.Catalog.FindById(st.DieId) ?? req.Catalog.ListDies().First();

            if (prevStNum.HasValue && byStNum.TryGetValue(prevStNum.Value, out var prevSt))
                dWalk += Math.Abs(st.ZCenterMm - prevSt.ZCenterMm);

            var cpf = BackgaugeCpfPlanner.PlanStep(tree, h.BendId, committed, st.ZCenterMm, ms.FlipPart, bgCfg);
            var pose = ToolingPhysicsRules.ApplyTipFlipToPose(
                cpf.Pose ?? new BackgaugeCpfPoseDto(40, 40, 2, st.ZStartMm + 15, st.ZStartMm + st.LengthMm - 15, false, 0, "LAY_ON_FACE", "CPF-MAN", 0.5, 0.5),
                pCat, st.FlippedOrientation);

            var diag = SweptAngleCollisionEngine.EvaluateStep(new SweptAngleCollisionEngine.SweptStepRequest(
                idx + 1, h.BendId, tree, committed, h.TargetDeflectionThetaDeg, req.SpringbackOverbendDeg,
                req.Profile, ToolingCatalog.ToPunchSnapshot(pCat), ToolingCatalog.ToDieSnapshot(dCat),
                st.ToLegacySegmentDto(), pose.X1Mm, pose.X2Mm, pose.RMm, pose.Z1Mm, pose.Z2Mm,
                FlipPart: ms.FlipPart, PunchCatalog: pCat, DieCatalog: dCat,
                BackgaugeRetractEnabled: pose.RetractEnabled, BackgaugeRetractDistanceMm: pose.RetractDistanceMm));

            double loadKnPerM = MultiStationZLayoutOptimizer.EstimateLoadKnPerM(
                req.MaterialUtsMpa, tree.ThicknessMm, dCat.DieOpeningVMm ?? 16.0, h.BendLengthMm, out double forceKn);
            string opAct = prevDir.HasValue && prevDir.Value != h.DirectionSign ? "FLIP_PART"
                : (prevFlip.HasValue && prevFlip.Value != ms.FlipPart ? "ROTATE_Z_180"
                : (prevStNum.HasValue && prevStNum.Value != st.StationNumber ? "MOVE_STATION" : "NONE"));

            if (diag.HasCollision && failReason is null)
            {
                failReason = diag.DiagnosticMessage;
                failAngle = diag.StopAngleThetaDeg;
                failHint = diag.SuggestionCode;
            }

            steps.Add(new PlannedBendStepDto(
                idx + 1, h.BendOrder, h.BendId, st.StationNumber, pCat.ToolId, dCat.ToolId,
                ms.FlipPart, ms.FlipPart ? "*2" : "*1", opAct,
                h.IncludedAngleBetaDeg, h.TargetDeflectionThetaDeg, h.BendLengthMm, forceKn, loadKnPerM,
                pose, 0.5, 0.25, cpf.OperatorSideMassRatio, 1.0, diag));

            committed[h.BendId] = h.TargetDeflectionThetaDeg;
            prevStNum = st.StationNumber;
            prevBendId = h.BendId;
            prevFlip = ms.FlipPart;
            prevDir = h.DirectionSign;
        }

        bool allClear = shutValid && steps.All(s => !s.Diagnostic.HasCollision);
        return new CamSequencePlanResultDto(
            true, req.PartId, allClear, allClear, "MANUAL_OVERRIDE", Math.Round(sw.Elapsed.TotalMilliseconds, 2),
            manualSteps.Count, 0, steps.Count(s => s.Diagnostic.HasCollision), 0,
            Math.Round(steps.Sum(s => s.StepCost), 3), Math.Round(dWalk, 2),
            shutValid, Math.Round(refShut, 2), true, patterns.AllPatterns,
            allClear ? null : failReason, allClear ? null : failAngle, allClear ? null : failHint,
            stations, steps);
    }

    private static CamSequencePlanResultDto FinalizeOptimalPlan(
        PlanRequest req,
        LocalCollisionPatternDetector.PartPatternSummary patterns,
        ToolSelectionScpSolver.PreselectionPlan preselect,
        List<UnbendChoice> forwardChoices,
        double elapsedMs,
        int nodesExpanded,
        int prunedTol,
        int prunedCol,
        int prunedBg)
    {
        var tree = req.FoilTree;
        // Phase 3 (P24_Nguyen2005): Euclidean Similarity Merge to unify redundant tool stations when feasible
        forwardChoices = TryPhase3EuclideanStationMerge(req, patterns, forwardChoices);
        // Group bends into minimal physical stations (same PunchId + DieId + PunchFlipped + compatible length/box window)
        var stationGroups = new List<(string Key, List<UnbendChoice> Members, double? BoxWidthMm)>();
        foreach (var ch in forwardChoices)
        {
            var pInfo = patterns.ByBendId.GetValueOrDefault(ch.Hinge.BendId);
            bool isInner = pInfo?.Patterns.Contains(LocalCollisionPatternDetector.PatternInner) == true;
            double? boxW = isInner ? Math.Round(ch.Hinge.BendLengthMm + 6.0, 1) : pInfo?.EnclosingBoxWidthMm;
            string boxKey = isInner ? $"INNER:{Math.Round(ch.Hinge.BendLengthMm, 0)}" : (boxW.HasValue ? $"BOX:{Math.Round(boxW.Value, 0)}" : "OPEN");
            string key = $"{ch.Pair.Punch.ToolId}|{ch.Pair.Die.ToolId}|{(ch.PunchFlipped ? 1 : 0)}|{boxKey}";
            var grp = stationGroups.FirstOrDefault(g => g.Key == key);
            if (grp.Key is null) stationGroups.Add((key, [ch], boxW));
            else grp.Members.Add(ch);
        }

        // Synthesize physical segments (ToolSegmentationDp + Left/Right Horns) & station inputs for Verlinden Z-layout
        var stMeta = new List<(int Id, ToolSelectionScpSolver.ToolPairCandidate Pair, bool Flipped, double? BoxW, ToolSegmentationDp.SegmentationResult Seg, double EffLenMm, double MaxForceKn, double ReqLoadKnPerM, double LeftClr, double RightClr)>();
        var stIdByBend = new Dictionary<string, int>(StringComparer.Ordinal);

        for (int sIdx = 0; sIdx < stationGroups.Count; sIdx++)
        {
            int stNum = sIdx + 1;
            var members = stationGroups[sIdx].Members;
            var rep = members[0];
            double? boxW = stationGroups[sIdx].BoxWidthMm;
            double maxBendLen = members.Max(m => m.Hinge.BendLengthMm);
            bool wantHorns = rep.Pair.Punch.HasHornEndSegments && (boxW.HasValue || patterns.IsFourWallBox
                || members.Any(m => patterns.ByBendId.GetValueOrDefault(m.Hinge.BendId)?.NeedsHorns == true));

            var seg = ToolSegmentationDp.SynthesizeStationSegments(
                maxBendLen, boxW, tree.ThicknessMm, rep.Pair.Punch.SegmentStockMm,
                preferHorns: wantHorns, hornLengthMm: (int)Math.Round(Math.Max(40.0, rep.Pair.Punch.HornLengthMm)),
                sideClearanceMm: 3.0, stationZStartMm: 0.0, flippedOrientation: rep.PunchFlipped);
            double stLen = seg.Ok && seg.TotalLengthMm > 0 ? seg.TotalLengthMm : Math.Ceiling(maxBendLen / 10.0) * 10.0;

            double maxF = 0.0, maxQ = 0.0;
            foreach (var m in members)
            {
                double q = MultiStationZLayoutOptimizer.EstimateLoadKnPerM(
                    req.MaterialUtsMpa, tree.ThicknessMm, rep.Pair.Die.DieOpeningVMm ?? 16.0, m.Hinge.BendLengthMm, out double fKn);
                if (fKn > maxF) maxF = fKn;
                if (q > maxQ) maxQ = q;
                stIdByBend[m.Hinge.BendId] = stNum;
            }
            double lrClr = Math.Round(Math.Clamp(0.25 * maxBendLen, 25.0, 120.0), 1);
            stMeta.Add((stNum, rep.Pair, rep.PunchFlipped, boxW, seg, stLen, maxF, maxQ, lrClr, lrClr));
        }

        // Optimize multi-station Z coordinates (Verlinden EnumC / INS)
        var zInputs = stMeta.Select(s => new MultiStationZLayoutOptimizer.StationInput(
            s.Id, s.EffLenMm, s.LeftClr, s.RightClr,
            s.Pair.Punch.WorkingHeightMm, s.Pair.Die.WorkingHeightMm,
            s.MaxForceKn, Math.Min(s.Pair.Punch.MaxLoadKnPerM, s.Pair.Die.MaxLoadKnPerM), s.ReqLoadKnPerM)).ToArray();
        int[] visitSeq = forwardChoices.Select(c => stIdByBend[c.Hinge.BendId]).ToArray();
        var zPlan = MultiStationZLayoutOptimizer.Optimize(zInputs, visitSeq, req.Profile.BedLengthMm, req.EnforceEnumCCenterAnchor, centerOnBed: true);

        // Materialize final PlannedStationDto[] shifted to exact optimized ZStartMm
        var plannedStations = new List<PlannedStationDto>(stMeta.Count);
        foreach (int orderedStId in zPlan.Ok ? zPlan.StationOrder : stMeta.Select(x => x.Id))
        {
            var s = stMeta.Single(x => x.Id == orderedStId);
            double zStart = zPlan.ZStartByStationId.TryGetValue(s.Id, out double zs) ? zs : Math.Max(0.0, 0.5 * (req.Profile.BedLengthMm - s.EffLenMm));
            double zCenter = zPlan.ZCenterByStationId.TryGetValue(s.Id, out double zc) ? zc : zStart + 0.5 * s.EffLenMm;
            double curZ = zStart;
            ToolSegmentPieceDto[] shiftedPieces = s.Seg.Pieces.Count > 0
                ? s.Seg.Pieces.Select(p => { var np = p with { ZStartMm = Math.Round(curZ, 2) }; curZ += p.LengthMm; return np; }).ToArray()
                : [new ToolSegmentPieceDto("STD", s.EffLenMm, Math.Round(zStart, 2), s.Flipped)];
            double hornClr = (s.Seg.HasLeftHorn || s.Seg.HasRightHorn) ? 25.0 : 0.0;
            plannedStations.Add(new PlannedStationDto(
                $"ST-{s.Id}", s.Id, s.Pair.Punch.ToolId, s.Pair.Die.ToolId, s.Pair.Punch.Name, s.Pair.Die.Name,
                s.Pair.Punch.Shape, Math.Round(zStart, 2), Math.Round(zCenter, 2), s.EffLenMm,
                s.LeftClr, s.RightClr, s.Flipped, hornClr,
                s.Pair.Punch.WorkingHeightMm, s.Pair.Die.WorkingHeightMm,
                Math.Round(s.Pair.Punch.WorkingHeightMm + s.Pair.Die.WorkingHeightMm, 2),
                s.ReqLoadKnPerM, Math.Min(s.Pair.Punch.MaxLoadKnPerM, s.Pair.Die.MaxLoadKnPerM),
                s.Seg.HasLeftHorn, s.Seg.HasRightHorn, s.Pair.Punch.CFeatures, shiftedPieces));
        }

        // Final end-to-end forward verification pass at exact Z-layout coordinates!
        var stByNum = plannedStations.ToDictionary(s => s.StationNumber);
        var bgCfg = (req.BackgaugeConfig ?? new BackgaugeCpfPlanner.BackgaugeConfig()) with { BedLengthMm = req.Profile.BedLengthMm };
        var committed = new Dictionary<string, double>(StringComparer.Ordinal);
        var finalSteps = new List<PlannedBendStepDto>(forwardChoices.Count);

        for (int idx = 0; idx < forwardChoices.Count; idx++)
        {
            var ch = forwardChoices[idx];
            var st = stByNum[stIdByBend[ch.Hinge.BendId]];
            var cpfFinal = BackgaugeCpfPlanner.PlanStep(tree, ch.Hinge.BendId, committed, st.ZCenterMm, ch.FlipPart, bgCfg);
            var pose = ToolingPhysicsRules.ApplyTipFlipToPose(cpfFinal.Pose ?? ch.Cpf.Pose!, ch.Pair.Punch, st.FlippedOrientation);
            var diagFinal = SweptAngleCollisionEngine.EvaluateStep(new SweptAngleCollisionEngine.SweptStepRequest(
                idx + 1, ch.Hinge.BendId, tree, committed, ch.Hinge.TargetDeflectionThetaDeg, req.SpringbackOverbendDeg,
                req.Profile, ToolingCatalog.ToPunchSnapshot(ch.Pair.Punch), ToolingCatalog.ToDieSnapshot(ch.Pair.Die),
                st.ToLegacySegmentDto(), pose.X1Mm, pose.X2Mm, pose.RMm, pose.Z1Mm, pose.Z2Mm,
                FlipPart: ch.FlipPart, PunchCatalog: ch.Pair.Punch, DieCatalog: ch.Pair.Die,
                BackgaugeRetractEnabled: pose.RetractEnabled, BackgaugeRetractDistanceMm: pose.RetractDistanceMm));

            double loadKnPerM = MultiStationZLayoutOptimizer.EstimateLoadKnPerM(
                req.MaterialUtsMpa, tree.ThicknessMm, ch.Pair.Die.DieOpeningVMm ?? 16.0, ch.Hinge.BendLengthMm, out double forceKn);
            finalSteps.Add(new PlannedBendStepDto(
                idx + 1, ch.Hinge.BendOrder, ch.Hinge.BendId, st.StationNumber, ch.Pair.Punch.ToolId, ch.Pair.Die.ToolId,
                ch.FlipPart, ch.FlipPart ? "*2" : "*1", idx == 0 ? "NONE" : ch.OperatorAction,
                ch.Hinge.IncludedAngleBetaDeg, ch.Hinge.TargetDeflectionThetaDeg, ch.Hinge.BendLengthMm,
                forceKn, loadKnPerM, pose, Math.Round(ch.RemainingTolMarginMm, 4),
                ch.FuzzyHandlingCost, Math.Round(cpfFinal.OperatorSideMassRatio, 3), ch.StepCost, diagFinal));
            committed[ch.Hinge.BendId] = ch.Hinge.TargetDeflectionThetaDeg;
        }

        bool allClear = zPlan.Ok && zPlan.CommonShutHeightValid && finalSteps.All(s => !s.Diagnostic.HasCollision);
        var firstErr = finalSteps.FirstOrDefault(s => s.Diagnostic.HasCollision)?.Diagnostic;
        return new CamSequencePlanResultDto(
            true, req.PartId, allClear, allClear, "BRANCH_AND_BOUND_WEIGHTED_ASTAR",
            Math.Round(elapsedMs, 2), nodesExpanded, prunedTol, prunedCol, prunedBg,
            Math.Round(finalSteps.Sum(s => s.StepCost), 3), zPlan.TotalOperatorWalkMm,
            zPlan.CommonShutHeightValid, zPlan.CommonShutHeightMm, zPlan.EccentricLoadBalanced,
            patterns.AllPatterns,
            allClear ? null : (zPlan.ErrorMessage ?? firstErr?.DiagnosticMessage),
            allClear ? null : firstErr?.StopAngleThetaDeg,
            allClear ? null : (zPlan.ErrorCode ?? firstErr?.SuggestionCode),
            plannedStations, finalSteps);
    }

    private static List<UnbendChoice> TryPhase3EuclideanStationMerge(
        PlanRequest req, LocalCollisionPatternDetector.PartPatternSummary patterns, List<UnbendChoice> choices)
    {
        var distinct = choices.Select(c => (c.Pair, c.PunchFlipped)).DistinctBy(x => (x.Pair.Punch.ToolId, x.Pair.Die.ToolId, x.PunchFlipped)).ToArray();
        if (distinct.Length <= 1) return choices;
        var ranked = distinct
            .OrderByDescending(d => d.Pair.Punch.CFeatures.Count)
            .ThenBy(d => distinct.Average(o => ToolSelectionScpSolver.PunchEuclideanDistance(d.Pair.Punch, o.Pair.Punch)));
        double centerZ = 0.5 * req.Profile.BedLengthMm;
        foreach (var (candPair, candFlip) in ranked)
        {
            if (choices.Any(c => candPair.Punch.TipAngleDeg >= Math.Max(15.0, c.Hinge.IncludedAngleBetaDeg - req.SpringbackOverbendDeg))) continue;
            bool okAll = true;
            var merged = new List<UnbendChoice>(choices.Count);
            var committed = new Dictionary<string, double>(StringComparer.Ordinal);
            for (int i = 0; i < choices.Count; i++)
            {
                var c = choices[i];
                double q = MultiStationZLayoutOptimizer.EstimateLoadKnPerM(req.MaterialUtsMpa, req.FoilTree.ThicknessMm, candPair.Die.DieOpeningVMm ?? 16.0, c.Hinge.BendLengthMm, out _);
                if (q > candPair.Punch.MaxLoadKnPerM || q > candPair.Die.MaxLoadKnPerM) { okAll = false; break; }
                double stLen = ComputeCandidateStationLength(c.Hinge, patterns.ByBendId.GetValueOrDefault(c.Hinge.BendId), req.FoilTree.ThicknessMm);
                var st = new ToolStationSegmentDto("ST-M", 1, candPair.Punch.ToolId, candPair.Die.ToolId, Math.Max(0.0, centerZ - 0.5 * stLen), stLen, candFlip, candPair.Punch.HasHornEndSegments ? 25.0 : 0.0, [stLen]);
                var pose = c.Cpf.Pose!;
                var diag = SweptAngleCollisionEngine.EvaluateStep(new(i + 1, c.Hinge.BendId, req.FoilTree, committed, c.Hinge.TargetDeflectionThetaDeg, req.SpringbackOverbendDeg, req.Profile,
                    ToolingCatalog.ToPunchSnapshot(candPair.Punch), ToolingCatalog.ToDieSnapshot(candPair.Die), st, pose.X1Mm, pose.X2Mm, pose.RMm, pose.Z1Mm, pose.Z2Mm,
                    FlipPart: c.FlipPart, PunchCatalog: candPair.Punch, DieCatalog: candPair.Die, BackgaugeRetractEnabled: pose.RetractEnabled, BackgaugeRetractDistanceMm: pose.RetractDistanceMm));
                if (diag.HasCollision) { okAll = false; break; }
                merged.Add(c with { Pair = candPair, PunchFlipped = candFlip, Diagnostic = diag });
                committed[c.Hinge.BendId] = c.Hinge.TargetDeflectionThetaDeg;
            }
            if (okAll) return merged;
        }
        return choices;
    }

    private static CamSequencePlanResultDto BuildInfeasibleResult(
        string partId, double elapsedMs, int nodes, int pTol, int pCol, int pBg,
        IReadOnlyList<string> patterns, string reason, double? angleDeg, string hint) => new(
            true, partId, false, false, "BRANCH_AND_BOUND_WEIGHTED_ASTAR", Math.Round(elapsedMs, 2),
            nodes, pTol, pCol, pBg, 0.0, 0.0, true, 180.0, true, patterns, reason, angleDeg, hint, [], []);
}
