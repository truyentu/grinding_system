using System.Diagnostics;
using Pressbrake.Contracts.Dto;
using Pressbrake.Domain;

namespace Pressbrake.Simulation.Geometry.Planning;

/// <summary>
/// Commercial backward-unbending CAM Bend Sequence Planner (<c>Branch-and-Bound / Weighted A*</c>,
/// <c>kb/04 §2.1</c> + <c>kb/05 §2.1</c>) coupling <see cref="SweptAngleCollisionEngine"/>,
/// <see cref="BackgaugeCpfPlanner"/>, <see cref="TolerancePruningEngine"/>,
/// <see cref="ToolSelectionScpSolver"/>, <see cref="ToolSegmentationDp"/>, and
/// <see cref="MultiStationZLayoutOptimizer"/>.
/// </summary>
public static partial class BendSequencePlanner
{
    public sealed record PlanRequest(
        string PartId,
        FoilHingeTreeDto FoilTree,
        MachineProfileState Profile,
        ToolingCatalog Catalog,
        double MaterialUtsMpa = 420.0,
        double SpringbackOverbendDeg = 3.0,
        IReadOnlyList<TolerancePruningEngine.CriticalToleranceSpec>? CriticalTolerances = null,
        TolerancePruningEngine.ProcessErrorSpec? ProcessErrors = null,
        BackgaugeCpfPlanner.BackgaugeConfig? BackgaugeConfig = null,
        int TimeBudgetMs = 1800,
        bool EnforceEnumCCenterAnchor = true);

    private sealed record UnbendChoice(
        FoilHingeJointDto Hinge,
        bool FlipPart,
        ToolSelectionScpSolver.ToolPairCandidate Pair,
        bool PunchFlipped,
        BackgaugeCpfPlanner.CpfPlanOutcome Cpf,
        double RemainingTolMarginMm,
        double FuzzyHandlingCost,
        double StepCost,
        string OperatorAction,
        CollisionDiagnosticDto Diagnostic);

    private sealed record SearchNode(
        int Mask,
        double GCost,
        IReadOnlyDictionary<string, double> TolBudget,
        string? LastBendId,
        bool? LastFlip,
        int? LastDirSign,
        string? LastPunchId,
        List<UnbendChoice> ChoicesRev);

    public static CamSequencePlanResultDto PlanOptimalSequence(PlanRequest req)
    {
        ArgumentNullException.ThrowIfNull(req);
        var sw = Stopwatch.StartNew();
        var tree = req.FoilTree;
        int n = tree.Hinges.Count;
        if (n == 0)
        {
            return new CamSequencePlanResultDto(
                true, req.PartId, true, true, "TRIVIAL_EMPTY", 0, 0, 0, 0, 0, 0, 0, true, 180, true,
                [], null, null, null, [], []);
        }

        var patterns = LocalCollisionPatternDetector.Analyze(tree);
        var preselect = ToolSelectionScpSolver.SolvePhase1PreselectionScp(
            tree, patterns, req.Catalog, req.MaterialUtsMpa, req.SpringbackOverbendDeg);
        if (!preselect.Ok)
        {
            return BuildInfeasibleResult(req.PartId, sw.Elapsed.TotalMilliseconds, 0, 0, 0, 0,
                patterns.AllPatterns, preselect.ErrorMessage ?? "NO_FEASIBLE_TOOLING", null,
                "Add compatible punch/die with matching Common Shut-Height & load rating.");
        }

        var hinges = tree.Hinges.ToArray();
        var collinearGroups = PartSHeuristicRules.AssignCollinearGroups(tree);
        var p19Channel = PartSHeuristicRules.DetectP19ChannelException(tree);
        var tols = req.CriticalTolerances ?? [];
        var initTolBudget = tols.ToDictionary(t => t.DimId, t => t.Tol1AccumulatedMm, StringComparer.Ordinal);
        var bgCfg = (req.BackgaugeConfig ?? new BackgaugeCpfPlanner.BackgaugeConfig()) with { BedLengthMm = req.Profile.BedLengthMm };

        int fullMask = n < 31 ? ((1 << n) - 1) : throw new InvalidOperationException("Max 30 bends supported in bitmask search.");
        var pq = new PriorityQueue<SearchNode, double>();
        var paretoByState = new Dictionary<(int Mask, string? PunchId, bool? Flip, int? Dir), List<(double G, double Tol)>>();
        pq.Enqueue(new SearchNode(fullMask, 0.0, initTolBudget, null, null, null, null, []), 0.0);

        List<UnbendChoice>? bestSolution = null;
        double bestG = double.PositiveInfinity;
        int nodesExpanded = 0, prunedTol = 0, prunedCol = 0, prunedBg = 0;
        string? bestFailReason = null;
        double? bestFailAngle = null;
        string? bestFailHint = null;
        int bestFailDepth = -1;

        var usedPunchIds = preselect.SelectedUniquePairs.Select(p => p.Punch.ToolId).ToHashSet(StringComparer.Ordinal);
        double centerZ = 0.5 * req.Profile.BedLengthMm;
        int budgetMs = Math.Clamp(req.TimeBudgetMs, 200, 10_000);

        while (pq.Count > 0 && sw.ElapsedMilliseconds < budgetMs)
        {
            if (bestSolution is not null && nodesExpanded >= 24 && sw.ElapsedMilliseconds >= Math.Min(550, budgetMs / 3)) break;
            var state = pq.Dequeue();
            if (state.GCost >= bestG - 1e-6) continue;
            double curMinTol = state.TolBudget.Count > 0 ? state.TolBudget.Values.Min() : 1.0;
            var stKey = (state.Mask, state.LastPunchId, state.LastFlip, state.LastDirSign);
            if (paretoByState.TryGetValue(stKey, out var frontier))
            {
                if (frontier.Any(p => p.G <= state.GCost - 0.05 && p.Tol >= curMinTol - 1e-6)) continue;
                if (frontier.Count < 6) frontier.Add((state.GCost, curMinTol));
            }
            else paretoByState[stKey] = [(state.GCost, curMinTol)];
            nodesExpanded++;

            if (state.Mask == 0)
            {
                bestG = state.GCost;
                bestSolution = [.. state.ChoicesRev];
                bestSolution.Reverse(); // reverse unbending -> forward bending order 1..N
                if (nodesExpanded >= 32 && sw.ElapsedMilliseconds > Math.Min(450, budgetMs / 3)) break;
                continue;
            }

            var remainingSet = new HashSet<string>(StringComparer.Ordinal);
            for (int i = 0; i < n; i++) if ((state.Mask & (1 << i)) != 0) remainingSet.Add(hinges[i].BendId);

            // Try each remaining bend as the "last bend" of state.Mask (all others in mask are already committed!)
            for (int i = 0; i < n; i++)
            {
                if (sw.ElapsedMilliseconds >= budgetMs || (bestSolution is not null && nodesExpanded >= 24 && sw.ElapsedMilliseconds >= Math.Min(550, budgetMs / 3))) break;
                if ((state.Mask & (1 << i)) == 0) continue;
                var h = hinges[i];
                int nextMask = state.Mask & ~(1 << i);
                var committed = BuildCommittedAngles(hinges, nextMask);

                var initPair = preselect.InitialPairByBendId[h.BendId];
                var pInfo = patterns.ByBendId.GetValueOrDefault(h.BendId);
                double stLen = ComputeCandidateStationLength(h, pInfo, tree.ThicknessMm);
                double hornClr = initPair.Punch.HasHornEndSegments && pInfo is { NeedsHorns: true } ? 25.0 : 0.0;

                // Evaluate both horizontal mirror orientations (*1 normal / *2 flipped)
                foreach (bool flip in new[] { false, true })
                {
                    // (1) HARD REJECT 1: Backgauge CPF planner (X1/X2, R, Z1/Z2 + X-Retract)
                    var cpf = BackgaugeCpfPlanner.PlanStep(tree, h.BendId, committed, centerZ, flip, bgCfg);
                    if (!cpf.Feasible || cpf.Pose is null)
                    {
                        prunedBg++;
                        RecordFailure(ref bestFailDepth, ref bestFailReason, ref bestFailAngle, ref bestFailHint,
                            state.ChoicesRev.Count, $"Backgauge CPF infeasible on {h.BendId}: {cpf.RejectReason}", null, "Flip part or use custom side-stop.");
                        continue;
                    }

                    // (2) HARD REJECT 2: De Vin backward worst-case tolerance pruning
                    var (tolOk, nextTolBudget, minTolMargin, sv, tolErr) = TolerancePruningEngine.PropagateBudgetBackward(
                        state.TolBudget, tols, cpf.GaugedFlangeLengthMm, req.ProcessErrors);
                    if (!tolOk)
                    {
                        prunedTol++;
                        RecordFailure(ref bestFailDepth, ref bestFailReason, ref bestFailAngle, ref bestFailHint,
                            state.ChoicesRev.Count, $"Tolerance pruned on {h.BendId}: {tolErr}", null, "Relax non-critical tolerance or change gauging edge.");
                        continue;
                    }

                    // (3) HARD REJECT 3 + Phase 2 C-Feature Refinement via SweptAngleCollisionEngine
                    var baseSt = new ToolStationSegmentDto("ST-TMP", 1, initPair.Punch.ToolId, initPair.Die.ToolId,
                        Math.Max(0.0, centerZ - 0.5 * stLen), stLen, false, hornClr, [stLen]);
                    var sweptReq = new SweptAngleCollisionEngine.SweptStepRequest(
                        n - state.ChoicesRev.Count, h.BendId, tree, committed, h.TargetDeflectionThetaDeg,
                        req.SpringbackOverbendDeg, req.Profile,
                        ToolingCatalog.ToPunchSnapshot(initPair.Punch), ToolingCatalog.ToDieSnapshot(initPair.Die),
                        baseSt, cpf.Pose.X1Mm, cpf.Pose.X2Mm, cpf.Pose.RMm, cpf.Pose.Z1Mm, cpf.Pose.Z2Mm,
                        FlipPart: flip, PunchCatalog: initPair.Punch, DieCatalog: initPair.Die,
                        BackgaugeRetractEnabled: cpf.Pose.RetractEnabled,
                        BackgaugeRetractDistanceMm: cpf.Pose.RetractDistanceMm);

                    var branchUsed = state.ChoicesRev.Count == 0
                        ? usedPunchIds
                        : usedPunchIds.Concat(state.ChoicesRev.Select(c => c.Pair.Punch.ToolId)).ToHashSet(StringComparer.Ordinal);
                    var initialDiag = SweptAngleCollisionEngine.EvaluateStep(sweptReq);
                    var refined = ToolSelectionScpSolver.RefineToolOnCollision(
                        sweptReq, initialDiag, initPair, preselect.AllCompatiblePairsInShutGroup, branchUsed);

                    if (!refined.Resolved || refined.RefinedPair is null)
                    {
                        prunedCol++;
                        var fd = refined.FinalDiagnostic;
                        RecordFailure(ref bestFailDepth, ref bestFailReason, ref bestFailAngle, ref bestFailHint,
                            state.ChoicesRev.Count, fd.DiagnosticMessage, fd.StopAngleThetaDeg, fd.SuggestionCode);
                        continue;
                    }

                    // (4) Multi-criteria cost Δg (7 PART-S rules + P18 Fuzzy + P19 channel + station/flip)
                    double halfExtent = refined.RefinedPair.Punch.CFeatures.Count > 0 ? -10.0 : refined.RefinedPair.Punch.BodyHalfWidthMm;
                    bool ftuWarn = PartSHeuristicRules.PredictsFtuCollision(halfExtent, 20.0, 25.0, h.IncludedAngleBetaDeg, 90.0, out _);
                    var hCost = PartSHeuristicRules.ComputeBackwardStepCost(
                        tree, h, remainingSet, flip, refined.RefinedPair.Punch.ToolId, refined.RefinedPair.Punch.Shape,
                        state.LastBendId, state.LastFlip, state.LastDirSign, state.LastPunchId,
                        cpf.OperatorSideMassRatio, sv, refined.ToolSwitchPenalty, collinearGroups, p19Channel, ftuWarn);

                    double newG = state.GCost + hCost.TotalDeltaG;
                    if (newG >= bestG - 1e-6) continue;

                    // (5) Weighted A* depth-biased priority f(i) = (0.60 * g + 0.40 * h) / (depth * (1 + 0.08 * depth)) (P21 Eq. 6-7)
                    int remainingCount = PopCount(nextMask);
                    double hEst = remainingCount * 2.4;
                    int depth = state.ChoicesRev.Count + 1;
                    double fPriority = (0.60 * newG + 0.40 * hEst) / (depth * (1.0 + 0.08 * depth));

                    var nextChoices = new List<UnbendChoice>(state.ChoicesRev)
                    {
                        new(h, flip, refined.RefinedPair, refined.PunchFlipped, cpf,
                            minTolMargin, hCost.FuzzyHandlingCost, hCost.TotalDeltaG, hCost.OperatorAction, refined.FinalDiagnostic)
                    };
                    pq.Enqueue(new SearchNode(nextMask, newG, nextTolBudget, h.BendId, flip, h.DirectionSign,
                        refined.RefinedPair.Punch.ToolId, nextChoices), fPriority);
                }
            }
        }

        if (bestSolution is null)
        {
            return BuildInfeasibleResult(req.PartId, sw.Elapsed.TotalMilliseconds, nodesExpanded, prunedTol, prunedCol, prunedBg,
                patterns.AllPatterns,
                bestFailReason ?? "NO_COLLISION_FREE_BEND_SEQUENCE_FOUND",
                bestFailAngle,
                bestFailHint ?? "Try taller Gooseneck punch, Horn segments, or relax tolerance.");
        }

        return FinalizeOptimalPlan(req, patterns, preselect, bestSolution, sw.Elapsed.TotalMilliseconds,
            nodesExpanded, prunedTol, prunedCol, prunedBg);
    }

    private static Dictionary<string, double> BuildCommittedAngles(FoilHingeJointDto[] hinges, int mask)
    {
        var dict = new Dictionary<string, double>(hinges.Length, StringComparer.Ordinal);
        for (int i = 0; i < hinges.Length; i++)
            if ((mask & (1 << i)) != 0)
                dict[hinges[i].BendId] = hinges[i].TargetDeflectionThetaDeg;
        return dict;
    }

    private static double ComputeCandidateStationLength(
        FoilHingeJointDto h, LocalCollisionPatternDetector.BendPatternInfo? pInfo, double tMm)
    {
        bool isInner = pInfo?.Patterns.Contains(LocalCollisionPatternDetector.PatternInner) == true;
        if (isInner)
            return Math.Max(20.0, Math.Floor(h.BendLengthMm / 5.0) * 5.0);
        if (pInfo?.EnclosingBoxWidthMm is double wBox && wBox > 20.0)
            return Math.Max(20.0, Math.Min(Math.Floor(wBox - 6.0), Math.Ceiling(h.BendLengthMm / 5.0) * 5.0));
        return Math.Max(25.0, Math.Ceiling((h.BendLengthMm + 20.0) / 10.0) * 10.0);
    }

    private static void RecordFailure(
        ref int bestDepth, ref string? reason, ref double? angle, ref string? hint,
        int depth, string msg, double? stopAngle, string suggestion)
    {
        if (depth >= bestDepth)
        {
            bestDepth = depth;
            reason = msg;
            angle = stopAngle;
            hint = suggestion;
        }
    }

    private static int PopCount(int mask) => System.Numerics.BitOperations.PopCount((uint)mask);
}
