using Pressbrake.Contracts.Dto;
using Pressbrake.Domain;

namespace Pressbrake.Simulation.Geometry.Planning;

/// <summary>
/// Two-Phase Tool Selection (<c>P23_Duflou2005CIRP</c> + <c>P24_Nguyen2005</c>, <c>kb/05 §2.1</c>):
/// Phase 1 Preselection (hard technological constraints × soft preference → <c>SCP</c> with <c>Common Shut-Height</c>),
/// Phase 2 <c>C-Feature</c> Collision Refinement (tool flip / gooseneck swap), and
/// Phase 3 Euclidean Similarity Merge.
/// </summary>
public static class ToolSelectionScpSolver
{
    public sealed record ToolPairCandidate(
        ToolCatalogEntryDto Punch,
        ToolCatalogEntryDto Die,
        double ShutHeightMm,
        double CombinedPreference);

    public sealed record PreselectionPlan(
        bool Ok,
        double CommonShutHeightMm,
        IReadOnlyDictionary<string, ToolPairCandidate> InitialPairByBendId,
        IReadOnlyList<ToolPairCandidate> SelectedUniquePairs,
        IReadOnlyList<ToolPairCandidate> AllCompatiblePairsInShutGroup,
        string? ErrorMessage = null);

    public sealed record RefinementOutcome(
        bool Resolved,
        ToolPairCandidate? RefinedPair,
        bool PunchFlipped,
        double ToolSwitchPenalty,
        CollisionDiagnosticDto FinalDiagnostic);

    public static PreselectionPlan SolvePhase1PreselectionScp(
        FoilHingeTreeDto tree,
        LocalCollisionPatternDetector.PartPatternSummary patterns,
        ToolingCatalog catalog,
        double materialUtsMpa = 420.0,
        double springbackMarginDeg = 3.0)
    {
        var punches = catalog.ListPunches();
        var dies = catalog.ListDies();
        if (punches.Count == 0 || dies.Count == 0)
            return new(false, 0, new Dictionary<string, ToolPairCandidate>(), [], [], "EMPTY_TOOL_CATALOG");

        // Build all (Punch, Die) candidate pairs grouped by identical Common Shut-Height (rounded to 0.5 mm)
        var allPairs = new List<ToolPairCandidate>();
        foreach (var p in punches)
        {
            foreach (var d in dies)
            {
                double shut = Math.Round(p.WorkingHeightMm + d.WorkingHeightMm, 1);
                allPairs.Add(new(p, d, shut, 0.55 * p.ShopPreferenceScore + 0.45 * d.ShopPreferenceScore));
            }
        }

        // Try each Common Shut-Height group; prefer fewest stations, then highest shop preference (PART-S Rule 6)
        PreselectionPlan? bestPlan = null;
        double bestObj = double.PositiveInfinity;
        bool partNeedsTallGoose = patterns.AllPatterns.Contains(LocalCollisionPatternDetector.PatternU)
            || patterns.AllPatterns.Contains(LocalCollisionPatternDetector.PatternOmega);

        foreach (var grp in allPairs.GroupBy(x => x.ShutHeightMm))
        {
            var groupPairs = grp.ToArray();
            var feasibleMatrix = new Dictionary<string, List<int>>(StringComparer.Ordinal);
            bool allBendsCovered = true;

            foreach (var h in tree.Hinges)
            {
                var pInfo = patterns.ByBendId.TryGetValue(h.BendId, out var pi) ? pi : null;
                var okIdx = new List<int>();
                for (int j = 0; j < groupPairs.Length; j++)
                {
                    if (IsTechnologicallyFeasible(h, tree.ThicknessMm, materialUtsMpa, springbackMarginDeg, groupPairs[j], pInfo, strictV: true))
                        okIdx.Add(j);
                }
                if (okIdx.Count == 0)
                {
                    // Relax V/t 6..12 window if catalog lacks exact die opening, still enforcing load & tip angle!
                    for (int j = 0; j < groupPairs.Length; j++)
                        if (IsTechnologicallyFeasible(h, tree.ThicknessMm, materialUtsMpa, springbackMarginDeg, groupPairs[j], pInfo, strictV: false))
                            okIdx.Add(j);
                }
                if (okIdx.Count == 0) { allBendsCovered = false; break; }
                feasibleMatrix[h.BendId] = okIdx;
            }
            if (!allBendsCovered) continue;

            var coverIndices = SolveSetCover(tree.Hinges, feasibleMatrix, groupPairs, patterns);
            if (coverIndices.Count == 0) continue;

            var assign = new Dictionary<string, ToolPairCandidate>(StringComparer.Ordinal);
            foreach (var h in tree.Hinges)
            {
                int chosenIdx = coverIndices
                    .Where(j => feasibleMatrix[h.BendId].Contains(j))
                    .OrderByDescending(j => ScorePairForBend(groupPairs[j], h, patterns.ByBendId.GetValueOrDefault(h.BendId)))
                    .First();
                assign[h.BendId] = groupPairs[chosenIdx];
            }

            var uniq = assign.Values.DistinctBy(p => (p.Punch.ToolId, p.Die.ToolId)).ToArray();
            double avgPref = uniq.Average(u => u.CombinedPreference);
            // Slightly favor tall H170 gooseneck shut-group when U/Omega pattern exists for deep clearance
            double tallBonus = partNeedsTallGoose && grp.Key >= 220.0 ? -15.0 : 0.0;
            double obj = uniq.Length * 1000.0 - avgPref * 100.0 + tallBonus;
            if (obj < bestObj)
            {
                bestObj = obj;
                bestPlan = new(true, grp.Key, assign, uniq, groupPairs);
            }
        }

        return bestPlan ?? new(false, 0, new Dictionary<string, ToolPairCandidate>(), [], [],
            "NO_COMMON_SHUT_HEIGHT_TOOL_COVER_FOUND");
    }

    /// <summary>
    /// Phase 2 (<c>P23 Fig. 5 / P24 p.5-7</c>): On collision, query <c>C-Feature</c> &amp; try flipping
    /// or swapping to a compatible punch within the SAME <c>Common Shut-Height</c>, verifying with
    /// <see cref="SweptAngleCollisionEngine"/>.
    /// </summary>
    public static RefinementOutcome RefineToolOnCollision(
        SweptAngleCollisionEngine.SweptStepRequest baseReq,
        CollisionDiagnosticDto initialHit,
        ToolPairCandidate currentPair,
        IReadOnlyList<ToolPairCandidate> sameShutGroup,
        HashSet<string> alreadyUsedPunchIds)
    {
        if (!initialHit.HasCollision)
            return new(true, currentPair, baseReq.Station.FlippedOrientation, 0.0, initialHit);
        if (initialHit.CollidingGroup is "BACKGAUGE" or "FRAME" or "SELF" or "RAM" or "TABLE")
            return new(false, null, baseReq.Station.FlippedOrientation, double.PositiveInfinity, initialHit);

        // Order candidate tools: (1) flipping current punch, (2) C-Feature matching punches already in setup,
        // (3) C-Feature matching punches from catalog (same Common Shut-Height!), (4) other gooseneck/acute punches
        var ordered = new List<(ToolPairCandidate Pair, bool Flip, double Pen)>();
        if (currentPair.Punch.CFeatures.Count > 0 && initialHit.CollidingGroup != "DIE")
            ordered.Add((currentPair, !baseReq.Station.FlippedOrientation, 0.35));

        double halfHitRad = Math.Clamp(initialHit.StopAngleThetaDeg, 0.0, 179.0) * 0.5 * (Math.PI / 180.0);
        double dieApexHit = initialHit.StopAngleThetaDeg <= 0.5 ? 0.5 * baseReq.FoilTree.ThicknessMm : -Math.Max(0.0, baseReq.PenetrationDepthMm) * Math.Sin(halfHitRad);
        double pTipRef = dieApexHit + baseReq.FoilTree.ThicknessMm / Math.Max(0.25, Math.Cos(halfHitRad));
        var rankedPunches = sameShutGroup
            .Where(c => initialHit.CollidingGroup == "DIE" ? c.Punch.ToolId == currentPair.Punch.ToolId : c.Die.ToolId == currentPair.Die.ToolId)
            .Where(c => c.Punch.TipAngleDeg < (180.0 - baseReq.TargetThetaDeg) - 1.0)
            .OrderByDescending(c => alreadyUsedPunchIds.Contains(c.Punch.ToolId) ? 1 : 0)
            .ThenByDescending(c => MatchesCFeature(c.Punch, false, initialHit, pTipRef) || MatchesCFeature(c.Punch, true, initialHit, pTipRef) ? 1 : 0)
            .ThenByDescending(c => c.Punch.CFeatures.Count > 0 && c.Punch.BodyHalfWidthMm <= 16.0 ? 1 : 0)
            .ThenByDescending(c => c.CombinedPreference)
            .DistinctBy(c => (c.Punch.Shape, c.Punch.HasHornEndSegments, c.Punch.CFeatures.Count, c.Die.Shape))
            .Take(4);

        foreach (var cand in rankedPunches)
        {
            foreach (bool flip in cand.Punch.CFeatures.Count > 0 ? new[] { false, true } : new[] { false })
            {
                if (cand.Punch.ToolId == currentPair.Punch.ToolId && cand.Die.ToolId == currentPair.Die.ToolId && flip == baseReq.Station.FlippedOrientation)
                    continue;
                double pen = alreadyUsedPunchIds.Contains(cand.Punch.ToolId) ? 0.5 : (3.0 - cand.CombinedPreference);
                ordered.Add((cand, flip, pen));
            }
        }

        CollisionDiagnosticDto bestFail = initialHit;
        foreach (var (pair, flip, pen) in ordered)
        {
            var pSnap = ToolingCatalog.ToPunchSnapshot(pair.Punch);
            var dSnap = ToolingCatalog.ToDieSnapshot(pair.Die);
            double tipShift = ToolingPhysicsRules.ComputeTipFlipDeltaXMm(pair.Punch.Extended?.TipOffsetXMm ?? 0.0, flip);
            var st = baseReq.Station with
            {
                PunchId = pair.Punch.ToolId, DieId = pair.Die.ToolId, FlippedOrientation = flip,
                HornClearanceMm = pair.Punch.HasHornEndSegments ? Math.Max(15.0, baseReq.Station.HornClearanceMm) : 0.0,
            };
            var probe = SweptAngleCollisionEngine.EvaluateStep(baseReq with
            {
                Punch = pSnap, Die = dSnap, Station = st, PunchCatalog = pair.Punch, DieCatalog = pair.Die,
                BackgaugeX1Mm = Math.Max(5.0, baseReq.BackgaugeX1Mm + tipShift), BackgaugeX2Mm = Math.Max(5.0, baseReq.BackgaugeX2Mm + tipShift),
            });
            if (!probe.HasCollision)
                return new(true, pair, flip, pen, probe);
            if (probe.StopAngleThetaDeg > bestFail.StopAngleThetaDeg)
                bestFail = probe;
        }

        return new(false, null, baseReq.Station.FlippedOrientation, double.PositiveInfinity, bestFail);
    }

    /// <summary>Phase 3 Euclidean similarity distance between two punches (<c>P24 p.5</c>).</summary>
    public static double PunchEuclideanDistance(ToolCatalogEntryDto a, ToolCatalogEntryDto b)
    {
        double dh = (a.WorkingHeightMm - b.WorkingHeightMm) / 100.0;
        double da = (a.TipAngleDeg - b.TipAngleDeg) / 90.0;
        double aDepth = a.CFeatures.Count > 0 ? Math.Abs(a.CFeatures[0].CDepthMm) : 0.0;
        double bDepth = b.CFeatures.Count > 0 ? Math.Abs(b.CFeatures[0].CDepthMm) : 0.0;
        double aHigh = a.CFeatures.Count > 0 ? a.CFeatures[0].CHighMm : 0.0;
        double bHigh = b.CFeatures.Count > 0 ? b.CFeatures[0].CHighMm : 0.0;
        return Math.Sqrt(dh * dh + da * da + Math.Pow((aDepth - bDepth) / 30.0, 2) + Math.Pow((aHigh - bHigh) / 100.0, 2));
    }

    private static bool MatchesCFeature(ToolCatalogEntryDto punch, bool flip, CollisionDiagnosticDto hit, double pTipY)
    {
        if (punch.CFeatures.Count == 0 || hit.InterferenceMinMm is null || hit.InterferenceMaxMm is null) return false;
        double relMinY = hit.InterferenceMinMm.Y - pTipY;
        double relMaxY = hit.InterferenceMaxMm.Y - pTipY;
        return punch.CFeatures.Any(cf => ToolingDxfCFeatureExtractor.QueryCFeatureClears(
            cf, flip, hit.InterferenceMinMm.X, hit.InterferenceMaxMm.X, relMinY, relMaxY, 2.5));
    }

    private static bool IsTechnologicallyFeasible(
        FoilHingeJointDto h, double tMm, double utsMpa, double sbDeg,
        ToolPairCandidate pair, LocalCollisionPatternDetector.BendPatternInfo? pInfo, bool strictV)
    {
        double betaLoad = Math.Max(15.0, h.IncludedAngleBetaDeg - sbDeg);
        if (strictV && (pair.Punch.Extended?.ToolCategory is "OFFSET_Z" or "SPRING_HEMMING" || pair.Die.Extended?.ToolCategory is "OFFSET_Z" or "SPRING_HEMMING")) return false;
        if (pair.Punch.TipAngleDeg >= betaLoad) return false;
        if (pair.Die.TipAngleDeg > betaLoad + 3.0) return false;
        double v = pair.Die.DieOpeningVMm ?? 16.0;
        if (strictV && (v < 5.5 * tMm || v > 12.5 * tMm)) return false;
        double qKnPerM = MultiStationZLayoutOptimizer.EstimateLoadKnPerM(utsMpa, tMm, v, h.BendLengthMm, out _);
        if (qKnPerM > pair.Punch.MaxLoadKnPerM || qKnPerM > pair.Die.MaxLoadKnPerM) return false;
        if (pInfo is { NeedsHorns: true } && strictV && !pair.Punch.HasHornEndSegments) return false;
        return true;
    }

    private static double ScorePairForBend(ToolPairCandidate pair, FoilHingeJointDto h, LocalCollisionPatternDetector.BendPatternInfo? pInfo)
    {
        double score = pair.CombinedPreference * 10.0;
        // PART-S Rule 6: prefer straight punch unless U/Omega pattern indicates gooseneck
        if (pInfo is { NeedsGooseneck: true })
            score += pair.Punch.CFeatures.Count > 0 ? 4.0 : -2.0;
        else
            score += pair.Punch.Shape == "STRAIGHT" ? 2.5 : -0.8;
        if (pInfo is { NeedsHorns: true } && pair.Punch.HasHornEndSegments) score += 3.0;
        if (pInfo is { NeedsNarrowDie: true } && pair.Die.Shape == "NARROW_DIE") score += 2.0;
        return score;
    }

    private static List<int> SolveSetCover(
        IReadOnlyList<FoilHingeJointDto> hinges,
        Dictionary<string, List<int>> feasibleByBend,
        ToolPairCandidate[] groupPairs,
        LocalCollisionPatternDetector.PartPatternSummary patterns)
    {
        var uncovered = new HashSet<string>(hinges.Select(h => h.BendId), StringComparer.Ordinal);
        var chosen = new List<int>();
        while (uncovered.Count > 0)
        {
            int bestJ = -1;
            double bestScore = double.NegativeInfinity;
            for (int j = 0; j < groupPairs.Length; j++)
            {
                int cov = 0;
                double bendBonus = 0.0;
                foreach (var h in hinges)
                {
                    if (!uncovered.Contains(h.BendId) || !feasibleByBend[h.BendId].Contains(j)) continue;
                    cov++;
                    bendBonus += ScorePairForBend(groupPairs[j], h, patterns.ByBendId.GetValueOrDefault(h.BendId));
                }
                if (cov == 0) continue;
                double sc = cov * 100.0 + bendBonus / cov;
                if (sc > bestScore) { bestScore = sc; bestJ = j; }
            }
            if (bestJ < 0) break;
            chosen.Add(bestJ);
            foreach (var bid in uncovered.ToArray())
                if (feasibleByBend[bid].Contains(bestJ)) uncovered.Remove(bid);
        }
        return chosen;
    }
}
