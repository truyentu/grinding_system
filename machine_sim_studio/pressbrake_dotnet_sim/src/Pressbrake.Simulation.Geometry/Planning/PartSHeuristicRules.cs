using System.Numerics;
using Pressbrake.Contracts.Dto;

namespace Pressbrake.Simulation.Geometry.Planning;

/// <summary>
/// Implements all 7 <c>PART-S</c> shop-floor heuristics (<c>P17_DeVin1994 p.7</c>),
/// <c>P18_Ong1997</c> Fuzzy Handling Cost <c>HC(B) = [S] · W[R]</c> &amp; <c>apc_m = SV * M</c>,
/// <c>P19_WangBourne1997</c> <c>(-,+,+)/(+,-,-) → (2,1,3)</c> channel exception, and
/// <c>P17</c> analytical <c>FTU-rule</c> early collision check (<c>kb/04 §3</c>).
/// </summary>
public static class PartSHeuristicRules
{
    private static readonly double[] OngRuleWeights = [1.0, 0.8, 0.6, 0.4, 0.2];

    public sealed record P19ChannelPattern(string FirstBendId, string MiddleBendId, string ThirdBendId);

    public sealed record StepHeuristicCost(
        double TotalDeltaG,
        double FuzzyHandlingCost,
        double AccuracyPreferenceApcM,
        string OperatorAction);

    /// <summary>
    /// Analytical <c>P17_DeVin1994 p.7-8 FTU-rule</c> (<c>T03-2</c>):
    /// returns <c>true</c> if punch interference is predicted when <c>punchHalfExtent &gt; D_b*sin(β/2) + L_s*sin(β_adj)*cos(β/2)</c>.
    /// For gooseneck punches, pass negative recessed relief <c>W_R &lt; 0</c> as <paramref name="punchHalfExtentOrWrMm"/>.
    /// </summary>
    public static bool PredictsFtuCollision(
        double punchHalfExtentOrWrMm,
        double dBMm,
        double lSMm,
        double includedBetaDeg,
        double adjacentBetaDeg,
        out double thresholdRhsMm)
    {
        double halfBeta = includedBetaDeg * 0.5 * (Math.PI / 180.0);
        double adjRad = adjacentBetaDeg * (Math.PI / 180.0);
        thresholdRhsMm = dBMm * Math.Sin(halfBeta) + lSMm * Math.Sin(adjRad) * Math.Cos(halfBeta);
        return punchHalfExtentOrWrMm > thresholdRhsMm;
    }

    /// <summary>
    /// Detect <c>P19_WangBourne1997 p.9-10 Fig. 8</c> 3-bend parallel channel pattern <c>(-,+,+)</c> or <c>(+,-,-)</c>
    /// where optimal forward order is <c>(2, 1, 3)</c> instead of outside-first <c>(3, 2, 1)</c>.
    /// </summary>
    public static P19ChannelPattern? DetectP19ChannelException(FoilHingeTreeDto tree)
    {
        if (!tree.AllBendsParallel || tree.Hinges.Count < 3) return null;
        var ordered = tree.Hinges.OrderBy(h => h.BendOrder).ToArray();
        for (int i = 0; i + 2 < ordered.Length; i++)
        {
            var h1 = ordered[i];
            var h2 = ordered[i + 1];
            var h3 = ordered[i + 2];
            int s1 = h1.DirectionSign >= 0 ? 1 : -1;
            int s2 = h2.DirectionSign >= 0 ? 1 : -1;
            int s3 = h3.DirectionSign >= 0 ? 1 : -1;
            // Match (-,+,+) or (+,-,-) (or symmetric (+,+,-) / (-,-,+))
            if ((s1 == -1 && s2 == 1 && s3 == 1) || (s1 == 1 && s2 == -1 && s3 == -1))
                return new P19ChannelPattern(h1.BendId, h2.BendId, h3.BendId);
        }
        return null;
    }

    /// <summary>
    /// Group collinear bends (same line in flat frame &amp; same direction sign) for PART-S Rule 1.
    /// </summary>
    public static Dictionary<string, int> AssignCollinearGroups(FoilHingeTreeDto tree)
    {
        var groupByBend = new Dictionary<string, int>(StringComparer.Ordinal);
        int nextGrp = 1;
        for (int i = 0; i < tree.Hinges.Count; i++)
        {
            var a = tree.Hinges[i];
            if (groupByBend.ContainsKey(a.BendId)) continue;
            int g = nextGrp++;
            groupByBend[a.BendId] = g;
            var axA = SafeUnit2D(a.HingeAxisFlat);
            var origA = new Vector2((float)a.HingeOriginFlat.X, (float)a.HingeOriginFlat.Y);
            for (int j = i + 1; j < tree.Hinges.Count; j++)
            {
                var b = tree.Hinges[j];
                if (groupByBend.ContainsKey(b.BendId) || a.DirectionSign != b.DirectionSign) continue;
                var axB = SafeUnit2D(b.HingeAxisFlat);
                if (MathF.Abs(Vector2.Dot(axA, axB)) < 0.998f) continue;
                var diff = new Vector2((float)b.HingeOriginFlat.X, (float)b.HingeOriginFlat.Y) - origA;
                float perpDist = MathF.Abs(diff.X * (-axA.Y) + diff.Y * axA.X);
                if (perpDist <= 1.5f)
                    groupByBend[b.BendId] = g;
            }
        }
        return groupByBend;
    }

    /// <summary>
    /// Compute incremental backward-search step cost <c>Δg</c> combining all 7 PART-S rules,
    /// <c>P18_Ong1997</c> Fuzzy Handling Cost <c>HC(B)</c> &amp; <c>apc_m</c>, <c>P19</c> channel exception,
    /// station switches, and operator handling (<c>FLIP_PART</c> / <c>ROTATE_Z_180</c> / <c>MOVE_STATION</c>).
    /// Note: in backward unbending search, choosing <paramref name="candidate"/> NOW means it is bent LATER in forward order!
    /// </summary>
    public static StepHeuristicCost ComputeBackwardStepCost(
        FoilHingeTreeDto tree,
        FoilHingeJointDto candidate,
        HashSet<string> remainingBentSet,
        bool candidateFlip,
        string punchId,
        string punchShape,
        string? prevUnbentBendId,
        bool? prevUnbentFlip,
        int? prevUnbentDirSign,
        string? prevPunchId,
        double operatorSideMassRatio,
        double slackValueSv,
        double toolSwitchPenalty,
        IReadOnlyDictionary<string, int> collinearGroups,
        P19ChannelPattern? p19Channel,
        bool ftuWarned)
    {
        double ongM = BackgaugeCpfPlanner.ComputeOngOperatorMassMembership(operatorSideMassRatio);
        double apcM = Math.Round(slackValueSv * ongM, 4);

        // Determine operator transition action between adjacent steps (Rule 2 + P37 Δθ > 90° flip check)
        bool stationChanged = prevPunchId is not null && !string.Equals(prevPunchId, punchId, StringComparison.Ordinal);
        bool dirFlipped = prevUnbentDirSign.HasValue && prevUnbentDirSign.Value != candidate.DirectionSign;
        bool horizRotated = prevUnbentFlip.HasValue && prevUnbentFlip.Value != candidateFlip;
        string opAction = dirFlipped ? "FLIP_PART" : (horizRotated ? "ROTATE_Z_180" : (stationChanged ? "MOVE_STATION" : "NONE"));

        // 5 Ong 1997 Fuzzy Satisfaction Scores S ∈ [0, 1] (higher = better; cost uses 1 - S):
        // R1 (1.0): Parallel / non-flip continuity
        double sParallel = dirFlipped ? 0.25 : 1.0;
        // R2 (0.8): Shape-determining / main long bends unbent early (bent late in forward sequence) — PART-S Rule 4
        double maxLen = tree.Hinges.Count > 0 ? tree.Hinges.Max(h => h.BendLengthMm) : 100.0;
        bool isLeaf = !tree.Hinges.Any(h => h.ParentFlangeId == candidate.ChildFlangeId);
        double sShapeDet = Math.Clamp(0.5 * (candidate.BendLengthMm / Math.Max(1.0, maxLen)) + (isLeaf ? 0.15 : 0.50), 0.0, 1.0);
        // R3 (0.6): Single-face / operator-side stability (P18 33% operator-side rule) — PART-S Rule 3
        double sSingleFace = ongM;
        // R4 (0.4): Combined rotation penalty — PART-S Rule 2
        double sNoRot = (dirFlipped ? 0.2 : 1.0) * (horizRotated ? 0.45 : 1.0);
        // R5 (0.2): Compound / Collinear continuity — PART-S Rule 1
        bool keepsCollinear = prevUnbentBendId is not null
            && collinearGroups.TryGetValue(prevUnbentBendId, out int gPrev)
            && collinearGroups.TryGetValue(candidate.BendId, out int gCur)
            && gPrev == gCur;
        bool splitsCollinear = prevUnbentBendId is not null
            && collinearGroups.TryGetValue(prevUnbentBendId, out int gPrev2)
            && remainingBentSet.Any(b => b != candidate.BendId && collinearGroups.GetValueOrDefault(b) == gPrev2)
            && !keepsCollinear;
        double sCompound = splitsCollinear ? 0.0 : (keepsCollinear ? 1.0 : 0.7);

        double[] sVec = [sParallel, sShapeDet, sSingleFace, sNoRot, sCompound];
        double hcScore = 0.0, wSum = 0.0;
        for (int i = 0; i < 5; i++) { hcScore += sVec[i] * OngRuleWeights[i]; wSum += OngRuleWeights[i]; }
        double fuzzyHandlingCost = Math.Round(1.0 - (hcScore / wSum), 4); // [0..1], lower is better

        // Base multi-criteria cost Δg
        double cost = 1.0 + fuzzyHandlingCost * 3.0 + (1.0 - apcM) * 2.5 + toolSwitchPenalty;
        if (dirFlipped) cost += 3.2;
        if (horizRotated) cost += 1.6;
        if (stationChanged) cost += 2.2;
        if (splitsCollinear) cost += 4.5; // PART-S Rule 1 strong penalty

        // PART-S Rule 3 hard penalty when < 33% on operator side (M == 0 -> dangerous back-heavy sheet!)
        if (ongM <= 0.001) cost += 6.0;

        // PART-S Rule 6: prefer straight punch over special gooseneck/acute when straight works
        if (!string.Equals(punchShape, "STRAIGHT", StringComparison.OrdinalIgnoreCase))
            cost += 0.45;

        // PART-S Rule 7: FTU analytical risk surcharge (ordering tie-breaker)
        if (ftuWarned) cost += 0.35;

        // PART-S Rule 5 + P19_WangBourne1997 (-,+,+) / (+,-,-) exception -> forward (2, 1, 3)
        // Backward unbending order for forward (2, 1, 3) is: unbend 3 FIRST, then 1, then 2 LAST!
        if (p19Channel is not null)
        {
            bool has1 = remainingBentSet.Contains(p19Channel.FirstBendId);
            bool has2 = remainingBentSet.Contains(p19Channel.MiddleBendId);
            bool has3 = remainingBentSet.Contains(p19Channel.ThirdBendId);
            if (has2 && (has1 || has3) && candidate.BendId == p19Channel.MiddleBendId)
                cost += 25.0; // violates (* b2 * b1 *) or (* b2 * b3 *)
            else if (has1 && has3 && candidate.BendId == p19Channel.FirstBendId)
                cost += 12.0; // prefer unbending b3 before b1 so forward order is (2, 1, 3)
        }
        else if (isLeaf)
        {
            // PART-S Rule 5 (general outside-first): leaf/outer flanges bent earlier -> unbent LATER in backward search
            cost += 0.35;
        }

        return new StepHeuristicCost(Math.Max(0.1, Math.Round(cost, 4)), fuzzyHandlingCost, apcM, opAction);
    }

    private static Vector2 SafeUnit2D(Vec3Dto v)
    {
        var d = new Vector2((float)v.X, (float)v.Y);
        return d.LengthSquared() > 1e-8f ? Vector2.Normalize(d) : Vector2.UnitY;
    }
}
