using Pressbrake.Contracts.Dto;

namespace Pressbrake.Calculation;

/// <summary>
/// Pure .NET 10 Owner IP 4-Quadrant DFM Manufacturability Assessment (<c>P37_BenDFM2025</c>)
/// and Manufacturing Effort / Cycle Time Estimator (<c>P38_Ballegeer2026</c>, <c>kb/07 §1.2 &amp; §3</c>).
/// </summary>
public static class DfmAndEffortEstimator
{
    public sealed record DfmEffortInput(
        double ThicknessMm,
        double FlatLengthMm,
        double FlatWidthMm,
        bool Has2DSelfOverlap,
        bool IsClosedTube,
        bool AllStepsCollisionFree,
        IReadOnlyList<AirBendingPhysicsResultDto> StepPhysics,
        IReadOnlyList<double> FlangeLengthsMm,
        IReadOnlyList<bool> StepFlips,
        IReadOnlyList<int> StepStations,
        double TotalOperatorWalkMm = 0.0,
        int HoleCount = 0,
        int HemCount = 0,
        int BumpTotalHits = 0,
        bool AllBendsParallel = true);

    public static DfmAndEffortResultDto Evaluate(DfmEffortInput input)
    {
        ArgumentNullException.ThrowIfNull(input);
        var diag = new List<string>(10);

        // Q1 — Configuration-Independent Geometric Feasibility (P37_BenDFM2025 Fig. 1)
        bool geoOk = !input.Has2DSelfOverlap && !input.IsClosedTube;
        if (input.Has2DSelfOverlap) diag.Add("Q1_FAIL: 2D flat-pattern self-overlap detected [P37]");
        if (input.IsClosedTube) diag.Add("Q1_FAIL: Closed tube cannot unfold without seam cut [P37]");

        for (int i = 0; i < input.StepPhysics.Count; i++)
        {
            var sp = input.StepPhysics[i];
            if (i < input.FlangeLengthsMm.Count && input.FlangeLengthsMm[i] > 0.0)
            {
                double minFlange = 0.70 * sp.DieOpeningVMm;
                if (input.FlangeLengthsMm[i] < minFlange)
                {
                    geoOk = false;
                    diag.Add($"Q1_WARN_SHORT_FLANGE: Step {sp.StepNumber} leg {input.FlangeLengthsMm[i]:F1} mm < 0.7·V ({minFlange:F1} mm)");
                }
            }
            if (sp.ElasticOnlyUnload)
                diag.Add($"Q1_WARN_ELASTIC_UNLOAD: Step {sp.StepNumber} springs back to flat (>= 180°)");
        }

        // Q2 — Configuration-Dependent Feasibility (collisions, die bottoming, tonnage overload)
        bool anyBottom = input.StepPhysics.Any(s => s.DieBottomingInterlock);
        bool anyPunch = input.StepPhysics.Any(s => s.PunchAngleCollision);
        bool anyOverload = input.StepPhysics.Any(s => s.TonnageOverloadLock);
        bool cfgOk = input.AllStepsCollisionFree && !anyBottom && !anyPunch && !anyOverload;

        if (!input.AllStepsCollisionFree) diag.Add("Q2_FAIL: Tool/machine collision in bend sequence");
        if (anyBottom) diag.Add("Q2_FAIL: DIE_BOTTOMING_INTERLOCK active (α_d >= β_load)");
        if (anyPunch) diag.Add("Q2_FAIL: PUNCH_ANGLE_COLLISION active (α_p >= β_load)");
        if (anyOverload) diag.Add("Q2_FAIL: TONNAGE_OVERLOAD_LOCK active (F_peak > limit)");

        // Q3 — Geometric Complexity (blank area cm^2, bends, holes, non-parallel axes)
        double areaCm2 = Math.Max(0.0, (input.FlatLengthMm * input.FlatWidthMm) / 100.0);
        int bendCount = input.StepPhysics.Count;
        double geoComplexity = Math.Round(
            bendCount * 4.5 + Math.Sqrt(areaCm2) * 0.45 + input.HoleCount * 0.8
            + (input.AllBendsParallel ? 0.0 : 12.0) + input.HemCount * 6.0 + input.BumpTotalHits * 1.2, 2);

        // Q4a — Configurational Complexity (predicted flips & station changes per P37/P38)
        int flips = 0;
        for (int i = 0; i < input.StepFlips.Count; i++)
        {
            if (i == 0) { if (input.StepFlips[0]) flips++; }
            else if (input.StepFlips[i] != input.StepFlips[i - 1]) flips++;
        }
        int stationChanges = 0;
        for (int i = 1; i < input.StepStations.Count; i++)
            if (input.StepStations[i] != input.StepStations[i - 1]) stationChanges++;

        // Q4b — Manufacturing Effort / Cycle Time Estimation (P38_Ballegeer2026 hybrid feature model)
        // Base handling + per-hit 6-phase stroke + part weight/area factor + flips + operator walk + special ops
        double areaHandlingFactor = 1.0 + Math.Min(1.5, areaCm2 / 4000.0);
        double strokeTimeSec = 0.0;
        foreach (var sp in input.StepPhysics)
        {
            // Fast approach (~0.9s) + mute/pinch (~0.5s) + bend/dwell (~1.2s + 0.5s) + decomp/return (~1.0s)
            double hitSec = 3.6 + 0.025 * Math.Max(0.0, sp.PunchDepthMm) + (sp.Regime == AirBendingPhysicsSolver.RegimeLargeRadius4Pt ? 0.8 : 0.0);
            strokeTimeSec += hitSec;
        }
        double flipTimeSec = flips * (4.2 * areaHandlingFactor);
        double walkTimeSec = (input.TotalOperatorWalkMm / 450.0) + stationChanges * 1.8;
        double specialSec = input.HemCount * 5.5 + input.BumpTotalHits * 2.1;
        double baseLoadUnloadSec = 5.0 * areaHandlingFactor;
        double totalTimeSec = Math.Round(baseLoadUnloadSec + strokeTimeSec + flipTimeSec + walkTimeSec + specialSec, 1);

        // Composite DFM score 0..100
        int score = 100;
        if (!geoOk) score -= 45;
        if (!cfgOk) score -= 35;
        score -= Math.Min(15, flips * 3 + stationChanges * 2);
        score -= Math.Min(10, input.StepPhysics.Count(s => s.SafetyWarnings.Any(w => w.StartsWith("VT_", StringComparison.Ordinal))) * 4);
        score = Math.Clamp(score, 0, 100);

        string quadrant = (geoOk, cfgOk) switch
        {
            (true, true) => $"Q1✓ Q2✓ FEASIBLE (Score {score}/100 · {totalTimeSec:F1}s)",
            (true, false) => $"Q1✓ Q2✗ CONFIG_BLOCKED (Score {score}/100)",
            (false, true) => $"Q1✗ Q2✓ GEO_BLOCKED (Score {score}/100)",
            _ => $"Q1✗ Q2✗ INFEASIBLE (Score {score}/100)",
        };

        return new DfmAndEffortResultDto(
            geoOk, cfgOk, Math.Round(areaCm2, 1), geoComplexity, flips, stationChanges,
            totalTimeSec, score, quadrant, diag);
    }
}
