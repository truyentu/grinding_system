namespace Pressbrake.Simulation.Geometry.Planning;

/// <summary>
/// Backward worst-case tolerance conversion &amp; branch pruning (<c>P17_DeVin1994 p.6</c>, <c>kb/04 §3 &amp; T04-1..T04-3</c>)
/// plus <c>P18_Ong1997</c> tolerance slack value <c>SV</c>.
/// </summary>
public static class TolerancePruningEngine
{
    public sealed record ProcessErrorSpec(
        double DeltaLMm = 0.20,
        double DeltaPMm = 0.10,
        double DeltaAlphaDeg = 0.50);

    public sealed record CriticalToleranceSpec(
        string DimId,
        double Tol3GaugedMm,
        double Tol1AccumulatedMm,
        bool IsHardPrune = true);

    public sealed record ToleranceStepCheck(
        bool Feasible,
        double Tol3MinRequiredMm,
        double Tol1LossMm,
        double Tol1RemainingPrevMm,
        string? PruneReason = null);

    /// <summary>
    /// Exact <c>P17_DeVin1994 p.6</c> worst-case backward tolerance equations:
    /// <list type="bullet">
    /// <item><c>tol3_min = 0.5 * ΔL + ΔP</c> (prune immediately if <c>tol3 &lt; tol3_min</c>)</item>
    /// <item><c>tol1_prev = tol1 - (0.5 * ΔL + ΔP + 0.5 * Δα_rad * L3)</c> (prune if <c>&lt;= 0</c>)</item>
    /// </list>
    /// </summary>
    public static ToleranceStepCheck EvaluateBackwardStep(
        double tol3Mm,
        double tol1Mm,
        double gaugedFlangeL3Mm,
        ProcessErrorSpec? errors = null)
    {
        var e = errors ?? new ProcessErrorSpec();
        double tol3Min = 0.5 * e.DeltaLMm + e.DeltaPMm;
        double deltaAlphaRad = e.DeltaAlphaDeg * (Math.PI / 180.0);
        double tol1Loss = tol3Min + 0.5 * deltaAlphaRad * Math.Max(0.0, gaugedFlangeL3Mm);
        double tol1Prev = tol1Mm - tol1Loss;

        if (tol3Mm < tol3Min - 1e-9)
            return new(false, tol3Min, tol1Loss, tol1Prev, $"TOL3_VIOLATION ({tol3Mm:F4} < {tol3Min:F4} mm)");
        if (tol1Prev <= 1e-9)
            return new(false, tol3Min, tol1Loss, tol1Prev, $"TOL1_EXHAUSTED ({tol1Prev:F4} <= 0 mm)");
        return new(true, tol3Min, tol1Loss, tol1Prev);
    }

    /// <summary>
    /// Propagate a dictionary of remaining critical tolerances backward across one unbend step.
    /// Returns <c>(Ok, NextBudget, MinMargin, SlackValueSV, PruneReason)</c>.
    /// </summary>
    public static (bool Ok, IReadOnlyDictionary<string, double> NextBudget, double MinMarginMm, double SlackValueSv, string? PruneReason)
        PropagateBudgetBackward(
            IReadOnlyDictionary<string, double> currentBudget,
            IReadOnlyList<CriticalToleranceSpec> specs,
            double gaugedFlangeL3Mm,
            ProcessErrorSpec? errors = null)
    {
        if (specs.Count == 0)
            return (true, currentBudget, 1.0, 1.0, null);

        var next = new Dictionary<string, double>(currentBudget, StringComparer.Ordinal);
        var slacks = new List<double>(specs.Count);
        double minMargin = double.PositiveInfinity;

        foreach (var sp in specs)
        {
            double curTol1 = currentBudget.TryGetValue(sp.DimId, out double rem) ? rem : sp.Tol1AccumulatedMm;
            var chk = EvaluateBackwardStep(sp.Tol3GaugedMm, curTol1, gaugedFlangeL3Mm, errors);
            if (!chk.Feasible && sp.IsHardPrune)
                return (false, next, chk.Tol1RemainingPrevMm, 0.0, $"{sp.DimId}: {chk.PruneReason}");
            double margin = Math.Max(0.0, chk.Tol1RemainingPrevMm);
            next[sp.DimId] = margin;
            slacks.Add(margin);
            if (margin < minMargin) minMargin = margin;
        }

        double sv = ComputeOngSlackValueSv(slacks);
        return (true, next, double.IsFinite(minMargin) ? Math.Round(minMargin, 4) : 1.0, sv, null);
    }

    /// <summary>
    /// <c>P18_Ong1997 p.5</c> Slack Value: <c>SV = avg(all slacks) * avg(2 smallest slacks)</c>, normalized to <c>[0, 1]</c>.
    /// </summary>
    public static double ComputeOngSlackValueSv(IReadOnlyList<double> slacks)
    {
        if (slacks.Count == 0) return 1.0;
        var sorted = slacks.Select(s => Math.Max(0.0, s)).OrderBy(s => s).ToArray();
        double avgAll = sorted.Average();
        double avgTwoSmallest = sorted.Length >= 2 ? 0.5 * (sorted[0] + sorted[1]) : sorted[0];
        return Math.Round(Math.Clamp(avgAll * avgTwoSmallest, 0.0, 1.0), 4);
    }
}
