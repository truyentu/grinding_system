using Pressbrake.Contracts.Dto;

namespace Pressbrake.Simulation.Geometry.Planning;

/// <summary>
/// Bounded Knapsack Dynamic Programming tool segmentation &amp; Left/Right Horn synthesis
/// (<c>P22_AlvaGupta2001</c>, <c>P20_Gupta1998</c>, <c>kb/05 §2.2</c>, Oracles <c>T05-2</c> &amp; <c>T05-3</c>).
/// Minimizes piece count (fewest joints) within <c>[L_min, L_max]</c>, tie-breaking by maximum coverage <c>&lt;= L_max</c>.
/// </summary>
public static class ToolSegmentationDp
{
    public sealed record SegmentationResult(
        bool Ok,
        int TotalLengthMm,
        int SegmentCount,
        bool HasLeftHorn,
        bool HasRightHorn,
        IReadOnlyList<ToolSegmentPieceDto> Pieces,
        string? ErrorMessage = null);

    /// <summary>
    /// Exact integer-mm Bounded Knapsack DP returning minimum-count segments summing in <c>[lMinMm, lMaxMm]</c>.
    /// </summary>
    public static int[]? SolveMinimumCountBounded(
        int lMinMm,
        int lMaxMm,
        IReadOnlyDictionary<int, int> stockByLengthMm)
    {
        if (lMinMm < 0 || lMaxMm < lMinMm || stockByLengthMm is null) return null;
        if (lMaxMm == 0) return [];

        const int Inf = 1_000_000;
        var dpCount = new int[lMaxMm + 1];
        var dpPrevSum = new int[lMaxMm + 1];
        var dpUsedLen = new int[lMaxMm + 1];
        Array.Fill(dpCount, Inf);
        Array.Fill(dpPrevSum, -1);
        dpCount[0] = 0;

        // Deterministic descending order so reconstruction prefers clean large-to-small combinations
        foreach (var (segLen, qty) in stockByLengthMm.OrderByDescending(kv => kv.Key))
        {
            if (segLen <= 0 || qty <= 0) continue;
            int boundedQty = Math.Min(qty, lMaxMm / segLen + 1);
            for (int q = 0; q < boundedQty; q++)
            {
                for (int s = lMaxMm; s >= segLen; s--)
                {
                    int cand = dpCount[s - segLen] + 1;
                    if (cand < dpCount[s])
                    {
                        dpCount[s] = cand;
                        dpPrevSum[s] = s - segLen;
                        dpUsedLen[s] = segLen;
                    }
                }
            }
        }

        int bestSum = -1;
        int bestCount = Inf;
        // Minimize piece count; tie-break by largest total sum <= lMaxMm (kb/05 §2.2 & verify_formulas.py)
        for (int s = lMinMm; s <= lMaxMm; s++)
        {
            if (dpCount[s] >= Inf) continue;
            if (dpCount[s] < bestCount || (dpCount[s] == bestCount && s > bestSum))
            {
                bestCount = dpCount[s];
                bestSum = s;
            }
        }
        if (bestSum < 0) return null;

        var chosen = new List<int>(bestCount);
        for (int cur = bestSum; cur > 0; cur = dpPrevSum[cur])
            chosen.Add(dpUsedLen[cur]);
        chosen.Sort((a, b) => b.CompareTo(a));
        return [.. chosen];
    }

    /// <summary>
    /// Synthesize segmented station layout with optional <c>LeftHorn</c> / <c>RightHorn</c> placed at outer ends
    /// for 4-wall enclosed boxes (<c>W_box - 2 * c_side</c>, <c>kb/05 §2.2</c>).
    /// </summary>
    public static SegmentationResult SynthesizeStationSegments(
        double bendLengthMm,
        double? boxInnerWidthMm,
        double sheetThicknessMm,
        IReadOnlyDictionary<int, int> stockByLengthMm,
        bool preferHorns,
        int hornLengthMm = 100,
        double sideClearanceMm = 3.0,
        double stationZStartMm = 0.0,
        bool flippedOrientation = false)
    {
        int lMin = (int)Math.Ceiling(Math.Max(10.0, bendLengthMm - 2.0 * Math.Max(0.5, sheetThicknessMm)));
        int lMax = boxInnerWidthMm.HasValue
            ? (int)Math.Floor(boxInnerWidthMm.Value - 2.0 * Math.Max(0.5, sideClearanceMm))
            : (int)Math.Ceiling(bendLengthMm + 50.0);

        if (boxInnerWidthMm.HasValue)
        {
            // Modular EU/Wila segments step in 5 mm increments; snap lMin down to the nearest 5 mm grid <= lMax
            int grid5Max = Math.Max(10, (lMax / 5) * 5);
            if (lMin > grid5Max) lMin = grid5Max;
        }
        if (lMin > lMax)
            return new(false, 0, 0, false, false, [], $"Box clearance conflict: L_min={lMin} mm > L_max={lMax} mm.");

        // Place Left + Right Horn at both outer ends when box-enclosed and horn length fits inside L_max
        bool useBothHorns = preferHorns && hornLengthMm > 0 && lMax >= 2 * hornLengthMm;
        if (useBothHorns)
        {
            int midMin = Math.Max(0, lMin - 2 * hornLengthMm);
            int midMax = lMax - 2 * hornLengthMm;
            var midSegs = SolveMinimumCountBounded(midMin, midMax, stockByLengthMm);
            if (midSegs is not null)
                return PackPieces(stationZStartMm, flippedOrientation, hornLengthMm, hornLengthMm, midSegs);
        }

        // Compact dual-horn pair (BOTH LeftHorn + RightHorn!) for narrow 4-wall boxes where 2*hornLen > L_max (e.g. W_box 60..199 mm)
        if (preferHorns && hornLengthMm > 0 && lMax >= 50)
        {
            SegmentationResult? bestDual = null;
            foreach (int compactEar in new[] { 50, 40, 30, 25 })
            {
                if (compactEar > hornLengthMm || 2 * compactEar > lMax) continue;
                int midMin = Math.Max(0, lMin - 2 * compactEar);
                int midMax = lMax - 2 * compactEar;
                var midSegs = SolveMinimumCountBounded(midMin, midMax, stockByLengthMm);
                if (midSegs is null) continue;
                var cand = PackPieces(stationZStartMm, flippedOrientation, compactEar, compactEar, midSegs);
                if (bestDual is null || cand.SegmentCount < bestDual.SegmentCount
                    || (cand.SegmentCount == bestDual.SegmentCount && cand.TotalLengthMm > bestDual.TotalLengthMm))
                    bestDual = cand;
            }
            if (bestDual is not null) return bestDual;

            if (lMax >= hornLengthMm)
            {
                var midSegs = SolveMinimumCountBounded(Math.Max(0, lMin - hornLengthMm), lMax - hornLengthMm, stockByLengthMm);
                if (midSegs is not null)
                    return PackPieces(stationZStartMm, flippedOrientation, hornLengthMm, 0, midSegs);
            }
        }

        var plain = SolveMinimumCountBounded(lMin, lMax, stockByLengthMm);
        if (plain is not null)
            return PackPieces(stationZStartMm, flippedOrientation, 0, 0, plain);

        // Unlimited-inventory fallback (using standard EU module breakdown) if shop stock exhausted
        var fallbackStock = new Dictionary<int, int>(stockByLengthMm);
        foreach (int stdLen in new[] { 415, 200, 100, 50, 40, 20, 15, 10 })
            fallbackStock[stdLen] = Math.Max(fallbackStock.GetValueOrDefault(stdLen), 8);
        var fallback = SolveMinimumCountBounded(lMin, lMax, fallbackStock);
        if (fallback is not null)
            return PackPieces(stationZStartMm, flippedOrientation, 0, 0, fallback);

        return new(false, 0, 0, false, false, [], $"No segment combination in [{lMin}, {lMax}] mm.");
    }

    /// <summary>Direct oracle entry point for box width <c>[lMinMm, lMaxMm]</c> with optional Left/Right horns.</summary>
    public static SegmentationResult SynthesizeBoxWindow(
        int lMinMm,
        int lMaxMm,
        IReadOnlyDictionary<int, int> stockByLengthMm,
        bool useHorns,
        int hornLengthMm = 100,
        double stationZStartMm = 0.0)
    {
        if (useHorns)
        {
            int midMin = Math.Max(0, lMinMm - 2 * hornLengthMm);
            int midMax = lMaxMm - 2 * hornLengthMm;
            var mid = SolveMinimumCountBounded(midMin, midMax, stockByLengthMm);
            return mid is null
                ? new(false, 0, 0, false, false, [], $"No horn combination in [{lMinMm}, {lMaxMm}] mm.")
                : PackPieces(stationZStartMm, false, hornLengthMm, hornLengthMm, mid);
        }
        var std = SolveMinimumCountBounded(lMinMm, lMaxMm, stockByLengthMm);
        return std is null
            ? new(false, 0, 0, false, false, [], $"No segment combination in [{lMinMm}, {lMaxMm}] mm.")
            : PackPieces(stationZStartMm, false, 0, 0, std);
    }

    private static SegmentationResult PackPieces(
        double zStart, bool flipped, int leftHornMm, int rightHornMm, int[] middleSegs)
    {
        var pieces = new List<ToolSegmentPieceDto>(middleSegs.Length + 2);
        double curZ = zStart;
        int total = 0;
        if (leftHornMm > 0)
        {
            pieces.Add(new("LEFT_HORN", leftHornMm, Math.Round(curZ, 2), flipped));
            curZ += leftHornMm; total += leftHornMm;
        }
        foreach (int s in middleSegs)
        {
            pieces.Add(new("STD", s, Math.Round(curZ, 2), flipped));
            curZ += s; total += s;
        }
        if (rightHornMm > 0)
        {
            pieces.Add(new("RIGHT_HORN", rightHornMm, Math.Round(curZ, 2), flipped));
            total += rightHornMm;
        }
        return new(true, total, pieces.Count, leftHornMm > 0, rightHornMm > 0, pieces);
    }
}
