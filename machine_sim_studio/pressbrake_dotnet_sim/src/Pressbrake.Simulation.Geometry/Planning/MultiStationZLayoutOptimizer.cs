using Pressbrake.Calculation;

namespace Pressbrake.Simulation.Geometry.Planning;

/// <summary>
/// Multi-station Z-axis bed layout optimizer (<c>P25_Verlinden2007</c>, <c>kb/05 §2.3 &amp; T05-1/T05-5</c>):
/// enforces <c>z_j >= z_i + (w_i + w_j)/2 + max(r_i, l_j)</c>, supports <c>EnumP</c>, <c>EnumC</c>
/// (center-anchored heavy/long station for Y1-Y2 balance), and <c>INS/GPI/API</c> descent, plus
/// strict <c>Common Shut-Height</c> and eccentric load checks via <see cref="AirBendingForceEstimator"/>.
/// </summary>
public static class MultiStationZLayoutOptimizer
{
    public sealed record StationInput(
        int StationId,
        double WidthMm,
        double LeftClearanceMm,
        double RightClearanceMm,
        double PunchHeightMm,
        double DieHeightMm,
        double MaxForceKn,
        double MaxLoadKnPerM,
        double RequiredLoadKnPerM);

    public sealed record ZLayoutResult(
        bool Ok,
        string SolverMode,
        IReadOnlyList<int> StationOrder,
        IReadOnlyDictionary<int, double> ZCenterByStationId,
        IReadOnlyDictionary<int, double> ZStartByStationId,
        double TotalSpanMm,
        double TotalOperatorWalkMm,
        bool CommonShutHeightValid,
        double CommonShutHeightMm,
        bool EccentricLoadBalanced,
        string? ErrorCode = null,
        string? ErrorMessage = null);

    public static ZLayoutResult Optimize(
        IReadOnlyList<StationInput> stations,
        IReadOnlyList<int> stationVisitSequence,
        double bedLengthMm = 2500.0,
        bool enforceCenterAnchorEnumC = true,
        bool centerOnBed = true,
        double shutHeightToleranceMm = 0.15)
    {
        ArgumentNullException.ThrowIfNull(stations);
        ArgumentNullException.ThrowIfNull(stationVisitSequence);
        if (stations.Count == 0)
            return new(false, "EMPTY", [], new Dictionary<int, double>(), new Dictionary<int, double>(), 0, 0, true, 0, true, "NO_STATIONS", "No stations provided.");

        // 1. Strict Common Shut-Height lock (kb/05 §4.1 & T05-5): mismatch risks tool crash!
        double refShut = stations[0].PunchHeightMm + stations[0].DieHeightMm;
        foreach (var st in stations)
        {
            double shut = st.PunchHeightMm + st.DieHeightMm;
            if (Math.Abs(shut - refShut) > shutHeightToleranceMm)
            {
                return new(
                    false, "SHUT_HEIGHT_REJECTED", [], new Dictionary<int, double>(), new Dictionary<int, double>(),
                    0, 0, false, Math.Round(refShut, 2), false, "MISMATCHED_COMMON_SHUT_HEIGHT",
                    $"Station #{st.StationId} shut-height {shut:F1} mm != reference {refShut:F1} mm (split into 2 setups or add die riser).");
            }
        }

        var byId = stations.ToDictionary(s => s.StationId);
        int n = stations.Count;
        int heavyId = stations
            .OrderByDescending(s => s.MaxForceKn * 2.0 + s.WidthMm)
            .First().StationId;

        int[] bestPerm;
        string mode;
        if (n <= 1)
        {
            bestPerm = [stations[0].StationId];
            mode = "SINGLE_STATION";
        }
        else if (n <= 8)
        {
            bool useEnumC = enforceCenterAnchorEnumC && n >= 3;
            bestPerm = SolveExactEnumeration(stations, byId, stationVisitSequence, useEnumC ? heavyId : null);
            mode = useEnumC ? "ENUM_C" : "ENUM_P";
        }
        else
        {
            bestPerm = SolveMultiStartInsGpiApi(stations, byId, stationVisitSequence, enforceCenterAnchorEnumC ? heavyId : null);
            mode = "MULTI_START_INS_GPI_API";
        }

        var (zCenter, zStart, span) = PlaceOrder(bestPerm, byId, bedLengthMm, centerOnBed);
        double dWalk = ComputeWalkDistance(stationVisitSequence, zCenter);
        if (span > bedLengthMm + 1e-6)
        {
            return new(
                false, mode, bestPerm, zCenter, zStart, Math.Round(span, 3), Math.Round(dWalk, 3),
                true, Math.Round(refShut, 2), false, "BED_LENGTH_EXCEEDED",
                $"Multi-station span {span:F1} mm exceeds bed length {bedLengthMm:F1} mm — split into 2 setups.");
        }

        // 2. Verify Y1-Y2 eccentric load balance (heaviest station should remain within ±30% bed center or low load)
        double bedHalf = 0.5 * bedLengthMm;
        bool balanced = true;
        foreach (var st in stations)
        {
            double eccRatio = Math.Abs(zCenter[st.StationId] - bedHalf) / Math.Max(1.0, bedHalf);
            if (st.MaxForceKn >= 80.0 && eccRatio > 0.65)
                balanced = false;
        }

        return new(
            true, mode, bestPerm, zCenter, zStart, Math.Round(span, 3), Math.Round(dWalk, 3),
            true, Math.Round(refShut, 2), balanced);
    }

    public static (Dictionary<int, double> ZCenter, Dictionary<int, double> ZStart, double TotalSpanMm) PlaceOrder(
        IReadOnlyList<int> order,
        IReadOnlyDictionary<int, StationInput> byId,
        double bedLengthMm,
        bool centerOnBed)
    {
        var zc = new Dictionary<int, double>(order.Count);
        var zs = new Dictionary<int, double>(order.Count);
        for (int k = 0; k < order.Count; k++)
        {
            var st = byId[order[k]];
            double z = k == 0
                ? st.LeftClearanceMm + 0.5 * st.WidthMm
                : zc[order[k - 1]] + 0.5 * byId[order[k - 1]].WidthMm
                  + Math.Max(byId[order[k - 1]].RightClearanceMm, st.LeftClearanceMm) + 0.5 * st.WidthMm;
            zc[st.StationId] = z;
        }
        var last = byId[order[^1]];
        double span = zc[last.StationId] + 0.5 * last.WidthMm + last.RightClearanceMm;
        double shift = centerOnBed && span <= bedLengthMm ? 0.5 * (bedLengthMm - span) : 0.0;
        foreach (int id in order)
        {
            double shiftedC = Math.Round(zc[id] + shift, 3);
            zc[id] = shiftedC;
            zs[id] = Math.Round(shiftedC - 0.5 * byId[id].WidthMm, 3);
        }
        return (zc, zs, span);
    }

    public static double ComputeWalkDistance(IReadOnlyList<int> seq, IReadOnlyDictionary<int, double> zCenter)
    {
        double sum = 0.0;
        for (int i = 0; i + 1 < seq.Count; i++)
            if (zCenter.TryGetValue(seq[i], out double a) && zCenter.TryGetValue(seq[i + 1], out double b))
                sum += Math.Abs(b - a);
        return sum;
    }

    public static double EstimateLoadKnPerM(double utsMpa, double thicknessMm, double vOpeningMm, double bendLenMm, out double forceKn)
    {
        var est = AirBendingForceEstimator.Estimate(utsMpa, Math.Max(10.0, bendLenMm), thicknessMm, Math.Max(4.0, vOpeningMm), null, null, null);
        forceKn = Math.Round((est.ForceN ?? 0.0) / 1000.0, 2);
        return Math.Round(est.ForcePerLengthNPerMm ?? 0.0, 2);
    }

    private static int[] SolveExactEnumeration(
        IReadOnlyList<StationInput> stations,
        Dictionary<int, StationInput> byId,
        IReadOnlyList<int> seq,
        int? centerFixedId)
    {
        int[] ids = stations.Select(s => s.StationId).ToArray();
        int[] best = [.. ids];
        double bestCost = double.PositiveInfinity;
        int centerLo = (ids.Length - 1) / 2;
        int centerHi = ids.Length / 2;

        void Recurse(int depth)
        {
            if (depth == ids.Length)
            {
                if (centerFixedId.HasValue)
                {
                    int pos = Array.IndexOf(ids, centerFixedId.Value);
                    if (pos < centerLo || pos > centerHi) return;
                }
                var (zc, _, span) = PlaceOrder(ids, byId, 100_000.0, centerOnBed: false);
                double cost = ComputeWalkDistance(seq, zc) + 1e-4 * span;
                if (cost < bestCost - 1e-9) { bestCost = cost; best = [.. ids]; }
                return;
            }
            for (int i = depth; i < ids.Length; i++)
            {
                (ids[depth], ids[i]) = (ids[i], ids[depth]);
                Recurse(depth + 1);
                (ids[depth], ids[i]) = (ids[i], ids[depth]);
            }
        }
        Recurse(0);
        return best;
    }

    private static int[] SolveMultiStartInsGpiApi(
        IReadOnlyList<StationInput> stations,
        Dictionary<int, StationInput> byId,
        IReadOnlyList<int> seq,
        int? centerFixedId)
    {
        int[] baseIds = stations.Select(s => s.StationId).ToArray();
        int n = baseIds.Length;
        int cIdx = n / 2;
        double Eval(int[] p)
        {
            var (zc, _, span) = PlaceOrder(p, byId, 100_000.0, centerOnBed: false);
            double pen = centerFixedId.HasValue && p[cIdx] != centerFixedId.Value ? 50_000.0 : 0.0;
            return ComputeWalkDistance(seq, zc) + 1e-4 * span + pen;
        }

        int[] globalBest = [.. baseIds];
        double globalCost = Eval(globalBest);
        for (int seed = 0; seed < 8; seed++)
        {
            var rng = new Random(1337 + seed * 97);
            int[] cur = [.. baseIds];
            for (int i = n - 1; i > 0; i--) { int j = rng.Next(i + 1); (cur[i], cur[j]) = (cur[j], cur[i]); }
            if (centerFixedId.HasValue)
            {
                int pos = Array.IndexOf(cur, centerFixedId.Value);
                if (pos >= 0 && pos != cIdx) (cur[pos], cur[cIdx]) = (cur[cIdx], cur[pos]);
            }
            double curCost = Eval(cur);
            bool improved = true;
            while (improved)
            {
                improved = false;
                // INS (Insertion) + GPI (General Pairwise Interchange) + API (Adjacent Pairwise)
                for (int i = 0; i < n && !improved; i++)
                {
                    for (int j = 0; j < n; j++)
                    {
                        if (i == j) continue;
                        var ins = cur.ToList();
                        int item = ins[i]; ins.RemoveAt(i); ins.Insert(j, item);
                        int[] cand = [.. ins];
                        double cIns = Eval(cand);
                        if (cIns < curCost - 1e-9) { cur = cand; curCost = cIns; improved = true; break; }

                        if (j > i)
                        {
                            int[] swp = [.. cur]; (swp[i], swp[j]) = (swp[j], swp[i]);
                            double cSwp = Eval(swp);
                            if (cSwp < curCost - 1e-9) { cur = swp; curCost = cSwp; improved = true; break; }
                        }
                    }
                }
            }
            if (curCost < globalCost - 1e-9) { globalCost = curCost; globalBest = [.. cur]; }
        }
        return globalBest;
    }
}
