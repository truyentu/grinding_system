using Pressbrake.Contracts.Dto;
using Pressbrake.Domain;

namespace Pressbrake.Simulation.Geometry;

/// <summary>
/// Multi-station segmented tooling &amp; forward-folding 2D sheet-chain collision evaluator
/// (<c>UP-02</c> / <c>GB-03</c>). Supports <c>SWAP</c>, <c>MOVE</c>, and <c>FLIP_PART</c>
/// with automatic <c>X1/X2/R/Z1/Z2</c> recalculation and Auto-Start interlock status.
/// </summary>
public static partial class MultiStationCollisionEvaluator
{
    private const double HalfPunchBodyWidthMm = 14.0;
    private const double HalfUpperBeamWidthMm = 45.0;
    private const double UpperBeamHeightMm = 100.0;
    private const double FingerDepthXMm = 35.0;
    private const double FingerHeightYMm = 20.0;

    public static IReadOnlyList<ToolStationSegmentDto> BuildDefaultStations(PartProgramDto part, MachineProfileState profile)
    {
        double maxLen = part.Bends.Count > 0 ? part.Bends.Max(b => b.BendLengthMm) : 500.0;
        double stLen = Math.Min(profile.BedLengthMm, Math.Max(200.0, Math.Ceiling(maxLen / 50.0) * 50.0));
        double zStart = Math.Round(Math.Max(0.0, (profile.BedLengthMm - stLen) * 0.5), 2);
        var segs = SegmentLength(stLen);
        return [new ToolStationSegmentDto("ST-1", 1, part.PunchId, part.DieId, zStart, stLen, false, 15.0, segs)];
    }

    public static IReadOnlyList<double> SegmentLength(double totalLengthMm)
    {
        double rem = Math.Max(20.0, Math.Round(totalLengthMm, 2));
        double[] std = [500.0, 200.0, 100.0, 50.0, 25.0, 15.0, 10.0];
        var res = new List<double>();
        foreach (double s in std)
            while (rem >= s - 1e-6 && res.Count < 24) { res.Add(s); rem = Math.Round(rem - s, 2); }
        if (rem > 0.5) res.Add(rem);
        return res;
    }

    public static BendSequenceEvaluationDto EvaluateSequence(
        PartProgramDto part, MachineProfileState profile,
        IReadOnlyDictionary<string, PunchSnapshot> punches,
        IReadOnlyDictionary<string, DieSnapshot> dies,
        IReadOnlyList<ToolStationSegmentDto>? stations = null,
        IReadOnlyDictionary<int, int>? setupByStation = null)
    {
        ArgumentNullException.ThrowIfNull(part);
        ArgumentNullException.ThrowIfNull(profile);
        var stList = stations is { Count: > 0 } ? stations : BuildDefaultStations(part, profile);
        int n = part.Bends.Count;
        if (n == 0) return new(part.PartId, true, true, 0, stList, []);

        // Derive canonical flat crease map (ordered by crease index encoded in StepGroupId "CREASE:k..." or initial step index)
        var stepMeta = part.Bends.Select((b, idx) => ParseStepMeta(b, idx + 1, n)).ToArray();
        var orderedCreases = stepMeta.OrderBy(m => m.CreaseOrder).ToArray();
        var flatLegs = BuildFlatLegLengths(orderedCreases, part);
        var committed = new Dictionary<int, (double TurnDeg, int DirSign)>();
        var entries = new List<StepCollisionEntryDto>(n);
        var overlapBySetup = DetectStationOverlapBySetup(stList, profile.BedLengthMm, setupByStation);

        for (int stepIdx = 0; stepIdx < n; stepIdx++)
        {
            var step = part.Bends[stepIdx];
            var meta = stepMeta[stepIdx];
            var st = stList.FirstOrDefault(s => s.StationNumber == meta.StationNumber) ?? stList[0];
            punches.TryGetValue(st.PunchId, out var punch);
            dies.TryGetValue(st.DieId, out var die);
            punch ??= punches.Values.First();
            die ??= dies.Values.First();

            int stSetup = setupByStation is not null && setupByStation.TryGetValue(st.StationNumber, out int sn) ? sn : 1;
            overlapBySetup.TryGetValue(stSetup, out string? stationOverlapErr);
            string? colCode = stationOverlapErr;
            string? colElem = stationOverlapErr is null ? null : "TOOL_STATION";
            if (colCode is null && step.BendLengthMm > st.LengthMm + st.HornClearanceMm * 2.0 + 1e-6)
            { colCode = "TOOL_STATION_TOO_SHORT"; colElem = "PUNCH"; }

            int cPos = Array.FindIndex(orderedCreases, c => c.CreaseOrder == meta.CreaseOrder);
            if (cPos < 0) cPos = stepIdx;
            double turnDeg = 180.0 - Math.Clamp(step.TargetAngleDeg, 15.0, 179.5);
            int dirSign = meta.FlipPart ? -meta.DirSign : meta.DirSign;

            if (colCode is null)
                (colCode, colElem) = CheckFoldedStepClearance(
                    flatLegs, orderedCreases, cPos, turnDeg, dirSign, meta.FlipPart,
                    committed, part.ThicknessMm, step, punch, die);

            committed[meta.CreaseOrder] = (turnDeg, meta.DirSign);
            var (x1, x2, rMm, z1, z2) = ComputeStepAxes(flatLegs, orderedCreases, cPos, committed, meta.FlipPart, step, st, profile);
            bool hasCol = colCode is not null;
            entries.Add(new StepCollisionEntryDto(
                stepIdx + 1, meta.CreaseOrder, st.StationNumber, hasCol, colCode, colElem,
                x1, x2, rMm, z1, z2, meta.FlipPart,
                $"STEP_{stepIdx + 1}_C{meta.CreaseOrder}_{(meta.FlipPart ? "FLIP" : "NORM")}_{(hasCol ? "ERR" : "OK")}"));
        }

        int firstCol = entries.FirstOrDefault(e => e.HasCollision)?.StepNumber ?? 0;
        bool allClear = firstCol == 0;
        return new BendSequenceEvaluationDto(part.PartId, allClear, allClear && !part.ValidationRequired, firstCol, stList, entries);
    }

    public static PartProgramDto ApplySequenceMutation(
        PartProgramDto part, MachineProfileState profile,
        IReadOnlyList<ToolStationSegmentDto>? stations,
        string operation, int stepA, int stepB = 0, int? stationOverride = null)
    {
        var list = part.Bends.Select((b, i) => (Bend: b, Meta: ParseStepMeta(b, i + 1, part.Bends.Count))).ToList();
        string op = (operation ?? "").Trim().ToUpperInvariant();
        if (op == "SWAP" && stepA >= 1 && stepA <= list.Count && stepB >= 1 && stepB <= list.Count && stepA != stepB)
            (list[stepA - 1], list[stepB - 1]) = (list[stepB - 1], list[stepA - 1]);
        else if (op == "MOVE" && stepA >= 1 && stepA <= list.Count && stepB >= 1 && stepB <= list.Count && stepA != stepB)
        {
            var item = list[stepA - 1];
            list.RemoveAt(stepA - 1);
            list.Insert(stepB - 1, item);
        }
        else if (op == "FLIP_PART" && stepA >= 1 && stepA <= list.Count)
        {
            var cur = list[stepA - 1];
            list[stepA - 1] = (cur.Bend, cur.Meta with { FlipPart = !cur.Meta.FlipPart });
        }
        else if (op == "ASSIGN_STATION" && stepA >= 1 && stepA <= list.Count && stationOverride is > 0)
        {
            var cur = list[stepA - 1];
            list[stepA - 1] = (cur.Bend, cur.Meta with { StationNumber = stationOverride.Value });
        }

        var stList = stations is { Count: > 0 } ? stations : BuildDefaultStations(part, profile);
        var orderedCreases = list.Select(x => x.Meta).OrderBy(m => m.CreaseOrder).ToArray();
        var flatLegs = BuildFlatLegLengths(orderedCreases, part);
        var committed = new Dictionary<int, (double TurnDeg, int DirSign)>();
        var nextBends = new List<BendStepDto>(list.Count);

        for (int i = 0; i < list.Count; i++)
        {
            var (b, meta) = list[i];
            var st = stList.FirstOrDefault(s => s.StationNumber == meta.StationNumber) ?? stList[0];
            int cPos = Array.FindIndex(orderedCreases, c => c.CreaseOrder == meta.CreaseOrder);
            if (cPos < 0) cPos = i;
            var (x1, _, rMm, z1, z2) = ComputeStepAxes(flatLegs, orderedCreases, cPos, committed, meta.FlipPart, b, st, profile);
            committed[meta.CreaseOrder] = (180.0 - Math.Clamp(b.TargetAngleDeg, 15.0, 179.5), meta.DirSign);
            string tag = FormatStepMeta(meta);
            nextBends.Add(b with
            {
                BendIndex = i + 1,
                BackgaugeXMm = x1,
                BackgaugeRMm = rMm,
                FingerZ1Mm = z1,
                FingerZ2Mm = z2,
                StepGroupId = tag,
            });
        }
        return part with { Bends = nextBends };
    }

    private sealed record StepMeta(int CreaseOrder, int DirSign, bool FlipPart, int StationNumber, double LegHintMm);
}
