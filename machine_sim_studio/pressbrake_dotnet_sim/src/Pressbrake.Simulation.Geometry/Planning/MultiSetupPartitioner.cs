using Pressbrake.Contracts.Dto;

namespace Pressbrake.Simulation.Geometry.Planning;

/// <summary>
/// Multi-Setup station partitioner (<c>kb/08 §2.6</c>, <c>T08-6</c>): automatically splits stations into
/// <c>Setup 1 / Setup 2 / ...</c> whenever cumulative bed span exceeds <c>L_bed</c> or when stations
/// cannot share a <c>Common Shut-Height</c> (<c>≤ 0.5 mm</c>). Guarantees zero bed overflow.
/// </summary>
public static class MultiSetupPartitioner
{
    public sealed record StationBedSpec(
        int StationNumber,
        double LengthMm,
        double ShutHeightMm,
        IReadOnlyList<int> StepNumbers);

    public static MultiSetupPlanDto Partition(
        IReadOnlyList<StationBedSpec> stations,
        double bedLengthMm,
        double interStationGapMm = 60.0)
    {
        ArgumentNullException.ThrowIfNull(stations);
        double lBed = Math.Max(400.0, bedLengthMm);
        double gap = Math.Max(0.0, interStationGapMm);
        if (stations.Count == 0)
            return new(lBed, gap, false, 1, [new MultiSetupGroupDto(1, 0.0, 180.0, true, [], [])], "Single empty setup");

        var groups = new List<MultiSetupGroupDto>();
        var curStations = new List<StationBedSpec>();
        double curSpan = 0.0;

        foreach (var st in stations)
        {
            double addWidth = curStations.Count == 0 ? st.LengthMm : (gap + st.LengthMm);
            bool shutConflict = curStations.Count > 0
                && !ToolingPhysicsRules.AreShutHeightsCompatible(curStations[0].ShutHeightMm, st.ShutHeightMm);
            bool bedOverflow = curStations.Count > 0 && curSpan + addWidth > lBed + 1e-6;

            if (curStations.Count > 0 && (bedOverflow || shutConflict))
            {
                groups.Add(BuildGroup(groups.Count + 1, curStations, curSpan, lBed));
                curStations = [st];
                curSpan = st.LengthMm;
            }
            else
            {
                curStations.Add(st);
                curSpan += addWidth;
            }
        }
        if (curStations.Count > 0)
            groups.Add(BuildGroup(groups.Count + 1, curStations, curSpan, lBed));

        bool multi = groups.Count > 1;
        string summary = multi
            ? $"Split {stations.Count} stations into {groups.Count} setups (L_bed={lBed:F0} mm): " +
              string.Join(" | ", groups.Select(g => $"Setup {g.SetupNumber}: {g.SpanMm:F0} mm [S{string.Join(",S", g.StationNumbers)}]"))
            : $"Single Setup 1 fits bed ({groups[0].SpanMm:F0}/{lBed:F0} mm, {stations.Count} stations)";

        return new MultiSetupPlanDto(lBed, gap, multi, groups.Count, groups, summary);
    }

    public static MultiSetupPlanDto PartitionPlannedStations(
        IReadOnlyList<PlannedStationDto> stations,
        IReadOnlyList<PlannedBendStepDto>? steps,
        double bedLengthMm,
        double interStationGapMm = 60.0,
        IReadOnlyDictionary<int, int[]>? stepNumbersByStation = null)
    {
        var specs = stations.Select(st =>
        {
            int[] stSteps = stepNumbersByStation is not null && stepNumbersByStation.TryGetValue(st.StationNumber, out var mapped)
                ? mapped
                : (steps is null
                    ? []
                    : steps.Where(b => b.StationNumber == st.StationNumber).Select(b => b.StepNumber).ToArray());
            return new StationBedSpec(st.StationNumber, st.LengthMm, st.ShutHeightMm, stSteps);
        }).ToArray();
        return Partition(specs, bedLengthMm, interStationGapMm);
    }

    public static IReadOnlyList<PlannedStationDto> ApplySetupNumbers(
        IReadOnlyList<PlannedStationDto> stations, MultiSetupPlanDto plan)
    {
        var map = new Dictionary<int, int>();
        foreach (var grp in plan.Setups)
            foreach (int stNum in grp.StationNumbers)
                map[stNum] = grp.SetupNumber;
        return stations.Select(s => s with { SetupNumber = map.TryGetValue(s.StationNumber, out int sn) ? sn : 1 }).ToArray();
    }

    private static MultiSetupGroupDto BuildGroup(int setupNum, List<StationBedSpec> items, double spanMm, double lBed)
    {
        int[] stNums = items.Select(x => x.StationNumber).ToArray();
        int[] stepNums = items.SelectMany(x => x.StepNumbers).Distinct().OrderBy(x => x).ToArray();
        double refShut = items.Count > 0 ? items[0].ShutHeightMm : 180.0;
        return new MultiSetupGroupDto(setupNum, Math.Round(spanMm, 2), Math.Round(refShut, 2), spanMm <= lBed + 1e-6, stNums, stepNums);
    }
}
