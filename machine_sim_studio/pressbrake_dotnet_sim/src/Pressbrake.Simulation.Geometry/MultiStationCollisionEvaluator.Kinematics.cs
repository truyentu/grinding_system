using System.Globalization;
using Pressbrake.Contracts.Dto;
using Pressbrake.Domain;

namespace Pressbrake.Simulation.Geometry;

public static partial class MultiStationCollisionEvaluator
{
    private static StepMeta ParseStepMeta(BendStepDto b, int fallbackIndex, int total)
    {
        int crease = fallbackIndex, dir = 1, st = 1;
        bool flip = false;
        double leg = Math.Max(15.0, b.BackgaugeXMm);
        string raw = b.StepGroupId ?? "";
        if (raw.Equals("DOWN", StringComparison.OrdinalIgnoreCase)) dir = -1;
        foreach (string tok in raw.Split(';', StringSplitOptions.RemoveEmptyEntries | StringSplitOptions.TrimEntries))
        {
            if (tok.StartsWith("C=", StringComparison.OrdinalIgnoreCase) && int.TryParse(tok[2..], out int c) && c >= 1 && c <= total + 8)
                crease = c;
            else if (tok.Equals("DIR=DOWN", StringComparison.OrdinalIgnoreCase)) dir = -1;
            else if (tok.Equals("FLIP=1", StringComparison.OrdinalIgnoreCase)) flip = true;
            else if (tok.StartsWith("ST=", StringComparison.OrdinalIgnoreCase) && int.TryParse(tok[3..], out int s) && s >= 1)
                st = s;
            else if (tok.StartsWith("LEG=", StringComparison.OrdinalIgnoreCase)
                && double.TryParse(tok[4..], CultureInfo.InvariantCulture, out double lg) && lg > 1.0)
                leg = lg;
        }
        return new StepMeta(crease, dir, flip, st, leg);
    }

    private static string FormatStepMeta(StepMeta m) =>
        $"C={m.CreaseOrder};DIR={(m.DirSign < 0 ? "DOWN" : "UP")};FLIP={(m.FlipPart ? 1 : 0)};ST={m.StationNumber};LEG={m.LegHintMm:F2}";

    private static double[] BuildFlatLegLengths(StepMeta[] orderedCreases, PartProgramDto part)
    {
        int n = orderedCreases.Length;
        var legs = new double[n + 1];
        for (int i = 0; i < n; i++) legs[i] = Math.Max(12.0, orderedCreases[i].LegHintMm);
        legs[n] = n >= 2 ? Math.Max(25.0, legs[0]) : Math.Max(40.0, part.Bends[0].BackgaugeXMm);
        return legs;
    }

    private static Dictionary<int, string?> DetectStationOverlapBySetup(
        IReadOnlyList<ToolStationSegmentDto> stations, double bedLen, IReadOnlyDictionary<int, int>? setupByStation)
    {
        var res = new Dictionary<int, string?>();
        foreach (var grp in stations.GroupBy(s => setupByStation is not null && setupByStation.TryGetValue(s.StationNumber, out int sn) ? sn : 1))
            res[grp.Key] = DetectStationOverlap(grp.ToArray(), bedLen);
        return res;
    }

    private static string? DetectStationOverlap(IReadOnlyList<ToolStationSegmentDto> stations, double bedLen)
    {
        var sorted = stations.OrderBy(s => s.ZStartMm).ToArray();
        for (int i = 0; i < sorted.Length; i++)
        {
            if (sorted[i].ZStartMm < -1e-6 || sorted[i].LengthMm <= 0.0
                || sorted[i].ZStartMm + sorted[i].LengthMm > bedLen + 1e-6)
                return "STATION_OUT_OF_BED_BOUNDS";
            if (i > 0 && sorted[i].ZStartMm < sorted[i - 1].ZStartMm + sorted[i - 1].LengthMm - 1e-6)
                return "STATION_OVERLAP";
        }
        return null;
    }

    private static (string? Code, string? Element) CheckFoldedStepClearance(
        double[] flatLegs, StepMeta[] creases, int activePos, double activeTurnDeg, int activeDir, bool flip,
        Dictionary<int, (double TurnDeg, int DirSign)> committed, double tMm,
        BendStepDto step, PunchSnapshot punch, DieSnapshot die)
    {
        double d = step.Calculation?.PenetrationDepthMm ?? 2.0;
        double punchTipY = -d + tMm / Math.Max(0.2, Math.Cos(activeTurnDeg * 0.5 * Math.PI / 180.0));
        double punchTopY = punchTipY + punch.HeightMm;
        double halfDieW = Math.Max(die.VOpeningMm + 30.0, 60.0) * 0.5;

        var frontChain = TraceChain(
            flatLegs, creases, activePos, goRight: flip, activeTurnDeg, activeDir, committed, -d, isRear: false);
        var rearChain = TraceChain(
            flatLegs, creases, activePos, goRight: !flip, activeTurnDeg, activeDir, committed, -d, isRear: true);

        foreach (var seg in frontChain.Skip(1).Concat(rearChain.Skip(1)))
        {
            if (SegmentHitsBox(seg.P0, seg.P1, -HalfUpperBeamWidthMm, HalfUpperBeamWidthMm, punchTopY, punchTopY + UpperBeamHeightMm))
                return ("COLLISION_UPPER_BEAM", "UPPER_BEAM");
            if (SegmentHitsBox(seg.P0, seg.P1, -HalfPunchBodyWidthMm, HalfPunchBodyWidthMm, punchTipY + 10.0, punchTopY))
                return ("COLLISION_PUNCH_BODY", "PUNCH");
            if (SegmentHitsBox(seg.P0, seg.P1, -halfDieW, halfDieW, -die.HeightMm, -3.0))
                return ("COLLISION_LOWER_DIE", "DIE");
            if (SegmentHitsBox(seg.P0, seg.P1, step.BackgaugeXMm + 2.0, step.BackgaugeXMm + FingerDepthXMm,
                step.BackgaugeRMm - FingerHeightYMm, step.BackgaugeRMm - 2.0))
                return ("COLLISION_BACKGAUGE_FINGER", "BACKGAUGE_FINGER");
        }
        return (null, null);
    }

    private static List<(Point2DDto P0, Point2DDto P1)> TraceChain(
        double[] legs, StepMeta[] creases, int activePos, bool goRight, double activeTurnDeg, int activeDir,
        Dictionary<int, (double TurnDeg, int DirSign)> committed, double apexY, bool isRear)
    {
        var segs = new List<(Point2DDto, Point2DDto)>();
        double halfRad = (activeTurnDeg * 0.5) * (Math.PI / 180.0);
        double ang = isRear ? activeDir * halfRad : Math.PI - activeDir * halfRad;
        double x = 0.0, y = apexY;
        if (goRight)
        {
            for (int k = activePos + 1; k < legs.Length; k++)
            {
                double nx = x + legs[k] * Math.Cos(ang), ny = y + legs[k] * Math.Sin(ang);
                segs.Add((new(x, y), new(nx, ny)));
                x = nx; y = ny;
                if (k < creases.Length && committed.TryGetValue(creases[k].CreaseOrder, out var cm))
                    ang += (isRear ? 1.0 : -1.0) * cm.DirSign * (cm.TurnDeg * Math.PI / 180.0);
            }
        }
        else
        {
            for (int k = activePos; k >= 0; k--)
            {
                double nx = x + legs[k] * Math.Cos(ang), ny = y + legs[k] * Math.Sin(ang);
                segs.Add((new(x, y), new(nx, ny)));
                x = nx; y = ny;
                if (k > 0 && committed.TryGetValue(creases[k - 1].CreaseOrder, out var cm))
                    ang += (isRear ? 1.0 : -1.0) * cm.DirSign * (cm.TurnDeg * Math.PI / 180.0);
            }
        }
        return segs;
    }

    private static bool SegmentHitsBox(Point2DDto a, Point2DDto b, double x0, double x1, double y0, double y1)
    {
        for (int i = 0; i <= 16; i++)
        {
            double t = i / 16.0;
            double px = a.XMm + (b.XMm - a.XMm) * t, py = a.YMm + (b.YMm - a.YMm) * t;
            if (px > x0 && px < x1 && py > y0 && py < y1) return true;
        }
        return false;
    }

    private static (double X1, double X2, double R, double Z1, double Z2) ComputeStepAxes(
        double[] legs, StepMeta[] creases, int activePos, Dictionary<int, (double TurnDeg, int DirSign)> committed,
        bool flip, BendStepDto step, ToolStationSegmentDto st, MachineProfileState profile)
    {
        bool rearRight = !flip;
        double gagingX = 0.0, riseR = 0.0, ang = 0.0;
        if (rearRight)
        {
            for (int k = activePos + 1; k < legs.Length; k++)
            {
                gagingX += legs[k] * Math.Cos(ang);
                riseR += legs[k] * Math.Sin(ang);
                if (k < creases.Length && committed.TryGetValue(creases[k].CreaseOrder, out var cm))
                    ang += cm.DirSign * (cm.TurnDeg * Math.PI / 180.0);
            }
        }
        else
        {
            for (int k = activePos; k >= 0; k--)
            {
                gagingX += legs[k] * Math.Cos(ang);
                riseR += legs[k] * Math.Sin(ang);
                if (k > 0 && committed.TryGetValue(creases[k - 1].CreaseOrder, out var cm))
                    ang += cm.DirSign * (cm.TurnDeg * Math.PI / 180.0);
            }
        }
        double xMm = Math.Round(Math.Clamp(Math.Abs(gagingX), 10.0, 950.0), 2);
        double rMm = Math.Round(Math.Clamp(riseR > 2.0 ? 0.0 : step.BackgaugeRMm, -50.0, 250.0), 2);
        double span = Math.Min(st.LengthMm, step.BendLengthMm);
        double cZ = st.ZStartMm + st.LengthMm * 0.5;
        double z1 = Math.Round(Math.Clamp(cZ - span * 0.35, 0.0, profile.BedLengthMm), 2);
        double z2 = Math.Round(Math.Clamp(cZ + span * 0.35, 0.0, profile.BedLengthMm), 2);
        return (xMm, xMm, rMm, z1, z2);
    }
}
