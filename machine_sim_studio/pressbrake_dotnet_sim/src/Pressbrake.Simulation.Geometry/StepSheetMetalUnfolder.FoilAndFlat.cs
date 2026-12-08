using Pressbrake.Contracts.Dto;

namespace Pressbrake.Simulation.Geometry;

public static partial class StepSheetMetalUnfolder
{
    /// <summary>
    /// Build a canonical <see cref="FlatPattern2DDto"/> and articulated <see cref="FoilHingeTreeDto"/>
    /// from straight tangent legs, bend features, and width for offline C# unfolding &amp; 3D simulation.
    /// </summary>
    public static (FlatPattern2DDto Flat, FoilHingeTreeDto Foil) BuildFlatAndFoilFromLegs(
        string partName,
        double thicknessMm,
        double widthMm,
        double[] straightLegs,
        IReadOnlyList<StepBendFeatureDto> bends)
    {
        double w = Math.Max(10.0, Math.Round(widthMm, 3));
        double totalX = Math.Round(straightLegs.Sum() + bends.Sum(b => b.BendAllowanceMm), 4);
        Point2DDto[] outer = [new(0, 0), new(totalX, 0), new(totalX, w), new(0, w)];

        var flatBends = new List<FlatBendLine2DDto>(bends.Count);
        var flanges = new List<FoilFlangeNodeDto>(straightLegs.Length);
        var hinges = new List<FoilHingeJointDto>(bends.Count);

        double curX = 0.0;
        for (int i = 0; i < straightLegs.Length; i++)
        {
            double x0 = i == 0 ? 0.0 : curX - 0.5 * bends[i - 1].BendAllowanceMm;
            double x1 = curX + straightLegs[i] + (i < bends.Count ? 0.5 * bends[i].BendAllowanceMm : 0.0);
            Vec3Dto[] verts = [new(x0, 0, 0), new(x1, 0, 0), new(x1, w, 0), new(x0, w, 0)];
            int[] tris = [0, 1, 2, 0, 2, 3];
            Vec3Dto[] edges = [
                verts[0], verts[1], verts[1], verts[2],
                verts[2], verts[3], verts[3], verts[0],
            ];
            flanges.Add(new FoilFlangeNodeDto(
                i, i == 0 ? null : i - 1, i == 0 ? null : $"B{i}", i == 0,
                verts, tris, edges, new(0, 0, 1)));

            if (i < bends.Count)
            {
                var b = bends[i];
                double hx = Math.Round(curX + straightLegs[i] + 0.5 * b.BendAllowanceMm, 4);
                double theta = Math.Round(180.0 - b.BendAngleDeg, 3);
                int dirSign = string.Equals(b.Direction, "DOWN", StringComparison.OrdinalIgnoreCase) ? -1 : 1;
                string kind = theta > 175.0
                    ? (b.InnerRadiusMm > 0.25 ? "HEM_OPEN" : "HEM_CLOSED")
                    : (b.InnerRadiusMm > 4.0 * thicknessMm ? "BUMP_ARC" : (b.InnerRadiusMm <= 0.05 ? "VIRTUAL_SHARP" : "SIMPLE"));
                flatBends.Add(new FlatBendLine2DDto(
                    $"B{i + 1}", b.BendOrder, new(hx, 0), new(hx, w), b.BendAngleDeg, theta,
                    b.Direction, kind, b.InnerRadiusMm, b.BendAllowanceMm, b.BendDeductionMm,
                    0.44, b.BendLengthMm, b.InnerRadiusMm <= 0.05));
                hinges.Add(new FoilHingeJointDto(
                    $"B{i + 1}", b.BendOrder, i, i + 1,
                    new(hx, 0.5 * w, 0), new(0, 1, 0), new(1, 0, 0),
                    b.BendAngleDeg, theta, dirSign, b.InnerRadiusMm, b.BendAllowanceMm,
                    b.BendLengthMm, kind, b.InnerRadiusMm <= 0.05));
                curX += straightLegs[i] + b.BendAllowanceMm;
            }
        }

        var flat = new FlatPattern2DDto(
            outer, [], flatBends, [], totalX, w, Math.Round(totalX * w, 2), false, []);
        var foil = new FoilHingeTreeDto(partName, thicknessMm, 0, true, flanges, hinges);
        return (flat, foil);
    }

    /// <summary>Synthesize an articulated Foil Hinge Tree directly from a sequential <see cref="PartProgramDto"/>.</summary>
    public static FoilHingeTreeDto BuildFoilTreeFromPartProgram(PartProgramDto part)
    {
        ArgumentNullException.ThrowIfNull(part);
        int n = part.Bends.Count;
        double w = n > 0 ? Math.Max(40.0, part.Bends.Max(b => b.BendLengthMm)) : 200.0;
        var legs = new double[n + 1];
        var stepBends = new List<StepBendFeatureDto>(n);
        for (int i = 0; i < n; i++)
        {
            var b = part.Bends[i];
            legs[i] = Math.Max(15.0, b.BackgaugeXMm);
            double theta = (180.0 - Math.Clamp(b.TargetAngleDeg, 15.0, 179.0)) * (Math.PI / 180.0);
            double rIn = Math.Max(1.0, part.ThicknessMm);
            double ba = Math.Round(theta * (rIn + 0.44 * part.ThicknessMm), 4);
            double ossb = (rIn + part.ThicknessMm) * Math.Tan(0.5 * theta);
            string dir = (b.StepGroupId ?? "").Contains("DOWN", StringComparison.OrdinalIgnoreCase) ? "DOWN" : "UP";
            stepBends.Add(new StepBendFeatureDto(
                i + 1, b.TargetAngleDeg, rIn, b.BendLengthMm, 0.0, ba, Math.Round(2.0 * ossb - ba, 4), dir));
        }
        legs[n] = n > 0 ? Math.Max(25.0, legs[0]) : 60.0;
        return BuildFlatAndFoilFromLegs(part.PartId, part.ThicknessMm, w, legs, stepBends).Foil;
    }
}
