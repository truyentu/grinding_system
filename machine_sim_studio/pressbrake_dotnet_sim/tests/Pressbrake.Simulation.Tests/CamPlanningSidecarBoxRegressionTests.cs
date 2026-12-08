using Pressbrake.Contracts.Dto;
using Pressbrake.Domain;
using Pressbrake.Simulation.Geometry.Planning;
using Xunit;

namespace Pressbrake.Simulation.Tests;

public sealed class CamPlanningSidecarBoxRegressionTests
{
    private static readonly MachineProfileState Profile = MachineProfileState.CreateDefaultDualY1Y2("PB-BOX", bedLengthMm: 1250.0);

    [Fact]
    public void RealSidecarStyle_L2_01_OpenBox_WithBendAllowanceCornerOverlap_SolvesClearWithHorns()
    {
        // Exact Sidecar B-Rep FoilHingeTree geometry of L2_01_Open_Box_4Walls_90deg_2mm.step:
        // flanges extend by +/-0.5*BA (~1.75 mm) into the bend corners (no artificial 6 mm corner trim)
        static FoilFlangeNodeDto Rect(int id, int? parent, string? via, bool root, double x0, double x1, double y0, double y1)
        {
            Vec3Dto[] v = [new(x0, y0, 0), new(x1, y0, 0), new(x1, y1, 0), new(x0, y1, 0)];
            return new(id, parent, via, root, v, [0, 1, 2, 0, 2, 3],
                [v[0], v[1], v[1], v[2], v[2], v[3], v[3], v[0]], new(0, 0, 1));
        }

        var tree = new FoilHingeTreeDto("L2_01_Open_Box_4Walls_90deg_2mm", 2.0, 0, false,
            [
                Rect(0, null, null, true, 41.52, 161.52, 41.52, 201.52),
                Rect(1, 0, "B1", false, 159.77, 203.05, 41.52, 201.52),
                Rect(2, 0, "B2", false, 0.00, 43.28, 41.52, 201.52),
                Rect(3, 0, "B3", false, 41.52, 161.52, 0.00, 43.28),
                Rect(4, 0, "B4", false, 41.52, 161.52, 199.77, 243.05),
            ],
            [
                new("B1", 1, 0, 1, new(159.7858, 121.5239, 0), new(0, 1, 0), new(1, 0, 0), 90, 90, 1, 2, 4.5239, 160.0, "SIMPLE", false),
                new("B2", 2, 0, 2, new(43.2619, 121.5239, 0), new(0, -1, 0), new(-1, 0, 0), 90, 90, 1, 2, 4.5239, 160.0, "SIMPLE", false),
                new("B3", 3, 0, 3, new(101.5239, 43.2619, 0), new(1, 0, 0), new(0, -1, 0), 90, 90, 1, 2, 4.5239, 120.0, "SIMPLE", false),
                new("B4", 4, 0, 4, new(101.5239, 199.7858, 0), new(-1, 0, 0), new(0, 1, 0), 90, 90, 1, 2, 4.5239, 120.0, "SIMPLE", false),
            ]);

        var cat = ToolingCatalog.CreateCommercialDefault();
        var plan = BendSequencePlanner.PlanOptimalSequence(new("L2_01_SIDECAR", tree, Profile, cat));
        Assert.True(plan.AllStepsClear, $"Reason={plan.InfeasibilityReason} | Angle={plan.InfeasibilityAngleDeg} | Hint={plan.InfeasibilityActionHint} | pCol={plan.PrunedByCollision} | pBg={plan.PrunedByBackgauge}");
        Assert.Equal(4, plan.Steps.Count);
        Assert.True(plan.ElapsedMs < 2000);
        Assert.Contains(plan.Stations, s => s.HasLeftHorn && s.HasRightHorn);
        Assert.All(plan.Stations, s =>
        {
            Assert.True(s.LengthMm > 0 && s.LengthMm <= 160.0);
            Assert.True(s.HasLeftHorn && s.HasRightHorn, $"Box station S{s.StationNumber} ({s.LengthMm}mm) must have BOTH Left+Right Horns!");
        });
    }

    [Fact]
    public void RealSidecarStyle_L2_04_ReturnFlangeEnclosure_6Bends_SolvesClearWithGooseneckAndHorns()
    {
        static FoilFlangeNodeDto Rect(int id, int? parent, string? via, bool root, double x0, double x1, double y0, double y1)
        {
            Vec3Dto[] v = [new(x0, y0, 0), new(x1, y0, 0), new(x1, y1, 0), new(x0, y1, 0)];
            return new(id, parent, via, root, v, [0, 1, 2, 0, 2, 3],
                [v[0], v[1], v[1], v[2], v[2], v[3], v[3], v[0]], new(0, 0, 1));
        }

        // Exact Sidecar L2_04_Return_Flange_Enclosure_6Bends_2mm geometry (180x120 base + 4 walls + 2 return lips)
        var tree = new FoilHingeTreeDto("L2_04_Return_Flange_Enclosure_6Bends_2mm", 2.0, 0, false,
            [
                Rect(0, null, null, true, 67.0, 187.0, 40.5, 220.5),
                Rect(1, 0, "B1", false, 185.3, 231.9, 40.5, 220.5),
                Rect(2, 0, "B2", false, 22.2, 68.8, 40.5, 220.5),
                Rect(5, 0, "B3", false, 67.0, 187.0, 218.8, 261.0),
                Rect(6, 0, "B4", false, 67.0, 187.0, 0.0, 42.3),
                Rect(3, 1, "B5", false, 231.8, 254.1, 46.5, 214.5),
                Rect(4, 2, "B6", false, 0.0, 22.3, 46.5, 214.5),
            ],
            [
                new("B1", 1, 0, 1, new(185.3, 130.5, 0), new(0, 1, 0), new(1, 0, 0), 90, 90, 1, 2, 4.5, 180.0, "SIMPLE", false),
                new("B2", 2, 0, 2, new(68.8, 130.5, 0), new(0, -1, 0), new(-1, 0, 0), 90, 90, 1, 2, 4.5, 180.0, "SIMPLE", false),
                new("B3", 3, 0, 5, new(127.0, 218.8, 0), new(-1, 0, 0), new(0, 1, 0), 90, 90, 1, 2, 4.5, 120.0, "SIMPLE", false),
                new("B4", 4, 0, 6, new(127.0, 42.3, 0), new(1, 0, 0), new(0, -1, 0), 90, 90, 1, 2, 4.5, 120.0, "SIMPLE", false),
                new("B5", 5, 1, 3, new(231.8, 130.5, 0), new(0, 1, 0), new(1, 0, 0), 90, 90, 1, 2, 4.5, 168.0, "SIMPLE", false),
                new("B6", 6, 2, 4, new(22.3, 130.5, 0), new(0, -1, 0), new(-1, 0, 0), 90, 90, 1, 2, 4.5, 168.0, "SIMPLE", false),
            ]);
        var plan = BendSequencePlanner.PlanOptimalSequence(new("L2_04_SIDECAR", tree, Profile, ToolingCatalog.CreateCommercialDefault()));
        Assert.True(plan.AllStepsClear, $"Reason={plan.InfeasibilityReason} | Angle={plan.InfeasibilityAngleDeg} | Hint={plan.InfeasibilityActionHint}");
        Assert.Equal(6, plan.Steps.Count);
        Assert.True(plan.ElapsedMs < 2000);
        Assert.Contains(plan.Stations, s => s.HasLeftHorn && s.HasRightHorn);
    }
}
