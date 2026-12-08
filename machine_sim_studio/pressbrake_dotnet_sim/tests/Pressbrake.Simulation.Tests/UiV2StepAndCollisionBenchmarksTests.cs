using Pressbrake.Contracts.Dto;
using Pressbrake.Domain;
using Pressbrake.Simulation.Geometry;
using Xunit;

namespace Pressbrake.Simulation.Tests;

public sealed class UiV2StepAndCollisionBenchmarksTests
{
    private static readonly PunchSnapshot DemoPunch = new("PUNCH-STD-86", "Std 86", 1, 86.0, 1.0, 100.0, 800.0, true, "SEED");
    private static readonly DieSnapshot DemoDie = new("DIE-V24-88", "V24 88", 1, 24.0, 88.0, 2.0, 60.0, 1200.0, true, "SEED");
    private static readonly MachineProfileState DemoProfile = MachineProfileState.CreateDefaultDualY1Y2("PB-G2");

    [Fact]
    public void Gb02_StepUnfolder_UnfoldsCanonical3MmUChannelWithin0p05Mm_HandlesAcuteAndReturnLips_AndRejectsSolids()
    {
        // Canonical GB-02 U-channel: outer 50mm x 100mm x 50mm, t=3.0mm, Ri=2.0mm, Ro=5.0mm, L=200mm
        var uChannel3Mm = new (double X, double Y)[]
        {
            (0.0, 50.0), (0.0, 0.0), (100.0, 0.0), (100.0, 50.0),
            (97.0, 50.0), (97.0, 3.0), (3.0, 3.0), (3.0, 50.0),
        };
        string uStep = StepSheetMetalUnfolder.BuildExtrudedPolygonStep(
            uChannel3Mm, 200.0, "U_Channel_100x50x3mm", [2.0, 5.0]);

        var ok = StepSheetMetalUnfolder.UnfoldStepContent(uStep, "U_Channel_100x50x3mm.step", kFactor: 0.44);
        Assert.True(ok.Ok);
        Assert.Null(ok.ErrorCode);
        Assert.Equal(3.0, ok.ThicknessMm, 2);
        Assert.Equal(200.0, ok.FlatWidthMm, 2);
        Assert.Equal(2, ok.DetectedBends.Count);
        Assert.All(ok.DetectedBends, b =>
        {
            Assert.InRange(b.BendAngleDeg, 89.95, 90.05);
            Assert.Equal("UP", b.Direction);
        });

        // Analytical truth: straight tangent legs = 45 + 90 + 45 = 180.0 mm
        // BA per 90° bend = (pi/2) * (2.0 + 0.44 * 3.0) = 5.2150438 mm -> flat = 190.4301 mm
        double expectedBa = (Math.PI * 0.5) * (2.0 + 0.44 * 3.0);
        double expectedFlatMm = 45.0 + 90.0 + 45.0 + 2.0 * expectedBa;
        Assert.InRange(Math.Abs(ok.FlatLengthMm - expectedFlatMm), 0.0, 0.05);
        Assert.NotNull(ok.GeneratedPart);
        Assert.Equal(2, ok.GeneratedPart!.Bends.Count);

        // Acute 45.0 deg bend + "PINCH_GUARD" filename must NOT false-trigger INCH scaling (25.4x)
        double ang = 135.0 * Math.PI / 180.0, c = Math.Cos(ang), s = Math.Sin(ang);
        double p2x = 80.0 + 60.0 * c, p2y = 60.0 * s;
        string acuteStep = StepSheetMetalUnfolder.BuildExtrudedPolygonStep(
            [(0.0, -1.0), (82.414214, -1.0), (p2x + s, p2y - c), (p2x - s, p2y + c), (77.585786, 1.0), (0.0, 1.0)],
            150.0, "PINCH_GUARD_ACUTE45", [2.0, 4.0]);
        var acuteOk = StepSheetMetalUnfolder.UnfoldStepContent(acuteStep, "PINCH_GUARD_ACUTE45.step", kFactor: 0.44);
        Assert.True(acuteOk.Ok);
        Assert.Equal(2.0, acuteOk.ThicknessMm, 2);
        Assert.Single(acuteOk.DetectedBends);
        Assert.InRange(acuteOk.DetectedBends[0].BendAngleDeg, 44.95, 45.05);

        // 4-bend Return C-channel: disconnected coplanar top return lips MUST stay distinct (4 x 90.0° UP)
        string retCStep = StepSheetMetalUnfolder.BuildExtrudedPolygonStep(
            [(-60, 0), (60, 0), (60, 50), (35, 50), (35, 48), (58, 48), (58, 2), (-58, 2), (-58, 48), (-35, 48), (-35, 50), (-60, 50)],
            200.0, "Return_C_Channel", [2.0, 4.0]);
        var retCOk = StepSheetMetalUnfolder.UnfoldStepContent(retCStep, "Return_C_Channel.step", kFactor: 0.44);
        Assert.True(retCOk.Ok);
        Assert.Equal(4, retCOk.DetectedBends.Count);
        Assert.All(retCOk.DetectedBends, b =>
        {
            Assert.InRange(b.BendAngleDeg, 89.95, 90.05);
            Assert.Equal("UP", b.Direction);
        });

        // Negative 1: Solid 50x50x50 mm cube -> ERR_NON_SHEET_METAL
        string cubeStep = StepSheetMetalUnfolder.BuildExtrudedPolygonStep(
            [(0.0, 0.0), (50.0, 0.0), (50.0, 50.0), (0.0, 50.0)], 50.0, "Solid_Cube_50");
        var badCube = StepSheetMetalUnfolder.UnfoldStepContent(cubeStep, "Solid_Cube_50.step");
        Assert.False(badCube.Ok);
        Assert.Equal(StepUnfoldResultDto.NonSheetMetalErrorCode, badCube.ErrorCode);
        Assert.Null(badCube.GeneratedPart);

        // Negative 2: Non-uniform stepped machined L-block (t1=3mm, t2=12mm) -> ERR_NON_SHEET_METAL
        string steppedStep = StepSheetMetalUnfolder.BuildExtrudedPolygonStep(
            [(0.0, 80.0), (0.0, 0.0), (120.0, 0.0), (120.0, 12.0), (3.0, 12.0), (3.0, 80.0)],
            150.0, "Stepped_Machined_Block");
        var badStepped = StepSheetMetalUnfolder.UnfoldStepContent(steppedStep, "Stepped_Machined_Block.step");
        Assert.False(badStepped.Ok);
        Assert.Equal(StepUnfoldResultDto.NonSheetMetalErrorCode, badStepped.ErrorCode);

        // Negative 3: Corrupt/non-STEP payload -> ERR_INVALID_STEP_GEOMETRY
        var badRaw = StepSheetMetalUnfolder.UnfoldStepContent("NOT A STEP FILE", "broken.step");
        Assert.False(badRaw.Ok);
        Assert.Equal(StepSheetMetalUnfolder.InvalidStepErrorCode, badRaw.ErrorCode);
    }

    [Fact]
    public void Gb03_MultiStationCollisionEvaluator_Detects4BendReturnCollision_AndSwapResolvesToClear()
    {
        var punches = new Dictionary<string, PunchSnapshot> { [DemoPunch.PunchId] = DemoPunch };
        var dies = new Dictionary<string, DieSnapshot> { [DemoDie.DieId] = DemoDie };

        var badOrderBends = new[]
        {
            new BendStepDto(1, 90.0, 400.0, 70.0, 0.0, 800.0, 1200.0, 35.0, 10.0, 200, 0.0, 0.0, null, null, 1, "C=2;DIR=UP;FLIP=0;ST=1;LEG=70.00", null),
            new BendStepDto(2, 90.0, 400.0, 200.0, 0.0, 800.0, 1200.0, 35.0, 10.0, 200, 0.0, 0.0, null, null, 1, "C=3;DIR=UP;FLIP=0;ST=1;LEG=200.00", null),
            new BendStepDto(3, 90.0, 400.0, 30.0, 0.0, 800.0, 1200.0, 35.0, 10.0, 200, 0.0, 0.0, null, null, 1, "C=1;DIR=UP;FLIP=0;ST=1;LEG=30.00", null),
            new BendStepDto(4, 90.0, 400.0, 70.0, 0.0, 800.0, 1200.0, 35.0, 10.0, 200, 0.0, 0.0, null, null, 1, "C=4;DIR=UP;FLIP=0;ST=1;LEG=70.00", null),
        };
        var collidingPart = new PartProgramDto(
            "PART-BOX-4", "Return Box 4-Bend", 1, "MAT-S235-3MM", 2.0,
            DemoPunch.PunchId, DemoDie.DieId, "VI", false, badOrderBends);

        var evalBad = MultiStationCollisionEvaluator.EvaluateSequence(collidingPart, DemoProfile, punches, dies);
        Assert.False(evalBad.AllStepsClear);
        Assert.False(evalBad.AutoStartPermitted);
        Assert.True(evalBad.FirstCollisionStep >= 3);
        Assert.Contains(evalBad.Steps, s => s.HasCollision && s.CollisionCode is "COLLISION_UPPER_BEAM" or "COLLISION_PUNCH_BODY");

        var afterSwap1 = MultiStationCollisionEvaluator.ApplySequenceMutation(collidingPart, DemoProfile, evalBad.Stations, "SWAP", 1, 3);
        var afterSwap2 = MultiStationCollisionEvaluator.ApplySequenceMutation(afterSwap1, DemoProfile, evalBad.Stations, "SWAP", 2, 4);
        var evalClear = MultiStationCollisionEvaluator.EvaluateSequence(afterSwap2, DemoProfile, punches, dies, evalBad.Stations);

        Assert.True(evalClear.AllStepsClear);
        Assert.True(evalClear.AutoStartPermitted);
        Assert.Equal(0, evalClear.FirstCollisionStep);
        Assert.All(evalClear.Steps, s => Assert.False(s.HasCollision));

        var shortStation = new[]
        {
            new ToolStationSegmentDto("ST-SHORT", 1, DemoPunch.PunchId, DemoDie.DieId, 500.0, 200.0, false, 10.0, [200.0])
        };
        var evalShort = MultiStationCollisionEvaluator.EvaluateSequence(afterSwap2, DemoProfile, punches, dies, shortStation);
        Assert.False(evalShort.AllStepsClear);
        Assert.Equal("TOOL_STATION_TOO_SHORT", evalShort.Steps[0].CollisionCode);
    }
}
