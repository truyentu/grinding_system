using Pressbrake.Contracts.Dto;
using Pressbrake.Domain;
using Pressbrake.Simulation.Geometry;
using Xunit;

namespace Pressbrake.Simulation.Tests;

/// <summary>
/// Round-2 regression tests for <see cref="MultiStationCollisionEvaluator"/>:
/// verifies that station overlap (<c>STATION_OVERLAP</c>) is evaluated strictly within each
/// <c>SetupNumber</c> rather than falsely across independent setups mounted separately on the bed.
/// </summary>
public sealed class ToolingU7MultiSetupRegressionTests
{
    private static readonly PunchSnapshot StdPunch = new("AMADA-AFH-GOOSE86-H120", "Goose 86", 1, 86.0, 0.8, 120.0, 450.0, true, "SEED");
    private static readonly DieSnapshot StdDie = new("AMADA-DIE-V16-85-H60", "V16 85", 1, 16.0, 85.0, 2.0, 60.0, 480.0, true, "SEED");
    private static readonly MachineProfileState Bed1250 = MachineProfileState.CreateDefaultDualY1Y2("PB-1250") with { BedLengthMm = 1250.0 };

    private static PartProgramDto BuildTwoBendClearPart() => new(
        "PART-MS-REG", "Multi-Setup Regression Part", 1, "MAT-S235-3MM", 2.0,
        StdPunch.PunchId, StdDie.DieId, "VI", false,
        [
            new BendStepDto(1, 90.0, 240.0, 40.0, 0.0, 120.0, 300.0, 35.0, 10.0, 200, 0, 0, null, null, 1, "C=1;DIR=UP;FLIP=0;ST=1;LEG=40.00", null),
            new BendStepDto(2, 90.0, 240.0, 140.0, 0.0, 120.0, 300.0, 35.0, 10.0, 200, 0, 0, null, null, 1, "C=2;DIR=UP;FLIP=0;ST=1;LEG=140.00", null),
        ]);

    [Fact]
    public void EvaluateSequence_FourStationsAcrossTwoSetups_DoesNotRaiseFalseInterSetupOverlap()
    {
        var punches = new Dictionary<string, PunchSnapshot> { [StdPunch.PunchId] = StdPunch };
        var dies = new Dictionary<string, DieSnapshot> { [StdDie.DieId] = StdDie };
        var part = BuildTwoBendClearPart();

        // Setup 1: S1 [90..340], S2 [400..750], S3 [810..1160] (valid on 1250 mm bed)
        // Setup 2: S4 [450..800] (centered at z=625 mm — shares Z coordinates with S2, but in a separate Setup!)
        ToolStationSegmentDto[] stations =
        [
            new("ST-1", 1, StdPunch.PunchId, StdDie.DieId, 90.0, 250.0, false, 25.0, [250.0]),
            new("ST-2", 2, StdPunch.PunchId, StdDie.DieId, 400.0, 350.0, false, 25.0, [350.0]),
            new("ST-3", 3, StdPunch.PunchId, StdDie.DieId, 810.0, 350.0, false, 25.0, [350.0]),
            new("ST-4", 4, StdPunch.PunchId, StdDie.DieId, 450.0, 350.0, false, 25.0, [350.0]),
        ];
        var setupMap = new Dictionary<int, int> { [1] = 1, [2] = 1, [3] = 1, [4] = 2 };

        var eval = MultiStationCollisionEvaluator.EvaluateSequence(part, Bed1250, punches, dies, stations, setupMap);

        Assert.True(eval.AllStepsClear, $"Expected no false overlap across setups, got step1={eval.Steps[0].CollisionCode}");
        Assert.Equal(0, eval.FirstCollisionStep);
        Assert.All(eval.Steps, s =>
        {
            Assert.False(s.HasCollision);
            Assert.NotEqual("STATION_OVERLAP", s.CollisionCode);
            Assert.NotEqual("TOOL_STATION", s.CollidingElement);
        });
    }

    [Fact]
    public void EvaluateSequence_TwoOverlappingStationsInSameSetup_StillBlocksWithStationOverlap()
    {
        var punches = new Dictionary<string, PunchSnapshot> { [StdPunch.PunchId] = StdPunch };
        var dies = new Dictionary<string, DieSnapshot> { [StdDie.DieId] = StdDie };
        var part = BuildTwoBendClearPart();

        // S1 [100..450] and S2 [350..700] BOTH belong to Setup 1 -> genuine physical overlap!
        ToolStationSegmentDto[] stations =
        [
            new("ST-1", 1, StdPunch.PunchId, StdDie.DieId, 100.0, 350.0, false, 25.0, [350.0]),
            new("ST-2", 2, StdPunch.PunchId, StdDie.DieId, 350.0, 350.0, false, 25.0, [350.0]),
        ];
        var setupMap = new Dictionary<int, int> { [1] = 1, [2] = 1 };

        var eval = MultiStationCollisionEvaluator.EvaluateSequence(part, Bed1250, punches, dies, stations, setupMap);

        Assert.False(eval.AllStepsClear);
        Assert.False(eval.AutoStartPermitted);
        Assert.Equal(1, eval.FirstCollisionStep);
        Assert.All(eval.Steps, s =>
        {
            Assert.True(s.HasCollision);
            Assert.Equal("STATION_OVERLAP", s.CollisionCode);
            Assert.Equal("TOOL_STATION", s.CollidingElement);
        });
    }

    [Fact]
    public void EvaluateSequence_OverlapOnlyInSetup2_BlocksSetup2StepWithoutFlaggingSetup1Step()
    {
        var punches = new Dictionary<string, PunchSnapshot> { [StdPunch.PunchId] = StdPunch };
        var dies = new Dictionary<string, DieSnapshot> { [StdDie.DieId] = StdDie };
        var part = new PartProgramDto(
            "PART-MS-ISO", "Isolated Setup Overlap", 1, "MAT-S235-3MM", 2.0,
            StdPunch.PunchId, StdDie.DieId, "VI", false,
            [
                new BendStepDto(1, 90.0, 240.0, 40.0, 0.0, 120.0, 300.0, 35.0, 10.0, 200, 0, 0, null, null, 1, "C=1;DIR=UP;FLIP=0;ST=1;LEG=40.00", null),
                new BendStepDto(2, 90.0, 240.0, 140.0, 0.0, 120.0, 300.0, 35.0, 10.0, 200, 0, 0, null, null, 1, "C=2;DIR=UP;FLIP=0;ST=2;LEG=140.00", null),
            ]);

        ToolStationSegmentDto[] stations =
        [
            new("ST-1", 1, StdPunch.PunchId, StdDie.DieId, 450.0, 350.0, false, 25.0, [350.0]),
            new("ST-2", 2, StdPunch.PunchId, StdDie.DieId, 100.0, 350.0, false, 25.0, [350.0]),
            new("ST-3", 3, StdPunch.PunchId, StdDie.DieId, 300.0, 350.0, false, 25.0, [350.0]),
        ];
        var setupMap = new Dictionary<int, int> { [1] = 1, [2] = 2, [3] = 2 };

        var eval = MultiStationCollisionEvaluator.EvaluateSequence(part, Bed1250, punches, dies, stations, setupMap);

        Assert.False(eval.AllStepsClear);
        Assert.False(eval.Steps[0].HasCollision);
        Assert.True(eval.Steps[1].HasCollision);
        Assert.Equal("STATION_OVERLAP", eval.Steps[1].CollisionCode);
        Assert.Equal("TOOL_STATION", eval.Steps[1].CollidingElement);
    }
}
