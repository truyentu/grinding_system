using System.Diagnostics;
using Pressbrake.Contracts.Dto;
using Pressbrake.Domain;
using Pressbrake.Simulation.Geometry;
using Xunit;

namespace Pressbrake.Simulation.Tests;

public sealed class FoilKinematicsAndSweptCollisionTests
{
    private static readonly MachineProfileState Profile = MachineProfileState.CreateDefaultDualY1Y2("PB-U3", bedLengthMm: 2500.0);
    private static readonly PunchSnapshot StraightPunch = new("PUNCH-STD-86", "Straight 86", 1, 95.0, 1.0, 86.0, 800.0, true, "SEED");
    private static readonly DieSnapshot DieV16 = new("DIE-V16-86", "V16 86", 1, 16.0, 86.0, 2.0, 60.0, 1200.0, true, "SEED");
    private static readonly ToolStationSegmentDto CenterStation = new("ST-1", 1, "PUNCH-STD-86", "DIE-V16-86", 800.0, 900.0, false, 15.0, [500.0, 200.0, 200.0]);

    private static FoilFlangeNodeDto MakeRectFlange(int id, int? parent, string? bendId, bool root, double x0, double x1, double y0, double y1)
    {
        Vec3Dto[] v = [new(x0, y0, 0), new(x1, y0, 0), new(x1, y1, 0), new(x0, y1, 0)];
        return new(id, parent, bendId, root, v, [0, 1, 2, 0, 2, 3], [v[0], v[1], v[1], v[2], v[2], v[3], v[3], v[0]], new(0, 0, 1));
    }

    private static FoilHingeTreeDto BuildLBracketTree(double l1 = 80, double l2 = 60, double w = 200)
    {
        var f0 = MakeRectFlange(0, null, null, true, 0, l1, 0, w);
        var f1 = MakeRectFlange(1, 0, "B1", false, l1, l1 + l2, 0, w);
        var h1 = new FoilHingeJointDto("B1", 1, 0, 1, new(l1, 0.5 * w, 0), new(0, 1, 0), new(1, 0, 0), 90, 90, 1, 2.0, 4.5, w, "SIMPLE", false);
        return new("L_Bracket", 2.0, 0, true, [f0, f1], [h1]);
    }

    private static FoilHingeTreeDto BuildNonParallelHopperTree(bool withCornerRelief = true)
    {
        // Trapezoid base + 1 front hinge along X + 1 skew hinge at 79 deg in XY plane
        Vec3Dto[] bV = [new(0, 0, 0), new(140, 0, 0), new(120, 100, 0), new(20, 100, 0)];
        var f0 = new FoilFlangeNodeDto(0, null, null, true, bV, [0, 1, 2, 0, 2, 3], [bV[0], bV[1], bV[1], bV[2], bV[2], bV[3], bV[3], bV[0]], new(0, 0, 1));
        var f1 = withCornerRelief
            ? MakeRectFlange(1, 0, "B1", false, 15, 115, -36, 0)
            : MakeRectFlange(1, 0, "B1", false, 10, 130, -40, 0);
        // Skew flange along right edge (140,0) -> (120,100) with optional corner relief
        Vec3Dto[] sV = withCornerRelief
            ? [new(136, 20, 0), new(170, 27, 0), new(156, 95, 0), new(122, 88, 0)]
            : [new(140, 0, 0), new(178, 8, 0), new(158, 108, 0), new(120, 100, 0)];
        var f2 = new FoilFlangeNodeDto(2, 0, "B2", false, sV, [0, 1, 2, 0, 2, 3], [sV[0], sV[1], sV[1], sV[2], sV[2], sV[3], sV[3], sV[0]], new(0, 0, 1));
        double axLen = double.Hypot(-20, 100);
        var h1 = new FoilHingeJointDto("B1", 1, 0, 1, new(65, 0, 0), new(1, 0, 0), new(0, -1, 0), 90, 90, 1, 2.0, 4.5, 100, "SIMPLE", false);
        var h2 = new FoilHingeJointDto("B2", 2, 0, 2, new(129, 54, 0), new(-20 / axLen, 100 / axLen, 0), new(100 / axLen, 20 / axLen, 0), 105, 75, 1, 2.0, 3.8, 70, "SIMPLE", false);
        return new("Tapered_Hopper", 2.0, 0, false, [f0, f1, f2], [h1, h2]);
    }

    private static FoilHingeTreeDto BuildReturnLipChannelTree(double webW, double sideH, double lipLen, double partW = 200)
    {
        // Chain: F0(lip) --B1-- F1(side1) --B2-- F2(web) --B3-- F3(side2)
        double x1 = lipLen, x2 = x1 + sideH, x3 = x2 + webW, x4 = x3 + sideH;
        var f0 = MakeRectFlange(0, null, null, true, 0, x1, 0, partW);
        var f1 = MakeRectFlange(1, 0, "B1", false, x1, x2, 0, partW);
        var f2 = MakeRectFlange(2, 1, "B2", false, x2, x3, 0, partW);
        var f3 = MakeRectFlange(3, 2, "B3", false, x3, x4, 0, partW);
        return new("Return_Channel", 2.0, 0, true, [f0, f1, f2, f3], [
            new("B1", 1, 0, 1, new(x1, 0.5 * partW, 0), new(0, 1, 0), new(1, 0, 0), 90, 90, 1, 2.0, 4.5, partW, "SIMPLE", false),
            new("B2", 2, 1, 2, new(x2, 0.5 * partW, 0), new(0, 1, 0), new(1, 0, 0), 90, 90, 1, 2.0, 4.5, partW, "SIMPLE", false),
            new("B3", 3, 2, 3, new(x3, 0.5 * partW, 0), new(0, 1, 0), new(1, 0, 0), 90, 90, 1, 2.0, 4.5, partW, "SIMPLE", false),
        ]);
    }

    [Fact]
    public void HybridRouting_ParallelUsesFast2D_NonParallelHopperUses4Level3DBvh_WithinBudget()
    {
        var lTree = BuildLBracketTree();
        var diagL = SweptAngleCollisionEngine.EvaluateStep(new(
            1, "B1", lTree, new Dictionary<string, double>(), 90.0, 3.0,
            Profile, StraightPunch, DieV16, CenterStation, 60.0, 60.0, 12.0, 1180.0, 1320.0));
        Assert.False(diagL.HasCollision, diagL.DiagnosticMessage);
        Assert.Equal("FAST_2D_PARALLEL", diagL.PathMode);
        Assert.True(diagL.CanExtract, diagL.DiagnosticMessage);
        Assert.Equal("DIE_CONTACT", diagL.ExtractionMode);

        var hopper = BuildNonParallelHopperTree();
        var hopperStation = new ToolStationSegmentDto("ST-BOX", 1, "PUNCH-STD-86", "DIE-V16-86", 1215.0, 65.0, false, 15.0, [50.0, 15.0]);
        var sw = Stopwatch.StartNew();
        var diagH = SweptAngleCollisionEngine.EvaluateStep(new(
            2, "B2", hopper, new Dictionary<string, double> { ["B1"] = 90.0 }, 75.0, 3.0,
            Profile, StraightPunch, DieV16, hopperStation, 90.0, 90.0, 12.0, 1225.0, 1270.0));
        sw.Stop();
        Assert.Equal("BVH_3D_4LEVEL", diagH.PathMode);
        Assert.False(diagH.HasCollision, diagH.DiagnosticMessage);
        Assert.True(sw.ElapsedMilliseconds < 250, $"3D BVH swept step took {sw.ElapsedMilliseconds} ms");

        // Without corner relief on skew hopper walls -> 4-level 3D BVH detects exact SELF collision mid-stroke!
        var selfCollideHopper = BuildNonParallelHopperTree(withCornerRelief: false);
        var diagSelf = SweptAngleCollisionEngine.EvaluateStep(new(
            2, "B2", selfCollideHopper, new Dictionary<string, double> { ["B1"] = 90.0 }, 75.0, 3.0,
            Profile, StraightPunch, DieV16, hopperStation, 90.0, 90.0, 12.0, 1225.0, 1270.0));
        Assert.True(diagSelf.HasCollision);
        Assert.Equal("SELF", diagSelf.CollidingGroup);
    }

    [Fact]
    public void SweptAngleMidStrokeAndOverbend_CatchesPunchBodyCollisionWithExactStopAngle()
    {
        // L4-05 return channel: B1 (lip=45) & B2 (side=65) already folded 90 deg, web=75 -> clears punch at 0 deg, hits PUNCH mid-stroke!
        var tree = BuildReturnLipChannelTree(webW: 75, sideH: 65, lipLen: 45);
        var committed = new Dictionary<string, double> { ["B1"] = 90.0, ["B2"] = 90.0 };
        var diag = SweptAngleCollisionEngine.EvaluateStep(new(
            3, "B3", tree, committed, 90.0, 4.0,
            Profile, StraightPunch, DieV16, CenterStation, 65.0, 65.0, 12.0, 1160.0, 1340.0, Force3DBvh: true));

        Assert.True(diag.HasCollision, diag.DiagnosticMessage);
        Assert.True(diag.CollidingGroup is "PUNCH" or "RAM", $"Expected PUNCH/RAM hit, got {diag.CollidingGroup}: {diag.DiagnosticMessage}");
        Assert.InRange(diag.StopAngleThetaDeg, 5.0, 94.0);
        Assert.NotNull(diag.InterferenceMinMm);
        Assert.NotNull(diag.InterferenceMaxMm);
        Assert.NotEqual("CLEAR", diag.SuggestionCode);

        // Overbend trap (T03-4): tall H=120mm punch, web=84, side=40, lip=20 -> X_tip(90°)=-17mm CLEAR, X_tip(106°)=-6.5mm HITS PUNCH!
        var tallPunch = StraightPunch with { HeightMm = 120.0 };
        var ovTree = BuildReturnLipChannelTree(webW: 84, sideH: 40, lipLen: 20);
        var clearNoOv = SweptAngleCollisionEngine.EvaluateStep(new(
            3, "B3", ovTree, new Dictionary<string, double> { ["B1"] = 90.0, ["B2"] = 90.0 }, 90.0, 0.0,
            Profile, tallPunch, DieV16, CenterStation, 65.0, 65.0, 12.0, 1160.0, 1340.0, Force3DBvh: true));
        var hitOverbend = SweptAngleCollisionEngine.EvaluateStep(new(
            3, "B3", ovTree, new Dictionary<string, double> { ["B1"] = 90.0, ["B2"] = 90.0 }, 90.0, 16.0,
            Profile, tallPunch, DieV16, CenterStation, 65.0, 65.0, 12.0, 1160.0, 1340.0, Force3DBvh: true));
        Assert.False(clearNoOv.HasCollision, clearNoOv.DiagnosticMessage);
        Assert.True(hitOverbend.HasCollision, hitOverbend.DiagnosticMessage);
        Assert.InRange(hitOverbend.StopAngleThetaDeg, 89.5, 106.5);
    }

    [Fact]
    public void PartExtraction_DetectsLockedTrap_WhenWrappedBoxHasClosedEndWallsOnLongPunch()
    {
        // Build wrapped 4-wall return box around straight punch (width 28mm):
        // Base web F0 (x in [0,60], y in [0,180]) + Left wall F1 + Left return lip F2 (overhangs punch!)
        // + Right wall F3 + Right return lip F4 (overhangs punch!) + Front end wall F5 + Back end wall F6!
        var f0 = MakeRectFlange(0, null, null, true, 0, 60, 0, 180);
        var f1 = MakeRectFlange(1, 0, "B1", false, -62, 0, 6, 174);
        var f2 = MakeRectFlange(2, 1, "B2", false, -84, -62, 6, 174);
        var f3 = MakeRectFlange(3, 0, "B3", false, 60, 122, 6, 174);
        var f4 = MakeRectFlange(4, 3, "B4", false, 122, 144, 6, 174);
        var f5 = MakeRectFlange(5, 0, "B5", false, 6, 54, -56, 0);
        var f6 = MakeRectFlange(6, 0, "B6", false, 6, 54, 180, 236);
        var boxTree = new FoilHingeTreeDto("Locked_Box", 2.0, 0, false, [f0, f1, f2, f3, f4, f5, f6], [
            new("B1", 1, 0, 1, new(0, 90, 0), new(0, 1, 0), new(-1, 0, 0), 90, 90, 1, 2, 4.5, 168, "SIMPLE", false),
            new("B2", 2, 1, 2, new(-62, 90, 0), new(0, 1, 0), new(-1, 0, 0), 90, 90, 1, 2, 4.5, 168, "SIMPLE", false),
            new("B3", 3, 0, 3, new(60, 90, 0), new(0, 1, 0), new(1, 0, 0), 90, 90, 1, 2, 4.5, 168, "SIMPLE", false),
            new("B4", 4, 3, 4, new(122, 90, 0), new(0, 1, 0), new(1, 0, 0), 90, 90, 1, 2, 4.5, 168, "SIMPLE", false),
            new("B5", 5, 0, 5, new(30, 0, 0), new(1, 0, 0), new(0, -1, 0), 90, 90, 1, 2, 4.5, 48, "SIMPLE", false),
            new("B6", 6, 0, 6, new(30, 180, 0), new(1, 0, 0), new(0, 1, 0), 90, 90, 1, 2, 4.5, 48, "SIMPLE", false),
        ]);

        var committed = new Dictionary<string, double> { ["B1"] = 90, ["B2"] = 90, ["B4"] = 90, ["B5"] = 90, ["B6"] = 90 };
        var req = new SweptAngleCollisionEngine.SweptStepRequest(
            6, "B3", boxTree, committed, 90.0, 2.0,
            Profile, StraightPunch, DieV16, CenterStation, 60.0, 60.0, 12.0, 1180.0, 1320.0);
        var (canExtract, mode, _, _) = SweptAngleCollisionEngine.CheckPartExtraction(req, 1250.0, 90.0);
        Assert.False(canExtract);
        Assert.Equal("LOCKED_TRAP", mode);
    }

    [Fact]
    public void MachineObstacles_CatchBackgaugeAndThroatFrameCollisions()
    {
        // Long rear flange (460 mm) hits C-frame throat backplate (throatDepth = 400 mm)!
        var longTree = BuildLBracketTree(l1: 60, l2: 460, w: 200);
        var throatHit = SweptAngleCollisionEngine.EvaluateStep(new(
            1, "B1", longTree, new Dictionary<string, double>(), 90.0, 2.0,
            Profile, StraightPunch, DieV16, CenterStation, 300.0, 300.0, 12.0, 1180.0, 1320.0, ThroatDepthMm: 400.0, Force3DBvh: true));
        Assert.True(throatHit.HasCollision, throatHit.DiagnosticMessage);
        Assert.True(throatHit.CollidingGroup == "FRAME", $"Expected FRAME, got {throatHit.CollidingGroup}: {throatHit.DiagnosticMessage}");

        // Downward-folded rear flange hits backgauge finger!
        var downTree = new FoilHingeTreeDto("Z_Down_BG", 2.0, 0, true, [
            MakeRectFlange(0, null, null, true, 0, 80, 0, 200),
            MakeRectFlange(1, 0, "B1", false, 80, 130, 0, 200),
            MakeRectFlange(2, 1, "B2", false, 130, 180, 0, 200),
        ], [
            new("B1", 1, 0, 1, new(80, 100, 0), new(0, 1, 0), new(1, 0, 0), 90, 90, 1, 2, 4.5, 200, "SIMPLE", false),
            new("B2", 2, 1, 2, new(130, 100, 0), new(0, 1, 0), new(1, 0, 0), 90, 90, -1, 2, 4.5, 200, "SIMPLE", false),
        ]);
        var bgHit = SweptAngleCollisionEngine.EvaluateStep(new(
            2, "B1", downTree, new Dictionary<string, double> { ["B2"] = 90.0 }, 90.0, 2.0,
            Profile, StraightPunch, DieV16, CenterStation, 45.0, 45.0, -5.0, 1200.0, 1300.0, Force3DBvh: true));
        Assert.True(bgHit.HasCollision);
        Assert.Equal("BACKGAUGE", bgHit.CollidingGroup);
    }

    [Fact]
    public void DownBendReindex_FlipsSheetFaceDownAndBendsUpward_NeverThroughSolidDie()
    {
        // Z-profile: F0(50) --B1(UP 90°)-- F1(100) --B2(DOWN 90°)-- F2(50)
        var zTree = new FoilHingeTreeDto("Z_Profile_90", 2.0, 0, true, [
            MakeRectFlange(0, null, null, true, 0, 50, 0, 200),
            MakeRectFlange(1, 0, "B1", false, 50, 150, 0, 200),
            MakeRectFlange(2, 1, "B2", false, 150, 200, 0, 200),
        ], [
            new("B1", 1, 0, 1, new(50, 100, 0), new(0, 1, 0), new(1, 0, 0), 90, 90, 1, 2, 4.5, 200, "SIMPLE", false),
            new("B2", 2, 1, 2, new(150, 100, 0), new(0, 1, 0), new(1, 0, 0), 90, 90, -1, 2, 4.5, 200, "SIMPLE", false),
        ]);
        var committed = new Dictionary<string, double> { ["B1"] = 90.0 };
        var pose = FoilKinematicsSolver.ComputeReindexedBendPose(zTree, "B2", committed, 90.0, 1250.0, -1.4, flipPart: false);
        var f2 = pose.Flanges.Single(f => f.FlangeId == 2);
        // Active child flange F2 MUST lift UP (+Y) toward punch, NEVER downward (-Y) through the V-die!
        Assert.True(f2.WorldVertices.Max(v => v.Y) > 25f, $"Expected active DOWN bend flange to lift UP (+Y), got maxY={f2.WorldVertices.Max(v => v.Y)}");
        Assert.True(f2.WorldVertices.Min(v => v.Y) > -5f, $"Active DOWN bend flange plunged into die: minY={f2.WorldVertices.Min(v => v.Y)}");

        // Full swept-angle check via FAST_2D_PARALLEL on B2 clears cleanly without false TABLE/DIE crash
        var diag = SweptAngleCollisionEngine.EvaluateStep(new(
            2, "B2", zTree, committed, 90.0, 2.0,
            Profile, StraightPunch, DieV16, CenterStation, 50.0, 50.0, 12.0, 1180.0, 1320.0));
        Assert.Equal("FAST_2D_PARALLEL", diag.PathMode);
        Assert.False(diag.HasCollision, diag.DiagnosticMessage);
    }

    [Fact]
    public void Fast2DParallel_CatchesMidStrokePunchCollision_AndActiveFlangeAcutePunchBodyHit()
    {
        // 1. FAST_2D_PARALLEL (Force3DBvh=false) must catch L4-05 mid-stroke punch-back hit in < 50 ms
        var tree = BuildReturnLipChannelTree(webW: 75, sideH: 65, lipLen: 45);
        var committed = new Dictionary<string, double> { ["B1"] = 90.0, ["B2"] = 90.0 };
        var diag2d = SweptAngleCollisionEngine.EvaluateStep(new(
            3, "B3", tree, committed, 90.0, 4.0,
            Profile, StraightPunch, DieV16, CenterStation, 65.0, 65.0, 12.0, 1160.0, 1340.0, Force3DBvh: false));
        Assert.Equal("FAST_2D_PARALLEL", diag2d.PathMode);
        Assert.True(diag2d.HasCollision, diag2d.DiagnosticMessage);
        Assert.True(diag2d.CollidingGroup is "PUNCH" or "RAM", diag2d.DiagnosticMessage);
        Assert.InRange(diag2d.StopAngleThetaDeg, 5.0, 94.0);

        // 2. Active adjacent flange bent acutely to beta=40° (theta=140°) hits fat straight 86° punch body (both 2D & 3D BVH)!
        var acuteL = BuildLBracketTree(l1: 80, l2: 80, w: 200);
        var acuteHit3d = SweptAngleCollisionEngine.EvaluateStep(new(
            1, "B1", acuteL, new Dictionary<string, double>(), 140.0, 2.0,
            Profile, StraightPunch, DieV16, CenterStation, 80.0, 80.0, 12.0, 1180.0, 1320.0, Force3DBvh: true));
        Assert.True(acuteHit3d.HasCollision, acuteHit3d.DiagnosticMessage);
        Assert.Equal("PUNCH", acuteHit3d.CollidingGroup);
    }
}
