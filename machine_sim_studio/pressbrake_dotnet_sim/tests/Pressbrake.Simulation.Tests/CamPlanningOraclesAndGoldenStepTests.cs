using System.Diagnostics;
using Pressbrake.Contracts.Dto;
using Pressbrake.Domain;
using Pressbrake.Simulation.Geometry;
using Pressbrake.Simulation.Geometry.Planning;
using Xunit;

namespace Pressbrake.Simulation.Tests;

public sealed class CamPlanningOraclesAndGoldenStepTests
{
    private static readonly MachineProfileState Profile = MachineProfileState.CreateDefaultDualY1Y2("PB-CAMB", bedLengthMm: 2500.0);

    private static FoilFlangeNodeDto Rect(int id, int? parent, string? bendId, bool root, double x0, double x1, double y0, double y1)
    {
        Vec3Dto[] v = [new(x0, y0, 0), new(x1, y0, 0), new(x1, y1, 0), new(x0, y1, 0)];
        return new(id, parent, bendId, root, v, [0, 1, 2, 0, 2, 3], [v[0], v[1], v[1], v[2], v[2], v[3], v[3], v[0]], new(0, 0, 1));
    }

    private static string FindGoldenStep(string fileName)
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir is not null)
        {
            string p = Path.Combine(dir.FullName, "machine_sim_studio", "backend", "tests", "golden_step", "parts", fileName);
            if (File.Exists(p)) return p;
            dir = dir.Parent;
        }
        throw new FileNotFoundException(fileName);
    }

    [Fact]
    public void Oracle_T05_1_And_T05_5_VerlindenMultiStationZLayout_360To340_AndCommonShutHeightReject()
    {
        // T05-1 (P25_Verlinden2007 p.10): w1=100,l1=90,r1=70; w2=80,l2=80,r2=50; seq=[1,2,1]
        var st1 = new MultiStationZLayoutOptimizer.StationInput(1, 100, 90, 70, 120, 60, 40, 500, 133);
        var st2 = new MultiStationZLayoutOptimizer.StationInput(2, 80, 80, 50, 120, 60, 30, 500, 133);
        var byId = new Dictionary<int, MultiStationZLayoutOptimizer.StationInput> { [1] = st1, [2] = st2 };
        int[] seq = [1, 2, 1];

        var (z21, _, _) = MultiStationZLayoutOptimizer.PlaceOrder([2, 1], byId, 2500, centerOnBed: false);
        Assert.Equal(120.0, z21[2], 6);
        Assert.Equal(300.0, z21[1], 6);
        Assert.Equal(360.0, MultiStationZLayoutOptimizer.ComputeWalkDistance(seq, z21), 6);

        var opt = MultiStationZLayoutOptimizer.Optimize([st1, st2], seq, 2500, enforceCenterAnchorEnumC: false, centerOnBed: false);
        Assert.True(opt.Ok);
        Assert.Equal([1, 2], opt.StationOrder);
        Assert.Equal(140.0, opt.ZCenterByStationId[1], 6);
        Assert.Equal(310.0, opt.ZCenterByStationId[2], 6);
        Assert.Equal(340.0, opt.TotalOperatorWalkMm, 6);

        // T05-5: Mismatched Common Shut-Height (120+60=180 vs 160+60=220) MUST be rejected!
        var stBad = st2 with { PunchHeightMm = 160.0 };
        var rej = MultiStationZLayoutOptimizer.Optimize([st1, stBad], seq, 2500);
        Assert.False(rej.Ok);
        Assert.False(rej.CommonShutHeightValid);
        Assert.Equal("MISMATCHED_COMMON_SHUT_HEIGHT", rej.ErrorCode);

        // Multi-start INS/GPI/API for n = 9 stations (> 8) completes cleanly
        var nine = Enumerable.Range(1, 9).Select(i =>
            new MultiStationZLayoutOptimizer.StationInput(i, 120 + i * 5, 25, 25, 120, 60, 20 + i * 5, 500, 120)).ToArray();
        var nineRes = MultiStationZLayoutOptimizer.Optimize(nine, [1, 5, 2, 9, 3, 5, 8, 4, 6, 7], 3000, enforceCenterAnchorEnumC: true);
        Assert.True(nineRes.Ok, nineRes.ErrorMessage);
        Assert.Equal("MULTI_START_INS_GPI_API", nineRes.SolverMode);
    }

    [Fact]
    public void Oracle_T05_2_T05_3_T05_4_HornBox350SegmentationDp_AndCFeatureQueryAndDxfExtraction()
    {
        // T05-2: W_box=350, c_side=3 -> [340, 344], Core stock -> 4 segs [200, 100, 25, 15] = 340 mm
        var rCore = ToolSegmentationDp.SynthesizeBoxWindow(340, 344, ToolingCatalog.CoreStandardStock, useHorns: false);
        Assert.True(rCore.Ok);
        Assert.Equal(4, rCore.SegmentCount);
        Assert.Equal(340, rCore.TotalLengthMm);
        Assert.Equal([200.0, 100.0, 25.0, 15.0], rCore.Pieces.Select(p => p.LengthMm).ToArray());

        // T05-3: W_box=350, LeftHorn=100 + RightHorn=100, EU stock -> [100H, 100, 40, 100H] = 340 mm
        var rHorn = ToolSegmentationDp.SynthesizeBoxWindow(340, 344, ToolingCatalog.EuStandardStock, useHorns: true, hornLengthMm: 100);
        Assert.True(rHorn.Ok);
        Assert.True(rHorn.HasLeftHorn && rHorn.HasRightHorn);
        Assert.Equal(340, rHorn.TotalLengthMm);
        Assert.Equal(["LEFT_HORN", "STD", "STD", "RIGHT_HORN"], rHorn.Pieces.Select(p => p.Kind).ToArray());
        Assert.Equal([100.0, 100.0, 40.0, 100.0], rHorn.Pieces.Select(p => p.LengthMm).ToArray());

        // T05-4 (P23 Fig. 1 p.2): interference X in [-10, -2.1213], Y in [46.3887, 54.9744]
        var goose = ToolingCatalog.CreateCommercialDefault().FindById("PUNCH-GOOSE-H170")!;
        Assert.True(ToolingDxfCFeatureExtractor.QueryCFeatureClears(goose.CFeatures[0], false, -10.0, -2.1213, 46.3887, 54.9744));
        Assert.False(ToolingDxfCFeatureExtractor.QueryCFeatureClears(goose.CFeatures[0], true, -10.0, -2.1213, 46.3887, 54.9744));
        // Flipped orientation clears mirrored +X interference [2.1213, 10.0]
        Assert.True(ToolingDxfCFeatureExtractor.QueryCFeatureClears(goose.CFeatures[0], true, 2.1213, 10.0, 46.3887, 54.9744));

        // 2D Gooseneck polygon contour -> automatic C-Feature extraction
        Point2DDto[] dxfPoly =
        [
            new(0, 0), new(10, 18), new(16, 22), new(16, 100), new(22, 105), new(22, 120),
            new(-22, 120), new(-22, 105), new(5, 96), new(5, 22), new(-10, 18)
        ];
        var extracted = ToolingDxfCFeatureExtractor.ExtractFromContour2D(dxfPoly, out double h, out _, out _);
        Assert.Equal(120.0, h, 1);
        Assert.Contains(extracted, f => f.CSide == -1 && f.CDepthMm >= 4.0 && f.CLowMm <= 26.0 && f.CHighMm >= 90.0);
    }

    [Fact]
    public void Oracle_T04_1_To_T04_5_DeVinTolerancePruning_Ong33Pct_BackgaugeSpread_AndP19Channel213()
    {
        var errs = new TolerancePruningEngine.ProcessErrorSpec(0.20, 0.10, 0.50);
        // T04-1: PASS (+0.0818 mm)
        var c1 = TolerancePruningEngine.EvaluateBackwardStep(0.30, 0.50, 50.0, errs);
        Assert.True(c1.Feasible);
        Assert.InRange(c1.Tol3MinRequiredMm, 0.1999, 0.2001);
        Assert.InRange(c1.Tol1RemainingPrevMm, 0.0813, 0.0823);
        // T04-2: PRUNE (-0.0182 mm)
        var c2 = TolerancePruningEngine.EvaluateBackwardStep(0.30, 0.40, 50.0, errs);
        Assert.False(c2.Feasible);
        // T04-3: PRUNE (tol3 = 0.15 < 0.20)
        var c3 = TolerancePruningEngine.EvaluateBackwardStep(0.15, 1.00, 50.0, errs);
        Assert.False(c3.Feasible);

        // Ong 1997 33% operator-side rule (>67% rear => M = 0; 100% operator => M = 1)
        Assert.Equal(0.0, BackgaugeCpfPlanner.ComputeOngOperatorMassMembership(0.32));
        Assert.Equal(0.0, BackgaugeCpfPlanner.ComputeOngOperatorMassMembership(0.33));
        Assert.True(BackgaugeCpfPlanner.ComputeOngOperatorMassMembership(0.50) > 0.20);
        Assert.Equal(1.0, BackgaugeCpfPlanner.ComputeOngOperatorMassMembership(1.00));

        // T04-4: 2-point backgauge spread |Z2 - Z1| >= max(0.45 * 1000, 60) = 450 mm
        var bgCfg = new BackgaugeCpfPlanner.BackgaugeConfig(FingerHalfWidthMm: 12.0, BedLengthMm: 2500.0);
        Assert.True(BackgaugeCpfPlanner.TryPlaceTwoFingers(0.0, 1000.0, 1000.0, 450.0, bgCfg, out double z1, out double z2, out _));
        Assert.True(z2 - z1 >= 450.0, $"Spread {z2 - z1} < 450 mm");

        // T04-5 (P19_WangBourne1997): 3-bend parallel channel (-, +, +) where all bends fit die table -> forward MUST be (B2, B1, B3)!
        var p19Tree = new FoilHingeTreeDto("P19_Channel", 2.0, 0, true,
            [Rect(0, null, null, true, 0, 35, 0, 200), Rect(1, 0, "B1", false, 35, 80, 0, 200),
             Rect(2, 1, "B2", false, 80, 112, 0, 200), Rect(3, 2, "B3", false, 112, 134, 0, 200)],
            [new("B1", 1, 0, 1, new(35, 100, 0), new(0, 1, 0), new(1, 0, 0), 90, 90, -1, 2, 4.3, 200, "SIMPLE", false),
             new("B2", 2, 1, 2, new(80, 100, 0), new(0, 1, 0), new(1, 0, 0), 90, 90, +1, 2, 4.3, 200, "SIMPLE", false),
             new("B3", 3, 2, 3, new(112, 100, 0), new(0, 1, 0), new(1, 0, 0), 90, 90, +1, 2, 4.3, 200, "SIMPLE", false)]);
        var planP19 = BendSequencePlanner.PlanOptimalSequence(new(
            "P19-CH", p19Tree, Profile, ToolingCatalog.CreateCommercialDefault()));
        Assert.True(planP19.AllStepsClear, planP19.InfeasibilityReason);
        Assert.Equal(["B2", "B1", "B3"], planP19.Steps.Select(s => s.BendId).ToArray());
    }

    [Fact]
    public void GoldenStep_L4_05_MidStrokeTrap_AutoResolves3Of3ClearViaHollowCFeatureGooseneck_Under2Sec()
    {
        // L4_05: web=65, side=65, return lip=45 (straight punch hits on Step 3; real hollow C-Feature Gooseneck solves 3/3 CLEAR!)
        var l405Tree = new FoilHingeTreeDto("L4_05_Trap", 2.0, 0, true,
            [Rect(0, null, null, true, 0, 65, 0, 240), Rect(1, 0, "B1", false, 65, 130, 0, 240),
             Rect(2, 1, "B2", false, 130, 195, 0, 240), Rect(3, 2, "B3", false, 195, 240, 0, 240)],
            [new("B1", 1, 0, 1, new(65, 120, 0), new(0, 1, 0), new(1, 0, 0), 90, 90, 1, 2, 4.3, 240, "SIMPLE", false),
             new("B2", 2, 1, 2, new(130, 120, 0), new(0, 1, 0), new(1, 0, 0), 90, 90, 1, 2, 4.3, 240, "SIMPLE", false),
             new("B3", 3, 2, 3, new(195, 120, 0), new(0, 1, 0), new(1, 0, 0), 90, 90, 1, 2, 4.3, 240, "SIMPLE", false)]);

        // Confirm straight punch fails in naive order B1->B2->B3
        var cat = ToolingCatalog.CreateCommercialDefault();
        var stdPunch = cat.FindById("PUNCH-STD-86")!;
        var dieV16 = cat.FindById("DIE-V16-85")!;
        var stStd = new ToolStationSegmentDto("ST-1", 1, stdPunch.ToolId, dieV16.ToolId, 1000, 500, false, 0, [500]);
        var hitStraight = SweptAngleCollisionEngine.EvaluateStep(new(
            3, "B3", l405Tree, new Dictionary<string, double> { ["B1"] = 90, ["B2"] = 90 }, 90, 3,
            Profile, ToolingCatalog.ToPunchSnapshot(stdPunch), ToolingCatalog.ToDieSnapshot(dieV16), stStd,
            65, 65, 10, 1150, 1350, PunchCatalog: stdPunch, DieCatalog: dieV16));
        Assert.True(hitStraight.HasCollision, "Straight punch must hit L4_05 return channel!");

        // Now run full CAM Compute Sequence -> must solve 3/3 CLEAR in < 2000 ms using Gooseneck C-Feature!
        var sw = Stopwatch.StartNew();
        var plan = BendSequencePlanner.PlanOptimalSequence(new("L4_05", l405Tree, Profile, cat));
        sw.Stop();
        Assert.True(sw.ElapsedMilliseconds < 2000, $"Planner took {sw.ElapsedMilliseconds} ms");
        Assert.True(plan.AllStepsClear, $"Expected 3/3 CLEAR, got: {plan.InfeasibilityReason}");
        Assert.Equal(3, plan.Steps.Count);
        Assert.Contains(plan.Stations, s => s.CFeatures.Count > 0);
        Assert.True(plan.CommonShutHeightValid);

        // Also test directly from actual Golden .STEP file L4_05_Trap_MidStroke_PunchBack_Collision_2mm.step
        string stepText = File.ReadAllText(FindGoldenStep("L4_05_Trap_MidStroke_PunchBack_Collision_2mm.step"));
        var unfold = StepSheetMetalUnfolder.UnfoldStepContent(stepText, "L4_05_Trap_MidStroke_PunchBack_Collision_2mm.step", 0.44, 16.0, "MAT-S235-3MM", "PUNCH-STD-86", "DIE-V16-85");
        Assert.True(unfold.Ok && unfold.FoilTree is not null);
        var filePlan = BendSequencePlanner.PlanOptimalSequence(new("L4_05_FILE", unfold.FoilTree!, Profile, cat));
        Assert.True(filePlan.AllStepsClear, filePlan.InfeasibilityReason);
        Assert.Equal(unfold.FoilTree!.Hinges.Count, filePlan.Steps.Count);
    }

    [Fact]
    public void GoldenStep_L1_05_ZProfile_L2_01_BoxHorns_And_L2_03_TaperedHopper_AllSolveUnder2Sec()
    {
        var cat = ToolingCatalog.CreateCommercialDefault();

        // 1. L1_05 Z-Profile from real Golden .STEP file
        var uZ = StepSheetMetalUnfolder.UnfoldStepContent(
            File.ReadAllText(FindGoldenStep("L1_05_Z_Profile_90deg_2mm.step")),
            "L1_05_Z_Profile_90deg_2mm.step", 0.44, 16.0, "MAT-S235-3MM", "PUNCH-STD-86", "DIE-V16-85");
        Assert.True(uZ.Ok && uZ.FoilTree is not null);
        var pZ = BendSequencePlanner.PlanOptimalSequence(new("L1_05", uZ.FoilTree!, Profile, cat));
        Assert.True(pZ.AllStepsClear, pZ.InfeasibilityReason);
        Assert.True(pZ.ElapsedMs < 2000);
        Assert.Contains(LocalCollisionPatternDetector.PatternZ, pZ.DetectedPatterns);
        Assert.All(pZ.Steps, s => Assert.True(s.Backgauge.Z2Mm - s.Backgauge.Z1Mm >= 60.0));

        // 2. 4-Wall Box (L2_01 geometry: 160x120 base, 4 walls 90 deg UP, t=2mm) -> Horn segmentation fits inside walls!
        var boxTree = new FoilHingeTreeDto("L2_01_Box4Wall", 2.0, 0, false,
            [Rect(0, null, null, true, 0, 160, 0, 120),
             Rect(1, 0, "B1", false, 6, 154, -45, 0),
             Rect(2, 0, "B2", false, 6, 154, 120, 165),
             Rect(3, 0, "B3", false, -45, 0, 6, 114),
             Rect(4, 0, "B4", false, 160, 205, 6, 114)],
            [new("B1", 1, 0, 1, new(80, 0, 0), new(1, 0, 0), new(0, -1, 0), 90, 90, 1, 2, 4.3, 148, "SIMPLE", false),
             new("B2", 2, 0, 2, new(80, 120, 0), new(1, 0, 0), new(0, 1, 0), 90, 90, 1, 2, 4.3, 148, "SIMPLE", false),
             new("B3", 3, 0, 3, new(0, 60, 0), new(0, 1, 0), new(-1, 0, 0), 90, 90, 1, 2, 4.3, 108, "SIMPLE", false),
             new("B4", 4, 0, 4, new(160, 60, 0), new(0, 1, 0), new(1, 0, 0), 90, 90, 1, 2, 4.3, 108, "SIMPLE", false)]);
        var pBox = BendSequencePlanner.PlanOptimalSequence(new("L2_01", boxTree, Profile, cat));
        Assert.True(pBox.AllStepsClear, pBox.InfeasibilityReason);
        Assert.True(pBox.ElapsedMs < 2000);
        Assert.Contains(LocalCollisionPatternDetector.PatternHiddenCorner, pBox.DetectedPatterns);
        Assert.Contains(pBox.Stations, s => s.HasLeftHorn || s.HasRightHorn);
        Assert.All(pBox.Stations, s => Assert.True(s.LengthMm <= 160.0));

        // 3. Tapered Hopper non-parallel skew bends (L2_03 geometry) -> 3D BVH + valid CPF X1/X2, R, Z1/Z2 < 2s!
        Vec3Dto[] bV = [new(0, 0, 0), new(160, 0, 0), new(135, 120, 0), new(25, 120, 0)];
        var f0 = new FoilFlangeNodeDto(0, null, null, true, bV, [0, 1, 2, 0, 2, 3], [bV[0], bV[1], bV[1], bV[2], bV[2], bV[3], bV[3], bV[0]], new(0, 0, 1));
        var f1 = Rect(1, 0, "B1", false, 12, 148, -40, 0);
        Vec3Dto[] rV = [new(155, 18, 0), new(194, 26, 0), new(177, 106, 0), new(138, 98, 0)];
        var f2 = new FoilFlangeNodeDto(2, 0, "B2", false, rV, [0, 1, 2, 0, 2, 3], [rV[0], rV[1], rV[1], rV[2], rV[2], rV[3], rV[3], rV[0]], new(0, 0, 1));
        double axL = double.Hypot(-25, 120);
        var hopTree = new FoilHingeTreeDto("L2_03_Hopper", 2.0, 0, false, [f0, f1, f2],
            [new("B1", 1, 0, 1, new(80, 0, 0), new(1, 0, 0), new(0, -1, 0), 100, 80, 1, 2, 3.9, 136, "SIMPLE", false),
             new("B2", 2, 0, 2, new(146.5, 58, 0), new(-25 / axL, 120 / axL, 0), new(120 / axL, 25 / axL, 0), 105, 75, 1, 2, 3.7, 82, "SIMPLE", false)]);
        var pHop = BendSequencePlanner.PlanOptimalSequence(new("L2_03", hopTree, Profile, cat));
        Assert.True(pHop.AllStepsClear, pHop.InfeasibilityReason);
        Assert.True(pHop.ElapsedMs < 2000);
        Assert.All(pHop.Steps, s => Assert.Equal("BVH_3D_4LEVEL", s.Diagnostic.PathMode));

        // 4. L2_02 Closed-Seam 4-Wall Box (140x100) + X-Retract on rear downward bend + Manual Override collision diagnostic!
        var box2Tree = new FoilHingeTreeDto("L2_02_Box4Wall", 2.0, 0, false,
            [Rect(0, null, null, true, 0, 140, 0, 100), Rect(1, 0, "B1", false, 2, 138, -40, 0),
             Rect(2, 0, "B2", false, 2, 138, 100, 140), Rect(3, 0, "B3", false, -40, 0, 2, 98), Rect(4, 0, "B4", false, 140, 180, 2, 98)],
            [new("B1", 1, 0, 1, new(70, 0, 0), new(1, 0, 0), new(0, -1, 0), 90, 90, 1, 2, 4.3, 136, "SIMPLE", false),
             new("B2", 2, 0, 2, new(70, 100, 0), new(1, 0, 0), new(0, 1, 0), 90, 90, 1, 2, 4.3, 136, "SIMPLE", false),
             new("B3", 3, 0, 3, new(0, 50, 0), new(0, 1, 0), new(-1, 0, 0), 90, 90, 1, 2, 4.3, 96, "SIMPLE", false),
             new("B4", 4, 0, 4, new(140, 50, 0), new(0, 1, 0), new(1, 0, 0), 90, 90, 1, 2, 4.3, 96, "SIMPLE", false)]);
        var pBox2 = BendSequencePlanner.PlanOptimalSequence(new("L2_02", box2Tree, Profile, cat));
        Assert.True(pBox2.AllStepsClear, pBox2.InfeasibilityReason);
        Assert.Contains(pBox2.Stations, s => s.HasLeftHorn || s.HasRightHorn);
        Assert.All(pBox2.Stations, s => { Assert.True(s.LengthMm > 0 && s.LengthMm <= 140.0); Assert.NotEmpty(s.Segments); });

        // 5. X-Retract at Pinch Point on rear downward-folded flange (L1_05 *1 & real L1_06 4-bend Hat Channel .STEP!)
        var zRearDownCpf = BackgaugeCpfPlanner.PlanStep(uZ.FoilTree!, "B1", new Dictionary<string, double> { ["B2"] = 90.0 }, 1250.0, flipPart: false);
        Assert.True(zRearDownCpf.Feasible && zRearDownCpf.Pose is { RetractEnabled: true, RetractDistanceMm: > 0.0 });
        var uHat = StepSheetMetalUnfolder.UnfoldStepContent(
            File.ReadAllText(FindGoldenStep("L1_06_Hat_Channel_4Bends_2mm.step")),
            "L1_06_Hat_Channel_4Bends_2mm.step", 0.44, 16.0, "MAT-S235-3MM", "PUNCH-STD-86", "DIE-V16-85");
        Assert.True(uHat.Ok && uHat.FoilTree is not null);
        var pHat = BendSequencePlanner.PlanOptimalSequence(new("L1_06", uHat.FoilTree!, Profile, cat));
        Assert.True(pHat.AllStepsClear, pHat.InfeasibilityReason);
        Assert.True(pHat.ElapsedMs < 2000);
        Assert.Equal(4, pHat.Steps.Count);
        var zManualRetract = BendSequencePlanner.EvaluateManualPlan(new("L1_05_RET", uZ.FoilTree!, Profile, cat),
            [new("B2", 1, false), new("B1", 1, false)], pZ.Stations);
        Assert.Contains(zManualRetract.Steps, s => s.Backgauge.RetractEnabled && s.Backgauge.RetractDistanceMm >= 20.0);

        // Manual Override with straight punch on L4_05 reports explainable collision + angle + fix hint
        var stdSt = new PlannedStationDto("ST-1", 1, "PUNCH-STD-86", "DIE-V16-85", "Std", "V16", "STRAIGHT",
            1000, 1250, 500, 40, 40, false, 0, 120, 60, 180, 133, 1000, false, false, [], [new("STD", 500, 1000, false)]);
        var l405Tree = new FoilHingeTreeDto("L4_05_Man", 2.0, 0, true,
            [Rect(0, null, null, true, 0, 65, 0, 240), Rect(1, 0, "B1", false, 65, 130, 0, 240),
             Rect(2, 1, "B2", false, 130, 195, 0, 240), Rect(3, 2, "B3", false, 195, 240, 0, 240)],
            [new("B1", 1, 0, 1, new(65, 120, 0), new(0, 1, 0), new(1, 0, 0), 90, 90, 1, 2, 4.3, 240, "SIMPLE", false),
             new("B2", 2, 1, 2, new(130, 120, 0), new(0, 1, 0), new(1, 0, 0), 90, 90, 1, 2, 4.3, 240, "SIMPLE", false),
             new("B3", 3, 2, 3, new(195, 120, 0), new(0, 1, 0), new(1, 0, 0), 90, 90, 1, 2, 4.3, 240, "SIMPLE", false)]);
        var manBad = BendSequencePlanner.EvaluateManualPlan(new("L4_05_Man", l405Tree, Profile, cat),
            [new("B1", 1, false), new("B2", 1, false), new("B3", 1, false)], [stdSt]);
        Assert.False(manBad.AllStepsClear);
        Assert.NotNull(manBad.InfeasibilityReason);
        Assert.NotNull(manBad.InfeasibilityAngleDeg);
        Assert.NotNull(manBad.InfeasibilityActionHint);
    }
}
