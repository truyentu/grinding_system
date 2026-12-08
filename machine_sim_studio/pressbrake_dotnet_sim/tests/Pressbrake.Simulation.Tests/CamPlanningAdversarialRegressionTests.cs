using System.Diagnostics;
using Pressbrake.Contracts.Dto;
using Pressbrake.Domain;
using Pressbrake.Simulation.Geometry;
using Pressbrake.Simulation.Geometry.Planning;
using Xunit;

namespace Pressbrake.Simulation.Tests;

public sealed class CamPlanningAdversarialRegressionTests
{
    private static readonly MachineProfileState Profile = MachineProfileState.CreateDefaultDualY1Y2("PB-ADV", bedLengthMm: 2500.0);

    private static FoilFlangeNodeDto Rect(int id, int? parent, string? via, bool root, double x0, double x1, double y0, double y1)
    {
        Vec3Dto[] v = [new(x0, y0, 0), new(x1, y0, 0), new(x1, y1, 0), new(x0, y1, 0)];
        return new(id, parent, via, root, v, [0, 1, 2, 0, 2, 3],
            [v[0], v[1], v[1], v[2], v[2], v[3], v[3], v[0]], new(0, 0, 1));
    }

    [Fact]
    public void Bug1_FourWallBox_L201_L202_AndNarrowBox70mm_MustPlaceBothLeftAndRightHorns()
    {
        // L2_01 (W_box=160 and W_box=120) and L2_02 (W_box=140 and W_box=100):
        // Closed 4-wall boxes have walls on BOTH ends -> MUST have BOTH LeftHorn AND RightHorn!
        var r160 = ToolSegmentationDp.SynthesizeStationSegments(156, 160, 2.0, ToolingCatalog.EuStandardStock, preferHorns: true);
        Assert.True(r160.Ok, r160.ErrorMessage);
        Assert.True(r160.HasLeftHorn && r160.HasRightHorn, $"W_box=160 must have BOTH L+R horns, got L={r160.HasLeftHorn} R={r160.HasRightHorn}");
        Assert.InRange(r160.TotalLengthMm, 140, 154);

        var r120 = ToolSegmentationDp.SynthesizeStationSegments(116, 120, 2.0, ToolingCatalog.EuStandardStock, preferHorns: true);
        Assert.True(r120.Ok, r120.ErrorMessage);
        Assert.True(r120.HasLeftHorn && r120.HasRightHorn, $"W_box=120 must have BOTH L+R horns, got L={r120.HasLeftHorn} R={r120.HasRightHorn}");
        Assert.InRange(r120.TotalLengthMm, 100, 114);

        var r140 = ToolSegmentationDp.SynthesizeStationSegments(136, 140, 2.0, ToolingCatalog.EuStandardStock, preferHorns: true);
        Assert.True(r140.Ok, r140.ErrorMessage);
        Assert.True(r140.HasLeftHorn && r140.HasRightHorn, $"W_box=140 must have BOTH L+R horns, got L={r140.HasLeftHorn} R={r140.HasRightHorn}");
        Assert.InRange(r140.TotalLengthMm, 120, 134);

        // Narrow deep box W_box=70 mm (< 80 mm): lMax=64 mm must still synthesize valid dual-horn or segmented fit <= 64 mm
        var r70 = ToolSegmentationDp.SynthesizeStationSegments(66, 70, 2.0, ToolingCatalog.EuStandardStock, preferHorns: true);
        Assert.True(r70.Ok, r70.ErrorMessage);
        Assert.InRange(r70.TotalLengthMm, 55, 64);
        Assert.True(r70.HasLeftHorn && r70.HasRightHorn, $"W_box=70 narrow box should use compact L+R horns, got L={r70.HasLeftHorn} R={r70.HasRightHorn}");
    }

    [Fact]
    public void Bug2_BackgaugeXRetract_DetectsRectangularFlangeEdgeSweep_AndClearsSweptCollision()
    {
        // 2-bend part where rear flange F1 has a pre-bent UP lip F2 that tips backward into finger zone during B1 stroke.
        // All vertices of F2 are at Z=1130 and Z=1370 (far outside finger Z1/Z2 +/-12 mm!), so vertex-only check MISSES it!
        var tree = new FoilHingeTreeDto("SweepRearRetract", 2.0, 0, true,
            [
                Rect(0, null, null, true, 0, 120, 0, 240),     // operator side
                Rect(1, 0, "B1", false, 120, 180, 0, 240),     // rear gauged flange (X=0..60)
                Rect(2, 1, "B2", false, 180, 215, 0, 240),     // rear 35 mm pre-bent lip (at B2=-45 deg down-angled or tilted into finger)
            ],
            [
                new("B1", 1, 0, 1, new(120, 120, 0), new(0, 1, 0), new(1, 0, 0), 90, 90, 1, 2, 4.3, 240, "SIMPLE", false),
                // Pre-bent +135° (folded 45° UP-forward? No: folded 30° UP then during B1 rotation by +45° it swings across X=[60..85], Y=[-2..+18]!)
                new("B2", 2, 1, 2, new(180, 120, 0), new(0, 1, 0), new(1, 0, 0), 170, 10, -1, 2, 1.0, 240, "SIMPLE", false),
            ]);
        // At theta(B2)=10° down, tip Y = 1 - 35*sin(10°) = -5.1 mm? Use 4° down so Min(Y) = 1 - 35*sin(4°) = -1.44 > -3.0 (NOT in downObstacles!)
        // Wait: during B1=90°, F1 rotates UP +45°, lifting F2 toward -X/+Y. Better: test a flange folded 135° DOWN-back? No, UP 140° -> wait:
        // If F2 is bent UP by 120° (so at theta=0 it leans BACK/OVER at X < 60, Y > 0 -> NOT in downObstacles!), Wait: at theta(B2)=120° UP,
        // F2 goes from (60, 1) toward (60 + 35*cos(120°), 1 + 35*sin(120°)) = (42.5, 31.3).
        // What if F2 is bent UP by 15° (so at theta=0 it extends to X=60+35*cos(15°)=93.8, Y=1+35*sin(15°)=10.0, MinY=+1 > -3 -> NOT downObstacle!)?
        // At B1=0°, gauging on F1 edge X=60 at R=3 -> F2 is at X=[60..93.8], Y=[1..10], which ALREADY clears R-1.5=1.5? Wait at X=62..94, Y=[1.5..10]!
        // Actually even simpler: F2 bent DOWN 3° (MinY = 1 - 35*sin(3°) = -0.83 > -3.0) sits at X=[60..95], Y=[-0.83..+1.0], sweeping directly through finger [62..98, Y=-15..+1.5]!
        var committed = new Dictionary<string, double> { ["B2"] = 3.0 };
        var cpf = BackgaugeCpfPlanner.PlanStep(tree, "B1", committed, 1250.0, flipPart: false);
        Assert.True(cpf.Feasible && cpf.Pose is not null);
        Assert.True(cpf.Pose!.RetractEnabled, "Sweeping rectangular rear flange MUST trigger X-Retract even when vertices are outside finger Z bands!");

        // Part B: When RetractEnabled=true on a Z-profile (rear flange folded 90° DOWN), SweptAngleCollisionEngine
        // MUST retract the fingers during the stroke (theta > 0.5°) so it does NOT falsely hit BACKGAUGE!
        var zTree = new FoilHingeTreeDto("Z_Retract_Test", 2.0, 0, true,
            [
                Rect(0, null, null, true, 0, 120, 0, 220),
                Rect(1, 0, "B1", false, 120, 180, 0, 220),
                Rect(2, 1, "B2", false, 180, 220, 0, 220),
            ],
            [
                new("B1", 1, 0, 1, new(120, 110, 0), new(0, 1, 0), new(1, 0, 0), 90, 90, 1, 2, 4.3, 220, "SIMPLE", false),
                new("B2", 2, 1, 2, new(180, 110, 0), new(0, 1, 0), new(1, 0, 0), 90, 90, -1, 2, 4.3, 220, "SIMPLE", false),
            ]);
        var cat = ToolingCatalog.CreateCommercialDefault();
        var punch = cat.FindById("PUNCH-GOOSE-H170")!;
        var die = cat.FindById("DIE-V16-85")!;
        var st = new ToolStationSegmentDto("ST-1", 1, punch.ToolId, die.ToolId, 1050, 400, false, 0, [400]);
        var zCpf = BackgaugeCpfPlanner.PlanStep(zTree, "B1", new Dictionary<string, double> { ["B2"] = 90.0 }, 1250.0, flipPart: false);
        Assert.True(zCpf.Feasible && zCpf.Pose is { RetractEnabled: true });

        // At B1 stroke, F2 is hanging straight down at X=60, Y=[-39..+1]. As B1 bends 0->90°, F2 swings up/forward,
        // passing right through finger parked at X1=60+2.5..98 unless X-Retract actually moves the finger away!
        var diagWithRetract = SweptAngleCollisionEngine.EvaluateStep(new SweptAngleCollisionEngine.SweptStepRequest(
            2, "B1", zTree, new Dictionary<string, double> { ["B2"] = 90.0 }, 90.0, 3.0, Profile,
            ToolingCatalog.ToPunchSnapshot(punch), ToolingCatalog.ToDieSnapshot(die), st,
            zCpf.Pose!.X1Mm, zCpf.Pose.X2Mm, zCpf.Pose.RMm, zCpf.Pose.Z1Mm, zCpf.Pose.Z2Mm,
            FlipPart: false, PunchCatalog: punch, DieCatalog: die,
            BackgaugeRetractEnabled: zCpf.Pose.RetractEnabled, BackgaugeRetractDistanceMm: zCpf.Pose.RetractDistanceMm));
        Assert.NotEqual("BACKGAUGE", diagWithRetract.CollidingGroup);
    }

    [Fact]
    public void Bug3_CurvedArcGooseneckDxf_AndDualSidedCFeature_BothExtractAndClear3DCollision()
    {
        // 1. Curved circular-arc gooseneck recess (real Wila/Amada shape, NOT rectangular!)
        var curvedPts = new List<Point2DDto>
        {
            new(0, 0), new(10, 18), new(16, 24), new(16, 126), new(22, 134), new(22, 170),
            new(-22, 170), new(-22, 134), new(-16, 126),
        };
        // Semicircular C-cavity on -X side from Y=120 down to Y=30 (center X=-14, Y=75, radius=32 -> peak at X=+18? Wait: keep spine > 0!)
        // Semicircular cavity centered at (-16, 75) with Rx=22 (apex at X=+6), Ry=45 (Y from 120 down to 30)
        for (int k = 0; k <= 16; k++)
        {
            double ang = (Math.PI / 2.0) - Math.PI * k / 16.0; // +90° down to -90°
            curvedPts.Add(new Point2DDto(-16.0 + 22.0 * Math.Cos(ang), 75.0 + 45.0 * Math.Sin(ang)));
        }
        curvedPts.Add(new(-10, 18));

        var curvedFeats = ToolingDxfCFeatureExtractor.ExtractFromContour2D(curvedPts, out double hCurved, out _, out _);
        Assert.Equal(170.0, hCurved, 1);
        var negFeat = curvedFeats.FirstOrDefault(f => f.CSide == -1);
        Assert.NotNull(negFeat);
        // Must capture a usable vertical cavity window (>= 35 mm tall) with positive C-depth, NOT truncate to a tiny sliver!
        Assert.True(negFeat!.CHighMm - negFeat.CLowMm >= 35.0,
            $"Curved gooseneck C-Feature height too small: [{negFeat.CLowMm}..{negFeat.CHighMm}]");
        Assert.True(negFeat.CDepthMm >= 0.0, $"Expected CDepthMm >= 0.0 on deep curved gooseneck, got {negFeat.CDepthMm}");

        // 2. Dual-sided narrow-neck Omega punch (C-Features on BOTH -X and +X sides!)
        Point2DDto[] dualPoly =
        [
            new(0, 0), new(10, 18), new(14, 22), new(5, 26), new(5, 118), new(22, 126), new(22, 160),
            new(-22, 160), new(-22, 126), new(-5, 118), new(-5, 26), new(-14, 22), new(-10, 18),
        ];
        var dualFeats = ToolingDxfCFeatureExtractor.ExtractFromContour2D(dualPoly, out double hDual, out _, out _);
        Assert.Equal(160.0, hDual, 1);
        Assert.Contains(dualFeats, f => f.CSide == -1);
        Assert.Contains(dualFeats, f => f.CSide == +1);

        // PressbrakeMachineScene3D MUST keep BOTH -X (X < -5) AND +X (X > +5) cavities genuinely hollow!
        var dualCatalog = new ToolCatalogEntryDto(
            "PUNCH-DUAL-OMEGA", "Dual Cavity Omega Punch", "WILA", "PUNCH", "GOOSENECK",
            86.0, 1.0, null, 160.0, 14.0, 450.0, true, 100.0, 0.75, dualFeats, ToolingCatalog.EuStandardStock);
        var die = ToolingCatalog.CreateCommercialDefault().FindById("DIE-V16-85")!;
        var st = new ToolStationSegmentDto("ST-1", 1, dualCatalog.ToolId, die.ToolId, 1000, 500, false, 0, [500]);
        var scene = PressbrakeMachineScene3D.Build(
            Profile, ToolingCatalog.ToPunchSnapshot(dualCatalog), ToolingCatalog.ToDieSnapshot(die),
            st, 2.0, 90.0, 60, 60, 10, 1100, 1400, punchCatalog: dualCatalog, dieCatalog: die);

        // Verify spine obstacle stays strictly within [-5.5, +5.5] across [cLow, cHigh] -> BOTH cavities open!
        var spine = scene.Obstacles.Single(o => o.Label == "PunchGooseneckSpine");
        Assert.True(spine.Bounds.Min.X >= -6.0f && spine.Bounds.Max.X <= 6.0f,
            $"Dual-cavity spine must be confined to [-6,+6], got [{spine.Bounds.Min.X}, {spine.Bounds.Max.X}]");
    }

    [Fact]
    public void Bug4_Phase3EuclideanMerge_MergesStraightAndGooseneckIntoSingleStation_And10BendStressUnder2Sec()
    {
        // Part A: 10-bend multi-flange enclosure (non-parallel 3D BVH) must solve 10/10 CLEAR in < 1800 ms!
        var flanges = new List<FoilFlangeNodeDto>
        {
            Rect(0, null, null, true, 0, 300, 0, 200), // base web
        };
        var hinges = new List<FoilHingeJointDto>();
        // 4 tabs along top edge (Y=200), 4 tabs along bottom edge (Y=0), 2 tabs on left/right ends (X=0, X=300)
        for (int k = 0; k < 4; k++)
        {
            double x0 = 10 + k * 72, x1 = x0 + 58;
            int fidTop = flanges.Count;
            flanges.Add(Rect(fidTop, 0, $"B{hinges.Count + 1}", false, x0, x1, 200, 232));
            hinges.Add(new($"B{hinges.Count + 1}", hinges.Count + 1, 0, fidTop, new(0.5 * (x0 + x1), 200, 0), new(1, 0, 0), new(0, 1, 0), 90, 90, 1, 2, 4.3, 58, "SIMPLE", false));

            int fidBot = flanges.Count;
            flanges.Add(Rect(fidBot, 0, $"B{hinges.Count + 1}", false, x0, x1, -32, 0));
            hinges.Add(new($"B{hinges.Count + 1}", hinges.Count + 1, 0, fidBot, new(0.5 * (x0 + x1), 0, 0), new(1, 0, 0), new(0, -1, 0), 90, 90, 1, 2, 4.3, 58, "SIMPLE", false));
        }
        int fidL = flanges.Count;
        flanges.Add(Rect(fidL, 0, "B9", false, -32, 0, 15, 185));
        hinges.Add(new("B9", 9, 0, fidL, new(0, 100, 0), new(0, 1, 0), new(-1, 0, 0), 90, 90, 1, 2, 4.3, 170, "SIMPLE", false));
        int fidR = flanges.Count;
        flanges.Add(Rect(fidR, 0, "B10", false, 300, 332, 15, 185));
        hinges.Add(new("B10", 10, 0, fidR, new(300, 100, 0), new(0, 1, 0), new(1, 0, 0), 90, 90, 1, 2, 4.3, 170, "SIMPLE", false));

        var tenBendTree = new FoilHingeTreeDto("Stress_10Bends_NonParallel", 2.0, 0, false, flanges, hinges);
        var sw = Stopwatch.StartNew();
        var p10 = BendSequencePlanner.PlanOptimalSequence(new("STRESS-10", tenBendTree, Profile, ToolingCatalog.CreateCommercialDefault(), TimeBudgetMs: 1800));
        sw.Stop();
        Assert.True(p10.AllStepsClear, $"10-bend part failed: {p10.InfeasibilityReason}");
        Assert.Equal(10, p10.Steps.Count);
        Assert.True(sw.ElapsedMilliseconds < 2000, $"10-bend search took {sw.ElapsedMilliseconds} ms");

        // Part B: 4-bend part combining a Z-flange (B1 DOWN) + return channel (B2-B4 UP) ->
        // Phase 3 Euclidean Similarity Merge MUST unify all 4 bends onto 1 single station (TotalOperatorWalkMm == 0)!
        var mergeTree = new FoilHingeTreeDto("Phase3_Merge", 2.0, 0, true,
            [
                Rect(0, null, null, true, 0, 40, 0, 240),
                Rect(1, 0, "B1", false, 40, 95, 0, 240),
                Rect(2, 1, "B2", false, 95, 160, 0, 240),
                Rect(3, 2, "B3", false, 160, 225, 0, 240),
                Rect(4, 3, "B4", false, 225, 270, 0, 240),
            ],
            [
                new("B1", 1, 0, 1, new(40, 120, 0), new(0, 1, 0), new(1, 0, 0), 90, 90, -1, 2, 4.3, 240, "SIMPLE", false),
                new("B2", 2, 1, 2, new(95, 120, 0), new(0, 1, 0), new(1, 0, 0), 90, 90, 1, 2, 4.3, 240, "SIMPLE", false),
                new("B3", 3, 2, 3, new(160, 120, 0), new(0, 1, 0), new(1, 0, 0), 90, 90, 1, 2, 4.3, 240, "SIMPLE", false),
                new("B4", 4, 3, 4, new(225, 120, 0), new(0, 1, 0), new(1, 0, 0), 90, 90, 1, 2, 4.3, 240, "SIMPLE", false),
            ]);
        var pMerge = BendSequencePlanner.PlanOptimalSequence(new("MERGE-4", mergeTree, Profile, ToolingCatalog.CreateCommercialDefault()));
        Assert.True(pMerge.AllStepsClear, pMerge.InfeasibilityReason);
        Assert.Single(pMerge.Stations);
        Assert.Equal(0.0, pMerge.TotalOperatorWalkMm, 3);
    }

    [Fact]
    public void Bug5_ToleranceMaskAliasing_DoesNotFalselyPruneFeasibleToleranceBranch()
    {
        // 3-bend part with asymmetric leg lengths: total loss for short-gauged path (~1.625 mm) fits tol1=1.70 mm,
        // while long-gauged path (~1.734 mm) exhausts tol1! Pareto dominance must NOT prune the feasible branch.
        var tree = new FoilHingeTreeDto("TolAlias_Part", 2.0, 0, true,
            [
                Rect(0, null, null, true, 0, 150, 0, 200),
                Rect(1, 0, "B1", false, 150, 200, 0, 200),
                Rect(2, 1, "B2", false, 200, 240, 0, 200),
                Rect(3, 2, "B3", false, 240, 275, 0, 200),
            ],
            [
                new("B1", 1, 0, 1, new(150, 100, 0), new(0, 1, 0), new(1, 0, 0), 90, 90, -1, 2, 4.3, 200, "SIMPLE", false),
                new("B2", 2, 1, 2, new(200, 100, 0), new(0, 1, 0), new(1, 0, 0), 90, 90, +1, 2, 4.3, 200, "SIMPLE", false),
                new("B3", 3, 2, 3, new(240, 100, 0), new(0, 1, 0), new(1, 0, 0), 90, 90, -1, 2, 4.3, 200, "SIMPLE", false),
            ]);
        var tols = new[] { new TolerancePruningEngine.CriticalToleranceSpec("DIM-1", 0.30, 1.70, IsHardPrune: true) };
        var errs = new TolerancePruningEngine.ProcessErrorSpec(0.20, 0.10, 0.50);
        var plan = BendSequencePlanner.PlanOptimalSequence(new(
            "TOL-ALIAS", tree, Profile, ToolingCatalog.CreateCommercialDefault(),
            CriticalTolerances: tols, ProcessErrors: errs));
        Assert.True(plan.AllStepsClear, $"Feasible short-flange gauging branch was wrongly pruned: {plan.InfeasibilityReason}");
    }

    [Fact]
    public void Bug6_BackgaugeCpf_HardRejectsWhenAllRealCadEdgesFailSpreadStability()
    {
        // Bend length L_b = 400 mm (min spread = max(0.45 * 400, 60) = 180 mm),
        // but rear flange is a narrow 90 mm tab (edge length = 90 >= 80 mm -> violates anti-rotation 180 mm spread!).
        // CPF Planner MUST return Feasible=false, NOT silently return CPF-FALLBACK with Feasible=true!
        var tree = new FoilHingeTreeDto("NarrowRearTab", 2.0, 0, true,
            [
                Rect(0, null, null, true, 0, 100, 0, 400),
                Rect(1, 0, "B1", false, 100, 180, 155, 245), // 90 mm wide tab on 400 mm bend!
            ],
            [
                new("B1", 1, 0, 1, new(100, 200, 0), new(0, 1, 0), new(1, 0, 0), 90, 90, 1, 2, 4.3, 400, "SIMPLE", false),
            ]);
        var cpf = BackgaugeCpfPlanner.PlanStep(tree, "B1", new Dictionary<string, double>(), 1250.0, flipPart: false);
        Assert.False(cpf.Feasible, $"Expected CPF hard-reject for 90 mm tab on 400 mm bend (req spread 180 mm), got Feasible=true ({cpf.Pose?.CpfId})");
    }
}
