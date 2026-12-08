using Pressbrake.Contracts.Dto;
using Pressbrake.Domain;
using Pressbrake.Domain.Tooling;
using Pressbrake.Simulation.Geometry;
using Pressbrake.Simulation.Geometry.Planning;
using Xunit;

namespace Pressbrake.Simulation.Tests;

/// <summary>
/// 100% C# xUnit mapping of Topic 08 Oracles (<c>T08-1..T08-6</c> in <c>kb/08</c> &amp; <c>verify_formulas.py</c>)
/// plus stepped <c>Horn</c> watertight Binary <c>.STL</c> round-trip, <c>COLLISION_HOLDER</c> 3D swept probe,
/// and <see cref="ToolCandidateEvaluator"/> Green/Yellow/Red Top-3 ranking.
/// </summary>
public sealed class ToolingU7Topic08OracleTests
{
    private static readonly MachineProfileState Profile2500 = MachineProfileState.CreateDefaultDualY1Y2("PB-T08", bedLengthMm: 2500.0);

    [Fact]
    public void T08_1_AmadaPromecam_TipOffsetX_FlipCompensation_MatchesOracleExact()
    {
        const double tipOffsetX = 7.0;
        const double xFlange = 50.0;
        double xTipNormal = ToolingPhysicsRules.ComputeTipXPositionMm(tipOffsetX, punchFlipped: false);
        double xTipRev = ToolingPhysicsRules.ComputeTipXPositionMm(tipOffsetX, punchFlipped: true);
        double deltaFlip = ToolingPhysicsRules.ComputeTipFlipDeltaXMm(tipOffsetX, punchFlipped: true);
        double xCmdRev = ToolingPhysicsRules.CompensateBackgaugeXForTipFlip(xFlange, tipOffsetX, punchFlipped: true);

        Assert.Equal(+7.0, xTipNormal, 6);
        Assert.Equal(-7.0, xTipRev, 6);
        Assert.Equal(-14.0, deltaFlip, 6);
        Assert.Equal(36.0, xCmdRev, 6);
        Assert.Equal(50.0, ToolingPhysicsRules.CompensateBackgaugeXForTipFlip(xFlange, tipOffsetX, punchFlipped: false), 6);
    }

    [Fact]
    public void T08_2_CommonShutHeight_WithDieRiser50_AndRegroundWearOffset_MatchesOracleExact()
    {
        double hShutS1 = ToolingPhysicsRules.ComputeCommonShutHeightMm(120.0, 0.0, 60.0, 50.0);
        double hShutS2 = ToolingPhysicsRules.ComputeCommonShutHeightMm(170.0, 0.0, 60.0, 0.0);
        Assert.Equal(230.0, hShutS1, 6);
        Assert.Equal(230.0, hShutS2, 6);
        Assert.True(ToolingPhysicsRules.AreShutHeightsCompatible(hShutS1, hShutS2));

        double dhWear = ToolingPhysicsRules.ComputeRegroundWearDeltaYMm(120.0, 119.55, 60.0, 60.0, out bool overLimit);
        Assert.Equal(0.45, dhWear, 6);
        Assert.False(overLimit);

        double dhOver = ToolingPhysicsRules.ComputeRegroundWearDeltaYMm(120.0, 116.5, 60.0, 60.0, out bool overLimit2);
        Assert.Equal(3.5, dhOver, 6);
        Assert.True(overLimit2);

        var seed = AmadaEuroCatalogSeedLoader.LoadSeed();
        var riser = ToolingPhysicsRules.FindMatchingRiser(230.0, 180.0, seed.DieRisers);
        Assert.NotNull(riser);
        Assert.Equal("RISER-H50", riser!.RiserId);
    }

    [Fact]
    public void T08_3_HolderFrontProtrusion_AndMultiV_VsNarrowTDie_DetectsCollisionHolderAndDieBody()
    {
        var seed = AmadaEuroCatalogSeedLoader.LoadSeed();
        var holder = seed.Holders.Single(h => h.HolderId == "HOLDER-PROMECAM-H100");
        var narrowDie = seed.Tools.Single(t => t.ToolId == "AMADA-DIE-V16-NARROW-H60");
        var multiV60 = seed.Tools.Single(t => t.ToolId == "EURO-4V-60X60-V16");
        var goose120 = seed.Tools.Single(t => t.ToolId == "AMADA-AFH-GOOSE86-H120");

        // Point oracle check (-22, 135) clears H120 punch but hits HOLDER H100 (front protrusion 26 mm)
        Assert.Equal("COLLISION_HOLDER", ToolingPhysicsRules.CheckPointAgainstPunchHolderDie(-22.0, 135.0, 120.0, holder, narrowDie));
        // Point oracle check (-20, -25) clears Narrow T-Die (±14 mm) but hits 4-Way 60×60 (±30 mm)
        Assert.Equal("CLEAR", ToolingPhysicsRules.CheckPointAgainstPunchHolderDie(-20.0, -25.0, 120.0, null, narrowDie));
        Assert.Equal("COLLISION_DIE", ToolingPhysicsRules.CheckPointAgainstPunchHolderDie(-20.0, -25.0, 120.0, null, multiV60));

        // 3D PressbrakeMachineScene3D & SweptAngleCollisionEngine MUST construct HOLDER obstacle & shift RAM upward!
        var st = new ToolStationSegmentDto("ST-1", 1, goose120.ToolId, narrowDie.ToolId, 1000, 400, false, 0, [400]);
        var scene = PressbrakeMachineScene3D.Build(
            Profile2500, ToolingCatalog.ToPunchSnapshot(goose120), ToolingCatalog.ToDieSnapshot(narrowDie),
            st, 2.0, 90.0, 60, 60, 10, 1100, 1300, punchCatalog: goose120, dieCatalog: narrowDie, holder: holder);
        var holderObs = Assert.Single(scene.Obstacles, o => o.Group == "HOLDER");
        var ramObs = Assert.Single(scene.Obstacles, o => o.Group == "RAM");
        Assert.True(holderObs.Bounds.Min.X <= -25.9f && holderObs.Bounds.Max.X >= 19.9f);
        Assert.True(ramObs.Bounds.Min.Y >= holderObs.Bounds.Max.Y - 0.1f);

        // Verify narrow die front shoulder stops at -14 mm while 4-Way 60x60 reaches -30 mm
        var narrowObs = scene.Obstacles.Single(o => o.Label == "DieFrontShoulder");
        var scene4V = PressbrakeMachineScene3D.Build(
            Profile2500, ToolingCatalog.ToPunchSnapshot(goose120), ToolingCatalog.ToDieSnapshot(multiV60),
            st with { DieId = multiV60.ToolId }, 2.0, 90.0, 60, 60, 10, 1100, 1300, punchCatalog: goose120, dieCatalog: multiV60);
        var multiObs = scene4V.Obstacles.Single(o => o.Label == "DieFrontShoulder");
        Assert.Equal(-14.0f, narrowObs.Bounds.Min.X, 2);
        Assert.Equal(-30.0f, multiObs.Bounds.Min.X, 2);
    }

    [Fact]
    public void T08_4_OffsetZBend_TonnageMultiplier_AndRollaVMinFlange_MatchesOracleExact()
    {
        var seed = AmadaEuroCatalogSeedLoader.LoadSeed();
        var goose120 = seed.Tools.Single(t => t.ToolId == "AMADA-AFH-GOOSE86-H120");
        var offsetZ = seed.Tools.Single(t => t.ToolId == "AMADA-OFFSET-Z4-H120");
        var dieV16 = seed.Tools.Single(t => t.ToolId == "AMADA-DIE-V16-85-H60");
        var rollaM2 = seed.Tools.Single(t => t.ToolId == "ROLLAV-RVS80-M2-H60");

        double fAir = MultiStationZLayoutOptimizer.EstimateLoadKnPerM(400.0, 2.0, 16.0, 1000.0, out _); // 133.0 kN/m
        double kZ = ToolingPhysicsRules.ResolveEffectiveTonnageMultiplier(offsetZ, dieV16);
        double fZ = fAir * kZ;
        Assert.Equal(4.5, kZ, 6);
        Assert.InRange(Math.Abs(fZ - 598.5), 0.0, 0.1);
        Assert.True(fZ > goose120.MaxLoadKnPerM);   // 598.5 > 450 -> Gooseneck BLOCKED
        Assert.True(fZ <= offsetZ.MaxLoadKnPerM);   // 598.5 <= 900 -> Offset Z tool OK

        const double shortFlange = 9.0;
        double v16Min = ToolingPhysicsRules.ComputeMinOutsideFlangeMm(dieV16);
        double rollaMin = ToolingPhysicsRules.ComputeMinOutsideFlangeMm(rollaM2);
        Assert.Equal(11.2, v16Min, 2);
        Assert.Equal(8.5, rollaMin, 2);
        Assert.True(shortFlange < v16Min && shortFlange >= rollaMin);
        Assert.True(ToolingPhysicsRules.IsRollaVThicknessAllowed(rollaM2, 3.0, out _));
        Assert.False(ToolingPhysicsRules.IsRollaVThicknessAllowed(rollaM2, 4.0, out double maxT));
        Assert.Equal(3.4, maxT, 2);
    }

    [Fact]
    public void T08_5_All28CatalogTools_StrictCcw_ZeroSelfIntersection_4nMinus4ManifoldStl_AndHornRoundTrip()
    {
        var seed = AmadaEuroCatalogSeedLoader.LoadSeed();
        Assert.Equal(3, seed.Holders.Count);
        Assert.Equal(4, seed.DieRisers.Count);
        Assert.Equal(28, seed.Tools.Count);
        Assert.Equal(15, seed.Tools.Count(t => t.Kind == "PUNCH"));
        Assert.Equal(13, seed.Tools.Count(t => t.Kind == "DIE"));

        foreach (var tool in seed.Tools)
        {
            var ccw = ToolGeometryExtruder.NormalizeCcwAndValidate(tool.ProfileContour2D, out double area);
            Assert.True(area > 1.0, $"{tool.ToolId} area={area}");
            if (tool.Kind == "PUNCH")
            {
                Assert.True(ccw.Min(p => p.YMm) >= -1e-6, $"{tool.ToolId} punch minY");
                Assert.InRange(Math.Abs(ccw.Max(p => p.YMm) - tool.WorkingHeightMm), 0.0, 1e-3);
                Assert.Contains(ccw, p => Math.Abs(p.XMm) <= 1e-6 && Math.Abs(p.YMm) <= 1e-6);
            }
            else
            {
                Assert.True(ccw.Max(p => p.YMm) <= 1e-6, $"{tool.ToolId} die maxY");
                Assert.InRange(Math.Abs(ccw.Min(p => p.YMm) + tool.WorkingHeightMm), 0.0, 1e-3);
            }

            var mesh = ToolGeometryExtruder.ExtrudeSegment(ccw, 0.0, 100.0);
            Assert.Equal(4 * ccw.Count - 4, mesh.Triangles.Count);
            Assert.True(mesh.IsManifoldWatertight, $"{tool.ToolId} must be watertight manifold");
            Assert.InRange(Math.Abs(mesh.SignedVolumeMm3 - area * 100.0), 0.0, 1e-1);

            byte[] stl = ToolGeometryExtruder.WriteBinaryStl(mesh.Triangles, tool.ToolId);
            Assert.Equal(84 + 50 * mesh.Triangles.Count, stl.Length);
        }

        // Stepped LEFT/RIGHT/BOTH Horn extrusion (strict 2-manifold single shell) & STL round-trip verification
        var goose = seed.Tools.Single(t => t.ToolId == "AMADA-AFH-GOOSE86-H120");
        var goose160 = seed.Tools.Single(t => t.ToolId == "AMADA-AFH-GOOSE86-H160");
        foreach (string horn in new[] { "LEFT", "RIGHT", "BOTH" })
        {
            var hm120 = ToolGeometryExtruder.ExtrudeSegment(goose.ProfileContour2D, 0.0, 100.0, horn, 34.0, 28.0);
            Assert.True(hm120.IsManifoldWatertight, $"H120 {horn} must be strict 2-manifold");
            Assert.True(hm120.SignedVolumeMm3 > 0.0 && hm120.SignedVolumeMm3 < hm120.Area2DMm2 * 100.0);
            var hm160 = ToolGeometryExtruder.ExtrudeSegment(goose160.ProfileContour2D, 0.0, 100.0, horn, 38.0, 28.0);
            Assert.True(hm160.IsManifoldWatertight, $"H160 {horn} must be strict 2-manifold");
            Assert.True(hm160.SignedVolumeMm3 > 0.0 && hm160.SignedVolumeMm3 < hm160.Area2DMm2 * 100.0);
        }

        var straightMesh = ToolGeometryExtruder.ExtrudeSegment(goose.ProfileContour2D, 0.0, 100.0);
        byte[] stlBytes = ToolGeometryExtruder.WriteBinaryStl(straightMesh.Triangles, goose.ToolId);
        var reimported = ToolDxfAndStlImporter.ImportFromStl(stlBytes, "STL-REIMP-GOOSE", "Reimported Gooseneck", "PUNCH");
        Assert.True(reimported.Succeeded, reimported.ErrorCode);
        Assert.NotNull(reimported.Entry);
        Assert.InRange(Math.Abs(reimported.Entry!.WorkingHeightMm - 120.0), 0.0, 0.5);
        Assert.NotEmpty(reimported.Entry.CFeatures);
    }

    [Fact]
    public void T08_6_MultiSetupPartitioner_Splits3StationsExceeding2500mmBed_ZeroOverflow()
    {
        MultiSetupPartitioner.StationBedSpec[] specs =
        [
            new(1, 1100.0, 180.0, [1, 2]),
            new(2, 950.0, 180.0, [3]),
            new(3, 900.0, 180.0, [4]),
        ];
        var plan = MultiSetupPartitioner.Partition(specs, bedLengthMm: 2500.0, interStationGapMm: 60.0);
        Assert.True(plan.RequiresMultiSetup);
        Assert.Equal(2, plan.TotalSetups);
        Assert.All(plan.Setups, g => Assert.True(g.FitsBed && g.SpanMm <= 2500.0));
        Assert.Equal(2110.0, plan.Setups[0].SpanMm, 3);
        Assert.Equal(900.0, plan.Setups[1].SpanMm, 3);
    }

    [Fact]
    public void ToolCandidateEvaluator_ScoresAllPunchesGreenYellowRed_AndSuggestsTop3OnL405()
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir is not null && !File.Exists(Path.Combine(dir.FullName, "machine_sim_studio", "backend", "tests", "golden_step", "parts", "L4_05_Trap_MidStroke_PunchBack_Collision_2mm.step")))
            dir = dir.Parent;
        Assert.NotNull(dir);
        string stepText = File.ReadAllText(Path.Combine(dir!.FullName, "machine_sim_studio", "backend", "tests", "golden_step", "parts", "L4_05_Trap_MidStroke_PunchBack_Collision_2mm.step"));
        var unfold = StepSheetMetalUnfolder.UnfoldStepContent(stepText, "L4_05.step", 0.44, 16.0, "MAT-S235-3MM", "AMADA-AFH-STR86-H120", "AMADA-DIE-V16-85-H60");
        Assert.True(unfold.Ok && unfold.FoilTree is not null);

        var seed = AmadaEuroCatalogSeedLoader.LoadSeed();
        var seedCat = new ToolingCatalog(seed.Tools, seed.Holders, seed.DieRisers);
        var fullCat = ToolingCatalog.CreateCommercialDefault();
        var str120 = seedCat.FindById("AMADA-AFH-STR86-H120")!;
        var dieV16 = seedCat.FindById("AMADA-DIE-V16-85-H60")!;

        // 1) Verify Golden L4_05.step solves with full commercial catalog and scores all punches (Green/Yellow/Red + Top-3)
        var tree = unfold.FoilTree!;
        var plan = BendSequencePlanner.PlanOptimalSequence(new("L4_05", tree, Profile2500, fullCat));
        Assert.True(plan.AllStepsClear && plan.Steps.Count == tree.Hinges.Count, plan.InfeasibilityReason);
        var lastStep = plan.Steps[^1];
        var committed = plan.Steps.Take(plan.Steps.Count - 1)
            .ToDictionary(s => s.BendId, s => 180.0 - s.IncludedAngleBetaDeg, StringComparer.Ordinal);
        var st = plan.Stations.First(s => s.StationNumber == lastStep.StationNumber).ToLegacySegmentDto();

        var stepRes = ToolCandidateEvaluator.Evaluate(new ToolCandidateEvaluator.EvaluationRequest(
            "L4_05", lastStep.StepNumber, "PUNCH", tree, lastStep.BendId,
            committed, 180.0 - lastStep.IncludedAngleBetaDeg,
            lastStep.BendLengthMm, 45.0, 2.0, 400.0, Profile2500, st,
            str120, dieV16, fullCat, 230.0,
            lastStep.Backgauge.X1Mm, lastStep.Backgauge.X2Mm, lastStep.Backgauge.RMm,
            lastStep.Backgauge.Z1Mm, lastStep.Backgauge.Z2Mm,
            FlipPart: lastStep.FlippedPart,
            BackgaugeRetractEnabled: lastStep.Backgauge.RetractEnabled,
            BackgaugeRetractDistanceMm: lastStep.Backgauge.RetractDistanceMm));
        Assert.True(stepRes.AllCandidates.Count >= 15);
        Assert.InRange(stepRes.TopSuggestions.Count, 1, 3);
        Assert.Contains(stepRes.AllCandidates, c => c.Status == ToolCandidateScoreDto.StatusSafeSameSetup);
        Assert.Contains(stepRes.AllCandidates, c => c.Status == ToolCandidateScoreDto.StatusBlocked);

        // 2) Verify pure 15-punch seed catalog on U-channel return bend differentiates Green (H170 Gooseneck), Yellow (H120 Gooseneck + RISER-H50), and Red (Straight BLOCKED)
        var trapTree = new FoilHingeTreeDto("U_Return_Trap", 2.0, 0, true,
            [MakeFlange(0, null, null, true, 0, 50, 0, 240), MakeFlange(1, 0, "B1", false, 50, 100, 0, 240),
             MakeFlange(2, 1, "B2", false, 100, 138, 0, 240)],
            [new("B1", 1, 0, 1, new(50, 120, 0), new(0, 1, 0), new(1, 0, 0), 90, 90, 1, 2, 4.3, 240, "SIMPLE", false),
             new("B2", 2, 1, 2, new(100, 120, 0), new(0, 1, 0), new(1, 0, 0), 90, 90, 1, 2, 4.3, 240, "SIMPLE", false)]);
        var trapRes = ToolCandidateEvaluator.Evaluate(new ToolCandidateEvaluator.EvaluationRequest(
            "U_TRAP", 2, "PUNCH", trapTree, "B2",
            new Dictionary<string, double> { ["B1"] = 90.0 }, 90.0,
            240.0, 38.0, 2.0, 400.0, Profile2500,
            new ToolStationSegmentDto("ST-1", 1, str120.ToolId, dieV16.ToolId, 1100, 300, false, 0, [300]),
            str120, dieV16, seedCat, 230.0, 48.0, 48.0, 10.0, 1150, 1350));
        Assert.Equal(15, trapRes.AllCandidates.Count);
        Assert.Contains(trapRes.AllCandidates, c => c.Status == ToolCandidateScoreDto.StatusSafeSameSetup);
        Assert.Contains(trapRes.AllCandidates, c => c.Status == ToolCandidateScoreDto.StatusNeedsRiserOrNewSetup && c.SuggestedRiserId == "RISER-H50");
        Assert.Contains(trapRes.AllCandidates, c => c.Status == ToolCandidateScoreDto.StatusBlocked);
    }

    private static FoilFlangeNodeDto MakeFlange(int id, int? parentId, string? viaBend, bool isRoot, double x0, double x1, double y0, double y1)
        => new(id, parentId, viaBend, isRoot,
            [new(x0, y0, 0), new(x1, y0, 0), new(x1, y1, 0), new(x0, y1, 0)], [0, 1, 2, 0, 2, 3],
            [new(x0, y0, 0), new(x1, y0, 0), new(x1, y0, 0), new(x1, y1, 0), new(x1, y1, 0), new(x0, y1, 0), new(x0, y1, 0), new(x0, y0, 0)],
            new(0, 0, 1));
}
