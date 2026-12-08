using Pressbrake.Contracts.Dto;
using Pressbrake.Domain;
using Pressbrake.Domain.Tooling;
using Pressbrake.Simulation.Geometry;
using Pressbrake.Simulation.Geometry.Planning;
using Xunit;

namespace Pressbrake.Simulation.Tests;

/// <summary>
/// Adversarial &amp; regression tests for Chặng D (<c>TOOLING-U7</c>):
/// broken STL rejection, true die V-opening/angle detection, asymmetric origin preservation,
/// all-Horn strict 2-manifold checks, holder compatibility, riser removal, riser tonnage cap,
/// and <c>TipOffsetX</c> flip compensation inside <see cref="BendSequencePlanner"/>.
/// </summary>
public sealed class ToolingU7AdversarialAndPhysicsTests
{
    private static readonly MachineProfileState Profile2500 = MachineProfileState.CreateDefaultDualY1Y2("PB-ADV", bedLengthMm: 2500.0);

    [Fact]
    public void StlImporter_RejectsOpenNonManifoldSlice_DetectsRealDieVAndAngle_AndPreservesAsymmetricOrigin()
    {
        var seed = AmadaEuroCatalogSeedLoader.LoadSeed();

        // 1) Broken STL missing one side wall -> open slice loop MUST be rejected!
        var str = seed.Tools.Single(t => t.ToolId == "AMADA-AFH-STR86-H120");
        var goodMesh = ToolGeometryExtruder.ExtrudeSegment(str.ProfileContour2D, 0.0, 100.0);
        var brokenTris = goodMesh.Triangles.Where(t => !(t.V0.X > 10.0 && t.V1.X > 10.0 && t.V2.X > 10.0)).ToArray();
        byte[] brokenStl = ToolGeometryExtruder.WriteBinaryStl(brokenTris, "BROKEN");
        var badRes = ToolDxfAndStlImporter.ImportFromStl(brokenStl, "BAD-STL", "Broken", "PUNCH");
        Assert.False(badRes.Succeeded);
        Assert.Equal("STL_OPEN_OR_NONMANIFOLD_SLICE", badRes.ErrorCode);

        // 2) Acute 30° V16 die STL round-trip MUST measure real V ≈ 16 mm and TipAngleDeg ≈ 30° (NOT hardcoded 85°!)
        var acuteDie = seed.Tools.Single(t => t.ToolId == "AMADA-DIE-V16-30-H60");
        var dieMesh = ToolGeometryExtruder.ExtrudeSegment(acuteDie.ProfileContour2D, 0.0, 100.0);
        byte[] dieStl = ToolGeometryExtruder.WriteBinaryStl(dieMesh.Triangles, acuteDie.ToolId);
        var dieImp = ToolDxfAndStlImporter.ImportFromStl(dieStl, "STL-DIE-30", "Reimported 30° Die", "DIE");
        Assert.True(dieImp.Succeeded, dieImp.ErrorCode);
        Assert.InRange(dieImp.Entry!.DieOpeningVMm!.Value, 15.0, 17.0);
        Assert.InRange(dieImp.Entry.TipAngleDeg, 26.0, 34.0);
        Assert.InRange(dieImp.Entry.WorkingHeightMm, 59.5, 60.5);

        // 3) Asymmetric punch AMADA-OFFSET-Z4-H120 STL round-trip MUST preserve (0,0) tip anchor!
        var offZ = seed.Tools.Single(t => t.ToolId == "AMADA-OFFSET-Z4-H120");
        var offMesh = ToolGeometryExtruder.ExtrudeSegment(offZ.ProfileContour2D, 0.0, 100.0);
        byte[] offStl = ToolGeometryExtruder.WriteBinaryStl(offMesh.Triangles, offZ.ToolId);
        var offImp = ToolDxfAndStlImporter.ImportFromStl(offStl, "STL-OFFSET-Z", "Reimported Offset Z", "PUNCH");
        Assert.True(offImp.Succeeded, offImp.ErrorCode);
        Assert.Contains(offImp.Entry!.ProfileContour2D, p => Math.Abs(p.XMm) <= 0.3 && Math.Abs(p.YMm) <= 0.3);
    }

    [Fact]
    public void AllHornPunchesInSeed_ExtrudeStrict2Manifold_LeftRightAndBoth()
    {
        var seed = AmadaEuroCatalogSeedLoader.LoadSeed();
        var hornPunches = seed.Tools.Where(t => t.Kind == "PUNCH" && t.HasHornEndSegments).ToArray();
        Assert.True(hornPunches.Length >= 5);
        foreach (var p in hornPunches)
        {
            double earH = p.Extended?.HornEarHeightMm ?? 34.0;
            double relW = p.Extended?.HornReliefWidthMm ?? 28.0;
            foreach (string side in new[] { "LEFT", "RIGHT", "BOTH" })
            {
                var mesh = ToolGeometryExtruder.ExtrudeSegment(p.ProfileContour2D, 0.0, 100.0, side, earH, relW);
                Assert.True(mesh.IsManifoldWatertight, $"{p.ToolId} {side} must be strict 2-manifold");
                Assert.True(mesh.SignedVolumeMm3 > 0.0 && mesh.SignedVolumeMm3 < mesh.Area2DMm2 * 100.0,
                    $"{p.ToolId} {side} volume={mesh.SignedVolumeMm3} area*L={mesh.Area2DMm2 * 100.0}");
            }
        }
    }

    [Fact]
    public void ToolCandidateEvaluator_EnforcesHolderStandard_RiserRemoval_AndRiserLoadCap()
    {
        var seed = AmadaEuroCatalogSeedLoader.LoadSeed();
        var cat = new ToolingCatalog(seed.Tools, seed.Holders, seed.DieRisers);
        var promecam = seed.Holders.Single(h => h.HolderId == "HOLDER-PROMECAM-H100");
        var riser50 = seed.DieRisers.Single(r => r.RiserId == "RISER-H50");
        var goose120 = seed.Tools.Single(t => t.ToolId == "AMADA-AFH-GOOSE86-H120");
        var dieV16 = seed.Tools.Single(t => t.ToolId == "AMADA-DIE-V16-85-H60");

        var tree = MakeSimpleLTree();
        var st = new ToolStationSegmentDto("ST-1", 1, goose120.ToolId, dieV16.ToolId, 1100, 300, false, 0, [300]);

        // Station mounted with HOLDER-PROMECAM-H100 (100) + H120 (120) + V16 (60) + RISER-H50 (50) => RefShut = 330 mm
        double refShut = ToolingPhysicsRules.ComputeCommonShutHeightMm(120.0, 100.0, 60.0, 50.0);
        var res = ToolCandidateEvaluator.Evaluate(new ToolCandidateEvaluator.EvaluationRequest(
            "L-ADV", 1, "PUNCH", tree, "B1", new Dictionary<string, double>(), 90.0,
            240.0, 60.0, 2.0, 400.0, Profile2500, st, goose120, dieV16, cat, refShut,
            60.0, 60.0, 10.0, 1150, 1350, ActiveHolder: promecam, ActiveRiser: riser50));

        // 1) Wila NSCL punch against PROMECAM holder MUST flag HOLDER_STANDARD_MISMATCH (Yellow)
        var wilaMismatch = res.AllCandidates.Single(c => c.ToolId == "WILA-BIU013-GOOSE86-H170");
        Assert.True(wilaMismatch.Status == ToolCandidateScoreDto.StatusNeedsRiserOrNewSetup, $"{wilaMismatch.Status} | {wilaMismatch.ReasonCode} | {wilaMismatch.ReasonDetail}");
        Assert.Equal("HOLDER_STANDARD_MISMATCH", wilaMismatch.ReasonCode);

        // 2) With compatible Wila holder + active RISER-H50 (RefShut=330 mm), H170 punch (170+100+60=330 mm) MUST suggest REMOVE_DIE_RISER!
        var wilaHolder = seed.Holders.Single(h => h.HolderId == "HOLDER-WILA-NSCL-H100");
        var resWila = ToolCandidateEvaluator.Evaluate(new ToolCandidateEvaluator.EvaluationRequest(
            "L-ADV-W", 1, "PUNCH", tree, "B1", new Dictionary<string, double>(), 90.0,
            240.0, 60.0, 2.0, 400.0, Profile2500, st, goose120, dieV16, cat, refShut,
            60.0, 60.0, 10.0, 1150, 1350, ActiveHolder: wilaHolder, ActiveRiser: riser50));
        var h170 = resWila.AllCandidates.Single(c => c.ToolId == "WILA-BIU013-GOOSE86-H170");
        Assert.Equal(ToolCandidateScoreDto.StatusNeedsRiserOrNewSetup, h170.Status);
        Assert.Equal("REMOVE_DIE_RISER", h170.ReasonCode);
        Assert.Equal(string.Empty, h170.SuggestedRiserId);
        Assert.Equal(0.0, h170.SuggestedRiserHeightMm, 4);

        // 3) Weak Die Riser (50 kN/m) MUST block a 133 kN/m bend with RISER_TONNAGE_OVERLOAD
        var weakRiser = riser50 with { RiserId = "RISER-WEAK-50", MaxLoadKnPerM = 50.0 };
        var weakCat = new ToolingCatalog(seed.Tools, seed.Holders, [weakRiser]);
        var resWeak = ToolCandidateEvaluator.Evaluate(new ToolCandidateEvaluator.EvaluationRequest(
            "L-WEAK", 1, "PUNCH", tree, "B1", new Dictionary<string, double>(), 90.0,
            240.0, 60.0, 2.0, 400.0, Profile2500, st, goose120, dieV16, weakCat, refShut,
            60.0, 60.0, 10.0, 1150, 1350, ActiveHolder: promecam, ActiveRiser: weakRiser));
        var g120Weak = resWeak.AllCandidates.Single(c => c.ToolId == "AMADA-AFH-GOOSE86-H120");
        Assert.Equal(ToolCandidateScoreDto.StatusBlocked, g120Weak.Status);
        Assert.Equal("RISER_TONNAGE_OVERLOAD", g120Weak.ReasonCode);
    }

    [Fact]
    public void BendSequencePlanner_EvaluateManualPlan_AppliesTipOffsetXFlipCompensation()
    {
        var seed = AmadaEuroCatalogSeedLoader.LoadSeed();
        var cat = new ToolingCatalog(seed.Tools, seed.Holders, seed.DieRisers);
        var goose120 = seed.Tools.Single(t => t.ToolId == "AMADA-AFH-GOOSE86-H120"); // TipOffsetX = +7.0 mm
        var dieV16 = seed.Tools.Single(t => t.ToolId == "AMADA-DIE-V16-85-H60");
        var tree = MakeSimpleLTree();

        var stNorm = new PlannedStationDto("ST-1", 1, goose120.ToolId, dieV16.ToolId, goose120.Name, dieV16.Name, goose120.Shape,
            1100, 1250, 300, 20, 20, false, 0, 120, 60, 180, 133, 450, true, true, goose120.CFeatures, [new("STD", 300, 1100, false)]);
        var stFlip = stNorm with { FlippedOrientation = true };

        var evalNorm = BendSequencePlanner.EvaluateManualPlan(
            new("L-TIP", tree, Profile2500, cat),
            [new("B1", 1, false)], [stNorm]);
        var evalFlip = BendSequencePlanner.EvaluateManualPlan(
            new("L-TIP", tree, Profile2500, cat),
            [new("B1", 1, false)], [stFlip]);

        Assert.Single(evalNorm.Steps);
        Assert.Single(evalFlip.Steps);
        double deltaX = evalFlip.Steps[0].Backgauge.X1Mm - evalNorm.Steps[0].Backgauge.X1Mm;
        Assert.InRange(Math.Abs(deltaX - (-14.0)), 0.0, 0.05);
    }

    private static FoilHingeTreeDto MakeSimpleLTree() => new("L_Simple", 2.0, 0, true,
        [MakeFlange(0, null, null, true, 0, 60, 0, 240), MakeFlange(1, 0, "B1", false, 60, 120, 0, 240)],
        [new("B1", 1, 0, 1, new(60, 120, 0), new(0, 1, 0), new(1, 0, 0), 90, 90, 1, 2, 4.3, 240, "SIMPLE", false)]);

    private static FoilFlangeNodeDto MakeFlange(int id, int? parentId, string? viaBend, bool isRoot, double x0, double x1, double y0, double y1)
        => new(id, parentId, viaBend, isRoot,
            [new(x0, y0, 0), new(x1, y0, 0), new(x1, y1, 0), new(x0, y1, 0)], [0, 1, 2, 0, 2, 3],
            [new(x0, y0, 0), new(x1, y0, 0), new(x1, y0, 0), new(x1, y1, 0), new(x1, y1, 0), new(x0, y1, 0), new(x0, y1, 0), new(x0, y0, 0)],
            new(0, 0, 1));
}
