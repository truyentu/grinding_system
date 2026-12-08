using System.Text.Json;
using Pressbrake.Contracts.Dto;
using Pressbrake.Contracts.Protocol;
using Pressbrake.Domain;
using Pressbrake.Simulation.Geometry;
using Xunit;

namespace Pressbrake.Simulation.Tests;

public sealed class SimulationGeometryTests
{
    private static MachineProfileState CreateProfile(double bedLengthMm = 1000.0)
        => MachineProfileState.CreateDefaultSingleY("M-SIM-01", bedLengthMm);

    private static PunchSnapshot CreatePunch(double heightMm = 120.0, double angleDeg = 86.0)
        => new("PUNCH-86-120", "Std Gooseneck 86", 1, heightMm, 0.8, angleDeg, 80.0, GeometryUsable: true, Provenance: "CATALOG");

    private static DieSnapshot CreateDie(double vOpeningMm = 24.0, double heightMm = 60.0, double angleDeg = 88.0)
        => new("DIE-V24-88", "Std V24", 1, vOpeningMm, heightMm, 1.5, angleDeg, 100.0, GeometryUsable: true, Provenance: "CATALOG");

    private static SimulationSceneRequest CreateClear90Request() => new(
        RenderSceneRevision: 7, Profile: CreateProfile(1000.0),
        Punch: CreatePunch(120.0, 86.0), Die: CreateDie(24.0, 60.0, 88.0),
        ThicknessMm: 3.0, BendLengthMm: 600.0, FrontFlangeMm: 40.0, RearFlangeMm: 40.0,
        CurrentIncludedAngleDeg: 90.0, CurrentPenetrationMm: 9.1, OpeningMm: 25.0,
        BackgaugeXMm: 45.0, BackgaugeRMm: 0.0, FingerZ1Mm: 250.0, FingerZ2Mm: 750.0, ReverseOrientation: false);

    [Fact]
    public void BuildScene_Clear90Flat180AndShortTrianglePunch_ProducesValidSceneWithZeroFalseCollisions()
    {
        var scene90 = SimulationSceneBuilder.BuildScene(CreateClear90Request());
        Assert.Equal(7, scene90.RenderSceneRevision);
        Assert.Equal(RenderSceneDto.RequiredCollisionBadge, scene90.CollisionBadge);
        Assert.Empty(scene90.CollisionMarkers);
        Assert.Equal(
            ["UPPER_BEAM", "PUNCH", "SHEET", "DIE", "LOWER_BED", "BACKGAUGE_FINGER"],
            scene90.Polygons2D.Select(p => p.Role).ToArray());
        Assert.Equal(7, scene90.Meshes3D.Count);

        var sheetMesh = Assert.Single(scene90.Meshes3D, m => m.Role == "SHEET");
        Assert.Equal(200.0, sheetMesh.ZStartMm, 6);
        Assert.Equal(800.0, sheetMesh.ZEndMm, 6);

        var fingerMeshes = scene90.Meshes3D.Where(m => m.Role == "BACKGAUGE_FINGER").ToArray();
        Assert.Equal(2, fingerMeshes.Length);
        Assert.Equal(238.0, fingerMeshes[0].ZStartMm, 6);
        Assert.Equal(262.0, fingerMeshes[0].ZEndMm, 6);

        var flatScene = SimulationSceneBuilder.BuildScene(
            CreateClear90Request() with { CurrentIncludedAngleDeg = 180.0, CurrentPenetrationMm = 0.0, OpeningMm = 25.0, Punch = CreatePunch(heightMm: 5.0, angleDeg: 86.0) });
        Assert.Empty(flatScene.CollisionMarkers);
        var shortPunch = Assert.Single(flatScene.Polygons2D, p => p.Role == "PUNCH");
        Assert.Equal(3, shortPunch.Points.Count);
        var flatSheet = Assert.Single(flatScene.Polygons2D, p => p.Role == "SHEET");
        Assert.All(flatSheet.Points, pt => Assert.InRange(pt.YMm, 0.0, 3.0));
    }

    [Fact]
    public void BuildScene_LongFlangeVsUpperBeamAndReverseOrientation_DetectsExpectedCollisions()
    {
        var beamCrashScene = SimulationSceneBuilder.BuildScene(CreateClear90Request() with
        {
            Punch = CreatePunch(heightMm: 45.0, angleDeg: 56.0),
            FrontFlangeMm = 250.0, RearFlangeMm = 30.0, CurrentIncludedAngleDeg = 60.0, CurrentPenetrationMm = 13.5
        });
        Assert.Contains(beamCrashScene.CollisionMarkers, m => m.RoleA == "SHEET" && m.RoleB == "UPPER_BEAM" && m.Severity == "COLLISION_CRITICAL");

        var asymForward = CreateClear90Request() with
        {
            FrontFlangeMm = 25.0, RearFlangeMm = 80.0, CurrentIncludedAngleDeg = 120.0,
            CurrentPenetrationMm = 5.5, BackgaugeXMm = 35.0, BackgaugeRMm = 20.0, ReverseOrientation = false
        };
        var forwardScene = SimulationSceneBuilder.BuildScene(asymForward);
        Assert.Contains(forwardScene.CollisionMarkers, m => m.RoleA == "SHEET" && m.RoleB == "BACKGAUGE_FINGER" && m.Severity == "COLLISION_ADVISORY");
        Assert.Empty(SimulationSceneBuilder.BuildScene(asymForward with { ReverseOrientation = true }).CollisionMarkers);
    }

    [Fact]
    public void BuildScene_ContainmentIdenticalOverlapAndConcaveVertexRayCast_PreserveExactTopology()
    {
        var box = new Polygon2DDto("BOX", [new(0.0, 0.0), new(20.0, 0.0), new(20.0, 15.0), new(0.0, 15.0)]);
        Assert.True(PolygonCollision2D.FindPolygonCollision(box, box, 0.001, out _));
        Assert.False(PolygonCollision2D.FindPolygonCollision(box, new("EDGE_TOUCH", [new(20.0, 0.0), new(30.0, 0.0), new(30.0, 15.0), new(20.0, 15.0)]), 0.001, out _));
        Assert.False(PolygonCollision2D.FindPolygonCollision(box, new("CORNER_TOUCH", [new(20.0, 15.0), new(30.0, 15.0), new(30.0, 25.0), new(20.0, 25.0)]), 0.001, out _));
        Assert.False(PolygonCollision2D.FindPolygonCollision(box, new("SUB_TOL", [new(19.97, 0.0), new(30.0, 0.0), new(30.0, 15.0), new(19.97, 15.0)]), 0.05, out _));
        Assert.True(PolygonCollision2D.FindPolygonCollision(box, new("OVER_TOL", [new(19.85, 0.0), new(30.0, 0.0), new(30.0, 15.0), new(19.85, 15.0)]), 0.05, out _));

        var flushFingerSheetScene = SimulationSceneBuilder.BuildScene(CreateClear90Request() with
        {
            ThicknessMm = 20.0, FrontFlangeMm = 10.0, RearFlangeMm = 35.0,
            CurrentIncludedAngleDeg = 180.0, CurrentPenetrationMm = 0.0, OpeningMm = 30.0,
            BackgaugeXMm = 0.0, BackgaugeRMm = 20.0
        });
        Assert.Contains(flushFingerSheetScene.CollisionMarkers, m => m.RoleA == "SHEET" && m.RoleB == "BACKGAUGE_FINGER");

        var fullContainmentScene = SimulationSceneBuilder.BuildScene(CreateClear90Request() with
        {
            Die = CreateDie(vOpeningMm: 50.0, heightMm: 80.0, angleDeg: 90.0),
            CurrentIncludedAngleDeg = 180.0, CurrentPenetrationMm = 0.0, BackgaugeXMm = 0.0, BackgaugeRMm = -30.0
        });
        Assert.Contains(fullContainmentScene.CollisionMarkers, m => m.RoleA == "DIE" && m.RoleB == "BACKGAUGE_FINGER" && m.Severity == "COLLISION_CRITICAL");

        var diePoly = Assert.Single(fullContainmentScene.Polygons2D, p => p.Role == "DIE");
        const double vGrooveDepth = 25.0;
        Assert.True(PolygonCollision2D.IsPointStrictlyInsidePolygon(new(-20.0, -vGrooveDepth), diePoly.Points, 0.01));
        Assert.False(PolygonCollision2D.IsPointStrictlyInsidePolygon(new(0.0, -vGrooveDepth + 2.0), diePoly.Points, 0.01));
        Assert.False(PolygonCollision2D.IsPointStrictlyInsidePolygon(new(-45.0, -vGrooveDepth), diePoly.Points, 0.01));
        Assert.False(PolygonCollision2D.IsPointStrictlyInsidePolygon(new(0.0, -vGrooveDepth), diePoly.Points, 0.01));
    }

    [Fact]
    public void BuildScene_ShortFlangeVBottomAndAcutePunchCrashes_AreCaughtWithoutBlindZones()
    {
        var narrowSheetThroughVBottom = SimulationSceneBuilder.BuildScene(CreateClear90Request() with
        {
            FrontFlangeMm = 6.0, RearFlangeMm = 6.0, CurrentIncludedAngleDeg = 90.0, CurrentPenetrationMm = 18.0
        });
        Assert.Contains(narrowSheetThroughVBottom.CollisionMarkers, m => m.RoleA == "SHEET" && m.RoleB == "DIE" && m.Severity == "COLLISION_CRITICAL");
        Assert.Contains(narrowSheetThroughVBottom.CollisionMarkers, m => m.RoleA == "PUNCH" && m.RoleB == "DIE" && m.Severity == "COLLISION_CRITICAL");

        var shortWingAcuteOnWidePunch = SimulationSceneBuilder.BuildScene(CreateClear90Request() with
        {
            Punch = CreatePunch(heightMm: 120.0, angleDeg: 86.0),
            FrontFlangeMm = 15.0, RearFlangeMm = 15.0, CurrentIncludedAngleDeg = 40.0, CurrentPenetrationMm = 8.0
        });
        Assert.Contains(shortWingAcuteOnWidePunch.CollisionMarkers, m => m.RoleA == "SHEET" && m.RoleB == "PUNCH" && m.Severity == "COLLISION_CRITICAL");

        var deepBedCrash = SimulationSceneBuilder.BuildScene(CreateClear90Request() with
        {
            CurrentIncludedAngleDeg = 120.0, CurrentPenetrationMm = 65.0, BackgaugeXMm = 0.0, BackgaugeRMm = 40.0
        });
        Assert.Contains(deepBedCrash.CollisionMarkers, m => m.RoleA == "SHEET" && m.RoleB == "LOWER_BED" && m.Severity == "COLLISION_CRITICAL");
        Assert.Contains(deepBedCrash.CollisionMarkers, m => m.RoleA == "PUNCH" && m.RoleB == "BACKGAUGE_FINGER" && m.Severity == "COLLISION_CRITICAL");

        var overflowScene = SimulationSceneBuilder.BuildScene(CreateClear90Request() with { BendLengthMm = 1200.0 });
        var clampedSheet = Assert.Single(overflowScene.Meshes3D, m => m.Role == "SHEET");
        Assert.Equal(0.0, clampedSheet.ZStartMm, 6);
        Assert.Equal(1000.0, clampedSheet.ZEndMm, 6);
        Assert.Contains(overflowScene.CollisionMarkers, m => m.Severity == "SHEET_EXCEEDS_BED_LENGTH");
    }

    [Fact]
    public void BuildScene_UnverifiedDxfToolGeometry_EmitsSingleMandatoryUnverifiedMarker()
    {
        var punchDraftScene = SimulationSceneBuilder.BuildScene(
            CreateClear90Request() with { Punch = PunchSnapshot.CreateDxfDraft("PUNCH-DXF-01", "Imported Draft Punch") });
        var marker = Assert.Single(punchDraftScene.CollisionMarkers);
        Assert.Equal(new CollisionMarkerDto("TOOLING", "SCENE", new Point2DDto(0.0, 0.0), "UNVERIFIED_GEOMETRY"), marker);

        var dieDraftScene = SimulationSceneBuilder.BuildScene(
            CreateClear90Request() with { Die = DieSnapshot.CreateDxfDraft("DIE-DXF-01", "Imported Draft Die") });
        Assert.Single(dieDraftScene.CollisionMarkers, m => m.Severity == "UNVERIFIED_GEOMETRY");
    }

    [Fact]
    public void SegmentNumericsExtremeCoordinatesValidationAndJsonRoundTrip_PreserveExactInvariants()
    {
        Assert.True(PolygonCollision2D.TrySegmentIntersection(new(5.0, 0.0), new(5.0, 0.0), new(0.0, 0.0), new(10.0, 0.0), 0.0, out var degHit));
        Assert.Equal(5.0, degHit.XMm, 6);
        Assert.False(PolygonCollision2D.TrySegmentIntersection(new(5.0, 2.0), new(5.0, 2.0), new(0.0, 0.0), new(10.0, 0.0), 0.0, out _));
        Assert.False(PolygonCollision2D.TrySegmentIntersection(new(0.0, 0.0), new(3.0, 0.0), new(5.0, 0.0), new(10.0, 0.0), 0.01, out _));

        Assert.True(PolygonCollision2D.TrySegmentIntersection(new(0.0, 0.0), new(1000.0, 0.0), new(0.0, -1e-10), new(1000.0, 8e-10), 0.0, out var grazePt));
        Assert.InRange(grazePt.XMm, 110.0, 112.0);

        Assert.True(PolygonCollision2D.TrySegmentIntersection(new(0.0, 0.0), new(1e160, 1e160), new(0.0, 1e160), new(1e160, 0.0), 0.0, out var hugePt));
        Assert.True(double.IsFinite(hugePt.XMm) && double.IsFinite(hugePt.YMm));
        Assert.Throws<ArgumentException>(() => PolygonCollision2D.FindPolygonCollision(new("BAD", [new(0.0, 0.0), null!, new(1.0, 1.0)]), new("OK", [new(0.0, 0.0), new(2.0, 0.0), new(1.0, 2.0)]), 0.01, out _));

        Assert.Throws<DomainException>(() => CreateClear90Request() with { OpeningMm = 1e308 });
        Assert.Throws<DomainException>(() => CreateClear90Request() with { FingerZ1Mm = -1.0 });
        Assert.Throws<DomainException>(() => CreateClear90Request() with { CurrentIncludedAngleDeg = 0.0 });
        Assert.Throws<DomainException>(() => CreateClear90Request() with { CurrentIncludedAngleDeg = 180.1 });
        Assert.Throws<DomainException>(() => CreateClear90Request() with { CurrentPenetrationMm = -0.1 });
        Assert.Throws<DomainException>(() => CreateClear90Request() with { ThicknessMm = double.NaN });
        Assert.Throws<DomainException>(() => CreateClear90Request() with { Profile = null! });

        var scene = SimulationSceneBuilder.BuildScene(CreateClear90Request());
        string json = JsonSerializer.Serialize(scene, ContractJson.DefaultOptions);
        Assert.Equal(scene, JsonSerializer.Deserialize<RenderSceneDto>(json, ContractJson.DefaultOptions));
    }
}
