using Pressbrake.Contracts.Dto;
using Pressbrake.Domain;

namespace Pressbrake.Simulation.Geometry;

public sealed record SimulationSceneRequest(
    long RenderSceneRevision, MachineProfileState Profile, PunchSnapshot Punch, DieSnapshot Die,
    double ThicknessMm, double BendLengthMm, double FrontFlangeMm, double RearFlangeMm,
    double CurrentIncludedAngleDeg, double CurrentPenetrationMm, double OpeningMm,
    double BackgaugeXMm, double BackgaugeRMm, double? FingerZ1Mm = null, double? FingerZ2Mm = null,
    bool ReverseOrientation = false)
{
    public const double MaxDimensionMm = 1_000_000.0;
    private const string ErrorCode = "INVALID_SIMULATION_REQUEST";

    public long RenderSceneRevision { get; init => field = value >= 1 ? value : throw new DomainException(ErrorCode, "RenderSceneRevision must be >= 1."); }
        = RenderSceneRevision >= 1 ? RenderSceneRevision : throw new DomainException(ErrorCode, "RenderSceneRevision must be >= 1.");
    public MachineProfileState Profile { get; init => field = RequireProfile(value); } = RequireProfile(Profile);
    public PunchSnapshot Punch { get; init => field = RequirePunch(value); } = RequirePunch(Punch);
    public DieSnapshot Die { get; init => field = RequireDie(value); } = RequireDie(Die);
    public double ThicknessMm { get; init => field = RequirePositiveBounded(value, nameof(ThicknessMm)); } = RequirePositiveBounded(ThicknessMm, nameof(ThicknessMm));
    public double BendLengthMm { get; init => field = RequirePositiveBounded(value, nameof(BendLengthMm)); } = RequirePositiveBounded(BendLengthMm, nameof(BendLengthMm));
    public double FrontFlangeMm { get; init => field = RequirePositiveBounded(value, nameof(FrontFlangeMm)); } = RequirePositiveBounded(FrontFlangeMm, nameof(FrontFlangeMm));
    public double RearFlangeMm { get; init => field = RequirePositiveBounded(value, nameof(RearFlangeMm)); } = RequirePositiveBounded(RearFlangeMm, nameof(RearFlangeMm));
    public double CurrentIncludedAngleDeg { get; init => field = RequireAngle(value); } = RequireAngle(CurrentIncludedAngleDeg);
    public double CurrentPenetrationMm { get; init => field = RequireNonNegativeBounded(value, nameof(CurrentPenetrationMm)); } = RequireNonNegativeBounded(CurrentPenetrationMm, nameof(CurrentPenetrationMm));
    public double OpeningMm { get; init => field = RequireNonNegativeBounded(value, nameof(OpeningMm)); } = RequireNonNegativeBounded(OpeningMm, nameof(OpeningMm));
    public double BackgaugeXMm { get; init => field = RequireNonNegativeBounded(value, nameof(BackgaugeXMm)); } = RequireNonNegativeBounded(BackgaugeXMm, nameof(BackgaugeXMm));
    public double BackgaugeRMm { get; init => field = RequireSignedBounded(value, nameof(BackgaugeRMm)); } = RequireSignedBounded(BackgaugeRMm, nameof(BackgaugeRMm));
    public double? FingerZ1Mm { get; init => field = RequireOptionalFingerZ(value, nameof(FingerZ1Mm)); } = RequireOptionalFingerZ(FingerZ1Mm, nameof(FingerZ1Mm));
    public double? FingerZ2Mm { get; init => field = RequireOptionalFingerZ(value, nameof(FingerZ2Mm)); } = RequireOptionalFingerZ(FingerZ2Mm, nameof(FingerZ2Mm));

    private static MachineProfileState RequireProfile(MachineProfileState? v)
        => v is null ? throw new DomainException(ErrorCode, "Profile cannot be null.")
            : v.BedLengthMm <= MaxDimensionMm ? v : throw new DomainException(ErrorCode, "Profile.BedLengthMm exceeds MaxDimensionMm.");
    private static PunchSnapshot RequirePunch(PunchSnapshot? v)
        => v is null ? throw new DomainException(ErrorCode, "Punch cannot be null.")
            : v.HeightMm <= MaxDimensionMm ? v : throw new DomainException(ErrorCode, "Punch.HeightMm exceeds MaxDimensionMm.");
    private static DieSnapshot RequireDie(DieSnapshot? v)
        => v is null ? throw new DomainException(ErrorCode, "Die cannot be null.")
            : v.VOpeningMm <= MaxDimensionMm && v.HeightMm <= MaxDimensionMm ? v : throw new DomainException(ErrorCode, "Die dimensions exceed MaxDimensionMm.");
    private static double RequirePositiveBounded(double v, string name)
        => double.IsFinite(v) && v > 0.0 && v <= MaxDimensionMm ? v : throw new DomainException(ErrorCode, $"{name} must be in (0, {MaxDimensionMm}].");
    private static double RequireNonNegativeBounded(double v, string name)
        => double.IsFinite(v) && v >= 0.0 && v <= MaxDimensionMm ? v : throw new DomainException(ErrorCode, $"{name} must be in [0, {MaxDimensionMm}].");
    private static double RequireSignedBounded(double v, string name)
        => double.IsFinite(v) && Math.Abs(v) <= MaxDimensionMm ? v : throw new DomainException(ErrorCode, $"{name} must be within [-{MaxDimensionMm}, {MaxDimensionMm}].");
    private static double? RequireOptionalFingerZ(double? v, string name)
        => !v.HasValue ? null : RequireNonNegativeBounded(v.Value, name);
    private static double RequireAngle(double v)
        => double.IsFinite(v) && v > 0.0 && v <= 180.0 ? v : throw new DomainException(ErrorCode, "CurrentIncludedAngleDeg must be in (0, 180].");
}

public static class SimulationSceneBuilder
{
    private const double HalfPunchBodyWidthMm = 14.0;
    private const double HalfUpperBeamWidthMm = 45.0;
    private const double UpperBeamHeightMm = 100.0;
    private const double FingerDepthXMm = 35.0;
    private const double FingerHeightYMm = 20.0;
    private const double HalfFingerWidthZMm = 12.0;
    private const double ContactToleranceMm = 0.05;
    private const double ForbiddenContactToleranceMm = 0.001;

    public static RenderSceneDto BuildScene(SimulationSceneRequest req)
    {
        if (req is null) throw new DomainException("INVALID_SIMULATION_REQUEST", "SimulationSceneRequest cannot be null.");

        double t = req.ThicknessMm, d = req.CurrentPenetrationMm;
        double halfTurnRad = ((180.0 - req.CurrentIncludedAngleDeg) * 0.5) * (Math.PI / 180.0);
        double cosHalf = Math.Cos(halfTurnRad), sinHalf = Math.Sin(halfTurnRad), safeCos = Math.Max(0.15, cosHalf);

        double dieV = req.Die.VOpeningMm, halfV = dieV * 0.5;
        double dieWidth = Math.Max(dieV + 30.0, 60.0), halfDieW = dieWidth * 0.5, dieBottomY = -req.Die.HeightMm;
        double halfBedW = Math.Max(dieWidth + 40.0, 120.0) * 0.5;
        var lowerBedPoly = BuildBox("LOWER_BED", -halfBedW, halfBedW, dieBottomY - 80.0, dieBottomY);

        double punchTipY = d > 0.0 ? (-d + t / safeCos) : (t + req.OpeningMm);
        double punchTopY = punchTipY + req.Punch.HeightMm;
        var upperBeamPoly = BuildBox("UPPER_BEAM", -HalfUpperBeamWidthMm, HalfUpperBeamWidthMm, punchTopY, punchTopY + UpperBeamHeightMm);
        var sheetPoly = BuildSheetPolygon(req, t, d, cosHalf, sinHalf, safeCos);
        var backgaugePoly = BuildBox("BACKGAUGE_FINGER", req.BackgaugeXMm, req.BackgaugeXMm + FingerDepthXMm, req.BackgaugeRMm - FingerHeightYMm, req.BackgaugeRMm);

        var markers = new List<CollisionMarkerDto>(6);
        Polygon2DDto punchPoly, diePoly;
        if (!req.Punch.GeometryUsable || !req.Die.GeometryUsable)
        {
            punchPoly = BuildBox("PUNCH", -HalfPunchBodyWidthMm, HalfPunchBodyWidthMm, punchTipY, punchTopY);
            diePoly = BuildBox("DIE", -halfDieW, halfDieW, dieBottomY, 0.0);
            markers.Add(new CollisionMarkerDto("TOOLING", "SCENE", new Point2DDto(0.0, 0.0), "UNVERIFIED_GEOMETRY"));
        }
        else
        {
            double tanPunchHalf = Math.Tan((req.Punch.AngleDeg * 0.5) * (Math.PI / 180.0));
            punchPoly = BuildPunchPolygon(punchTipY, punchTopY, req.Punch.HeightMm, tanPunchHalf);
            double vGrooveDepth = Math.Min(req.Die.HeightMm * 0.85, halfV / Math.Tan((req.Die.AngleDeg * 0.5) * (Math.PI / 180.0)));
            diePoly = new Polygon2DDto("DIE",
            [
                new(-halfDieW, dieBottomY), new(halfDieW, dieBottomY), new(halfDieW, 0.0),
                new(halfV, 0.0), new(0.0, -vGrooveDepth), new(-halfV, 0.0), new(-halfDieW, 0.0)
            ]);

            CheckPair(sheetPoly, upperBeamPoly, ForbiddenContactToleranceMm, "COLLISION_CRITICAL", markers);
            CheckPair(sheetPoly, punchPoly, ContactToleranceMm, "COLLISION_CRITICAL", markers);
            CheckPair(sheetPoly, diePoly, ContactToleranceMm, "COLLISION_CRITICAL", markers);
            CheckPair(sheetPoly, lowerBedPoly, ForbiddenContactToleranceMm, "COLLISION_CRITICAL", markers);
            CheckPair(sheetPoly, backgaugePoly, ContactToleranceMm, "COLLISION_ADVISORY", markers);
            CheckPair(punchPoly, diePoly, ForbiddenContactToleranceMm, "COLLISION_CRITICAL", markers);
            CheckPair(punchPoly, lowerBedPoly, ForbiddenContactToleranceMm, "COLLISION_CRITICAL", markers);
            CheckPair(punchPoly, backgaugePoly, ForbiddenContactToleranceMm, "COLLISION_CRITICAL", markers);
            CheckPair(upperBeamPoly, diePoly, ForbiddenContactToleranceMm, "COLLISION_CRITICAL", markers);
            CheckPair(upperBeamPoly, lowerBedPoly, ForbiddenContactToleranceMm, "COLLISION_CRITICAL", markers);
            CheckPair(upperBeamPoly, backgaugePoly, ForbiddenContactToleranceMm, "COLLISION_CRITICAL", markers);
            CheckPair(diePoly, backgaugePoly, ForbiddenContactToleranceMm, "COLLISION_CRITICAL", markers);
            CheckPair(lowerBedPoly, backgaugePoly, ForbiddenContactToleranceMm, "COLLISION_CRITICAL", markers);
        }

        double bedLen = req.Profile.BedLengthMm;
        if (req.BendLengthMm > bedLen)
            markers.Add(new CollisionMarkerDto("SHEET", "LOWER_BED", new Point2DDto(0.0, 0.0), "SHEET_EXCEEDS_BED_LENGTH"));

        double sheetZStart = Math.Max(0.0, (bedLen - req.BendLengthMm) * 0.5);
        double sheetZEnd = Math.Min(bedLen, (bedLen + req.BendLengthMm) * 0.5);
        Polygon2DDto[] polygons2D = [upperBeamPoly, punchPoly, sheetPoly, diePoly, lowerBedPoly, backgaugePoly];
        var meshes3D = new List<ExtrudedMesh3DDto>(7)
        {
            new("UPPER_BEAM", 0.0, bedLen, upperBeamPoly.Points),
            new("PUNCH", 0.0, bedLen, punchPoly.Points),
            new("SHEET", sheetZStart, sheetZEnd, sheetPoly.Points),
            new("DIE", 0.0, bedLen, diePoly.Points),
            new("LOWER_BED", 0.0, bedLen, lowerBedPoly.Points)
        };
        TryAddFingerMesh(req.FingerZ1Mm, "Z1", req.Profile, bedLen, backgaugePoly.Points, meshes3D);
        TryAddFingerMesh(req.FingerZ2Mm, "Z2", req.Profile, bedLen, backgaugePoly.Points, meshes3D);

        return new RenderSceneDto(req.RenderSceneRevision, polygons2D, meshes3D, RenderSceneDto.RequiredCollisionBadge, markers);
    }

    private static Polygon2DDto BuildSheetPolygon(SimulationSceneRequest req, double t, double d, double cosHalf, double sinHalf, double safeCos)
    {
        double frontLen = req.ReverseOrientation ? req.RearFlangeMm : req.FrontFlangeMm;
        double rearLen = req.ReverseOrientation ? req.FrontFlangeMm : req.RearFlangeMm;
        if (Math.Abs(180.0 - req.CurrentIncludedAngleDeg) <= 1e-9)
            return BuildBox("SHEET", -frontLen, rearLen, -d, -d + t);

        double innerApexY = -d + t / safeCos;
        bool usePerpCap = cosHalf >= 0.15 && rearLen * cosHalf > t * sinHalf + 1e-4 && frontLen * cosHalf > t * sinHalf + 1e-4;
        var tRear = usePerpCap
            ? new Point2DDto(rearLen * cosHalf - t * sinHalf, -d + rearLen * sinHalf + t * cosHalf)
            : new Point2DDto(rearLen * cosHalf, innerApexY + rearLen * sinHalf);
        var tFront = usePerpCap
            ? new Point2DDto(-frontLen * cosHalf + t * sinHalf, -d + frontLen * sinHalf + t * cosHalf)
            : new Point2DDto(-frontLen * cosHalf, innerApexY + frontLen * sinHalf);
        return new Polygon2DDto("SHEET",
            [new(0.0, -d), new(rearLen * cosHalf, -d + rearLen * sinHalf), tRear, new(0.0, innerApexY), tFront, new(-frontLen * cosHalf, -d + frontLen * sinHalf)]);
    }

    private static Polygon2DDto BuildPunchPolygon(double tipY, double topY, double heightMm, double tanPunchHalf)
    {
        double bevelHeight = HalfPunchBodyWidthMm / tanPunchHalf;
        if (bevelHeight < heightMm - 1e-6)
        {
            double sY = tipY + bevelHeight;
            return new Polygon2DDto("PUNCH", [new(0.0, tipY), new(HalfPunchBodyWidthMm, sY), new(HalfPunchBodyWidthMm, topY), new(-HalfPunchBodyWidthMm, topY), new(-HalfPunchBodyWidthMm, sY)]);
        }
        double halfTopW = Math.Max(0.5, Math.Min(HalfPunchBodyWidthMm, heightMm * tanPunchHalf));
        return new Polygon2DDto("PUNCH", [new(0.0, tipY), new(halfTopW, topY), new(-halfTopW, topY)]);
    }

    private static void CheckPair(Polygon2DDto a, Polygon2DDto b, double tolMm, string severity, List<CollisionMarkerDto> markers)
    {
        if (PolygonCollision2D.FindPolygonCollision(a, b, tolMm, out var pt))
            markers.Add(new CollisionMarkerDto(a.Role, b.Role, pt, severity));
    }

    private static void TryAddFingerMesh(double? fingerZ, string axisName, MachineProfileState profile, double bedLen, IReadOnlyList<Point2DDto> crossSection, List<ExtrudedMesh3DDto> meshes)
    {
        if (fingerZ is not double z || z < 0.0 || z > bedLen || !profile.ActiveAxes.Contains(axisName, StringComparer.Ordinal)) return;
        double zStart = Math.Max(0.0, z - HalfFingerWidthZMm), zEnd = Math.Min(bedLen, z + HalfFingerWidthZMm);
        if (zEnd > zStart) meshes.Add(new ExtrudedMesh3DDto("BACKGAUGE_FINGER", zStart, zEnd, crossSection));
    }

    private static Polygon2DDto BuildBox(string role, double x0, double x1, double y0, double y1)
        => new(role, [new(x0, y0), new(x1, y0), new(x1, y1), new(x0, y1)]);
}
