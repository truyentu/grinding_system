using Pressbrake.Contracts.Protocol;

namespace Pressbrake.Contracts.Dto;

public sealed record ForceAdvisoryDto(
    string StrengthDefinition,
    double? ForceN,
    double? ForcePerLengthNPerMm,
    double? ForceTon,
    double? ToolLoadTonPerMeter,
    double? MachineLimitTon,
    double? ToolLimitTonPerMeter,
    string Badge,
    IReadOnlyList<string> Warnings)
{
    public const string RequiredBadge = "ESTIMATED_ADVISORY";

    public double? ForceN { get; init => field = ContractGuard.RequireFinite(value, nameof(ForceN)); } = ContractGuard.RequireFinite(ForceN, nameof(ForceN));
    public double? ForcePerLengthNPerMm { get; init => field = ContractGuard.RequireFinite(value, nameof(ForcePerLengthNPerMm)); } = ContractGuard.RequireFinite(ForcePerLengthNPerMm, nameof(ForcePerLengthNPerMm));
    public double? ForceTon { get; init => field = ContractGuard.RequireFinite(value, nameof(ForceTon)); } = ContractGuard.RequireFinite(ForceTon, nameof(ForceTon));
    public double? ToolLoadTonPerMeter { get; init => field = ContractGuard.RequireFinite(value, nameof(ToolLoadTonPerMeter)); } = ContractGuard.RequireFinite(ToolLoadTonPerMeter, nameof(ToolLoadTonPerMeter));
    public double? MachineLimitTon { get; init => field = ContractGuard.RequireFinite(value, nameof(MachineLimitTon)); } = ContractGuard.RequireFinite(MachineLimitTon, nameof(MachineLimitTon));
    public double? ToolLimitTonPerMeter { get; init => field = ContractGuard.RequireFinite(value, nameof(ToolLimitTonPerMeter)); } = ContractGuard.RequireFinite(ToolLimitTonPerMeter, nameof(ToolLimitTonPerMeter));
    public string Badge { get; init => field = ContractGuard.RequireExact(value, RequiredBadge, nameof(Badge)); } = ContractGuard.RequireExact(Badge, RequiredBadge, nameof(Badge));
    public IReadOnlyList<string> Warnings { get; init => field = ContractGuard.Snapshot(value, nameof(Warnings)); } = ContractGuard.Snapshot(Warnings, nameof(Warnings));

    public bool Equals(ForceAdvisoryDto? other)
        => other is not null
        && string.Equals(StrengthDefinition, other.StrengthDefinition, StringComparison.Ordinal)
        && ForceN == other.ForceN && ForcePerLengthNPerMm == other.ForcePerLengthNPerMm
        && ForceTon == other.ForceTon && ToolLoadTonPerMeter == other.ToolLoadTonPerMeter
        && MachineLimitTon == other.MachineLimitTon && ToolLimitTonPerMeter == other.ToolLimitTonPerMeter
        && string.Equals(Badge, other.Badge, StringComparison.Ordinal)
        && ContractGuard.SeqEq(Warnings, other.Warnings);

    public override int GetHashCode()
    {
        var hash = new HashCode();
        hash.Add(StrengthDefinition, StringComparer.Ordinal);
        hash.Add(ForceN); hash.Add(ForcePerLengthNPerMm); hash.Add(ForceTon);
        hash.Add(ToolLoadTonPerMeter); hash.Add(MachineLimitTon); hash.Add(ToolLimitTonPerMeter);
        hash.Add(Badge, StringComparer.Ordinal);
        ContractGuard.AddSeq(ref hash, Warnings);
        return hash.ToHashCode();
    }
}

public sealed record Point2DDto(double XMm, double YMm)
{
    public double XMm { get; init => field = ContractGuard.RequireFinite(value, nameof(XMm)); } = ContractGuard.RequireFinite(XMm, nameof(XMm));
    public double YMm { get; init => field = ContractGuard.RequireFinite(value, nameof(YMm)); } = ContractGuard.RequireFinite(YMm, nameof(YMm));
}

public sealed record Polygon2DDto(string Role, IReadOnlyList<Point2DDto> Points)
{
    public IReadOnlyList<Point2DDto> Points { get; init => field = ContractGuard.Snapshot(value, nameof(Points)); } = ContractGuard.Snapshot(Points, nameof(Points));

    public bool Equals(Polygon2DDto? other)
        => other is not null && string.Equals(Role, other.Role, StringComparison.Ordinal) && ContractGuard.SeqEq(Points, other.Points);

    public override int GetHashCode()
    {
        var hash = new HashCode();
        hash.Add(Role, StringComparer.Ordinal);
        ContractGuard.AddSeq(ref hash, Points);
        return hash.ToHashCode();
    }
}

public sealed record ExtrudedMesh3DDto(string Role, double ZStartMm, double ZEndMm, IReadOnlyList<Point2DDto> CrossSection)
{
    public double ZStartMm { get; init => field = ContractGuard.RequireFinite(value, nameof(ZStartMm)); } = ContractGuard.RequireFinite(ZStartMm, nameof(ZStartMm));
    public double ZEndMm { get; init => field = ContractGuard.RequireFinite(value, nameof(ZEndMm)); } = ContractGuard.RequireFinite(ZEndMm, nameof(ZEndMm));
    public IReadOnlyList<Point2DDto> CrossSection { get; init => field = ContractGuard.Snapshot(value, nameof(CrossSection)); } = ContractGuard.Snapshot(CrossSection, nameof(CrossSection));

    public bool Equals(ExtrudedMesh3DDto? other)
        => other is not null && string.Equals(Role, other.Role, StringComparison.Ordinal)
        && ZStartMm == other.ZStartMm && ZEndMm == other.ZEndMm && ContractGuard.SeqEq(CrossSection, other.CrossSection);

    public override int GetHashCode()
    {
        var hash = new HashCode();
        hash.Add(Role, StringComparer.Ordinal); hash.Add(ZStartMm); hash.Add(ZEndMm);
        ContractGuard.AddSeq(ref hash, CrossSection);
        return hash.ToHashCode();
    }
}

public sealed record CollisionMarkerDto(string RoleA, string RoleB, Point2DDto ContactPoint, string Severity);

public sealed record RenderSceneDto(
    long RenderSceneRevision,
    IReadOnlyList<Polygon2DDto> Polygons2D,
    IReadOnlyList<ExtrudedMesh3DDto> Meshes3D,
    string CollisionBadge,
    IReadOnlyList<CollisionMarkerDto> CollisionMarkers)
{
    public const string RequiredCollisionBadge = "SIM_2D_COLLISION_ADVISORY";

    public IReadOnlyList<Polygon2DDto> Polygons2D { get; init => field = ContractGuard.Snapshot(value, nameof(Polygons2D)); } = ContractGuard.Snapshot(Polygons2D, nameof(Polygons2D));
    public IReadOnlyList<ExtrudedMesh3DDto> Meshes3D { get; init => field = ContractGuard.Snapshot(value, nameof(Meshes3D)); } = ContractGuard.Snapshot(Meshes3D, nameof(Meshes3D));
    public string CollisionBadge { get; init => field = ContractGuard.RequireExact(value, RequiredCollisionBadge, nameof(CollisionBadge)); } = ContractGuard.RequireExact(CollisionBadge, RequiredCollisionBadge, nameof(CollisionBadge));
    public IReadOnlyList<CollisionMarkerDto> CollisionMarkers { get; init => field = ContractGuard.Snapshot(value, nameof(CollisionMarkers)); } = ContractGuard.Snapshot(CollisionMarkers, nameof(CollisionMarkers));

    public bool Equals(RenderSceneDto? other)
        => other is not null && RenderSceneRevision == other.RenderSceneRevision
        && ContractGuard.SeqEq(Polygons2D, other.Polygons2D) && ContractGuard.SeqEq(Meshes3D, other.Meshes3D)
        && string.Equals(CollisionBadge, other.CollisionBadge, StringComparison.Ordinal)
        && ContractGuard.SeqEq(CollisionMarkers, other.CollisionMarkers);

    public override int GetHashCode()
    {
        var hash = new HashCode();
        hash.Add(RenderSceneRevision);
        ContractGuard.AddSeq(ref hash, Polygons2D); ContractGuard.AddSeq(ref hash, Meshes3D);
        hash.Add(CollisionBadge, StringComparer.Ordinal);
        ContractGuard.AddSeq(ref hash, CollisionMarkers);
        return hash.ToHashCode();
    }
}

public sealed record FlywheelRecordDto(
    string ObservationId,
    string RecordedUtc,
    string MachineId,
    string MachineProfile,
    string Origin,
    int SchemaVersion,
    string MaterialId,
    double ThicknessMm,
    double DieOpeningMm,
    double BendLengthMm,
    double TargetAngleUnloadedDeg,
    double AppliedDepthMm,
    double? MeasuredAngleUnloadedDeg,
    string? MeasuredLocation,
    string OutcomeStatus)
{
    public double ThicknessMm { get; init => field = ContractGuard.RequireFinite(value, nameof(ThicknessMm)); } = ContractGuard.RequireFinite(ThicknessMm, nameof(ThicknessMm));
    public double DieOpeningMm { get; init => field = ContractGuard.RequireFinite(value, nameof(DieOpeningMm)); } = ContractGuard.RequireFinite(DieOpeningMm, nameof(DieOpeningMm));
    public double BendLengthMm { get; init => field = ContractGuard.RequireFinite(value, nameof(BendLengthMm)); } = ContractGuard.RequireFinite(BendLengthMm, nameof(BendLengthMm));
    public double TargetAngleUnloadedDeg { get; init => field = ContractGuard.RequireFinite(value, nameof(TargetAngleUnloadedDeg)); } = ContractGuard.RequireFinite(TargetAngleUnloadedDeg, nameof(TargetAngleUnloadedDeg));
    public double AppliedDepthMm { get; init => field = ContractGuard.RequireFinite(value, nameof(AppliedDepthMm)); } = ContractGuard.RequireFinite(AppliedDepthMm, nameof(AppliedDepthMm));
    public double? MeasuredAngleUnloadedDeg { get; init => field = ContractGuard.RequireFinite(value, nameof(MeasuredAngleUnloadedDeg)); } = ContractGuard.RequireFinite(MeasuredAngleUnloadedDeg, nameof(MeasuredAngleUnloadedDeg));
}
