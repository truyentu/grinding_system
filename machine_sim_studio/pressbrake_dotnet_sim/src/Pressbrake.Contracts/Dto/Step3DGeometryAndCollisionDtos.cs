using Pressbrake.Contracts.Protocol;

namespace Pressbrake.Contracts.Dto;

/// <summary>Finite 3D millimeter vector for Foil Hinge Tree vertices, normals, axes, and AABB bounds.</summary>
public sealed record Vec3Dto(double X, double Y, double Z)
{
    public double X { get; init => field = ContractGuard.RequireFinite(value, nameof(X)); }
        = ContractGuard.RequireFinite(X, nameof(X));
    public double Y { get; init => field = ContractGuard.RequireFinite(value, nameof(Y)); }
        = ContractGuard.RequireFinite(Y, nameof(Y));
    public double Z { get; init => field = ContractGuard.RequireFinite(value, nameof(Z)); }
        = ContractGuard.RequireFinite(Z, nameof(Z));
}

/// <summary>2D flat-pattern bend crease with canonical ISO beta/theta angles and DIN/ISO compensation.</summary>
public sealed record FlatBendLine2DDto(
    string BendId,
    int BendOrder,
    Point2DDto Start,
    Point2DDto End,
    double IncludedAngleBetaDeg,
    double DeflectionAngleThetaDeg,
    string Direction,
    string BendKind,
    double InnerRadiusMm,
    double BendAllowanceMm,
    double BendDeductionMm,
    double EffectiveKFactor,
    double BendLengthMm,
    bool IsVirtualBend)
{
    public double IncludedAngleBetaDeg { get; init => field = ContractGuard.RequireFinite(value, nameof(IncludedAngleBetaDeg)); }
        = ContractGuard.RequireFinite(IncludedAngleBetaDeg, nameof(IncludedAngleBetaDeg));
    public double DeflectionAngleThetaDeg { get; init => field = ContractGuard.RequireFinite(value, nameof(DeflectionAngleThetaDeg)); }
        = ContractGuard.RequireFinite(DeflectionAngleThetaDeg, nameof(DeflectionAngleThetaDeg));
    public double InnerRadiusMm { get; init => field = ContractGuard.RequireFinite(value, nameof(InnerRadiusMm)); }
        = ContractGuard.RequireFinite(InnerRadiusMm, nameof(InnerRadiusMm));
    public double BendAllowanceMm { get; init => field = ContractGuard.RequireFinite(value, nameof(BendAllowanceMm)); }
        = ContractGuard.RequireFinite(BendAllowanceMm, nameof(BendAllowanceMm));
    public double BendDeductionMm { get; init => field = ContractGuard.RequireFinite(value, nameof(BendDeductionMm)); }
        = ContractGuard.RequireFinite(BendDeductionMm, nameof(BendDeductionMm));
    public double EffectiveKFactor { get; init => field = ContractGuard.RequireFinite(value, nameof(EffectiveKFactor)); }
        = ContractGuard.RequireFinite(EffectiveKFactor, nameof(EffectiveKFactor));
    public double BendLengthMm { get; init => field = ContractGuard.RequireFinite(value, nameof(BendLengthMm)); }
        = ContractGuard.RequireFinite(BendLengthMm, nameof(BendLengthMm));
}

/// <summary>Conical countersink hole annotation filtered to smallest through-hole diameter for laser cutting.</summary>
public sealed record CountersinkFeatureDto(
    Point2DDto Center,
    double ThroughDiameterMm,
    double OuterDiameterMm,
    double ConeAngleDeg,
    int FlangeId)
{
    public double ThroughDiameterMm { get; init => field = ContractGuard.RequireFinite(value, nameof(ThroughDiameterMm)); }
        = ContractGuard.RequireFinite(ThroughDiameterMm, nameof(ThroughDiameterMm));
    public double OuterDiameterMm { get; init => field = ContractGuard.RequireFinite(value, nameof(OuterDiameterMm)); }
        = ContractGuard.RequireFinite(OuterDiameterMm, nameof(OuterDiameterMm));
    public double ConeAngleDeg { get; init => field = ContractGuard.RequireFinite(value, nameof(ConeAngleDeg)); }
        = ContractGuard.RequireFinite(ConeAngleDeg, nameof(ConeAngleDeg));
}

/// <summary>True 2D unfolded sheet-metal flat pattern with outer contour, holes/cutouts, bends &amp; self-overlap check.</summary>
public sealed record FlatPattern2DDto(
    IReadOnlyList<Point2DDto> OuterContour2D,
    IReadOnlyList<IReadOnlyList<Point2DDto>> InnerHoleLoops2D,
    IReadOnlyList<FlatBendLine2DDto> BendLines2D,
    IReadOnlyList<CountersinkFeatureDto> Countersinks,
    double WidthMm,
    double HeightMm,
    double FlatAreaMm2,
    bool HasSelfOverlap,
    IReadOnlyList<string> OverlapPairs)
{
    public IReadOnlyList<Point2DDto> OuterContour2D { get; init => field = ContractGuard.Snapshot(value, nameof(OuterContour2D)); }
        = ContractGuard.Snapshot(OuterContour2D, nameof(OuterContour2D));
    public IReadOnlyList<IReadOnlyList<Point2DDto>> InnerHoleLoops2D { get; init => field = SnapshotLoops(value); }
        = SnapshotLoops(InnerHoleLoops2D);
    public IReadOnlyList<FlatBendLine2DDto> BendLines2D { get; init => field = ContractGuard.Snapshot(value, nameof(BendLines2D)); }
        = ContractGuard.Snapshot(BendLines2D, nameof(BendLines2D));
    public IReadOnlyList<CountersinkFeatureDto> Countersinks { get; init => field = ContractGuard.Snapshot(value, nameof(Countersinks)); }
        = ContractGuard.Snapshot(Countersinks, nameof(Countersinks));
    public double WidthMm { get; init => field = ContractGuard.RequireFinite(value, nameof(WidthMm)); }
        = ContractGuard.RequireFinite(WidthMm, nameof(WidthMm));
    public double HeightMm { get; init => field = ContractGuard.RequireFinite(value, nameof(HeightMm)); }
        = ContractGuard.RequireFinite(HeightMm, nameof(HeightMm));
    public double FlatAreaMm2 { get; init => field = ContractGuard.RequireFinite(value, nameof(FlatAreaMm2)); }
        = ContractGuard.RequireFinite(FlatAreaMm2, nameof(FlatAreaMm2));
    public IReadOnlyList<string> OverlapPairs { get; init => field = ContractGuard.Snapshot(value, nameof(OverlapPairs)); }
        = ContractGuard.Snapshot(OverlapPairs, nameof(OverlapPairs));

    private static IReadOnlyList<IReadOnlyList<Point2DDto>> SnapshotLoops(IReadOnlyList<IReadOnlyList<Point2DDto>> loops)
    {
        ArgumentNullException.ThrowIfNull(loops);
        return loops.Select(l => (IReadOnlyList<Point2DDto>)ContractGuard.Snapshot(l, nameof(InnerHoleLoops2D))).ToArray();
    }

    public bool Equals(FlatPattern2DDto? other)
        => other is not null && WidthMm == other.WidthMm && HeightMm == other.HeightMm
        && FlatAreaMm2 == other.FlatAreaMm2 && HasSelfOverlap == other.HasSelfOverlap
        && ContractGuard.SeqEq(OuterContour2D, other.OuterContour2D)
        && InnerHoleLoops2D.Count == other.InnerHoleLoops2D.Count
        && InnerHoleLoops2D.Zip(other.InnerHoleLoops2D).All(p => ContractGuard.SeqEq(p.First, p.Second))
        && ContractGuard.SeqEq(BendLines2D, other.BendLines2D)
        && ContractGuard.SeqEq(Countersinks, other.Countersinks)
        && ContractGuard.SeqEq(OverlapPairs, other.OverlapPairs);

    public override int GetHashCode()
    {
        var h = new HashCode();
        h.Add(WidthMm); h.Add(HeightMm); h.Add(FlatAreaMm2); h.Add(HasSelfOverlap);
        ContractGuard.AddSeq(ref h, OuterContour2D);
        ContractGuard.AddSeq(ref h, BendLines2D);
        ContractGuard.AddSeq(ref h, Countersinks);
        ContractGuard.AddSeq(ref h, OverlapPairs);
        return h.ToHashCode();
    }
}

/// <summary>Rigid planar foil flange node in flat reference frame with triangles &amp; black CAD outline edges.</summary>
public sealed record FoilFlangeNodeDto(
    int FlangeId,
    int? ParentFlangeId,
    string? ConnectingBendId,
    bool IsBaseWeb,
    IReadOnlyList<Vec3Dto> FlatVertices,
    IReadOnlyList<int> TriangleIndices,
    IReadOnlyList<Vec3Dto> CadEdgeSegments,
    Vec3Dto FlatNormal)
{
    public IReadOnlyList<Vec3Dto> FlatVertices { get; init => field = ContractGuard.Snapshot(value, nameof(FlatVertices)); }
        = ContractGuard.Snapshot(FlatVertices, nameof(FlatVertices));
    public IReadOnlyList<int> TriangleIndices { get; init => field = ContractGuard.Snapshot(value, nameof(TriangleIndices)); }
        = ContractGuard.Snapshot(TriangleIndices, nameof(TriangleIndices));
    public IReadOnlyList<Vec3Dto> CadEdgeSegments { get; init => field = ContractGuard.Snapshot(value, nameof(CadEdgeSegments)); }
        = ContractGuard.Snapshot(CadEdgeSegments, nameof(CadEdgeSegments));

    public bool Equals(FoilFlangeNodeDto? other)
        => other is not null && FlangeId == other.FlangeId && ParentFlangeId == other.ParentFlangeId
        && string.Equals(ConnectingBendId, other.ConnectingBendId, StringComparison.Ordinal)
        && IsBaseWeb == other.IsBaseWeb && Equals(FlatNormal, other.FlatNormal)
        && ContractGuard.SeqEq(FlatVertices, other.FlatVertices)
        && ContractGuard.SeqEq(TriangleIndices, other.TriangleIndices)
        && ContractGuard.SeqEq(CadEdgeSegments, other.CadEdgeSegments);

    public override int GetHashCode()
    {
        var h = new HashCode();
        h.Add(FlangeId); h.Add(ParentFlangeId); h.Add(ConnectingBendId, StringComparer.Ordinal);
        h.Add(IsBaseWeb); h.Add(FlatNormal);
        ContractGuard.AddSeq(ref h, FlatVertices); ContractGuard.AddSeq(ref h, TriangleIndices);
        ContractGuard.AddSeq(ref h, CadEdgeSegments);
        return h.ToHashCode();
    }
}

/// <summary>Articulated hinge joint connecting parent and child foil flanges (supports non-parallel skew bends).</summary>
public sealed record FoilHingeJointDto(
    string BendId,
    int BendOrder,
    int ParentFlangeId,
    int ChildFlangeId,
    Vec3Dto HingeOriginFlat,
    Vec3Dto HingeAxisFlat,
    Vec3Dto ParentOutwardDirFlat,
    double IncludedAngleBetaDeg,
    double TargetDeflectionThetaDeg,
    int DirectionSign,
    double InnerRadiusMm,
    double BendAllowanceMm,
    double BendLengthMm,
    string BendKind,
    bool IsVirtualBend)
{
    public double IncludedAngleBetaDeg { get; init => field = ContractGuard.RequireFinite(value, nameof(IncludedAngleBetaDeg)); }
        = ContractGuard.RequireFinite(IncludedAngleBetaDeg, nameof(IncludedAngleBetaDeg));
    public double TargetDeflectionThetaDeg { get; init => field = ContractGuard.RequireFinite(value, nameof(TargetDeflectionThetaDeg)); }
        = ContractGuard.RequireFinite(TargetDeflectionThetaDeg, nameof(TargetDeflectionThetaDeg));
    public double InnerRadiusMm { get; init => field = ContractGuard.RequireFinite(value, nameof(InnerRadiusMm)); }
        = ContractGuard.RequireFinite(InnerRadiusMm, nameof(InnerRadiusMm));
    public double BendAllowanceMm { get; init => field = ContractGuard.RequireFinite(value, nameof(BendAllowanceMm)); }
        = ContractGuard.RequireFinite(BendAllowanceMm, nameof(BendAllowanceMm));
    public double BendLengthMm { get; init => field = ContractGuard.RequireFinite(value, nameof(BendLengthMm)); }
        = ContractGuard.RequireFinite(BendLengthMm, nameof(BendLengthMm));
}

/// <summary>Complete articulated 3D Foil Hinge Tree (`kb/03`) for 60 fps kinematic folding &amp; 4-level AABB-BVH collision.</summary>
public sealed record FoilHingeTreeDto(
    string PartName,
    double ThicknessMm,
    int RootFlangeId,
    bool AllBendsParallel,
    IReadOnlyList<FoilFlangeNodeDto> Flanges,
    IReadOnlyList<FoilHingeJointDto> Hinges)
{
    public double ThicknessMm { get; init => field = ContractGuard.RequireFinite(value, nameof(ThicknessMm)); }
        = ContractGuard.RequireFinite(ThicknessMm, nameof(ThicknessMm));
    public IReadOnlyList<FoilFlangeNodeDto> Flanges { get; init => field = ContractGuard.Snapshot(value, nameof(Flanges)); }
        = ContractGuard.Snapshot(Flanges, nameof(Flanges));
    public IReadOnlyList<FoilHingeJointDto> Hinges { get; init => field = ContractGuard.Snapshot(value, nameof(Hinges)); }
        = ContractGuard.Snapshot(Hinges, nameof(Hinges));

    public bool Equals(FoilHingeTreeDto? other)
        => other is not null && string.Equals(PartName, other.PartName, StringComparison.Ordinal)
        && ThicknessMm == other.ThicknessMm && RootFlangeId == other.RootFlangeId
        && AllBendsParallel == other.AllBendsParallel
        && ContractGuard.SeqEq(Flanges, other.Flanges) && ContractGuard.SeqEq(Hinges, other.Hinges);

    public override int GetHashCode()
    {
        var h = new HashCode();
        h.Add(PartName, StringComparer.Ordinal); h.Add(ThicknessMm); h.Add(RootFlangeId); h.Add(AllBendsParallel);
        ContractGuard.AddSeq(ref h, Flanges); ContractGuard.AddSeq(ref h, Hinges);
        return h.ToHashCode();
    }
}

/// <summary>Explainable swept-angle 3D collision &amp; part-extraction diagnostic (`kb/03`).</summary>
public sealed record CollisionDiagnosticDto(
    int StepIndex,
    string BendId,
    bool HasCollision,
    string PathMode,
    string CollidingGroup,
    int? CollidingFlangeId,
    double StopAngleThetaDeg,
    double TargetAngleThetaDeg,
    double OverbendAngleThetaDeg,
    double MinClearanceMm,
    Vec3Dto? InterferenceMinMm,
    Vec3Dto? InterferenceMaxMm,
    bool CanExtract,
    string ExtractionMode,
    double RequiredOpenHeightMm,
    string SuggestionCode,
    string DiagnosticMessage)
{
    public double StopAngleThetaDeg { get; init => field = ContractGuard.RequireFinite(value, nameof(StopAngleThetaDeg)); }
        = ContractGuard.RequireFinite(StopAngleThetaDeg, nameof(StopAngleThetaDeg));
    public double TargetAngleThetaDeg { get; init => field = ContractGuard.RequireFinite(value, nameof(TargetAngleThetaDeg)); }
        = ContractGuard.RequireFinite(TargetAngleThetaDeg, nameof(TargetAngleThetaDeg));
    public double OverbendAngleThetaDeg { get; init => field = ContractGuard.RequireFinite(value, nameof(OverbendAngleThetaDeg)); }
        = ContractGuard.RequireFinite(OverbendAngleThetaDeg, nameof(OverbendAngleThetaDeg));
    public double MinClearanceMm { get; init => field = ContractGuard.RequireFinite(value, nameof(MinClearanceMm)); }
        = ContractGuard.RequireFinite(MinClearanceMm, nameof(MinClearanceMm));
    public double RequiredOpenHeightMm { get; init => field = ContractGuard.RequireFinite(value, nameof(RequiredOpenHeightMm)); }
        = ContractGuard.RequireFinite(RequiredOpenHeightMm, nameof(RequiredOpenHeightMm));
}
