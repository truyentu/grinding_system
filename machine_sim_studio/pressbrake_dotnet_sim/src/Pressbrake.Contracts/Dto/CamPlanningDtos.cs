using Pressbrake.Contracts.Protocol;

namespace Pressbrake.Contracts.Dto;

/// <summary>Gooseneck punch concave recess cavity (<c>P23_Duflou2005CIRP</c>, <c>kb/05 §1.2</c>).</summary>
public sealed record PunchCFeatureDto(
    int CSide,
    double CDepthMm,
    double CLowMm,
    double CHighMm)
{
    public double CDepthMm { get; init => field = ContractGuard.RequireFinite(value, nameof(CDepthMm)); }
        = ContractGuard.RequireFinite(CDepthMm, nameof(CDepthMm));
    public double CLowMm { get; init => field = ContractGuard.RequireFinite(value, nameof(CLowMm)); }
        = ContractGuard.RequireFinite(CLowMm, nameof(CLowMm));
    public double CHighMm { get; init => field = ContractGuard.RequireFinite(value, nameof(CHighMm)); }
        = ContractGuard.RequireFinite(CHighMm, nameof(CHighMm));
}

/// <summary>Single physical punch/die segment piece placed along a station (<c>LEFT_HORN</c>/<c>STD</c>/<c>RIGHT_HORN</c>).</summary>
public sealed record ToolSegmentPieceDto(
    string Kind,
    double LengthMm,
    double ZStartMm,
    bool Flipped)
{
    public double LengthMm { get; init => field = ContractGuard.RequireFinite(value, nameof(LengthMm)); }
        = ContractGuard.RequireFinite(LengthMm, nameof(LengthMm));
    public double ZStartMm { get; init => field = ContractGuard.RequireFinite(value, nameof(ZStartMm)); }
        = ContractGuard.RequireFinite(ZStartMm, nameof(ZStartMm));
}

/// <summary>Commercial punch/die catalog record (Wila/Promecam/Amada JSON or DXF) with C-Features &amp; segment stock.</summary>
public sealed record ToolCatalogEntryDto(
    string ToolId,
    string Name,
    string Vendor,
    string Kind,
    string Shape,
    double TipAngleDeg,
    double TipRadiusMm,
    double? DieOpeningVMm,
    double WorkingHeightMm,
    double BodyHalfWidthMm,
    double MaxLoadKnPerM,
    bool HasHornEndSegments,
    double HornLengthMm,
    double ShopPreferenceScore,
    IReadOnlyList<PunchCFeatureDto> CFeatures,
    IReadOnlyDictionary<int, int> SegmentStockMm,
    IReadOnlyList<Point2DDto>? ProfileContour2D = null,
    ToolCatalogExtendedMetadataDto? Extended = null)
{
    public double TipAngleDeg { get; init => field = ContractGuard.RequireFinite(value, nameof(TipAngleDeg)); } = ContractGuard.RequireFinite(TipAngleDeg, nameof(TipAngleDeg));
    public double TipRadiusMm { get; init => field = ContractGuard.RequireFinite(value, nameof(TipRadiusMm)); } = ContractGuard.RequireFinite(TipRadiusMm, nameof(TipRadiusMm));
    public double? DieOpeningVMm { get; init => field = ContractGuard.RequireFinite(value, nameof(DieOpeningVMm)); } = ContractGuard.RequireFinite(DieOpeningVMm, nameof(DieOpeningVMm));
    public double WorkingHeightMm { get; init => field = ContractGuard.RequireFinite(value, nameof(WorkingHeightMm)); } = ContractGuard.RequireFinite(WorkingHeightMm, nameof(WorkingHeightMm));
    public double BodyHalfWidthMm { get; init => field = ContractGuard.RequireFinite(value, nameof(BodyHalfWidthMm)); } = ContractGuard.RequireFinite(BodyHalfWidthMm, nameof(BodyHalfWidthMm));
    public double MaxLoadKnPerM { get; init => field = ContractGuard.RequireFinite(value, nameof(MaxLoadKnPerM)); } = ContractGuard.RequireFinite(MaxLoadKnPerM, nameof(MaxLoadKnPerM));
    public double HornLengthMm { get; init => field = ContractGuard.RequireFinite(value, nameof(HornLengthMm)); } = ContractGuard.RequireFinite(HornLengthMm, nameof(HornLengthMm));
    public double ShopPreferenceScore { get; init => field = ContractGuard.RequireFinite(value, nameof(ShopPreferenceScore)); } = ContractGuard.RequireFinite(ShopPreferenceScore, nameof(ShopPreferenceScore));
    public IReadOnlyList<PunchCFeatureDto> CFeatures { get; init => field = ContractGuard.Snapshot(value, nameof(CFeatures)); } = ContractGuard.Snapshot(CFeatures, nameof(CFeatures));
    public IReadOnlyDictionary<int, int> SegmentStockMm { get; init => field = SnapshotDict(value); } = SnapshotDict(SegmentStockMm);
    public IReadOnlyList<Point2DDto> ProfileContour2D { get; init => field = value is null ? [] : ContractGuard.Snapshot(value, nameof(ProfileContour2D)); } = ProfileContour2D is null ? [] : ContractGuard.Snapshot(ProfileContour2D, nameof(ProfileContour2D));

    private static IReadOnlyDictionary<int, int> SnapshotDict(IReadOnlyDictionary<int, int> src)
        => new Dictionary<int, int>(src ?? throw new ArgumentNullException(nameof(src)));

    public bool Equals(ToolCatalogEntryDto? other)
        => other is not null && string.Equals(ToolId, other.ToolId, StringComparison.Ordinal)
        && string.Equals(Name, other.Name, StringComparison.Ordinal)
        && string.Equals(Vendor, other.Vendor, StringComparison.Ordinal)
        && string.Equals(Kind, other.Kind, StringComparison.Ordinal)
        && string.Equals(Shape, other.Shape, StringComparison.Ordinal)
        && TipAngleDeg == other.TipAngleDeg && TipRadiusMm == other.TipRadiusMm && DieOpeningVMm == other.DieOpeningVMm
        && WorkingHeightMm == other.WorkingHeightMm && BodyHalfWidthMm == other.BodyHalfWidthMm
        && MaxLoadKnPerM == other.MaxLoadKnPerM && HasHornEndSegments == other.HasHornEndSegments
        && HornLengthMm == other.HornLengthMm && ShopPreferenceScore == other.ShopPreferenceScore
        && ContractGuard.SeqEq(CFeatures, other.CFeatures)
        && SegmentStockMm.Count == other.SegmentStockMm.Count
        && SegmentStockMm.All(kv => other.SegmentStockMm.TryGetValue(kv.Key, out int v) && v == kv.Value)
        && ContractGuard.SeqEq(ProfileContour2D, other.ProfileContour2D)
        && EqualityComparer<ToolCatalogExtendedMetadataDto?>.Default.Equals(Extended, other.Extended);

    public override int GetHashCode()
    {
        var h = new HashCode();
        h.Add(ToolId, StringComparer.Ordinal); h.Add(Kind, StringComparer.Ordinal);
        h.Add(WorkingHeightMm); h.Add(MaxLoadKnPerM);
        ContractGuard.AddSeq(ref h, CFeatures);
        return h.ToHashCode();
    }
}

/// <summary>Backgauge CPF pose (<c>X1/X2, R, Z1/Z2 + X-Retract</c>, <c>kb/04 §1.2</c>).</summary>
public sealed record BackgaugeCpfPoseDto(
    double X1Mm,
    double X2Mm,
    double RMm,
    double Z1Mm,
    double Z2Mm,
    bool RetractEnabled,
    double RetractDistanceMm,
    string StopKind,
    string CpfId,
    double StabilityScore,
    double OperatorSideMassRatio,
    string? BackgaugeWarning = null)
{
    public double X1Mm { get; init => field = ContractGuard.RequireFinite(value, nameof(X1Mm)); } = ContractGuard.RequireFinite(X1Mm, nameof(X1Mm));
    public double X2Mm { get; init => field = ContractGuard.RequireFinite(value, nameof(X2Mm)); } = ContractGuard.RequireFinite(X2Mm, nameof(X2Mm));
    public double RMm { get; init => field = ContractGuard.RequireFinite(value, nameof(RMm)); } = ContractGuard.RequireFinite(RMm, nameof(RMm));
    public double Z1Mm { get; init => field = ContractGuard.RequireFinite(value, nameof(Z1Mm)); } = ContractGuard.RequireFinite(Z1Mm, nameof(Z1Mm));
    public double Z2Mm { get; init => field = ContractGuard.RequireFinite(value, nameof(Z2Mm)); } = ContractGuard.RequireFinite(Z2Mm, nameof(Z2Mm));
    public double RetractDistanceMm { get; init => field = ContractGuard.RequireFinite(value, nameof(RetractDistanceMm)); } = ContractGuard.RequireFinite(RetractDistanceMm, nameof(RetractDistanceMm));
    public double StabilityScore { get; init => field = ContractGuard.RequireFinite(value, nameof(StabilityScore)); } = ContractGuard.RequireFinite(StabilityScore, nameof(StabilityScore));
    public double OperatorSideMassRatio { get; init => field = ContractGuard.RequireFinite(value, nameof(OperatorSideMassRatio)); } = ContractGuard.RequireFinite(OperatorSideMassRatio, nameof(OperatorSideMassRatio));
}

/// <summary>Planned multi-station tooling setup with Z coordinates, clearances, shut-height, load &amp; Horn segments.</summary>
public sealed record PlannedStationDto(
    string StationId,
    int StationNumber,
    string PunchId,
    string DieId,
    string PunchName,
    string DieName,
    string PunchShape,
    double ZStartMm,
    double ZCenterMm,
    double LengthMm,
    double LeftClearanceMm,
    double RightClearanceMm,
    bool FlippedOrientation,
    double HornClearanceMm,
    double WorkingHeightMm,
    double DieHeightMm,
    double ShutHeightMm,
    double RequiredLoadKnPerM,
    double MaxLoadKnPerM,
    bool HasLeftHorn,
    bool HasRightHorn,
    IReadOnlyList<PunchCFeatureDto> CFeatures,
    IReadOnlyList<ToolSegmentPieceDto> Segments,
    string? HolderId = null,
    string? RiserId = null,
    double RiserHeightMm = 0.0,
    int SetupNumber = 1)
{
    public double ZStartMm { get; init => field = ContractGuard.RequireFinite(value, nameof(ZStartMm)); } = ContractGuard.RequireFinite(ZStartMm, nameof(ZStartMm));
    public double ZCenterMm { get; init => field = ContractGuard.RequireFinite(value, nameof(ZCenterMm)); } = ContractGuard.RequireFinite(ZCenterMm, nameof(ZCenterMm));
    public double LengthMm { get; init => field = ContractGuard.RequireFinite(value, nameof(LengthMm)); } = ContractGuard.RequireFinite(LengthMm, nameof(LengthMm));
    public double LeftClearanceMm { get; init => field = ContractGuard.RequireFinite(value, nameof(LeftClearanceMm)); } = ContractGuard.RequireFinite(LeftClearanceMm, nameof(LeftClearanceMm));
    public double RightClearanceMm { get; init => field = ContractGuard.RequireFinite(value, nameof(RightClearanceMm)); } = ContractGuard.RequireFinite(RightClearanceMm, nameof(RightClearanceMm));
    public double HornClearanceMm { get; init => field = ContractGuard.RequireFinite(value, nameof(HornClearanceMm)); } = ContractGuard.RequireFinite(HornClearanceMm, nameof(HornClearanceMm));
    public double WorkingHeightMm { get; init => field = ContractGuard.RequireFinite(value, nameof(WorkingHeightMm)); } = ContractGuard.RequireFinite(WorkingHeightMm, nameof(WorkingHeightMm));
    public double DieHeightMm { get; init => field = ContractGuard.RequireFinite(value, nameof(DieHeightMm)); } = ContractGuard.RequireFinite(DieHeightMm, nameof(DieHeightMm));
    public double ShutHeightMm { get; init => field = ContractGuard.RequireFinite(value, nameof(ShutHeightMm)); } = ContractGuard.RequireFinite(ShutHeightMm, nameof(ShutHeightMm));
    public double RequiredLoadKnPerM { get; init => field = ContractGuard.RequireFinite(value, nameof(RequiredLoadKnPerM)); } = ContractGuard.RequireFinite(RequiredLoadKnPerM, nameof(RequiredLoadKnPerM));
    public double MaxLoadKnPerM { get; init => field = ContractGuard.RequireFinite(value, nameof(MaxLoadKnPerM)); } = ContractGuard.RequireFinite(MaxLoadKnPerM, nameof(MaxLoadKnPerM));
    public double RiserHeightMm { get; init => field = ContractGuard.RequireFinite(value, nameof(RiserHeightMm)); } = ContractGuard.RequireFinite(RiserHeightMm, nameof(RiserHeightMm));
    public IReadOnlyList<PunchCFeatureDto> CFeatures { get; init => field = ContractGuard.Snapshot(value, nameof(CFeatures)); } = ContractGuard.Snapshot(CFeatures, nameof(CFeatures));
    public IReadOnlyList<ToolSegmentPieceDto> Segments { get; init => field = ContractGuard.Snapshot(value, nameof(Segments)); } = ContractGuard.Snapshot(Segments, nameof(Segments));

    public ToolStationSegmentDto ToLegacySegmentDto() => new(
        StationId, StationNumber, PunchId, DieId, ZStartMm, LengthMm, FlippedOrientation, HornClearanceMm,
        Segments.Select(s => s.LengthMm).ToArray());

    public bool Equals(PlannedStationDto? other)
        => other is not null && string.Equals(StationId, other.StationId, StringComparison.Ordinal)
        && StationNumber == other.StationNumber && string.Equals(PunchId, other.PunchId, StringComparison.Ordinal)
        && string.Equals(DieId, other.DieId, StringComparison.Ordinal) && ZStartMm == other.ZStartMm
        && ZCenterMm == other.ZCenterMm && LengthMm == other.LengthMm && FlippedOrientation == other.FlippedOrientation
        && ShutHeightMm == other.ShutHeightMm && HasLeftHorn == other.HasLeftHorn && HasRightHorn == other.HasRightHorn
        && string.Equals(HolderId, other.HolderId, StringComparison.Ordinal) && string.Equals(RiserId, other.RiserId, StringComparison.Ordinal)
        && RiserHeightMm == other.RiserHeightMm && SetupNumber == other.SetupNumber
        && ContractGuard.SeqEq(CFeatures, other.CFeatures) && ContractGuard.SeqEq(Segments, other.Segments);

    public override int GetHashCode()
    {
        var h = new HashCode();
        h.Add(StationId, StringComparer.Ordinal); h.Add(StationNumber); h.Add(PunchId, StringComparer.Ordinal);
        h.Add(ZStartMm); h.Add(LengthMm);
        ContractGuard.AddSeq(ref h, Segments);
        return h.ToHashCode();
    }
}

/// <summary>Single planned bend step in optimal or manually overridden CAM sequence (<c>kb/04</c> + <c>kb/05</c>).</summary>
public sealed record PlannedBendStepDto(
    int StepNumber,
    int BendOrder,
    string BendId,
    int StationNumber,
    string PunchId,
    string DieId,
    bool FlippedPart,
    string HorizontalMirrorTag,
    string OperatorAction,
    double IncludedAngleBetaDeg,
    double DeflectionAngleThetaDeg,
    double BendLengthMm,
    double ForceKn,
    double LoadKnPerM,
    BackgaugeCpfPoseDto Backgauge,
    double RemainingTolMarginMm,
    double FuzzyHandlingCost,
    double OperatorSideMassRatio,
    double StepCost,
    CollisionDiagnosticDto Diagnostic)
{
    public double IncludedAngleBetaDeg { get; init => field = ContractGuard.RequireFinite(value, nameof(IncludedAngleBetaDeg)); } = ContractGuard.RequireFinite(IncludedAngleBetaDeg, nameof(IncludedAngleBetaDeg));
    public double DeflectionAngleThetaDeg { get; init => field = ContractGuard.RequireFinite(value, nameof(DeflectionAngleThetaDeg)); } = ContractGuard.RequireFinite(DeflectionAngleThetaDeg, nameof(DeflectionAngleThetaDeg));
    public double BendLengthMm { get; init => field = ContractGuard.RequireFinite(value, nameof(BendLengthMm)); } = ContractGuard.RequireFinite(BendLengthMm, nameof(BendLengthMm));
    public double ForceKn { get; init => field = ContractGuard.RequireFinite(value, nameof(ForceKn)); } = ContractGuard.RequireFinite(ForceKn, nameof(ForceKn));
    public double LoadKnPerM { get; init => field = ContractGuard.RequireFinite(value, nameof(LoadKnPerM)); } = ContractGuard.RequireFinite(LoadKnPerM, nameof(LoadKnPerM));
    public double RemainingTolMarginMm { get; init => field = ContractGuard.RequireFinite(value, nameof(RemainingTolMarginMm)); } = ContractGuard.RequireFinite(RemainingTolMarginMm, nameof(RemainingTolMarginMm));
    public double FuzzyHandlingCost { get; init => field = ContractGuard.RequireFinite(value, nameof(FuzzyHandlingCost)); } = ContractGuard.RequireFinite(FuzzyHandlingCost, nameof(FuzzyHandlingCost));
    public double OperatorSideMassRatio { get; init => field = ContractGuard.RequireFinite(value, nameof(OperatorSideMassRatio)); } = ContractGuard.RequireFinite(OperatorSideMassRatio, nameof(OperatorSideMassRatio));
    public double StepCost { get; init => field = ContractGuard.RequireFinite(value, nameof(StepCost)); } = ContractGuard.RequireFinite(StepCost, nameof(StepCost));
}

/// <summary>Complete CAM bend sequence, multi-station tooling, CPF backgauge &amp; explainable infeasibility result.</summary>
public sealed record CamSequencePlanResultDto(
    bool Ok,
    string PartId,
    bool AllStepsClear,
    bool AutoStartPermitted,
    string SolverMode,
    double ElapsedMs,
    int NodesExpanded,
    int PrunedByTolerance,
    int PrunedByCollision,
    int PrunedByBackgauge,
    double TotalCost,
    double TotalOperatorWalkMm,
    bool CommonShutHeightValid,
    double CommonShutHeightMm,
    bool EccentricLoadBalanced,
    IReadOnlyList<string> DetectedPatterns,
    string? InfeasibilityReason,
    double? InfeasibilityAngleDeg,
    string? InfeasibilityActionHint,
    IReadOnlyList<PlannedStationDto> Stations,
    IReadOnlyList<PlannedBendStepDto> Steps)
{
    public double ElapsedMs { get; init => field = ContractGuard.RequireFinite(value, nameof(ElapsedMs)); } = ContractGuard.RequireFinite(ElapsedMs, nameof(ElapsedMs));
    public double TotalCost { get; init => field = ContractGuard.RequireFinite(value, nameof(TotalCost)); } = ContractGuard.RequireFinite(TotalCost, nameof(TotalCost));
    public double TotalOperatorWalkMm { get; init => field = ContractGuard.RequireFinite(value, nameof(TotalOperatorWalkMm)); } = ContractGuard.RequireFinite(TotalOperatorWalkMm, nameof(TotalOperatorWalkMm));
    public double CommonShutHeightMm { get; init => field = ContractGuard.RequireFinite(value, nameof(CommonShutHeightMm)); } = ContractGuard.RequireFinite(CommonShutHeightMm, nameof(CommonShutHeightMm));
    public double? InfeasibilityAngleDeg { get; init => field = value.HasValue ? ContractGuard.RequireFinite(value.Value, nameof(InfeasibilityAngleDeg)) : null; } = InfeasibilityAngleDeg.HasValue ? ContractGuard.RequireFinite(InfeasibilityAngleDeg.Value, nameof(InfeasibilityAngleDeg)) : null;
    public IReadOnlyList<string> DetectedPatterns { get; init => field = ContractGuard.Snapshot(value, nameof(DetectedPatterns)); } = ContractGuard.Snapshot(DetectedPatterns, nameof(DetectedPatterns));
    public IReadOnlyList<PlannedStationDto> Stations { get; init => field = ContractGuard.Snapshot(value, nameof(Stations)); } = ContractGuard.Snapshot(Stations, nameof(Stations));
    public IReadOnlyList<PlannedBendStepDto> Steps { get; init => field = ContractGuard.Snapshot(value, nameof(Steps)); } = ContractGuard.Snapshot(Steps, nameof(Steps));

    public bool Equals(CamSequencePlanResultDto? other)
        => other is not null && Ok == other.Ok && string.Equals(PartId, other.PartId, StringComparison.Ordinal)
        && AllStepsClear == other.AllStepsClear && AutoStartPermitted == other.AutoStartPermitted
        && string.Equals(SolverMode, other.SolverMode, StringComparison.Ordinal)
        && TotalOperatorWalkMm == other.TotalOperatorWalkMm && CommonShutHeightValid == other.CommonShutHeightValid
        && CommonShutHeightMm == other.CommonShutHeightMm && EccentricLoadBalanced == other.EccentricLoadBalanced
        && ContractGuard.SeqEq(DetectedPatterns, other.DetectedPatterns)
        && ContractGuard.SeqEq(Stations, other.Stations) && ContractGuard.SeqEq(Steps, other.Steps);

    public override int GetHashCode()
    {
        var h = new HashCode();
        h.Add(Ok); h.Add(PartId, StringComparer.Ordinal); h.Add(AllStepsClear); h.Add(CommonShutHeightMm);
        ContractGuard.AddSeq(ref h, Stations); ContractGuard.AddSeq(ref h, Steps);
        return h.ToHashCode();
    }
}
