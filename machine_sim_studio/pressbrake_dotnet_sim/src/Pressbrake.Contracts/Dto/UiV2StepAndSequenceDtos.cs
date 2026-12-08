using Pressbrake.Contracts.Protocol;

namespace Pressbrake.Contracts.Dto;

/// <summary>
/// Detected sheet-metal bend line from ISO-10303-21 `.STEP` B-Rep unfolding (`UP-01` / `GB-02`).
/// </summary>
public sealed record StepBendFeatureDto(
    int BendOrder,
    double BendAngleDeg,
    double InnerRadiusMm,
    double BendLengthMm,
    double BendPositionMm,
    double BendAllowanceMm,
    double BendDeductionMm,
    string Direction)
{
    public double BendAngleDeg { get; init => field = ContractGuard.RequireFinite(value, nameof(BendAngleDeg)); }
        = ContractGuard.RequireFinite(BendAngleDeg, nameof(BendAngleDeg));
    public double InnerRadiusMm { get; init => field = ContractGuard.RequireFinite(value, nameof(InnerRadiusMm)); }
        = ContractGuard.RequireFinite(InnerRadiusMm, nameof(InnerRadiusMm));
    public double BendLengthMm { get; init => field = ContractGuard.RequireFinite(value, nameof(BendLengthMm)); }
        = ContractGuard.RequireFinite(BendLengthMm, nameof(BendLengthMm));
    public double BendPositionMm { get; init => field = ContractGuard.RequireFinite(value, nameof(BendPositionMm)); }
        = ContractGuard.RequireFinite(BendPositionMm, nameof(BendPositionMm));
    public double BendAllowanceMm { get; init => field = ContractGuard.RequireFinite(value, nameof(BendAllowanceMm)); }
        = ContractGuard.RequireFinite(BendAllowanceMm, nameof(BendAllowanceMm));
    public double BendDeductionMm { get; init => field = ContractGuard.RequireFinite(value, nameof(BendDeductionMm)); }
        = ContractGuard.RequireFinite(BendDeductionMm, nameof(BendDeductionMm));
}

/// <summary>
/// Result of on-controller `.STEP` import and flat-pattern unfolding (`UP-01` / `GB-02`).
/// </summary>
public sealed record StepUnfoldResultDto(
    bool Ok,
    string? ErrorCode,
    string PartName,
    double ThicknessMm,
    double FlatLengthMm,
    double FlatWidthMm,
    double KFactor,
    IReadOnlyList<Point2DDto> FlatContour2D,
    IReadOnlyList<StepBendFeatureDto> DetectedBends,
    PartProgramDto? GeneratedPart,
    FlatPattern2DDto? FlatPattern2D = null,
    FoilHingeTreeDto? FoilTree = null,
    string Classification = "BENT_SHEET",
    IReadOnlyList<string>? Diagnostics = null)
{
    public const string NonSheetMetalErrorCode = "ERR_NON_SHEET_METAL";

    public double ThicknessMm { get; init => field = ContractGuard.RequireFinite(value, nameof(ThicknessMm)); }
        = ContractGuard.RequireFinite(ThicknessMm, nameof(ThicknessMm));
    public double FlatLengthMm { get; init => field = ContractGuard.RequireFinite(value, nameof(FlatLengthMm)); }
        = ContractGuard.RequireFinite(FlatLengthMm, nameof(FlatLengthMm));
    public double FlatWidthMm { get; init => field = ContractGuard.RequireFinite(value, nameof(FlatWidthMm)); }
        = ContractGuard.RequireFinite(FlatWidthMm, nameof(FlatWidthMm));
    public double KFactor { get; init => field = ContractGuard.RequireFinite(value, nameof(KFactor)); }
        = ContractGuard.RequireFinite(KFactor, nameof(KFactor));
    public IReadOnlyList<Point2DDto> FlatContour2D { get; init => field = ContractGuard.Snapshot(value, nameof(FlatContour2D)); }
        = ContractGuard.Snapshot(FlatContour2D, nameof(FlatContour2D));
    public IReadOnlyList<StepBendFeatureDto> DetectedBends { get; init => field = ContractGuard.Snapshot(value, nameof(DetectedBends)); }
        = ContractGuard.Snapshot(DetectedBends, nameof(DetectedBends));
    public IReadOnlyList<string> Diagnostics { get; init => field = value is null ? [] : ContractGuard.Snapshot(value, nameof(Diagnostics)); }
        = Diagnostics is null ? [] : ContractGuard.Snapshot(Diagnostics, nameof(Diagnostics));

    public bool Equals(StepUnfoldResultDto? other)
        => other is not null
        && Ok == other.Ok
        && string.Equals(ErrorCode, other.ErrorCode, StringComparison.Ordinal)
        && string.Equals(PartName, other.PartName, StringComparison.Ordinal)
        && ThicknessMm == other.ThicknessMm
        && FlatLengthMm == other.FlatLengthMm
        && FlatWidthMm == other.FlatWidthMm
        && KFactor == other.KFactor
        && ContractGuard.SeqEq(FlatContour2D, other.FlatContour2D)
        && ContractGuard.SeqEq(DetectedBends, other.DetectedBends)
        && EqualityComparer<PartProgramDto?>.Default.Equals(GeneratedPart, other.GeneratedPart)
        && EqualityComparer<FlatPattern2DDto?>.Default.Equals(FlatPattern2D, other.FlatPattern2D)
        && EqualityComparer<FoilHingeTreeDto?>.Default.Equals(FoilTree, other.FoilTree)
        && string.Equals(Classification, other.Classification, StringComparison.Ordinal)
        && ContractGuard.SeqEq(Diagnostics, other.Diagnostics);

    public override int GetHashCode()
    {
        var hash = new HashCode();
        hash.Add(Ok); hash.Add(ErrorCode, StringComparer.Ordinal); hash.Add(PartName, StringComparer.Ordinal);
        hash.Add(ThicknessMm); hash.Add(FlatLengthMm); hash.Add(FlatWidthMm); hash.Add(KFactor);
        ContractGuard.AddSeq(ref hash, FlatContour2D);
        ContractGuard.AddSeq(ref hash, DetectedBends);
        hash.Add(GeneratedPart); hash.Add(FlatPattern2D); hash.Add(FoilTree);
        hash.Add(Classification, StringComparer.Ordinal);
        ContractGuard.AddSeq(ref hash, Diagnostics);
        return hash.ToHashCode();
    }
}

/// <summary>
/// Multi-station segmented tooling setup along machine Z bed (`DM03-TOOL-SETUP` / `G2-U3`).
/// </summary>
public sealed record ToolStationSegmentDto(
    string StationId,
    int StationNumber,
    string PunchId,
    string DieId,
    double ZStartMm,
    double LengthMm,
    bool FlippedOrientation,
    double HornClearanceMm,
    IReadOnlyList<double> SegmentLengthsMm)
{
    public double ZStartMm { get; init => field = ContractGuard.RequireFinite(value, nameof(ZStartMm)); }
        = ContractGuard.RequireFinite(ZStartMm, nameof(ZStartMm));
    public double LengthMm { get; init => field = ContractGuard.RequireFinite(value, nameof(LengthMm)); }
        = ContractGuard.RequireFinite(LengthMm, nameof(LengthMm));
    public double HornClearanceMm { get; init => field = ContractGuard.RequireFinite(value, nameof(HornClearanceMm)); }
        = ContractGuard.RequireFinite(HornClearanceMm, nameof(HornClearanceMm));
    public IReadOnlyList<double> SegmentLengthsMm { get; init => field = ContractGuard.Snapshot(value, nameof(SegmentLengthsMm)); }
        = ContractGuard.Snapshot(SegmentLengthsMm, nameof(SegmentLengthsMm));

    public bool Equals(ToolStationSegmentDto? other)
        => other is not null
        && string.Equals(StationId, other.StationId, StringComparison.Ordinal)
        && StationNumber == other.StationNumber
        && string.Equals(PunchId, other.PunchId, StringComparison.Ordinal)
        && string.Equals(DieId, other.DieId, StringComparison.Ordinal)
        && ZStartMm == other.ZStartMm && LengthMm == other.LengthMm
        && FlippedOrientation == other.FlippedOrientation
        && HornClearanceMm == other.HornClearanceMm
        && ContractGuard.SeqEq(SegmentLengthsMm, other.SegmentLengthsMm);

    public override int GetHashCode()
    {
        var hash = new HashCode();
        hash.Add(StationId, StringComparer.Ordinal); hash.Add(StationNumber);
        hash.Add(PunchId, StringComparer.Ordinal); hash.Add(DieId, StringComparer.Ordinal);
        hash.Add(ZStartMm); hash.Add(LengthMm); hash.Add(FlippedOrientation); hash.Add(HornClearanceMm);
        ContractGuard.AddSeq(ref hash, SegmentLengthsMm);
        return hash.ToHashCode();
    }
}

/// <summary>
/// Per-step collision, station assignment, backgauge X1/X2/R/Z1/Z2, and mosaic card state (`UP-02` / `GB-03`).
/// </summary>
public sealed record StepCollisionEntryDto(
    int StepNumber,
    int BendId,
    int StationNumber,
    bool HasCollision,
    string? CollisionCode,
    string? CollidingElement,
    double BackgaugeX1Mm,
    double BackgaugeX2Mm,
    double BackgaugeRMm,
    double FingerZ1Mm,
    double FingerZ2Mm,
    bool PartFlipped,
    string ThumbnailKey,
    CollisionDiagnosticDto? Diagnostic = null,
    bool RetractEnabled = false,
    double RetractDistanceMm = 0.0)
{
    public double BackgaugeX1Mm { get; init => field = ContractGuard.RequireFinite(value, nameof(BackgaugeX1Mm)); }
        = ContractGuard.RequireFinite(BackgaugeX1Mm, nameof(BackgaugeX1Mm));
    public double BackgaugeX2Mm { get; init => field = ContractGuard.RequireFinite(value, nameof(BackgaugeX2Mm)); }
        = ContractGuard.RequireFinite(BackgaugeX2Mm, nameof(BackgaugeX2Mm));
    public double BackgaugeRMm { get; init => field = ContractGuard.RequireFinite(value, nameof(BackgaugeRMm)); }
        = ContractGuard.RequireFinite(BackgaugeRMm, nameof(BackgaugeRMm));
    public double FingerZ1Mm { get; init => field = ContractGuard.RequireFinite(value, nameof(FingerZ1Mm)); }
        = ContractGuard.RequireFinite(FingerZ1Mm, nameof(FingerZ1Mm));
    public double FingerZ2Mm { get; init => field = ContractGuard.RequireFinite(value, nameof(FingerZ2Mm)); }
        = ContractGuard.RequireFinite(FingerZ2Mm, nameof(FingerZ2Mm));
    public double RetractDistanceMm { get; init => field = ContractGuard.RequireFinite(value, nameof(RetractDistanceMm)); }
        = ContractGuard.RequireFinite(RetractDistanceMm, nameof(RetractDistanceMm));
}

/// <summary>
/// Full bend sequence evaluation matrix and Auto-Start safety interlock (`UP-02` / `GB-03`).
/// </summary>
public sealed record BendSequenceEvaluationDto(
    string PartId,
    bool AllStepsClear,
    bool AutoStartPermitted,
    int FirstCollisionStep,
    IReadOnlyList<ToolStationSegmentDto> Stations,
    IReadOnlyList<StepCollisionEntryDto> Steps)
{
    public IReadOnlyList<ToolStationSegmentDto> Stations { get; init => field = ContractGuard.Snapshot(value, nameof(Stations)); }
        = ContractGuard.Snapshot(Stations, nameof(Stations));
    public IReadOnlyList<StepCollisionEntryDto> Steps { get; init => field = ContractGuard.Snapshot(value, nameof(Steps)); }
        = ContractGuard.Snapshot(Steps, nameof(Steps));

    public bool Equals(BendSequenceEvaluationDto? other)
        => other is not null
        && string.Equals(PartId, other.PartId, StringComparison.Ordinal)
        && AllStepsClear == other.AllStepsClear
        && AutoStartPermitted == other.AutoStartPermitted
        && FirstCollisionStep == other.FirstCollisionStep
        && ContractGuard.SeqEq(Stations, other.Stations)
        && ContractGuard.SeqEq(Steps, other.Steps);

    public override int GetHashCode()
    {
        var hash = new HashCode();
        hash.Add(PartId, StringComparer.Ordinal);
        hash.Add(AllStepsClear); hash.Add(AutoStartPermitted); hash.Add(FirstCollisionStep);
        ContractGuard.AddSeq(ref hash, Stations);
        ContractGuard.AddSeq(ref hash, Steps);
        return hash.ToHashCode();
    }
}

/// <summary>
/// Ghost Upper Tool &amp; Crease Color Highlight camera preset state (`UP-03`).
/// </summary>
public sealed record ViewportFocusStateDto(
    bool GhostUpperTool,
    bool CreaseHighlight,
    string CameraPreset,
    string ActiveCreaseHex,
    string CompletedCreaseHex)
{
    public const string DefaultActiveCreaseHex = "#FF6D00";
    public const string DefaultCompletedCreaseHex = "#00BFA5";
}
