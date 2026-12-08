using Pressbrake.Contracts.Protocol;

namespace Pressbrake.Contracts.Dto;

/// <summary>
/// Intermediate punch clamp / holder envelope (<c>kb/08 §1.1</c>) with asymmetric front clamp protrusion
/// (<c>-X</c> lever/cam) for <c>COLLISION_HOLDER</c> detection and <c>Common Shut-Height</c> summation.
/// </summary>
public sealed record ToolHolderSpecDto(
    string HolderId,
    string Name,
    string ClampingStandard,
    double HeightMm,
    double FrontProtrusionXMm,
    double RearProtrusionXMm,
    double TangSlotWidthMm,
    double MaxLoadKnPerM)
{
    public double HeightMm { get; init => field = ContractGuard.RequireFinite(value, nameof(HeightMm)); } = ContractGuard.RequireFinite(HeightMm, nameof(HeightMm));
    public double FrontProtrusionXMm { get; init => field = ContractGuard.RequireFinite(value, nameof(FrontProtrusionXMm)); } = ContractGuard.RequireFinite(FrontProtrusionXMm, nameof(FrontProtrusionXMm));
    public double RearProtrusionXMm { get; init => field = ContractGuard.RequireFinite(value, nameof(RearProtrusionXMm)); } = ContractGuard.RequireFinite(RearProtrusionXMm, nameof(RearProtrusionXMm));
    public double TangSlotWidthMm { get; init => field = ContractGuard.RequireFinite(value, nameof(TangSlotWidthMm)); } = ContractGuard.RequireFinite(TangSlotWidthMm, nameof(TangSlotWidthMm));
    public double MaxLoadKnPerM { get; init => field = ContractGuard.RequireFinite(value, nameof(MaxLoadKnPerM)); } = ContractGuard.RequireFinite(MaxLoadKnPerM, nameof(MaxLoadKnPerM));
}

/// <summary>
/// Lower die riser / adapter block (<c>kb/08 §1.1, §2.2</c>) compensating <c>Common Shut-Height</c>
/// (<c>H_shut = H_punch + H_holder + H_die + H_riser</c>) across multi-station setups.
/// </summary>
public sealed record DieRiserSpecDto(
    string RiserId,
    string Name,
    double HeightMm,
    double HalfWidthMm,
    double MaxLoadKnPerM)
{
    public double HeightMm { get; init => field = ContractGuard.RequireFinite(value, nameof(HeightMm)); } = ContractGuard.RequireFinite(HeightMm, nameof(HeightMm));
    public double HalfWidthMm { get; init => field = ContractGuard.RequireFinite(value, nameof(HalfWidthMm)); } = ContractGuard.RequireFinite(HalfWidthMm, nameof(HalfWidthMm));
    public double MaxLoadKnPerM { get; init => field = ContractGuard.RequireFinite(value, nameof(MaxLoadKnPerM)); } = ContractGuard.RequireFinite(MaxLoadKnPerM, nameof(MaxLoadKnPerM));
}

/// <summary>
/// Extended industrial tooling metadata (<c>kb/08 §1.1</c>): clamping standard, Amada-Promecam
/// <c>TipOffsetX</c>, reground <c>MeasuredHeightMm</c>, <c>TonnageMultiplier</c> (Hem 4× / Offset Z 4.5×),
/// <c>Rolla-V</c> minimum flange, <c>Multi-V</c> block envelope, spring-hem stroke, and stepped <c>Horn</c> ear dims.
/// </summary>
public sealed record ToolCatalogExtendedMetadataDto(
    string ClampingStandard,
    double TipOffsetXMm,
    double NominalHeightMm,
    double MeasuredHeightMm,
    string ToolCategory,
    double TonnageMultiplier,
    double? MinOutsideFlangeMm = null,
    double? MultiVBlockWidthMm = null,
    double MultiVGrooveOffsetXMm = 0.0,
    double? SpringHemStrokeMm = null,
    double? HornEarHeightMm = null,
    double? HornReliefWidthMm = null)
{
    public double TipOffsetXMm { get; init => field = ContractGuard.RequireFinite(value, nameof(TipOffsetXMm)); } = ContractGuard.RequireFinite(TipOffsetXMm, nameof(TipOffsetXMm));
    public double NominalHeightMm { get; init => field = ContractGuard.RequireFinite(value, nameof(NominalHeightMm)); } = ContractGuard.RequireFinite(NominalHeightMm, nameof(NominalHeightMm));
    public double MeasuredHeightMm { get; init => field = ContractGuard.RequireFinite(value, nameof(MeasuredHeightMm)); } = ContractGuard.RequireFinite(MeasuredHeightMm, nameof(MeasuredHeightMm));
    public double TonnageMultiplier { get; init => field = ContractGuard.RequireFinite(value, nameof(TonnageMultiplier)); } = ContractGuard.RequireFinite(TonnageMultiplier, nameof(TonnageMultiplier));
    public double? MinOutsideFlangeMm { get; init => field = ContractGuard.RequireFinite(value, nameof(MinOutsideFlangeMm)); } = ContractGuard.RequireFinite(MinOutsideFlangeMm, nameof(MinOutsideFlangeMm));
    public double? MultiVBlockWidthMm { get; init => field = ContractGuard.RequireFinite(value, nameof(MultiVBlockWidthMm)); } = ContractGuard.RequireFinite(MultiVBlockWidthMm, nameof(MultiVBlockWidthMm));
    public double MultiVGrooveOffsetXMm { get; init => field = ContractGuard.RequireFinite(value, nameof(MultiVGrooveOffsetXMm)); } = ContractGuard.RequireFinite(MultiVGrooveOffsetXMm, nameof(MultiVGrooveOffsetXMm));
    public double? SpringHemStrokeMm { get; init => field = ContractGuard.RequireFinite(value, nameof(SpringHemStrokeMm)); } = ContractGuard.RequireFinite(SpringHemStrokeMm, nameof(SpringHemStrokeMm));
    public double? HornEarHeightMm { get; init => field = ContractGuard.RequireFinite(value, nameof(HornEarHeightMm)); } = ContractGuard.RequireFinite(HornEarHeightMm, nameof(HornEarHeightMm));
    public double? HornReliefWidthMm { get; init => field = ContractGuard.RequireFinite(value, nameof(HornReliefWidthMm)); } = ContractGuard.RequireFinite(HornReliefWidthMm, nameof(HornReliefWidthMm));

    public static ToolCatalogExtendedMetadataDto CreateDefault(double nominalHeightMm, string clampingStandard = "AMADA_PROMECAM")
        => new(clampingStandard, 0.0, nominalHeightMm, nominalHeightMm, "AIR_BEND", 1.0);
}

/// <summary>Full persistent SQLite tooling ecosystem snapshot (28+ tools + holders + die risers).</summary>
public sealed record ToolCatalogBundleDto(
    IReadOnlyList<ToolCatalogEntryDto> Tools,
    IReadOnlyList<ToolHolderSpecDto> Holders,
    IReadOnlyList<DieRiserSpecDto> DieRisers)
{
    public IReadOnlyList<ToolCatalogEntryDto> Tools { get; init => field = ContractGuard.Snapshot(value, nameof(Tools)); }
        = ContractGuard.Snapshot(Tools, nameof(Tools));
    public IReadOnlyList<ToolHolderSpecDto> Holders { get; init => field = ContractGuard.Snapshot(value, nameof(Holders)); }
        = ContractGuard.Snapshot(Holders, nameof(Holders));
    public IReadOnlyList<DieRiserSpecDto> DieRisers { get; init => field = ContractGuard.Snapshot(value, nameof(DieRisers)); }
        = ContractGuard.Snapshot(DieRisers, nameof(DieRisers));

    public bool Equals(ToolCatalogBundleDto? other)
        => other is not null && ContractGuard.SeqEq(Tools, other.Tools)
        && ContractGuard.SeqEq(Holders, other.Holders) && ContractGuard.SeqEq(DieRisers, other.DieRisers);

    public override int GetHashCode()
    {
        var h = new HashCode();
        ContractGuard.AddSeq(ref h, Tools); ContractGuard.AddSeq(ref h, Holders); ContractGuard.AddSeq(ref h, DieRisers);
        return h.ToHashCode();
    }
}

/// <summary>
/// Per-candidate Green/Yellow/Red feasibility &amp; collision score for interactive <c>Tool Picker</c>
/// (<c>SAFE_SAME_SETUP</c> / <c>NEEDS_RISER_OR_NEW_SETUP</c> / <c>BLOCKED</c>, <c>kb/08 §2.6</c>).
/// </summary>
public sealed record ToolCandidateScoreDto(
    string ToolId,
    string ToolName,
    string Kind,
    string Shape,
    string Status,
    double Score,
    string ReasonCode,
    string ReasonDetail,
    string? CollidingGroup,
    double? StopAngleThetaDeg,
    double RequiredLoadKnPerM,
    double MaxLoadKnPerM,
    double WorkingHeightMm,
    double ShutHeightDeltaMm,
    bool RecommendedFlip,
    string? SuggestedRiserId,
    double SuggestedRiserHeightMm,
    bool RequiresNewSetup,
    IReadOnlyList<Point2DDto>? ProfileContour2D = null)
{
    public const string StatusSafeSameSetup = "SAFE_SAME_SETUP";
    public const string StatusNeedsRiserOrNewSetup = "NEEDS_RISER_OR_NEW_SETUP";
    public const string StatusBlocked = "BLOCKED";

    public double Score { get; init => field = ContractGuard.RequireFinite(value, nameof(Score)); } = ContractGuard.RequireFinite(Score, nameof(Score));
    public double? StopAngleThetaDeg { get; init => field = ContractGuard.RequireFinite(value, nameof(StopAngleThetaDeg)); } = ContractGuard.RequireFinite(StopAngleThetaDeg, nameof(StopAngleThetaDeg));
    public double RequiredLoadKnPerM { get; init => field = ContractGuard.RequireFinite(value, nameof(RequiredLoadKnPerM)); } = ContractGuard.RequireFinite(RequiredLoadKnPerM, nameof(RequiredLoadKnPerM));
    public double MaxLoadKnPerM { get; init => field = ContractGuard.RequireFinite(value, nameof(MaxLoadKnPerM)); } = ContractGuard.RequireFinite(MaxLoadKnPerM, nameof(MaxLoadKnPerM));
    public double WorkingHeightMm { get; init => field = ContractGuard.RequireFinite(value, nameof(WorkingHeightMm)); } = ContractGuard.RequireFinite(WorkingHeightMm, nameof(WorkingHeightMm));
    public double ShutHeightDeltaMm { get; init => field = ContractGuard.RequireFinite(value, nameof(ShutHeightDeltaMm)); } = ContractGuard.RequireFinite(ShutHeightDeltaMm, nameof(ShutHeightDeltaMm));
    public double SuggestedRiserHeightMm { get; init => field = ContractGuard.RequireFinite(value, nameof(SuggestedRiserHeightMm)); } = ContractGuard.RequireFinite(SuggestedRiserHeightMm, nameof(SuggestedRiserHeightMm));
    public IReadOnlyList<Point2DDto> ProfileContour2D { get; init => field = value is null ? [] : ContractGuard.Snapshot(value, nameof(ProfileContour2D)); }
        = ProfileContour2D is null ? [] : ContractGuard.Snapshot(ProfileContour2D, nameof(ProfileContour2D));

    public bool Equals(ToolCandidateScoreDto? other)
        => other is not null && string.Equals(ToolId, other.ToolId, StringComparison.Ordinal)
        && string.Equals(Kind, other.Kind, StringComparison.Ordinal) && string.Equals(Status, other.Status, StringComparison.Ordinal)
        && Score == other.Score && string.Equals(ReasonCode, other.ReasonCode, StringComparison.Ordinal)
        && RecommendedFlip == other.RecommendedFlip && string.Equals(SuggestedRiserId, other.SuggestedRiserId, StringComparison.Ordinal)
        && RequiresNewSetup == other.RequiresNewSetup && ContractGuard.SeqEq(ProfileContour2D, other.ProfileContour2D);

    public override int GetHashCode() => HashCode.Combine(ToolId, Kind, Status, Score, ReasonCode, RecommendedFlip, SuggestedRiserId, RequiresNewSetup);
}

/// <summary>Top-3 collision-fix suggestions + full scored candidate list returned by <c>EvaluateStepToolCandidates</c>.</summary>
public sealed record StepToolCandidatesResultDto(
    string PartId,
    int StepNumber,
    string Kind,
    string CurrentToolId,
    double ReferenceShutHeightMm,
    IReadOnlyList<ToolCandidateScoreDto> TopSuggestions,
    IReadOnlyList<ToolCandidateScoreDto> AllCandidates)
{
    public double ReferenceShutHeightMm { get; init => field = ContractGuard.RequireFinite(value, nameof(ReferenceShutHeightMm)); }
        = ContractGuard.RequireFinite(ReferenceShutHeightMm, nameof(ReferenceShutHeightMm));
    public IReadOnlyList<ToolCandidateScoreDto> TopSuggestions { get; init => field = ContractGuard.Snapshot(value, nameof(TopSuggestions)); }
        = ContractGuard.Snapshot(TopSuggestions, nameof(TopSuggestions));
    public IReadOnlyList<ToolCandidateScoreDto> AllCandidates { get; init => field = ContractGuard.Snapshot(value, nameof(AllCandidates)); }
        = ContractGuard.Snapshot(AllCandidates, nameof(AllCandidates));

    public bool Equals(StepToolCandidatesResultDto? other)
        => other is not null && string.Equals(PartId, other.PartId, StringComparison.Ordinal)
        && StepNumber == other.StepNumber && string.Equals(Kind, other.Kind, StringComparison.Ordinal)
        && string.Equals(CurrentToolId, other.CurrentToolId, StringComparison.Ordinal)
        && ReferenceShutHeightMm == other.ReferenceShutHeightMm
        && ContractGuard.SeqEq(TopSuggestions, other.TopSuggestions) && ContractGuard.SeqEq(AllCandidates, other.AllCandidates);

    public override int GetHashCode() => HashCode.Combine(PartId, StepNumber, Kind, CurrentToolId, ReferenceShutHeightMm, TopSuggestions.Count, AllCandidates.Count);
}

/// <summary>Single physical machine setup partition (<c>Setup 1</c> / <c>Setup 2</c>) fitting within <c>L_bed</c>.</summary>
public sealed record MultiSetupGroupDto(
    int SetupNumber,
    double SpanMm,
    double CommonShutHeightMm,
    bool FitsBed,
    IReadOnlyList<int> StationNumbers,
    IReadOnlyList<int> StepNumbers)
{
    public double SpanMm { get; init => field = ContractGuard.RequireFinite(value, nameof(SpanMm)); } = ContractGuard.RequireFinite(SpanMm, nameof(SpanMm));
    public double CommonShutHeightMm { get; init => field = ContractGuard.RequireFinite(value, nameof(CommonShutHeightMm)); } = ContractGuard.RequireFinite(CommonShutHeightMm, nameof(CommonShutHeightMm));
    public IReadOnlyList<int> StationNumbers { get; init => field = ContractGuard.Snapshot(value, nameof(StationNumbers)); } = ContractGuard.Snapshot(StationNumbers, nameof(StationNumbers));
    public IReadOnlyList<int> StepNumbers { get; init => field = ContractGuard.Snapshot(value, nameof(StepNumbers)); } = ContractGuard.Snapshot(StepNumbers, nameof(StepNumbers));

    public bool Equals(MultiSetupGroupDto? other)
        => other is not null && SetupNumber == other.SetupNumber && SpanMm == other.SpanMm
        && CommonShutHeightMm == other.CommonShutHeightMm && FitsBed == other.FitsBed
        && ContractGuard.SeqEq(StationNumbers, other.StationNumbers) && ContractGuard.SeqEq(StepNumbers, other.StepNumbers);

    public override int GetHashCode() => HashCode.Combine(SetupNumber, SpanMm, CommonShutHeightMm, FitsBed, StationNumbers.Count, StepNumbers.Count);
}

/// <summary>Multi-setup partitioning result when stations exceed <c>L_bed</c> or shut-height cannot be unified (<c>T08-6</c>).</summary>
public sealed record MultiSetupPlanDto(
    double BedLengthMm,
    double InterStationGapMm,
    bool RequiresMultiSetup,
    int TotalSetups,
    IReadOnlyList<MultiSetupGroupDto> Setups,
    string Summary)
{
    public double BedLengthMm { get; init => field = ContractGuard.RequireFinite(value, nameof(BedLengthMm)); } = ContractGuard.RequireFinite(BedLengthMm, nameof(BedLengthMm));
    public double InterStationGapMm { get; init => field = ContractGuard.RequireFinite(value, nameof(InterStationGapMm)); } = ContractGuard.RequireFinite(InterStationGapMm, nameof(InterStationGapMm));
    public IReadOnlyList<MultiSetupGroupDto> Setups { get; init => field = ContractGuard.Snapshot(value, nameof(Setups)); } = ContractGuard.Snapshot(Setups, nameof(Setups));

    public bool Equals(MultiSetupPlanDto? other)
        => other is not null && BedLengthMm == other.BedLengthMm && InterStationGapMm == other.InterStationGapMm
        && RequiresMultiSetup == other.RequiresMultiSetup && TotalSetups == other.TotalSetups
        && string.Equals(Summary, other.Summary, StringComparison.Ordinal) && ContractGuard.SeqEq(Setups, other.Setups);

    public override int GetHashCode() => HashCode.Combine(BedLengthMm, RequiresMultiSetup, TotalSetups, Summary);
}

/// <summary>Result of watertight Binary <c>.STL</c> tool segment extrusion (<c>ExportToolSegmentStl</c>, <c>T08-5</c>).</summary>
public sealed record ExportToolSegmentStlResultDto(
    bool Ok,
    string ToolId,
    double LengthMm,
    string HornSide,
    int TriangleCount,
    double Area2DMm2,
    double SignedVolumeMm3,
    bool IsManifoldWatertight,
    string? OutputPath,
    string? StlBase64,
    string? ErrorCode = null)
{
    public double LengthMm { get; init => field = ContractGuard.RequireFinite(value, nameof(LengthMm)); } = ContractGuard.RequireFinite(LengthMm, nameof(LengthMm));
    public double Area2DMm2 { get; init => field = ContractGuard.RequireFinite(value, nameof(Area2DMm2)); } = ContractGuard.RequireFinite(Area2DMm2, nameof(Area2DMm2));
    public double SignedVolumeMm3 { get; init => field = ContractGuard.RequireFinite(value, nameof(SignedVolumeMm3)); } = ContractGuard.RequireFinite(SignedVolumeMm3, nameof(SignedVolumeMm3));
}

/// <summary>Result of <c>UpsertToolDefinition</c> or <c>DeleteToolDefinition</c>.</summary>
public sealed record ToolMutationResultDto(
    bool Ok,
    string Operation,
    string ToolId,
    int TotalToolsCount,
    ToolCatalogEntryDto? Entry = null,
    string? ErrorCode = null);

/// <summary>Result of <c>AddOrRemoveToolStation</c> or <c>AssignStepToolOverride</c>.</summary>
public sealed record StationToolingUpdateResultDto(
    bool Ok,
    string PartId,
    IReadOnlyList<PlannedStationDto> PlannedStations,
    MultiSetupPlanDto MultiSetupPlan,
    BendSequenceEvaluationDto Evaluation,
    PartPhysicsSummaryDto? Physics = null,
    string? Warning = null)
{
    public IReadOnlyList<PlannedStationDto> PlannedStations { get; init => field = ContractGuard.Snapshot(value, nameof(PlannedStations)); }
        = ContractGuard.Snapshot(PlannedStations, nameof(PlannedStations));

    public bool Equals(StationToolingUpdateResultDto? other)
        => other is not null && Ok == other.Ok && string.Equals(PartId, other.PartId, StringComparison.Ordinal)
        && ContractGuard.SeqEq(PlannedStations, other.PlannedStations) && Equals(MultiSetupPlan, other.MultiSetupPlan)
        && Equals(Evaluation, other.Evaluation) && Equals(Physics, other.Physics);

    public override int GetHashCode() => HashCode.Combine(Ok, PartId, PlannedStations.Count, MultiSetupPlan, Evaluation);
}
