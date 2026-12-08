using Pressbrake.Contracts.Protocol;

namespace Pressbrake.Contracts.Dto;

/// <summary>Empirical shop Bend Deduction Table row (<c>P13_Schmid2026</c>, persisted in SQLite <c>shop_bdt_entries</c>).</summary>
public sealed record ShopBdtEntryDto(
    string EntryId,
    string MaterialCode,
    double ThicknessMm,
    double DieOpeningVMm,
    double IncludedAngleBetaDeg,
    double InnerRadiusMm,
    double BendDeductionMm,
    double EffectiveKFactor,
    string Source,
    string UpdatedUtc)
{
    public double ThicknessMm { get; init => field = ContractGuard.RequireFinite(value, nameof(ThicknessMm)); }
        = ContractGuard.RequireFinite(ThicknessMm, nameof(ThicknessMm));
    public double DieOpeningVMm { get; init => field = ContractGuard.RequireFinite(value, nameof(DieOpeningVMm)); }
        = ContractGuard.RequireFinite(DieOpeningVMm, nameof(DieOpeningVMm));
    public double IncludedAngleBetaDeg { get; init => field = ContractGuard.RequireFinite(value, nameof(IncludedAngleBetaDeg)); }
        = ContractGuard.RequireFinite(IncludedAngleBetaDeg, nameof(IncludedAngleBetaDeg));
    public double InnerRadiusMm { get; init => field = ContractGuard.RequireFinite(value, nameof(InnerRadiusMm)); }
        = ContractGuard.RequireFinite(InnerRadiusMm, nameof(InnerRadiusMm));
    public double BendDeductionMm { get; init => field = ContractGuard.RequireFinite(value, nameof(BendDeductionMm)); }
        = ContractGuard.RequireFinite(BendDeductionMm, nameof(BendDeductionMm));
    public double EffectiveKFactor { get; init => field = ContractGuard.RequireFinite(value, nameof(EffectiveKFactor)); }
        = ContractGuard.RequireFinite(EffectiveKFactor, nameof(EffectiveKFactor));
}

/// <summary>Result of resolving bend compensation with Shop BDT priority over DIN 6935 (<c>K_ISO ∈ [0.25, 0.50]</c>).</summary>
public sealed record ShopBdtLookupResultDto(
    string Source,
    double BendDeductionMm,
    double BendAllowanceMm,
    double EffectiveKFactor,
    double Din6935FallbackKFactor,
    bool UsedShopBdt);

/// <summary>Persisted 1-trial material-lot springback calibration record (SQLite <c>material_lot_calibrations</c>).</summary>
public sealed record MaterialLotCalibrationDto(
    string CalibrationId,
    string MaterialCode,
    string LotCode,
    double ThicknessMm,
    double DieOpeningVMm,
    double TargetAngleDeg,
    double MeasuredAngleDeg,
    double AngleErrorCoreDeg,
    double DeltaDepthYMm,
    double AppliedTotalOffsetMm,
    double LearnedSpringbackDeltaDeg,
    string MethodUsed,
    string RecordedUtc);

/// <summary>4-Quadrant BenDFM assessment (<c>P37_BenDFM2025</c>) &amp; manufacturing effort time (<c>P38_Ballegeer2026</c>).</summary>
public sealed record DfmAndEffortResultDto(
    bool GeometricFeasible,
    bool ConfigurationFeasible,
    double UnfoldedBoundingAreaCm2,
    double GeometricComplexityScore,
    int PredictedPartFlips,
    int PredictedToolChanges,
    double EstimatedBendTimeSec,
    int DfmScore0To100,
    string QuadrantSummary,
    IReadOnlyList<string> Diagnostics)
{
    public IReadOnlyList<string> Diagnostics { get; init => field = ContractGuard.Snapshot(value, nameof(Diagnostics)); }
        = ContractGuard.Snapshot(Diagnostics, nameof(Diagnostics));

    public bool Equals(DfmAndEffortResultDto? other)
        => other is not null
        && GeometricFeasible == other.GeometricFeasible
        && ConfigurationFeasible == other.ConfigurationFeasible
        && UnfoldedBoundingAreaCm2 == other.UnfoldedBoundingAreaCm2
        && PredictedPartFlips == other.PredictedPartFlips
        && PredictedToolChanges == other.PredictedToolChanges
        && EstimatedBendTimeSec == other.EstimatedBendTimeSec
        && DfmScore0To100 == other.DfmScore0To100
        && string.Equals(QuadrantSummary, other.QuadrantSummary, StringComparison.Ordinal)
        && ContractGuard.SeqEq(Diagnostics, other.Diagnostics);

    public override int GetHashCode()
    {
        var h = new HashCode();
        h.Add(GeometricFeasible); h.Add(ConfigurationFeasible);
        h.Add(DfmScore0To100); h.Add(EstimatedBendTimeSec);
        ContractGuard.AddSeq(ref h, Diagnostics);
        return h.ToHashCode();
    }
}

/// <summary>Full part-level CNC physics evaluation returned over Live IPC to <c>DM03/DM05/DM06</c>.</summary>
public sealed record PartPhysicsSummaryDto(
    string PartId,
    string MaterialCode,
    string LotCode,
    double ThicknessMm,
    bool AnyDieBottomingInterlock,
    bool AnyPunchAngleCollision,
    bool AnyTonnageOverload,
    double MaxPeakForceKn,
    double MaxLoadKnPerM,
    double LearnedLotSpringbackDeltaDeg,
    string BdtSourceSummary,
    IReadOnlyList<AirBendingPhysicsResultDto> StepPhysics,
    IReadOnlyList<BumpBendPlanDto> BumpPlans,
    IReadOnlyList<HemmingTwoStagePlanDto> HemPlans,
    DfmAndEffortResultDto DfmEffort)
{
    public IReadOnlyList<AirBendingPhysicsResultDto> StepPhysics { get; init => field = ContractGuard.Snapshot(value, nameof(StepPhysics)); }
        = ContractGuard.Snapshot(StepPhysics, nameof(StepPhysics));
    public IReadOnlyList<BumpBendPlanDto> BumpPlans { get; init => field = ContractGuard.Snapshot(value, nameof(BumpPlans)); }
        = ContractGuard.Snapshot(BumpPlans, nameof(BumpPlans));
    public IReadOnlyList<HemmingTwoStagePlanDto> HemPlans { get; init => field = ContractGuard.Snapshot(value, nameof(HemPlans)); }
        = ContractGuard.Snapshot(HemPlans, nameof(HemPlans));

    public bool Equals(PartPhysicsSummaryDto? other)
        => other is not null
        && string.Equals(PartId, other.PartId, StringComparison.Ordinal)
        && string.Equals(MaterialCode, other.MaterialCode, StringComparison.Ordinal)
        && ThicknessMm == other.ThicknessMm
        && AnyDieBottomingInterlock == other.AnyDieBottomingInterlock
        && AnyTonnageOverload == other.AnyTonnageOverload
        && MaxPeakForceKn == other.MaxPeakForceKn
        && ContractGuard.SeqEq(StepPhysics, other.StepPhysics)
        && EqualityComparer<DfmAndEffortResultDto>.Default.Equals(DfmEffort, other.DfmEffort);

    public override int GetHashCode()
    {
        var h = new HashCode();
        h.Add(PartId, StringComparer.Ordinal); h.Add(MaterialCode, StringComparer.Ordinal);
        h.Add(AnyDieBottomingInterlock); h.Add(AnyTonnageOverload);
        ContractGuard.AddSeq(ref h, StepPhysics);
        h.Add(DfmEffort);
        return h.ToHashCode();
    }
}
