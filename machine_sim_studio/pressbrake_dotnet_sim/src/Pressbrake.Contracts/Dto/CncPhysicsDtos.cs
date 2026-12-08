using Pressbrake.Contracts.Protocol;

namespace Pressbrake.Contracts.Dto;

/// <summary>
/// Constitutive sheet-metal material model for Air Bending physics (<c>P31_Vorkov2018Circ</c> Tables 1–4,
/// <c>P26_DeVin1996</c>, <c>kb/06</c>). Supports Swift, Aerens tensile, and measured unit-moment tables.
/// </summary>
public sealed record MaterialConstitutiveDto(
    string MaterialCode,
    string DisplayName,
    double ElasticModulusMpa,
    double SecantModulusMpa,
    double PoissonRatio,
    double YieldStrengthMpa,
    double UtsMpa,
    double SwiftKMpa,
    double SwiftN,
    double SwiftEps0,
    double FrictionCoeffMu,
    double ElongationPct = 22.0,
    string HardeningMode = "SWIFT",
    double? AerensKMpa = null,
    double? AerensN = null,
    double? AerensEps0 = null,
    double? AerensSigmaElMpa = null,
    double? AerensEpsEl = null,
    double? UnitMomentSwiftCMpa = null,
    double? UnitMomentSwiftN = null,
    double? UnitMomentSwiftEpsD = null,
    double? UnitMomentAerensCMpa = null,
    double? UnitMomentAerensN = null,
    double? UnitMomentAerensEpsD = null,
    double? UnitMomentAerensEbMpa = null,
    double? UnitMomentAerensSigmaElMpa = null,
    double? UnitMomentAerensEpsBEl = null)
{
    public double ElasticModulusMpa { get; init => field = ContractGuard.RequireFinite(value, nameof(ElasticModulusMpa)); }
        = ContractGuard.RequireFinite(ElasticModulusMpa, nameof(ElasticModulusMpa));
    public double SecantModulusMpa { get; init => field = ContractGuard.RequireFinite(value, nameof(SecantModulusMpa)); }
        = ContractGuard.RequireFinite(SecantModulusMpa, nameof(SecantModulusMpa));
    public double PoissonRatio { get; init => field = ContractGuard.RequireFinite(value, nameof(PoissonRatio)); }
        = ContractGuard.RequireFinite(PoissonRatio, nameof(PoissonRatio));
    public double YieldStrengthMpa { get; init => field = ContractGuard.RequireFinite(value, nameof(YieldStrengthMpa)); }
        = ContractGuard.RequireFinite(YieldStrengthMpa, nameof(YieldStrengthMpa));
    public double UtsMpa { get; init => field = ContractGuard.RequireFinite(value, nameof(UtsMpa)); }
        = ContractGuard.RequireFinite(UtsMpa, nameof(UtsMpa));
    public double SwiftKMpa { get; init => field = ContractGuard.RequireFinite(value, nameof(SwiftKMpa)); }
        = ContractGuard.RequireFinite(SwiftKMpa, nameof(SwiftKMpa));
    public double SwiftN { get; init => field = ContractGuard.RequireFinite(value, nameof(SwiftN)); }
        = ContractGuard.RequireFinite(SwiftN, nameof(SwiftN));
    public double SwiftEps0 { get; init => field = ContractGuard.RequireFinite(value, nameof(SwiftEps0)); }
        = ContractGuard.RequireFinite(SwiftEps0, nameof(SwiftEps0));
    public double FrictionCoeffMu { get; init => field = ContractGuard.RequireFinite(value, nameof(FrictionCoeffMu)); }
        = ContractGuard.RequireFinite(FrictionCoeffMu, nameof(FrictionCoeffMu));
}

/// <summary>
/// Commercial Air-Bending physics solution (<c>CNC-U6</c>, <c>kb/06</c>): Vorkov Circular + De Vin E'-Drop,
/// 3 safety interlocks (<c>DIE_BOTTOMING_INTERLOCK</c>, peak-stroke tonnage, <c>ELASTIC_ONLY_UNLOAD</c>),
/// sensitivity <c>|∂β/∂d_Y|</c>, Datum <c>Y1/Y2</c>, and Timoshenko + Crowning <c>V</c>.
/// </summary>
public sealed record AirBendingPhysicsResultDto(
    int StepNumber,
    string Regime,
    string UnitMomentModelUsed,
    double ShoulderSpanWMm,
    double EffectiveDieOpeningMm,
    double NeutralRadiusRAMm,
    double CurvedArcLaMm,
    double StraightLegLdMm,
    double BendingStrainEpsB,
    double UnitMomentSigmaAMpa,
    double TargetAngleBetaDeg,
    double LoadedAngleBetaDeg,
    double PredictedSpringbackDeg,
    double UnloadedAngleBetaPrimeDeg,
    bool ElasticOnlyUnload,
    double PunchDepthMm,
    double? MachineY1Mm,
    double? MachineY2Mm,
    double NoScaleDeflectionMm,
    double AngleSensitivityDegPerMm,
    double ForceBdcKn,
    double ForcePeakStrokeKn,
    double ForceShopEstimateKn,
    double ForceGuardKn,
    double LoadPerMeterKnPerM,
    double CrowningTargetMm,
    double BeamDeflectionBendingMm,
    double TimoshenkoShearDeflectionMm,
    double BeamDeflectionTotalMm,
    double DeVinEiDropRatio,
    double? VorkovDinVMm,
    double? BendAllowanceIsoMm,
    double? BendDeductionIsoMm,
    double? UnloadedRadiusRbaMm,
    bool DieBottomingInterlock,
    bool PunchAngleCollision,
    bool TonnageOverloadLock,
    string? RecommendedDieId,
    string? RecommendedDieName,
    double DieAngleDeg,
    double DieOpeningVMm,
    double PunchAngleDeg,
    double PunchRadiusMm,
    IReadOnlyList<string> SafetyWarnings)
{
    public IReadOnlyList<string> SafetyWarnings { get; init => field = ContractGuard.Snapshot(value, nameof(SafetyWarnings)); }
        = ContractGuard.Snapshot(SafetyWarnings, nameof(SafetyWarnings));

    public bool Equals(AirBendingPhysicsResultDto? other)
        => other is not null
        && StepNumber == other.StepNumber
        && string.Equals(Regime, other.Regime, StringComparison.Ordinal)
        && string.Equals(UnitMomentModelUsed, other.UnitMomentModelUsed, StringComparison.Ordinal)
        && ShoulderSpanWMm == other.ShoulderSpanWMm
        && LoadedAngleBetaDeg == other.LoadedAngleBetaDeg
        && PredictedSpringbackDeg == other.PredictedSpringbackDeg
        && PunchDepthMm == other.PunchDepthMm
        && MachineY1Mm == other.MachineY1Mm && MachineY2Mm == other.MachineY2Mm
        && ForceBdcKn == other.ForceBdcKn && ForcePeakStrokeKn == other.ForcePeakStrokeKn
        && CrowningTargetMm == other.CrowningTargetMm
        && DieBottomingInterlock == other.DieBottomingInterlock
        && PunchAngleCollision == other.PunchAngleCollision
        && TonnageOverloadLock == other.TonnageOverloadLock
        && ElasticOnlyUnload == other.ElasticOnlyUnload
        && string.Equals(RecommendedDieId, other.RecommendedDieId, StringComparison.Ordinal)
        && ContractGuard.SeqEq(SafetyWarnings, other.SafetyWarnings);

    public override int GetHashCode()
    {
        var h = new HashCode();
        h.Add(StepNumber); h.Add(Regime, StringComparer.Ordinal);
        h.Add(LoadedAngleBetaDeg); h.Add(PunchDepthMm);
        h.Add(ForceBdcKn); h.Add(ForcePeakStrokeKn);
        h.Add(DieBottomingInterlock); h.Add(TonnageOverloadLock);
        ContractGuard.AddSeq(ref h, SafetyWarnings);
        return h.ToHashCode();
    }
}

/// <summary>Bump / Step Bending plan with sagitta &amp; die-pitch guards and cumulative springback (<c>kb/07 §2.1</c>).</summary>
public sealed record BumpBendPlanDto(
    int HitCountN,
    double InnerRadiusMm,
    double NeutralRadiusRnMm,
    double TotalIncludedBetaDeg,
    double TotalDeflectionThetaDeg,
    double ArcLengthMm,
    double StepAngleThetaDeg,
    double StepIncludedBetaDeg,
    double ArcIncrementMm,
    double ChordPitchMm,
    double ActualSagittaErrMm,
    double MaxSagittaAllowedMm,
    double MinDiePitchMm,
    bool VDieTooWideWarning,
    double CumulativeSpringbackDeg,
    IReadOnlyList<double> PerHitDepthYMm,
    IReadOnlyList<double> PerHitSpringbackDeg,
    IReadOnlyList<double> PerHitBackgaugeXMm,
    IReadOnlyList<string> Warnings)
{
    public IReadOnlyList<double> PerHitDepthYMm { get; init => field = ContractGuard.Snapshot(value, nameof(PerHitDepthYMm)); }
        = ContractGuard.Snapshot(PerHitDepthYMm, nameof(PerHitDepthYMm));
    public IReadOnlyList<double> PerHitSpringbackDeg { get; init => field = ContractGuard.Snapshot(value, nameof(PerHitSpringbackDeg)); }
        = ContractGuard.Snapshot(PerHitSpringbackDeg, nameof(PerHitSpringbackDeg));
    public IReadOnlyList<double> PerHitBackgaugeXMm { get; init => field = ContractGuard.Snapshot(value, nameof(PerHitBackgaugeXMm)); }
        = ContractGuard.Snapshot(PerHitBackgaugeXMm, nameof(PerHitBackgaugeXMm));
    public IReadOnlyList<string> Warnings { get; init => field = ContractGuard.Snapshot(value, nameof(Warnings)); }
        = ContractGuard.Snapshot(Warnings, nameof(Warnings));
}

/// <summary>2-Stage Hemming plan (30° pre-bend → flatten <c>h_close = 2t + g_hem</c>, 4× force interlock, continuous BA/BD).</summary>
public sealed record HemmingTwoStagePlanDto(
    string HemKind,
    double GapMm,
    double PreBendIncludedBetaDeg,
    double FlattenCloseHeightMm,
    double AirBend90ForceKn,
    double EstimatedHemForceKn,
    double HemLoadKnPerM,
    double FlatBendAllowanceMm,
    double FlatBendDeductionMm,
    bool TonnageSafetyApproved,
    bool CrackRiskWarning,
    IReadOnlyList<string> SafetyWarnings)
{
    public IReadOnlyList<string> SafetyWarnings { get; init => field = ContractGuard.Snapshot(value, nameof(SafetyWarnings)); }
        = ContractGuard.Snapshot(SafetyWarnings, nameof(SafetyWarnings));
}

/// <summary>1-Trial Analytical Jacobian / 2-Trial Secant stroke correction matching <c>AngleErrorCore = Target - Measured</c>.</summary>
public sealed record TrialStrokeCorrectionDto(
    string ObservationId,
    string MaterialCode,
    string LotCode,
    double MeasuredAngleBetaDeg,
    double TargetAngleBetaDeg,
    double AngleErrorCoreDeg,
    double DeltaDepthYMm,
    double NextPunchDepthYMm,
    double DeltaY1Mm,
    double DeltaY2Mm,
    double? NewMachineY1Mm,
    double? NewMachineY2Mm,
    string MethodUsed,
    bool ClampedBySafetyBound,
    bool PersistedToSqlite,
    string? DiagnosticMessage = null);
