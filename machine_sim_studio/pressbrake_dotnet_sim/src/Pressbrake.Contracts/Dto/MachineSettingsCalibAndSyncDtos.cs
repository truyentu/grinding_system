using Pressbrake.Contracts.Protocol;

namespace Pressbrake.Contracts.Dto;

public sealed record AxisCalibrationItemDto(
    string AxisId, double ReferencePositionMm, double BacklashCompMm, double SoftLimitMinMm, double SoftLimitMaxMm)
{
    public double ReferencePositionMm { get; init => field = ContractGuard.RequireFinite(value, nameof(ReferencePositionMm)); }
        = ContractGuard.RequireFinite(ReferencePositionMm, nameof(ReferencePositionMm));
    public double BacklashCompMm { get; init => field = ContractGuard.RequireFinite(value, nameof(BacklashCompMm)); }
        = ContractGuard.RequireFinite(BacklashCompMm, nameof(BacklashCompMm));
    public double SoftLimitMinMm { get; init => field = ContractGuard.RequireFinite(value, nameof(SoftLimitMinMm)); }
        = ContractGuard.RequireFinite(SoftLimitMinMm, nameof(SoftLimitMinMm));
    public double SoftLimitMaxMm { get; init => field = ContractGuard.RequireFinite(value, nameof(SoftLimitMaxMm)); }
        = ContractGuard.RequireFinite(SoftLimitMaxMm, nameof(SoftLimitMaxMm));
}

public sealed record MachineCalibrationLimitsDto(
    string SchemaId, long Revision, double NoScaleComplianceMmPerTon, double MaxCompensationCapMm,
    double MaxMotorToScaleSlipMm, double FastApproachSpeedMmS, double DefaultMuteOffsetMm,
    double MaxWorkingSpeedMmS, double DecompressionDistanceMm, double DecompressionSpeedMmS,
    double FastReturnSpeedMmS, double RamAccMmS2, double RamDecMmS2, double EStopDecMmS2,
    int SCurveJerkMs, double DrivetrainEfficiency, double MaxMachineTonnageTon,
    double MaxSingleScrewTonnageTon, int HighLoadDwellThresholdPct, double MaxHighLoadDwellSec,
    double CrowningGainMmPerTonPerM, double InPositionWindowMm, double MaxAllowedTiltMm,
    double DynamicSkewWarningMm, double CriticalSkewTripMm, int AutoLubeWipeEveryStrokes,
    IReadOnlyList<AxisCalibrationItemDto> AxisCalibrations)
{
    public const string RequiredSchemaId = "MACHINE_CALIB/1";

    public string SchemaId { get; init => field = ContractGuard.RequireExact(value, RequiredSchemaId, nameof(SchemaId)); }
        = ContractGuard.RequireExact(SchemaId, RequiredSchemaId, nameof(SchemaId));
    public double NoScaleComplianceMmPerTon { get; init => field = ContractGuard.RequireFinite(value, nameof(NoScaleComplianceMmPerTon)); }
        = ContractGuard.RequireFinite(NoScaleComplianceMmPerTon, nameof(NoScaleComplianceMmPerTon));
    public double MaxCompensationCapMm { get; init => field = ContractGuard.RequireFinite(value, nameof(MaxCompensationCapMm)); }
        = ContractGuard.RequireFinite(MaxCompensationCapMm, nameof(MaxCompensationCapMm));
    public double MaxMotorToScaleSlipMm { get; init => field = ContractGuard.RequireFinite(value, nameof(MaxMotorToScaleSlipMm)); }
        = ContractGuard.RequireFinite(MaxMotorToScaleSlipMm, nameof(MaxMotorToScaleSlipMm));
    public double FastApproachSpeedMmS { get; init => field = ContractGuard.RequireFinite(value, nameof(FastApproachSpeedMmS)); }
        = ContractGuard.RequireFinite(FastApproachSpeedMmS, nameof(FastApproachSpeedMmS));
    public double DefaultMuteOffsetMm { get; init => field = ContractGuard.RequireFinite(value, nameof(DefaultMuteOffsetMm)); }
        = ContractGuard.RequireFinite(DefaultMuteOffsetMm, nameof(DefaultMuteOffsetMm));
    public double MaxWorkingSpeedMmS { get; init => field = ContractGuard.RequireFinite(value, nameof(MaxWorkingSpeedMmS)); }
        = ContractGuard.RequireFinite(MaxWorkingSpeedMmS, nameof(MaxWorkingSpeedMmS));
    public double DecompressionDistanceMm { get; init => field = ContractGuard.RequireFinite(value, nameof(DecompressionDistanceMm)); }
        = ContractGuard.RequireFinite(DecompressionDistanceMm, nameof(DecompressionDistanceMm));
    public double DecompressionSpeedMmS { get; init => field = ContractGuard.RequireFinite(value, nameof(DecompressionSpeedMmS)); }
        = ContractGuard.RequireFinite(DecompressionSpeedMmS, nameof(DecompressionSpeedMmS));
    public double FastReturnSpeedMmS { get; init => field = ContractGuard.RequireFinite(value, nameof(FastReturnSpeedMmS)); }
        = ContractGuard.RequireFinite(FastReturnSpeedMmS, nameof(FastReturnSpeedMmS));
    public double RamAccMmS2 { get; init => field = ContractGuard.RequireFinite(value, nameof(RamAccMmS2)); }
        = ContractGuard.RequireFinite(RamAccMmS2, nameof(RamAccMmS2));
    public double RamDecMmS2 { get; init => field = ContractGuard.RequireFinite(value, nameof(RamDecMmS2)); }
        = ContractGuard.RequireFinite(RamDecMmS2, nameof(RamDecMmS2));
    public double EStopDecMmS2 { get; init => field = ContractGuard.RequireFinite(value, nameof(EStopDecMmS2)); }
        = ContractGuard.RequireFinite(EStopDecMmS2, nameof(EStopDecMmS2));
    public double DrivetrainEfficiency { get; init => field = ContractGuard.RequireFinite(value, nameof(DrivetrainEfficiency)); }
        = ContractGuard.RequireFinite(DrivetrainEfficiency, nameof(DrivetrainEfficiency));
    public double MaxMachineTonnageTon { get; init => field = ContractGuard.RequireFinite(value, nameof(MaxMachineTonnageTon)); }
        = ContractGuard.RequireFinite(MaxMachineTonnageTon, nameof(MaxMachineTonnageTon));
    public double MaxSingleScrewTonnageTon { get; init => field = ContractGuard.RequireFinite(value, nameof(MaxSingleScrewTonnageTon)); }
        = ContractGuard.RequireFinite(MaxSingleScrewTonnageTon, nameof(MaxSingleScrewTonnageTon));
    public double MaxHighLoadDwellSec { get; init => field = ContractGuard.RequireFinite(value, nameof(MaxHighLoadDwellSec)); }
        = ContractGuard.RequireFinite(MaxHighLoadDwellSec, nameof(MaxHighLoadDwellSec));
    public double CrowningGainMmPerTonPerM { get; init => field = ContractGuard.RequireFinite(value, nameof(CrowningGainMmPerTonPerM)); }
        = ContractGuard.RequireFinite(CrowningGainMmPerTonPerM, nameof(CrowningGainMmPerTonPerM));
    public double InPositionWindowMm { get; init => field = ContractGuard.RequireFinite(value, nameof(InPositionWindowMm)); }
        = ContractGuard.RequireFinite(InPositionWindowMm, nameof(InPositionWindowMm));
    public double MaxAllowedTiltMm { get; init => field = ContractGuard.RequireFinite(value, nameof(MaxAllowedTiltMm)); }
        = ContractGuard.RequireFinite(MaxAllowedTiltMm, nameof(MaxAllowedTiltMm));
    public double DynamicSkewWarningMm { get; init => field = ContractGuard.RequireFinite(value, nameof(DynamicSkewWarningMm)); }
        = ContractGuard.RequireFinite(DynamicSkewWarningMm, nameof(DynamicSkewWarningMm));
    public double CriticalSkewTripMm { get; init => field = ContractGuard.RequireFinite(value, nameof(CriticalSkewTripMm)); }
        = ContractGuard.RequireFinite(CriticalSkewTripMm, nameof(CriticalSkewTripMm));
    public IReadOnlyList<AxisCalibrationItemDto> AxisCalibrations { get; init => field = ContractGuard.Snapshot(value, nameof(AxisCalibrations)); }
        = ContractGuard.Snapshot(AxisCalibrations, nameof(AxisCalibrations));

    public bool Equals(MachineCalibrationLimitsDto? other)
        => other is not null && string.Equals(SchemaId, other.SchemaId, StringComparison.Ordinal)
        && Revision == other.Revision && NoScaleComplianceMmPerTon == other.NoScaleComplianceMmPerTon
        && MaxCompensationCapMm == other.MaxCompensationCapMm && MaxMotorToScaleSlipMm == other.MaxMotorToScaleSlipMm
        && FastApproachSpeedMmS == other.FastApproachSpeedMmS && DefaultMuteOffsetMm == other.DefaultMuteOffsetMm
        && MaxWorkingSpeedMmS == other.MaxWorkingSpeedMmS && DecompressionDistanceMm == other.DecompressionDistanceMm
        && DecompressionSpeedMmS == other.DecompressionSpeedMmS && FastReturnSpeedMmS == other.FastReturnSpeedMmS
        && RamAccMmS2 == other.RamAccMmS2 && RamDecMmS2 == other.RamDecMmS2 && EStopDecMmS2 == other.EStopDecMmS2
        && SCurveJerkMs == other.SCurveJerkMs && DrivetrainEfficiency == other.DrivetrainEfficiency
        && MaxMachineTonnageTon == other.MaxMachineTonnageTon && MaxSingleScrewTonnageTon == other.MaxSingleScrewTonnageTon
        && HighLoadDwellThresholdPct == other.HighLoadDwellThresholdPct && MaxHighLoadDwellSec == other.MaxHighLoadDwellSec
        && CrowningGainMmPerTonPerM == other.CrowningGainMmPerTonPerM && InPositionWindowMm == other.InPositionWindowMm
        && MaxAllowedTiltMm == other.MaxAllowedTiltMm && DynamicSkewWarningMm == other.DynamicSkewWarningMm
        && CriticalSkewTripMm == other.CriticalSkewTripMm && AutoLubeWipeEveryStrokes == other.AutoLubeWipeEveryStrokes
        && ContractGuard.SeqEq(AxisCalibrations, other.AxisCalibrations);

    public override int GetHashCode()
    {
        var hash = new HashCode();
        hash.Add(SchemaId, StringComparer.Ordinal); hash.Add(Revision);
        hash.Add(NoScaleComplianceMmPerTon); hash.Add(MaxCompensationCapMm); hash.Add(MaxMotorToScaleSlipMm);
        hash.Add(FastApproachSpeedMmS); hash.Add(DefaultMuteOffsetMm); hash.Add(MaxWorkingSpeedMmS);
        hash.Add(DecompressionDistanceMm); hash.Add(DecompressionSpeedMmS); hash.Add(FastReturnSpeedMmS);
        hash.Add(RamAccMmS2); hash.Add(RamDecMmS2); hash.Add(EStopDecMmS2); hash.Add(SCurveJerkMs);
        hash.Add(DrivetrainEfficiency); hash.Add(MaxMachineTonnageTon); hash.Add(MaxSingleScrewTonnageTon);
        hash.Add(HighLoadDwellThresholdPct); hash.Add(MaxHighLoadDwellSec); hash.Add(CrowningGainMmPerTonPerM);
        hash.Add(InPositionWindowMm); hash.Add(MaxAllowedTiltMm); hash.Add(DynamicSkewWarningMm);
        hash.Add(CriticalSkewTripMm); hash.Add(AutoLubeWipeEveryStrokes);
        ContractGuard.AddSeq(ref hash, AxisCalibrations);
        return hash.ToHashCode();
    }
}

public sealed record MachineSettingsDiffItemDto(
    string FieldPath, string BeforeValue, string AfterValue, ActivationImpactKind Impact);

public sealed record MachineSettingsPreviewDto(
    string SectionKind, long ExpectedRevision, ActivationImpactKind OverallImpact,
    IReadOnlyList<MachineSettingsDiffItemDto> Diffs, IReadOnlyList<DerivedAxisKinematicsDto> DerivedAxes)
{
    public IReadOnlyList<MachineSettingsDiffItemDto> Diffs { get; init => field = ContractGuard.Snapshot(value, nameof(Diffs)); }
        = ContractGuard.Snapshot(Diffs, nameof(Diffs));
    public IReadOnlyList<DerivedAxisKinematicsDto> DerivedAxes { get; init => field = ContractGuard.Snapshot(value, nameof(DerivedAxes)); }
        = ContractGuard.Snapshot(DerivedAxes, nameof(DerivedAxes));

    public bool Equals(MachineSettingsPreviewDto? other)
        => other is not null && string.Equals(SectionKind, other.SectionKind, StringComparison.Ordinal)
        && ExpectedRevision == other.ExpectedRevision && OverallImpact == other.OverallImpact
        && ContractGuard.SeqEq(Diffs, other.Diffs) && ContractGuard.SeqEq(DerivedAxes, other.DerivedAxes);

    public override int GetHashCode()
    {
        var hash = new HashCode();
        hash.Add(SectionKind, StringComparer.Ordinal); hash.Add(ExpectedRevision); hash.Add(OverallImpact);
        ContractGuard.AddSeq(ref hash, Diffs); ContractGuard.AddSeq(ref hash, DerivedAxes);
        return hash.ToHashCode();
    }
}

public sealed record Smc606PlcConfigEnvelopeDto(
    long ConfigRevision, uint ExpectedCrc32, bool RehomeRequired, RamTopologyKind RamTopology,
    YFeedbackModeKind YFeedbackMode, bool CrowningEnabled, double CriticalSkewTripMm,
    IReadOnlyList<int> DintStagingRegisters)
{
    public double CriticalSkewTripMm { get; init => field = ContractGuard.RequireFinite(value, nameof(CriticalSkewTripMm)); }
        = ContractGuard.RequireFinite(CriticalSkewTripMm, nameof(CriticalSkewTripMm));
    public IReadOnlyList<int> DintStagingRegisters { get; init => field = ContractGuard.Snapshot(value, nameof(DintStagingRegisters)); }
        = ContractGuard.Snapshot(DintStagingRegisters, nameof(DintStagingRegisters));

    public bool Equals(Smc606PlcConfigEnvelopeDto? other)
        => other is not null && ConfigRevision == other.ConfigRevision && ExpectedCrc32 == other.ExpectedCrc32
        && RehomeRequired == other.RehomeRequired && RamTopology == other.RamTopology
        && YFeedbackMode == other.YFeedbackMode && CrowningEnabled == other.CrowningEnabled
        && CriticalSkewTripMm == other.CriticalSkewTripMm
        && ContractGuard.SeqEq(DintStagingRegisters, other.DintStagingRegisters);

    public override int GetHashCode()
    {
        var hash = new HashCode();
        hash.Add(ConfigRevision); hash.Add(ExpectedCrc32); hash.Add(RehomeRequired);
        hash.Add(RamTopology); hash.Add(YFeedbackMode); hash.Add(CrowningEnabled); hash.Add(CriticalSkewTripMm);
        ContractGuard.AddSeq(ref hash, DintStagingRegisters);
        return hash.ToHashCode();
    }
}

public sealed record Smc606PlcConfigReadbackDto(
    long ActiveConfigRevision, uint ActiveCrc32, bool IsHomed, string SyncState);

public sealed record MachineSettingsSummaryDto(
    long DriveRevision, long CalibRevision, RamTopologyKind RamTopology, YFeedbackModeKind YFeedbackMode,
    ForceControlTierKind ForceTier, int EnabledAxisCount, bool CrowningEnabled,
    string SyncStage, uint StoredCrc32, uint? PlcVerifiedCrc32, bool RehomeNeeded);

public sealed record MachineSettingsBundleDto(
    MachineDriveConfigDto StoredDrive, MachineCalibrationLimitsDto StoredCalib,
    IReadOnlyList<DerivedAxisKinematicsDto> DerivedAxes, string SyncStage,
    uint StoredCrc32, uint? PlcVerifiedCrc32, bool RehomeNeeded)
{
    public IReadOnlyList<DerivedAxisKinematicsDto> DerivedAxes { get; init => field = ContractGuard.Snapshot(value, nameof(DerivedAxes)); }
        = ContractGuard.Snapshot(DerivedAxes, nameof(DerivedAxes));

    public bool Equals(MachineSettingsBundleDto? other)
        => other is not null
        && EqualityComparer<MachineDriveConfigDto>.Default.Equals(StoredDrive, other.StoredDrive)
        && EqualityComparer<MachineCalibrationLimitsDto>.Default.Equals(StoredCalib, other.StoredCalib)
        && ContractGuard.SeqEq(DerivedAxes, other.DerivedAxes)
        && string.Equals(SyncStage, other.SyncStage, StringComparison.Ordinal)
        && StoredCrc32 == other.StoredCrc32 && PlcVerifiedCrc32 == other.PlcVerifiedCrc32
        && RehomeNeeded == other.RehomeNeeded;

    public override int GetHashCode()
    {
        var hash = new HashCode();
        hash.Add(StoredDrive); hash.Add(StoredCalib);
        ContractGuard.AddSeq(ref hash, DerivedAxes);
        hash.Add(SyncStage, StringComparer.Ordinal);
        hash.Add(StoredCrc32); hash.Add(PlcVerifiedCrc32); hash.Add(RehomeNeeded);
        return hash.ToHashCode();
    }
}
