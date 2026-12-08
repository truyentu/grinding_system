using System.Text.Json.Serialization;
using Pressbrake.Contracts.Protocol;

namespace Pressbrake.Contracts.Dto;

[JsonConverter(typeof(StrictStringEnumConverter<RamTopologyKind>))]
public enum RamTopologyKind
{
    SingleScrewY = 0,
    DualScrewY1Y2 = 1
}

[JsonConverter(typeof(StrictStringEnumConverter<YFeedbackModeKind>))]
public enum YFeedbackModeKind
{
    WithLinearScale = 0,
    WithoutLinearScaleServoOaOb = 1
}

[JsonConverter(typeof(StrictStringEnumConverter<ForceControlTierKind>))]
public enum ForceControlTierKind
{
    Tier1DriveFixed = 0,
    Tier2Rs485Modbus = 1,
    Tier3AnalogEm06Ax = 2
}

[JsonConverter(typeof(StrictStringEnumConverter<AxisChannelKind>))]
public enum AxisChannelKind
{
    Unassigned = 0,
    Db25Axis0 = 1,
    Db25Axis1 = 2,
    Db25Axis2 = 3,
    Db25Axis3 = 4,
    Db25Axis4 = 5,
    Db25Axis5 = 6,
    EtherCatEm02DpCh0 = 7,
    CanOpenNode = 8,
    Rs485Actuator = 9,
    EtherCatCoe = 10
}

[JsonConverter(typeof(StrictStringEnumConverter<PulseOutputModeKind>))]
public enum PulseOutputModeKind
{
    PulseDirMode0 = 0,
    PulseDirMode1 = 1,
    PulseDirMode2 = 2,
    PulseDirMode3 = 3,
    CwCcwMode4 = 4,
    CwCcwMode5 = 5
}

[JsonConverter(typeof(StrictStringEnumConverter<HomingMethodKind>))]
public enum HomingMethodKind
{
    OrgAndEzLatch = 0,
    OrgSwitchOnly = 1
}

[JsonConverter(typeof(StrictStringEnumConverter<ActivationImpactKind>))]
public enum ActivationImpactKind
{
    HotApplyStopped = 0,
    RehomeRequired = 1
}

public sealed record AxisDrivetrainConfigDto(
    string AxisId, bool Enabled, AxisChannelKind Channel, PulseOutputModeKind PulseMode,
    int MotorPulsesPerRev, int GearboxNum, int GearboxDenom, int PulleyTeethMotor,
    int PulleyTeethScrew, int ScrewLeadUm, bool InvertPulseDir, bool InvertEncoderDir,
    HomingMethodKind HomingMethod, int SpecialIoLowActiveMask);

public sealed record MachineDriveConfigDto(
    string SchemaId, long Revision, RamTopologyKind RamTopology,
    double BendingLengthMm, double ScrewCenterDistanceMm, double ScaleCenterDistanceMm,
    double MaxDaylightMm, double MaxStrokeMm, YFeedbackModeKind YFeedbackMode,
    double YScaleResolutionUm, int ServoFeedbackPulsesPerRev, bool AopdLaserGuardInstalled,
    ForceControlTierKind ForceTier, int? DualTorqueDoPin, int Rs485BaudRate,
    int Rs485Y1SlaveId, int Rs485Y2SlaveId, double AnalogFullScalePercent,
    int ServoRatedRpm, int ServoMaxRpm, double ServoRatedTorqueNm,
    int ServoMaxPeakTorquePercent, int BrakeReleaseDelayMs, int BrakeEngageDelayMs,
    IReadOnlyList<AxisDrivetrainConfigDto> Axes)
{
    public const string RequiredSchemaId = "MACHINE_DRIVE/1";

    public string SchemaId { get; init => field = ContractGuard.RequireExact(value, RequiredSchemaId, nameof(SchemaId)); }
        = ContractGuard.RequireExact(SchemaId, RequiredSchemaId, nameof(SchemaId));
    public double BendingLengthMm { get; init => field = ContractGuard.RequireFinite(value, nameof(BendingLengthMm)); }
        = ContractGuard.RequireFinite(BendingLengthMm, nameof(BendingLengthMm));
    public double ScrewCenterDistanceMm { get; init => field = ContractGuard.RequireFinite(value, nameof(ScrewCenterDistanceMm)); }
        = ContractGuard.RequireFinite(ScrewCenterDistanceMm, nameof(ScrewCenterDistanceMm));
    public double ScaleCenterDistanceMm { get; init => field = ContractGuard.RequireFinite(value, nameof(ScaleCenterDistanceMm)); }
        = ContractGuard.RequireFinite(ScaleCenterDistanceMm, nameof(ScaleCenterDistanceMm));
    public double MaxDaylightMm { get; init => field = ContractGuard.RequireFinite(value, nameof(MaxDaylightMm)); }
        = ContractGuard.RequireFinite(MaxDaylightMm, nameof(MaxDaylightMm));
    public double MaxStrokeMm { get; init => field = ContractGuard.RequireFinite(value, nameof(MaxStrokeMm)); }
        = ContractGuard.RequireFinite(MaxStrokeMm, nameof(MaxStrokeMm));
    public double YScaleResolutionUm { get; init => field = ContractGuard.RequireFinite(value, nameof(YScaleResolutionUm)); }
        = ContractGuard.RequireFinite(YScaleResolutionUm, nameof(YScaleResolutionUm));
    public double AnalogFullScalePercent { get; init => field = ContractGuard.RequireFinite(value, nameof(AnalogFullScalePercent)); }
        = ContractGuard.RequireFinite(AnalogFullScalePercent, nameof(AnalogFullScalePercent));
    public double ServoRatedTorqueNm { get; init => field = ContractGuard.RequireFinite(value, nameof(ServoRatedTorqueNm)); }
        = ContractGuard.RequireFinite(ServoRatedTorqueNm, nameof(ServoRatedTorqueNm));
    public IReadOnlyList<AxisDrivetrainConfigDto> Axes { get; init => field = ContractGuard.Snapshot(value, nameof(Axes)); }
        = ContractGuard.Snapshot(Axes, nameof(Axes));

    public bool Equals(MachineDriveConfigDto? other)
        => other is not null && string.Equals(SchemaId, other.SchemaId, StringComparison.Ordinal)
        && Revision == other.Revision && RamTopology == other.RamTopology
        && BendingLengthMm == other.BendingLengthMm && ScrewCenterDistanceMm == other.ScrewCenterDistanceMm
        && ScaleCenterDistanceMm == other.ScaleCenterDistanceMm && MaxDaylightMm == other.MaxDaylightMm
        && MaxStrokeMm == other.MaxStrokeMm && YFeedbackMode == other.YFeedbackMode
        && YScaleResolutionUm == other.YScaleResolutionUm
        && ServoFeedbackPulsesPerRev == other.ServoFeedbackPulsesPerRev
        && AopdLaserGuardInstalled == other.AopdLaserGuardInstalled && ForceTier == other.ForceTier
        && DualTorqueDoPin == other.DualTorqueDoPin && Rs485BaudRate == other.Rs485BaudRate
        && Rs485Y1SlaveId == other.Rs485Y1SlaveId && Rs485Y2SlaveId == other.Rs485Y2SlaveId
        && AnalogFullScalePercent == other.AnalogFullScalePercent
        && ServoRatedRpm == other.ServoRatedRpm && ServoMaxRpm == other.ServoMaxRpm
        && ServoRatedTorqueNm == other.ServoRatedTorqueNm
        && ServoMaxPeakTorquePercent == other.ServoMaxPeakTorquePercent
        && BrakeReleaseDelayMs == other.BrakeReleaseDelayMs && BrakeEngageDelayMs == other.BrakeEngageDelayMs
        && ContractGuard.SeqEq(Axes, other.Axes);

    public override int GetHashCode()
    {
        var hash = new HashCode();
        hash.Add(SchemaId, StringComparer.Ordinal); hash.Add(Revision); hash.Add(RamTopology);
        hash.Add(BendingLengthMm); hash.Add(ScrewCenterDistanceMm); hash.Add(ScaleCenterDistanceMm);
        hash.Add(MaxDaylightMm); hash.Add(MaxStrokeMm); hash.Add(YFeedbackMode);
        hash.Add(YScaleResolutionUm); hash.Add(ServoFeedbackPulsesPerRev); hash.Add(AopdLaserGuardInstalled);
        hash.Add(ForceTier); hash.Add(DualTorqueDoPin); hash.Add(Rs485BaudRate);
        hash.Add(Rs485Y1SlaveId); hash.Add(Rs485Y2SlaveId); hash.Add(AnalogFullScalePercent);
        hash.Add(ServoRatedRpm); hash.Add(ServoMaxRpm); hash.Add(ServoRatedTorqueNm);
        hash.Add(ServoMaxPeakTorquePercent); hash.Add(BrakeReleaseDelayMs); hash.Add(BrakeEngageDelayMs);
        ContractGuard.AddSeq(ref hash, Axes);
        return hash.ToHashCode();
    }
}

public sealed record DerivedAxisKinematicsDto(
    string AxisId, double TotalReductionRatio, double EffectiveLeadMmPerRev, double PulsesPerMm,
    int PlcRatioNumerator, int PlcRatioDenominator, double MaxSpeedAtMaxRpmMmS,
    double PeakPulseFreqAtApproachHz, double SingleScrewPeakTonnageTon, bool ExceedsSafePulseFreq)
{
    public double TotalReductionRatio { get; init => field = ContractGuard.RequireFinite(value, nameof(TotalReductionRatio)); }
        = ContractGuard.RequireFinite(TotalReductionRatio, nameof(TotalReductionRatio));
    public double EffectiveLeadMmPerRev { get; init => field = ContractGuard.RequireFinite(value, nameof(EffectiveLeadMmPerRev)); }
        = ContractGuard.RequireFinite(EffectiveLeadMmPerRev, nameof(EffectiveLeadMmPerRev));
    public double PulsesPerMm { get; init => field = ContractGuard.RequireFinite(value, nameof(PulsesPerMm)); }
        = ContractGuard.RequireFinite(PulsesPerMm, nameof(PulsesPerMm));
    public double MaxSpeedAtMaxRpmMmS { get; init => field = ContractGuard.RequireFinite(value, nameof(MaxSpeedAtMaxRpmMmS)); }
        = ContractGuard.RequireFinite(MaxSpeedAtMaxRpmMmS, nameof(MaxSpeedAtMaxRpmMmS));
    public double PeakPulseFreqAtApproachHz { get; init => field = ContractGuard.RequireFinite(value, nameof(PeakPulseFreqAtApproachHz)); }
        = ContractGuard.RequireFinite(PeakPulseFreqAtApproachHz, nameof(PeakPulseFreqAtApproachHz));
    public double SingleScrewPeakTonnageTon { get; init => field = ContractGuard.RequireFinite(value, nameof(SingleScrewPeakTonnageTon)); }
        = ContractGuard.RequireFinite(SingleScrewPeakTonnageTon, nameof(SingleScrewPeakTonnageTon));
}
