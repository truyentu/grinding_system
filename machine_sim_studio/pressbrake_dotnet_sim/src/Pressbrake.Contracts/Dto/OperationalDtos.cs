using System.Text.Json.Serialization;
using Pressbrake.Contracts.Protocol;

namespace Pressbrake.Contracts.Dto;

[JsonConverter(typeof(StrictStringEnumConverter<MachineProfileKind>))]
public enum MachineProfileKind
{
    Unknown = 0,
    SingleY = 1,
    DualY1Y2 = 2
}

public sealed record MachineProfileDto(
    string MachineId,
    MachineProfileKind Kind,
    long ProfileRevision,
    double MaxForceTon,
    double BedLengthMm,
    IReadOnlyList<string> ActiveAxes,
    double? DatumY0LeftMm,
    double? DatumD0LeftMm,
    int? SignLeft,
    double? DatumY0RightMm,
    double? DatumD0RightMm,
    int? SignRight)
{
    public double MaxForceTon { get; init => field = ContractGuard.RequireFinite(value, nameof(MaxForceTon)); } = ContractGuard.RequireFinite(MaxForceTon, nameof(MaxForceTon));
    public double BedLengthMm { get; init => field = ContractGuard.RequireFinite(value, nameof(BedLengthMm)); } = ContractGuard.RequireFinite(BedLengthMm, nameof(BedLengthMm));
    public IReadOnlyList<string> ActiveAxes { get; init => field = ContractGuard.Snapshot(value, nameof(ActiveAxes)); } = ContractGuard.Snapshot(ActiveAxes, nameof(ActiveAxes));
    public double? DatumY0LeftMm { get; init => field = ContractGuard.RequireFinite(value, nameof(DatumY0LeftMm)); } = ContractGuard.RequireFinite(DatumY0LeftMm, nameof(DatumY0LeftMm));
    public double? DatumD0LeftMm { get; init => field = ContractGuard.RequireFinite(value, nameof(DatumD0LeftMm)); } = ContractGuard.RequireFinite(DatumD0LeftMm, nameof(DatumD0LeftMm));
    public double? DatumY0RightMm { get; init => field = ContractGuard.RequireFinite(value, nameof(DatumY0RightMm)); } = ContractGuard.RequireFinite(DatumY0RightMm, nameof(DatumY0RightMm));
    public double? DatumD0RightMm { get; init => field = ContractGuard.RequireFinite(value, nameof(DatumD0RightMm)); } = ContractGuard.RequireFinite(DatumD0RightMm, nameof(DatumD0RightMm));

    public bool Equals(MachineProfileDto? other)
        => other is not null && string.Equals(MachineId, other.MachineId, StringComparison.Ordinal)
        && Kind == other.Kind && ProfileRevision == other.ProfileRevision
        && MaxForceTon == other.MaxForceTon && BedLengthMm == other.BedLengthMm
        && ContractGuard.SeqEq(ActiveAxes, other.ActiveAxes)
        && DatumY0LeftMm == other.DatumY0LeftMm && DatumD0LeftMm == other.DatumD0LeftMm && SignLeft == other.SignLeft
        && DatumY0RightMm == other.DatumY0RightMm && DatumD0RightMm == other.DatumD0RightMm && SignRight == other.SignRight;

    public override int GetHashCode()
    {
        var hash = new HashCode();
        hash.Add(MachineId, StringComparer.Ordinal); hash.Add(Kind); hash.Add(ProfileRevision);
        hash.Add(MaxForceTon); hash.Add(BedLengthMm);
        ContractGuard.AddSeq(ref hash, ActiveAxes);
        hash.Add(DatumY0LeftMm); hash.Add(DatumD0LeftMm); hash.Add(SignLeft);
        hash.Add(DatumY0RightMm); hash.Add(DatumD0RightMm); hash.Add(SignRight);
        return hash.ToHashCode();
    }
}

[JsonConverter(typeof(StrictStringEnumConverter<CalculationStatus>))]
public enum CalculationStatus
{
    Unknown = 0,
    NeedsData = 1,
    NeedsCalibration = 2,
    Invalid = 3,
    OutOfDomain = 4,
    Stale = 5,
    CalculatedSim = 6
}

public sealed record BendCalculationDto(
    CalculationStatus Status,
    double? UnloadedAngleDeg,
    double? PenetrationDepthMm,
    double? TargetYLeftMm,
    double? TargetYRightMm,
    double? CrowningMm,
    ForceAdvisoryDto? ForceAdvisory,
    IReadOnlyList<string> Diagnostics)
{
    public double? UnloadedAngleDeg { get; init => field = ContractGuard.RequireFinite(value, nameof(UnloadedAngleDeg)); } = ContractGuard.RequireFinite(UnloadedAngleDeg, nameof(UnloadedAngleDeg));
    public double? PenetrationDepthMm { get; init => field = ContractGuard.RequireFinite(value, nameof(PenetrationDepthMm)); } = ContractGuard.RequireFinite(PenetrationDepthMm, nameof(PenetrationDepthMm));
    public double? TargetYLeftMm { get; init => field = ContractGuard.RequireFinite(value, nameof(TargetYLeftMm)); } = ContractGuard.RequireFinite(TargetYLeftMm, nameof(TargetYLeftMm));
    public double? TargetYRightMm { get; init => field = ContractGuard.RequireFinite(value, nameof(TargetYRightMm)); } = ContractGuard.RequireFinite(TargetYRightMm, nameof(TargetYRightMm));
    public double? CrowningMm { get; init => field = ContractGuard.RequireFinite(value, nameof(CrowningMm)); } = ContractGuard.RequireFinite(CrowningMm, nameof(CrowningMm));
    public IReadOnlyList<string> Diagnostics { get; init => field = ContractGuard.Snapshot(value, nameof(Diagnostics)); } = ContractGuard.Snapshot(Diagnostics, nameof(Diagnostics));

    public bool Equals(BendCalculationDto? other)
        => other is not null && Status == other.Status
        && UnloadedAngleDeg == other.UnloadedAngleDeg && PenetrationDepthMm == other.PenetrationDepthMm
        && TargetYLeftMm == other.TargetYLeftMm && TargetYRightMm == other.TargetYRightMm && CrowningMm == other.CrowningMm
        && EqualityComparer<ForceAdvisoryDto?>.Default.Equals(ForceAdvisory, other.ForceAdvisory)
        && ContractGuard.SeqEq(Diagnostics, other.Diagnostics);

    public override int GetHashCode()
    {
        var hash = new HashCode();
        hash.Add(Status); hash.Add(UnloadedAngleDeg); hash.Add(PenetrationDepthMm);
        hash.Add(TargetYLeftMm); hash.Add(TargetYRightMm); hash.Add(CrowningMm); hash.Add(ForceAdvisory);
        ContractGuard.AddSeq(ref hash, Diagnostics);
        return hash.ToHashCode();
    }
}

public sealed record BendStepDto(
    int BendIndex,
    double TargetAngleDeg,
    double BendLengthMm,
    double BackgaugeXMm,
    double BackgaugeRMm,
    double FingerZ1Mm,
    double FingerZ2Mm,
    double OpeningMm,
    double SpeedMmPerSec,
    int DwellMs,
    double AngleCorrectionDeg,
    double DepthCorrectionMm,
    double? Y1IndepCorrMm,
    double? Y2IndepCorrMm,
    int RepeatCount,
    string? StepGroupId,
    BendCalculationDto? Calculation)
{
    public double TargetAngleDeg { get; init => field = ContractGuard.RequireFinite(value, nameof(TargetAngleDeg)); } = ContractGuard.RequireFinite(TargetAngleDeg, nameof(TargetAngleDeg));
    public double BendLengthMm { get; init => field = ContractGuard.RequireFinite(value, nameof(BendLengthMm)); } = ContractGuard.RequireFinite(BendLengthMm, nameof(BendLengthMm));
    public double BackgaugeXMm { get; init => field = ContractGuard.RequireFinite(value, nameof(BackgaugeXMm)); } = ContractGuard.RequireFinite(BackgaugeXMm, nameof(BackgaugeXMm));
    public double BackgaugeRMm { get; init => field = ContractGuard.RequireFinite(value, nameof(BackgaugeRMm)); } = ContractGuard.RequireFinite(BackgaugeRMm, nameof(BackgaugeRMm));
    public double FingerZ1Mm { get; init => field = ContractGuard.RequireFinite(value, nameof(FingerZ1Mm)); } = ContractGuard.RequireFinite(FingerZ1Mm, nameof(FingerZ1Mm));
    public double FingerZ2Mm { get; init => field = ContractGuard.RequireFinite(value, nameof(FingerZ2Mm)); } = ContractGuard.RequireFinite(FingerZ2Mm, nameof(FingerZ2Mm));
    public double OpeningMm { get; init => field = ContractGuard.RequireFinite(value, nameof(OpeningMm)); } = ContractGuard.RequireFinite(OpeningMm, nameof(OpeningMm));
    public double SpeedMmPerSec { get; init => field = ContractGuard.RequireFinite(value, nameof(SpeedMmPerSec)); } = ContractGuard.RequireFinite(SpeedMmPerSec, nameof(SpeedMmPerSec));
    public double AngleCorrectionDeg { get; init => field = ContractGuard.RequireFinite(value, nameof(AngleCorrectionDeg)); } = ContractGuard.RequireFinite(AngleCorrectionDeg, nameof(AngleCorrectionDeg));
    public double DepthCorrectionMm { get; init => field = ContractGuard.RequireFinite(value, nameof(DepthCorrectionMm)); } = ContractGuard.RequireFinite(DepthCorrectionMm, nameof(DepthCorrectionMm));
    public double? Y1IndepCorrMm { get; init => field = ContractGuard.RequireFinite(value, nameof(Y1IndepCorrMm)); } = ContractGuard.RequireFinite(Y1IndepCorrMm, nameof(Y1IndepCorrMm));
    public double? Y2IndepCorrMm { get; init => field = ContractGuard.RequireFinite(value, nameof(Y2IndepCorrMm)); } = ContractGuard.RequireFinite(Y2IndepCorrMm, nameof(Y2IndepCorrMm));
}

public sealed record PartProgramDto(
    string PartId,
    string Name,
    long Revision,
    string MaterialId,
    double ThicknessMm,
    string PunchId,
    string DieId,
    string LanguageHint,
    bool ValidationRequired,
    IReadOnlyList<BendStepDto> Bends)
{
    public double ThicknessMm { get; init => field = ContractGuard.RequireFinite(value, nameof(ThicknessMm)); } = ContractGuard.RequireFinite(ThicknessMm, nameof(ThicknessMm));
    public IReadOnlyList<BendStepDto> Bends { get; init => field = ContractGuard.Snapshot(value, nameof(Bends)); } = ContractGuard.Snapshot(Bends, nameof(Bends));

    public bool Equals(PartProgramDto? other)
        => other is not null && string.Equals(PartId, other.PartId, StringComparison.Ordinal)
        && string.Equals(Name, other.Name, StringComparison.Ordinal) && Revision == other.Revision
        && string.Equals(MaterialId, other.MaterialId, StringComparison.Ordinal) && ThicknessMm == other.ThicknessMm
        && string.Equals(PunchId, other.PunchId, StringComparison.Ordinal) && string.Equals(DieId, other.DieId, StringComparison.Ordinal)
        && string.Equals(LanguageHint, other.LanguageHint, StringComparison.Ordinal) && ValidationRequired == other.ValidationRequired
        && ContractGuard.SeqEq(Bends, other.Bends);

    public override int GetHashCode()
    {
        var hash = new HashCode();
        hash.Add(PartId, StringComparer.Ordinal); hash.Add(Name, StringComparer.Ordinal); hash.Add(Revision);
        hash.Add(MaterialId, StringComparer.Ordinal); hash.Add(ThicknessMm);
        hash.Add(PunchId, StringComparer.Ordinal); hash.Add(DieId, StringComparer.Ordinal);
        hash.Add(LanguageHint, StringComparer.Ordinal); hash.Add(ValidationRequired);
        ContractGuard.AddSeq(ref hash, Bends);
        return hash.ToHashCode();
    }
}

public sealed record PunchDto(
    string PunchId, string Name, long Revision, double HeightMm, double RadiusMm,
    double AngleDeg, double? MaxLoadTonPerMeter, bool GeometryUsable, string Provenance)
{
    public double HeightMm { get; init => field = ContractGuard.RequireFinite(value, nameof(HeightMm)); } = ContractGuard.RequireFinite(HeightMm, nameof(HeightMm));
    public double RadiusMm { get; init => field = ContractGuard.RequireFinite(value, nameof(RadiusMm)); } = ContractGuard.RequireFinite(RadiusMm, nameof(RadiusMm));
    public double AngleDeg { get; init => field = ContractGuard.RequireFinite(value, nameof(AngleDeg)); } = ContractGuard.RequireFinite(AngleDeg, nameof(AngleDeg));
    public double? MaxLoadTonPerMeter { get; init => field = ContractGuard.RequireFinite(value, nameof(MaxLoadTonPerMeter)); } = ContractGuard.RequireFinite(MaxLoadTonPerMeter, nameof(MaxLoadTonPerMeter));
}

public sealed record DieDto(
    string DieId, string Name, long Revision, double VOpeningMm, double HeightMm,
    double RadiusMm, double AngleDeg, double? MaxLoadTonPerMeter, bool GeometryUsable, string Provenance)
{
    public double VOpeningMm { get; init => field = ContractGuard.RequireFinite(value, nameof(VOpeningMm)); } = ContractGuard.RequireFinite(VOpeningMm, nameof(VOpeningMm));
    public double HeightMm { get; init => field = ContractGuard.RequireFinite(value, nameof(HeightMm)); } = ContractGuard.RequireFinite(HeightMm, nameof(HeightMm));
    public double RadiusMm { get; init => field = ContractGuard.RequireFinite(value, nameof(RadiusMm)); } = ContractGuard.RequireFinite(RadiusMm, nameof(RadiusMm));
    public double AngleDeg { get; init => field = ContractGuard.RequireFinite(value, nameof(AngleDeg)); } = ContractGuard.RequireFinite(AngleDeg, nameof(AngleDeg));
    public double? MaxLoadTonPerMeter { get; init => field = ContractGuard.RequireFinite(value, nameof(MaxLoadTonPerMeter)); } = ContractGuard.RequireFinite(MaxLoadTonPerMeter, nameof(MaxLoadTonPerMeter));
}

public sealed record MaterialDto(
    string MaterialId, string Name, long Revision, double NominalUtsMpa,
    double EModulusGpa, double KFactor, bool IsCustom, string DatasetKind)
{
    public double NominalUtsMpa { get; init => field = ContractGuard.RequireFinite(value, nameof(NominalUtsMpa)); } = ContractGuard.RequireFinite(NominalUtsMpa, nameof(NominalUtsMpa));
    public double EModulusGpa { get; init => field = ContractGuard.RequireFinite(value, nameof(EModulusGpa)); } = ContractGuard.RequireFinite(EModulusGpa, nameof(EModulusGpa));
    public double KFactor { get; init => field = ContractGuard.RequireFinite(value, nameof(KFactor)); } = ContractGuard.RequireFinite(KFactor, nameof(KFactor));
}

public sealed record AngleCorrectionDto(
    string PartId, int BendIndex, string ObservationId, double TargetAngleDeg,
    double MeasuredAngleDeg, string MeasuredLocation, double ComputedDeltaDepthMm, double AppliedTotalCorrectionMm)
{
    public double TargetAngleDeg { get; init => field = ContractGuard.RequireFinite(value, nameof(TargetAngleDeg)); } = ContractGuard.RequireFinite(TargetAngleDeg, nameof(TargetAngleDeg));
    public double MeasuredAngleDeg { get; init => field = ContractGuard.RequireFinite(value, nameof(MeasuredAngleDeg)); } = ContractGuard.RequireFinite(MeasuredAngleDeg, nameof(MeasuredAngleDeg));
    public double ComputedDeltaDepthMm { get; init => field = ContractGuard.RequireFinite(value, nameof(ComputedDeltaDepthMm)); } = ContractGuard.RequireFinite(ComputedDeltaDepthMm, nameof(ComputedDeltaDepthMm));
    public double AppliedTotalCorrectionMm { get; init => field = ContractGuard.RequireFinite(value, nameof(AppliedTotalCorrectionMm)); } = ContractGuard.RequireFinite(AppliedTotalCorrectionMm, nameof(AppliedTotalCorrectionMm));
}

public sealed record ActiveMessageDto(
    string MessageId, string Code, string Severity, string Source,
    string TitleVi, string TitleEn, bool Latched, bool Acknowledged, string RaisedUtc);
