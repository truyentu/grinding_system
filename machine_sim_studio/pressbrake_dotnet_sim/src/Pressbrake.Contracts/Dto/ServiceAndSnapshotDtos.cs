using System.Text.Json.Serialization;
using Pressbrake.Contracts.Protocol;
using Pressbrake.Contracts.Transport;

namespace Pressbrake.Contracts.Dto;

[JsonConverter(typeof(StrictStringEnumConverter<UserRole>))]
public enum UserRole { Operator = 0, Setup = 1, Service = 2 }

public sealed record AuthSessionDto(
    string SessionId, UserRole Role, bool FirstBootPinRequired, long? ExpiresAtMonoMs, bool ServiceKeyPresent);

[JsonConverter(typeof(StrictStringEnumConverter<TransferZoneKind>))]
public enum TransferZoneKind { Unknown = 0, Local = 1, Usb = 2, SmbLan2 = 3 }

public sealed record TransferManifestDto(
    string PackageId, string SchemaVersion, string Sha256Hex, long SizeBytes, IReadOnlyList<string> IncludedIds)
{
    public IReadOnlyList<string> IncludedIds { get; init => field = ContractGuard.Snapshot(value, nameof(IncludedIds)); } = ContractGuard.Snapshot(IncludedIds, nameof(IncludedIds));

    public bool Equals(TransferManifestDto? other)
        => other is not null && string.Equals(PackageId, other.PackageId, StringComparison.Ordinal)
        && string.Equals(SchemaVersion, other.SchemaVersion, StringComparison.Ordinal)
        && string.Equals(Sha256Hex, other.Sha256Hex, StringComparison.Ordinal)
        && SizeBytes == other.SizeBytes && ContractGuard.SeqEq(IncludedIds, other.IncludedIds);

    public override int GetHashCode()
    {
        var hash = new HashCode();
        hash.Add(PackageId, StringComparer.Ordinal); hash.Add(SchemaVersion, StringComparer.Ordinal);
        hash.Add(Sha256Hex, StringComparer.Ordinal); hash.Add(SizeBytes);
        ContractGuard.AddSeq(ref hash, IncludedIds);
        return hash.ToHashCode();
    }
}

public sealed record BackupEntryDto(
    string BackupId, string CreatedUtc, string MachineId, long ProfileRevision, string Sha256Hex, bool ProtectedCopy);

public sealed record SystemInfoDto(
    string ApplicationVersion, string ContractsVersion, string ControllerMode,
    string PlatformOs, bool HardwareAuthorized, string ProvenanceQuality);

public sealed record StatisticsSnapshotDto(
    long LifetimeBends, long PeriodBends, long SessionBends,
    long LifetimePowerMs, long PeriodRunningMs, long PeriodAlarmMs, bool IncompletePowerLossFlag);

public sealed record ServiceLogEntryDto(
    long SequenceId, string RecordedUtc, string Code, string Severity, string Source, string RedactedSummary);

public sealed record ParametersQuitStateDto(
    string SchemaStatus, string DemoLabel, int DemoTimeoutMs, string DemoModeEnum,
    bool RestartRequired, string QuitLifecyclePhase, IReadOnlyList<string> DirtyOwners,
    MachineSettingsSummaryDto? MachineSettings = null)
{
    public IReadOnlyList<string> DirtyOwners { get; init => field = ContractGuard.Snapshot(value, nameof(DirtyOwners)); } = ContractGuard.Snapshot(DirtyOwners, nameof(DirtyOwners));

    public bool Equals(ParametersQuitStateDto? other)
        => other is not null && string.Equals(SchemaStatus, other.SchemaStatus, StringComparison.Ordinal)
        && string.Equals(DemoLabel, other.DemoLabel, StringComparison.Ordinal) && DemoTimeoutMs == other.DemoTimeoutMs
        && string.Equals(DemoModeEnum, other.DemoModeEnum, StringComparison.Ordinal) && RestartRequired == other.RestartRequired
        && string.Equals(QuitLifecyclePhase, other.QuitLifecyclePhase, StringComparison.Ordinal)
        && ContractGuard.SeqEq(DirtyOwners, other.DirtyOwners)
        && EqualityComparer<MachineSettingsSummaryDto?>.Default.Equals(MachineSettings, other.MachineSettings);

    public override int GetHashCode()
    {
        var hash = new HashCode();
        hash.Add(SchemaStatus, StringComparer.Ordinal); hash.Add(DemoLabel, StringComparer.Ordinal);
        hash.Add(DemoTimeoutMs); hash.Add(DemoModeEnum, StringComparer.Ordinal);
        hash.Add(RestartRequired); hash.Add(QuitLifecyclePhase, StringComparer.Ordinal);
        ContractGuard.AddSeq(ref hash, DirtyOwners);
        hash.Add(MachineSettings);
        return hash.ToHashCode();
    }
}

public sealed record FlywheelExportRecordDto(
    string ExportSchema, string ObservationId, string RecordedUtc, string MachineId, string MachineProfile,
    string Origin, int SchemaVersion, string MaterialId, string MaterialGrade, string? MaterialLot,
    double StrengthUtsMpa, double ThicknessMm, double BendLengthMm, string PunchId, double PunchRadiusMm,
    double PunchAngleDeg, string DieId, double DieVMm, double DieRadiusMm, double DieAngleDeg,
    double BendSpeedMmPerSec, int DwellMs, double TargetAngleUnloadedDeg, string ModelId, string DatasetId,
    long DatasetRevision, double NominalDepthMm, double AppliedCorrectionMm, double AppliedDepthMm,
    double? PredictedForceN, double? MeasuredAngleUnloadedDeg, string? MeasuredLocation,
    double? ComputedDeltaDMm, double? SpringbackErrorDeg, string OutcomeStatus)
{
    public const string RequiredExportSchema = "PB_FLYWHEEL/1";

    public string ExportSchema { get; init => field = ContractGuard.RequireExact(value, RequiredExportSchema, nameof(ExportSchema)); } = ContractGuard.RequireExact(ExportSchema, RequiredExportSchema, nameof(ExportSchema));
    public double StrengthUtsMpa { get; init => field = ContractGuard.RequireFinite(value, nameof(StrengthUtsMpa)); } = ContractGuard.RequireFinite(StrengthUtsMpa, nameof(StrengthUtsMpa));
    public double ThicknessMm { get; init => field = ContractGuard.RequireFinite(value, nameof(ThicknessMm)); } = ContractGuard.RequireFinite(ThicknessMm, nameof(ThicknessMm));
    public double BendLengthMm { get; init => field = ContractGuard.RequireFinite(value, nameof(BendLengthMm)); } = ContractGuard.RequireFinite(BendLengthMm, nameof(BendLengthMm));
    public double PunchRadiusMm { get; init => field = ContractGuard.RequireFinite(value, nameof(PunchRadiusMm)); } = ContractGuard.RequireFinite(PunchRadiusMm, nameof(PunchRadiusMm));
    public double PunchAngleDeg { get; init => field = ContractGuard.RequireFinite(value, nameof(PunchAngleDeg)); } = ContractGuard.RequireFinite(PunchAngleDeg, nameof(PunchAngleDeg));
    public double DieVMm { get; init => field = ContractGuard.RequireFinite(value, nameof(DieVMm)); } = ContractGuard.RequireFinite(DieVMm, nameof(DieVMm));
    public double DieRadiusMm { get; init => field = ContractGuard.RequireFinite(value, nameof(DieRadiusMm)); } = ContractGuard.RequireFinite(DieRadiusMm, nameof(DieRadiusMm));
    public double DieAngleDeg { get; init => field = ContractGuard.RequireFinite(value, nameof(DieAngleDeg)); } = ContractGuard.RequireFinite(DieAngleDeg, nameof(DieAngleDeg));
    public double BendSpeedMmPerSec { get; init => field = ContractGuard.RequireFinite(value, nameof(BendSpeedMmPerSec)); } = ContractGuard.RequireFinite(BendSpeedMmPerSec, nameof(BendSpeedMmPerSec));
    public double TargetAngleUnloadedDeg { get; init => field = ContractGuard.RequireFinite(value, nameof(TargetAngleUnloadedDeg)); } = ContractGuard.RequireFinite(TargetAngleUnloadedDeg, nameof(TargetAngleUnloadedDeg));
    public double NominalDepthMm { get; init => field = ContractGuard.RequireFinite(value, nameof(NominalDepthMm)); } = ContractGuard.RequireFinite(NominalDepthMm, nameof(NominalDepthMm));
    public double AppliedCorrectionMm { get; init => field = ContractGuard.RequireFinite(value, nameof(AppliedCorrectionMm)); } = ContractGuard.RequireFinite(AppliedCorrectionMm, nameof(AppliedCorrectionMm));
    public double AppliedDepthMm { get; init => field = ContractGuard.RequireFinite(value, nameof(AppliedDepthMm)); } = ContractGuard.RequireFinite(AppliedDepthMm, nameof(AppliedDepthMm));
    public double? PredictedForceN { get; init => field = ContractGuard.RequireFinite(value, nameof(PredictedForceN)); } = ContractGuard.RequireFinite(PredictedForceN, nameof(PredictedForceN));
    public double? MeasuredAngleUnloadedDeg { get; init => field = ContractGuard.RequireFinite(value, nameof(MeasuredAngleUnloadedDeg)); } = ContractGuard.RequireFinite(MeasuredAngleUnloadedDeg, nameof(MeasuredAngleUnloadedDeg));
    public double? ComputedDeltaDMm { get; init => field = ContractGuard.RequireFinite(value, nameof(ComputedDeltaDMm)); } = ContractGuard.RequireFinite(ComputedDeltaDMm, nameof(ComputedDeltaDMm));
    public double? SpringbackErrorDeg { get; init => field = ContractGuard.RequireFinite(value, nameof(SpringbackErrorDeg)); } = ContractGuard.RequireFinite(SpringbackErrorDeg, nameof(SpringbackErrorDeg));
}

public sealed record FullStateSnapshotDto(
    string MachineId, long SnapshotRevision, string CurrentBootId, MachineProfileDto Profile, AuthSessionDto Auth,
    string LanguageCode, string OperatingMode, bool MachineReady, string? ActivePartId,
    IReadOnlyList<PartProgramDto> Parts, IReadOnlyList<PunchDto> Punches, IReadOnlyList<DieDto> Dies,
    IReadOnlyList<MaterialDto> Materials, IReadOnlyList<ActiveMessageDto> Messages,
    RenderSceneDto? CurrentScene, TelemetryFrame? LatestTelemetry,
    StatisticsSnapshotDto? Statistics, ParametersQuitStateDto? ParametersQuit)
{
    public IReadOnlyList<PartProgramDto> Parts { get; init => field = ContractGuard.Snapshot(value, nameof(Parts)); } = ContractGuard.Snapshot(Parts, nameof(Parts));
    public IReadOnlyList<PunchDto> Punches { get; init => field = ContractGuard.Snapshot(value, nameof(Punches)); } = ContractGuard.Snapshot(Punches, nameof(Punches));
    public IReadOnlyList<DieDto> Dies { get; init => field = ContractGuard.Snapshot(value, nameof(Dies)); } = ContractGuard.Snapshot(Dies, nameof(Dies));
    public IReadOnlyList<MaterialDto> Materials { get; init => field = ContractGuard.Snapshot(value, nameof(Materials)); } = ContractGuard.Snapshot(Materials, nameof(Materials));
    public IReadOnlyList<ActiveMessageDto> Messages { get; init => field = ContractGuard.Snapshot(value, nameof(Messages)); } = ContractGuard.Snapshot(Messages, nameof(Messages));

    public bool Equals(FullStateSnapshotDto? other)
        => other is not null && string.Equals(MachineId, other.MachineId, StringComparison.Ordinal)
        && SnapshotRevision == other.SnapshotRevision && string.Equals(CurrentBootId, other.CurrentBootId, StringComparison.Ordinal)
        && EqualityComparer<MachineProfileDto>.Default.Equals(Profile, other.Profile)
        && EqualityComparer<AuthSessionDto>.Default.Equals(Auth, other.Auth)
        && string.Equals(LanguageCode, other.LanguageCode, StringComparison.Ordinal)
        && string.Equals(OperatingMode, other.OperatingMode, StringComparison.Ordinal)
        && MachineReady == other.MachineReady && string.Equals(ActivePartId, other.ActivePartId, StringComparison.Ordinal)
        && ContractGuard.SeqEq(Parts, other.Parts) && ContractGuard.SeqEq(Punches, other.Punches)
        && ContractGuard.SeqEq(Dies, other.Dies) && ContractGuard.SeqEq(Materials, other.Materials)
        && ContractGuard.SeqEq(Messages, other.Messages)
        && EqualityComparer<RenderSceneDto?>.Default.Equals(CurrentScene, other.CurrentScene)
        && EqualityComparer<TelemetryFrame?>.Default.Equals(LatestTelemetry, other.LatestTelemetry)
        && EqualityComparer<StatisticsSnapshotDto?>.Default.Equals(Statistics, other.Statistics)
        && EqualityComparer<ParametersQuitStateDto?>.Default.Equals(ParametersQuit, other.ParametersQuit);

    public override int GetHashCode()
    {
        var hash = new HashCode();
        hash.Add(MachineId, StringComparer.Ordinal); hash.Add(SnapshotRevision); hash.Add(CurrentBootId, StringComparer.Ordinal);
        hash.Add(Profile); hash.Add(Auth); hash.Add(LanguageCode, StringComparer.Ordinal);
        hash.Add(OperatingMode, StringComparer.Ordinal); hash.Add(MachineReady); hash.Add(ActivePartId, StringComparer.Ordinal);
        ContractGuard.AddSeq(ref hash, Parts); ContractGuard.AddSeq(ref hash, Punches);
        ContractGuard.AddSeq(ref hash, Dies); ContractGuard.AddSeq(ref hash, Materials);
        ContractGuard.AddSeq(ref hash, Messages);
        hash.Add(CurrentScene); hash.Add(LatestTelemetry); hash.Add(Statistics); hash.Add(ParametersQuit);
        return hash.ToHashCode();
    }
}
