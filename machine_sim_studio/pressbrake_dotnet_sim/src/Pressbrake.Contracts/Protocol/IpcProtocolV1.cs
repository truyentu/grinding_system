using System.Text.Json.Serialization;
using Pressbrake.Contracts.Transport;

namespace Pressbrake.Contracts.Protocol;

public static class IpcProtocolV1
{
    public const string PackageSemVer = "1.3.0";
    public const string DefaultUnixSocketPath = "/run/pressbrake/core.sock";
    public const string DefaultNamedPipeName = "pressbrake-core-ipc";
    public const int MaxFrameBytes = 4 * 1024 * 1024;
    public const int HeartbeatIntervalMs = 1000;
    public const int HeartbeatTimeoutMs = 3000;
    public const int MovingTelemetryHz = 20;
    public const int IdleTelemetryHz = 2;

    public const string CoreDisconnectedCode = "CORE_DISCONNECTED";
    public const string ActiveLeaseBusyCode = "ACTIVE_HMI_LEASE_HELD";
    public const string InvalidLeaseCode = "INVALID_OR_EXPIRED_LEASE";
    public const string RevisionConflictCode = "REVISION_CONFLICT";
    public const string TokenDigestMismatchCode = "TOKEN_DIGEST_MISMATCH";
    public const string AuthRoleForbiddenCode = "AUTH_ROLE_FORBIDDEN";
    public const string MachineNotStoppedCode = "MACHINE_NOT_STOPPED";
    public const string FirstBootPinRequiredCode = "FIRST_BOOT_PIN_REQUIRED";
}

[JsonConverter(typeof(StrictStringEnumConverter<IpcFrameKind>))]
public enum IpcFrameKind
{
    Unknown = 0,
    HandshakeRequest = 1,
    HandshakeResponse = 2,
    CommandEnvelope = 3,
    CommandResult = 4,
    InspectRequest = 5,
    InspectResponse = 6,
    HeartbeatPing = 7,
    HeartbeatPong = 8,
    ServerEvent = 9
}

public sealed record IpcFrameEnvelope(IpcFrameKind Kind, long Sequence, string PayloadJson);

public sealed record InspectOperationRequest(string LeaseId, string Token);

public sealed record InspectOperationResponse(string Token, OperationReceipt? Receipt, long CurrentSnapshotRevision);

public sealed record IpcServerEventDto(
    long EventSequence,
    string EventKind,
    long SnapshotRevision,
    long RenderSceneRevision,
    TelemetryFrame? Telemetry,
    string? PayloadJson);
