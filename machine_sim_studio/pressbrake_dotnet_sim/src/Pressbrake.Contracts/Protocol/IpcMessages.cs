using System.Text.Json.Serialization;

namespace Pressbrake.Contracts.Protocol;

public sealed record SessionBinding(
    string MachineId,
    string Profile,
    string SessionId,
    string BootId);

public sealed record CommandEnvelope(
    string Token,
    ProtocolVersion Protocol,
    SessionBinding Binding,
    long ExpectedRevision,
    string ActorSessionId,
    string Action,
    string PayloadJson);

[JsonConverter(typeof(StrictStringEnumConverter<OperationOutcome>))]
public enum OperationOutcome
{
    Unknown = 0,
    Requested = 1,
    Committed = 2,
    NotCommitted = 3,
    Error = 4
}

public sealed record OperationReceipt(
    string Token,
    OperationOutcome Outcome,
    long ExpectedRevision,
    long? NewRevision,
    string RequestDigest);

public sealed record CommandResult(
    OperationReceipt Receipt,
    long CurrentSnapshotRevision,
    string? SnapshotJson,
    IReadOnlyList<string> ValidationErrors)
{
    public IReadOnlyList<string> ValidationErrors { get; init => field = ContractGuard.Snapshot(value, nameof(ValidationErrors)); }
        = ContractGuard.Snapshot(ValidationErrors, nameof(ValidationErrors));

    public bool Equals(CommandResult? other)
        => other is not null
        && EqualityComparer<OperationReceipt>.Default.Equals(Receipt, other.Receipt)
        && CurrentSnapshotRevision == other.CurrentSnapshotRevision
        && string.Equals(SnapshotJson, other.SnapshotJson, StringComparison.Ordinal)
        && ContractGuard.SeqEq(ValidationErrors, other.ValidationErrors);

    public override int GetHashCode()
    {
        var hash = new HashCode();
        hash.Add(Receipt);
        hash.Add(CurrentSnapshotRevision);
        hash.Add(SnapshotJson, StringComparer.Ordinal);
        ContractGuard.AddSeq(ref hash, ValidationErrors);
        return hash.ToHashCode();
    }
}

public sealed record HandshakeRequest(
    ProtocolVersion Protocol,
    string ClientInstanceId,
    string? LastSeenBootId,
    long? LastSeenSnapshotRevision);

public sealed record HandshakeResponse(
    bool Accepted,
    string? RejectionCode,
    ProtocolVersion ServerVersion,
    string? LeaseId,
    string CurrentBootId,
    long CurrentSnapshotRevision,
    string? FullStateSnapshotJson,
    IReadOnlyList<OperationReceipt> PendingOperations)
{
    public IReadOnlyList<OperationReceipt> PendingOperations { get; init => field = ContractGuard.Snapshot(value, nameof(PendingOperations)); }
        = ContractGuard.Snapshot(PendingOperations, nameof(PendingOperations));

    public bool Equals(HandshakeResponse? other)
        => other is not null
        && Accepted == other.Accepted
        && string.Equals(RejectionCode, other.RejectionCode, StringComparison.Ordinal)
        && EqualityComparer<ProtocolVersion>.Default.Equals(ServerVersion, other.ServerVersion)
        && string.Equals(LeaseId, other.LeaseId, StringComparison.Ordinal)
        && string.Equals(CurrentBootId, other.CurrentBootId, StringComparison.Ordinal)
        && CurrentSnapshotRevision == other.CurrentSnapshotRevision
        && string.Equals(FullStateSnapshotJson, other.FullStateSnapshotJson, StringComparison.Ordinal)
        && ContractGuard.SeqEq(PendingOperations, other.PendingOperations);

    public override int GetHashCode()
    {
        var hash = new HashCode();
        hash.Add(Accepted);
        hash.Add(RejectionCode, StringComparer.Ordinal);
        hash.Add(ServerVersion);
        hash.Add(LeaseId, StringComparer.Ordinal);
        hash.Add(CurrentBootId, StringComparer.Ordinal);
        hash.Add(CurrentSnapshotRevision);
        hash.Add(FullStateSnapshotJson, StringComparer.Ordinal);
        ContractGuard.AddSeq(ref hash, PendingOperations);
        return hash.ToHashCode();
    }
}

public sealed record HeartbeatPing(string LeaseId, long ClientMonoMs);

public sealed record HeartbeatPong(string LeaseId, long ServerMonoMs, string CurrentBootId);
