using Pressbrake.Contracts.Dto;
using Pressbrake.Contracts.Protocol;

namespace Pressbrake.Contracts.Transport;

public sealed record AxisFeedbackDto(string AxisId, double? CommandMm, double? EncoderMm, string Quality)
{
    public double? CommandMm { get; init => field = ContractGuard.RequireFinite(value, nameof(CommandMm)); }
        = ContractGuard.RequireFinite(CommandMm, nameof(CommandMm));

    public double? EncoderMm { get; init => field = ContractGuard.RequireFinite(value, nameof(EncoderMm)); }
        = ContractGuard.RequireFinite(EncoderMm, nameof(EncoderMm));
}

public sealed record TelemetryFrame(
    long BootCounter,
    long Sequence,
    long SourceMonoMs,
    long ReceiveMonoMs,
    string ClockQuality,
    string CyclePhase,
    bool StoppedEvidence,
    IReadOnlyList<AxisFeedbackDto> Axes,
    string? SubPhase = null,
    TriggerModeKind TriggerMode = TriggerModeKind.OperatorPedal,
    string? Pedal = null,
    bool SafetyStoLatched = false,
    double? Y1Y2SkewMm = null,
    AutomationHandshakeDto? AutomationHandshake = null,
    IReadOnlyList<string>? ActiveFaultCodes = null)
{
    public IReadOnlyList<AxisFeedbackDto> Axes { get; init => field = ContractGuard.Snapshot(value, nameof(Axes)); }
        = ContractGuard.Snapshot(Axes, nameof(Axes));

    public TriggerModeKind TriggerMode { get; init => field = RequireTriggerMode(value, nameof(TriggerMode)); }
        = RequireTriggerMode(TriggerMode, nameof(TriggerMode));

    public double? Y1Y2SkewMm { get; init => field = ContractGuard.RequireFinite(value, nameof(Y1Y2SkewMm)); }
        = ContractGuard.RequireFinite(Y1Y2SkewMm, nameof(Y1Y2SkewMm));

    public IReadOnlyList<string>? ActiveFaultCodes { get; init => field = SnapshotOptional(value, nameof(ActiveFaultCodes)); }
        = SnapshotOptional(ActiveFaultCodes, nameof(ActiveFaultCodes));

    public bool Equals(TelemetryFrame? other)
        => other is not null
        && BootCounter == other.BootCounter
        && Sequence == other.Sequence
        && SourceMonoMs == other.SourceMonoMs
        && ReceiveMonoMs == other.ReceiveMonoMs
        && string.Equals(ClockQuality, other.ClockQuality, StringComparison.Ordinal)
        && string.Equals(CyclePhase, other.CyclePhase, StringComparison.Ordinal)
        && StoppedEvidence == other.StoppedEvidence
        && ContractGuard.SeqEq(Axes, other.Axes)
        && string.Equals(SubPhase, other.SubPhase, StringComparison.Ordinal)
        && TriggerMode == other.TriggerMode
        && string.Equals(Pedal, other.Pedal, StringComparison.Ordinal)
        && SafetyStoLatched == other.SafetyStoLatched
        && Y1Y2SkewMm == other.Y1Y2SkewMm
        && EqualityComparer<AutomationHandshakeDto?>.Default.Equals(AutomationHandshake, other.AutomationHandshake)
        && NullableSeqEq(ActiveFaultCodes, other.ActiveFaultCodes);

    public override int GetHashCode()
    {
        var hash = new HashCode();
        hash.Add(BootCounter);
        hash.Add(Sequence);
        hash.Add(SourceMonoMs);
        hash.Add(ReceiveMonoMs);
        hash.Add(ClockQuality, StringComparer.Ordinal);
        hash.Add(CyclePhase, StringComparer.Ordinal);
        hash.Add(StoppedEvidence);
        ContractGuard.AddSeq(ref hash, Axes);
        hash.Add(SubPhase, StringComparer.Ordinal);
        hash.Add(TriggerMode);
        hash.Add(Pedal, StringComparer.Ordinal);
        hash.Add(SafetyStoLatched);
        hash.Add(Y1Y2SkewMm);
        hash.Add(AutomationHandshake);
        if (ActiveFaultCodes is not null) ContractGuard.AddSeq(ref hash, ActiveFaultCodes);
        else hash.Add(-1);
        return hash.ToHashCode();
    }

    private static TriggerModeKind RequireTriggerMode(TriggerModeKind value, string paramName)
        => Enum.IsDefined(value)
            ? value
            : throw new ArgumentOutOfRangeException(paramName, value, "TriggerMode must be a defined enum value.");

    private static IReadOnlyList<string>? SnapshotOptional(IReadOnlyList<string>? source, string paramName)
        => source is null ? null : ContractGuard.Snapshot(source, paramName);

    private static bool NullableSeqEq(IReadOnlyList<string>? left, IReadOnlyList<string>? right)
        => left is null ? right is null : (right is not null && ContractGuard.SeqEq(left, right));
}

public sealed record TransportCommand(
    long CommandSequence,
    string Token,
    SessionBinding Binding,
    string Operation,
    string ParametersJson);

public sealed record TransportReceipt(
    long CommandSequence,
    string Token,
    bool Accepted,
    string? RejectionCode,
    long BootCounter);

public interface ITransport
{
    Task<TransportReceipt> SendCommandAsync(TransportCommand command, CancellationToken ct);
    Task<TelemetryFrame> ReadTelemetryAsync(CancellationToken ct);
}
