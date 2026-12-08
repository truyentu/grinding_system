using System.Text.Json.Serialization;
using Pressbrake.Contracts.Protocol;

namespace Pressbrake.Contracts.Transport;

[JsonConverter(typeof(StrictStringEnumConverter<PedalState>))]
public enum PedalState
{
    Unknown = 0,
    Released = 1,
    ReadyMid = 2,
    DownBend = 3,
    EmergencyStop = 4
}

public static class Smc606ContractConstants
{
    public const int ModbusStationId = 8;
    public const int EncoderChannelCount = 6;
    public const int DefaultWatchdogTimeoutMs = 500;
    public const double DefaultMaxY1Y2SkewMm = 0.5;
}

public sealed record Smc606StateSnapshotDto(
    long BootCounter,
    long LastCmdSeq,
    long LastAckSeq,
    bool HeartbeatHealthy,
    bool SafetyStoLatched,
    PedalState Pedal,
    double Y1Y2SkewMm,
    IReadOnlyList<string> ActiveFaultCodes)
{
    public double Y1Y2SkewMm { get; init => field = ContractGuard.RequireFinite(value, nameof(Y1Y2SkewMm)); } = ContractGuard.RequireFinite(Y1Y2SkewMm, nameof(Y1Y2SkewMm));
    public IReadOnlyList<string> ActiveFaultCodes { get; init => field = ContractGuard.Snapshot(value, nameof(ActiveFaultCodes)); } = ContractGuard.Snapshot(ActiveFaultCodes, nameof(ActiveFaultCodes));

    public bool Equals(Smc606StateSnapshotDto? other)
        => other is not null
        && BootCounter == other.BootCounter && LastCmdSeq == other.LastCmdSeq && LastAckSeq == other.LastAckSeq
        && HeartbeatHealthy == other.HeartbeatHealthy && SafetyStoLatched == other.SafetyStoLatched
        && Pedal == other.Pedal && Y1Y2SkewMm == other.Y1Y2SkewMm
        && ContractGuard.SeqEq(ActiveFaultCodes, other.ActiveFaultCodes);

    public override int GetHashCode()
    {
        var hash = new HashCode();
        hash.Add(BootCounter); hash.Add(LastCmdSeq); hash.Add(LastAckSeq);
        hash.Add(HeartbeatHealthy); hash.Add(SafetyStoLatched); hash.Add(Pedal); hash.Add(Y1Y2SkewMm);
        ContractGuard.AddSeq(ref hash, ActiveFaultCodes);
        return hash.ToHashCode();
    }
}
