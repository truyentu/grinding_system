using System.Text.Json.Serialization;
using Pressbrake.Contracts.Protocol;
using Pressbrake.Contracts.Transport;

namespace Pressbrake.Contracts.Dto;

[JsonConverter(typeof(StrictStringEnumConverter<TriggerModeKind>))]
public enum TriggerModeKind
{
    OperatorPedal = 0,
    RobotAutoCell = 1
}

public sealed record AutomationHandshakeDto(
    bool ReadyToLoad,
    bool PartSeatedOnFingers,
    bool AtPinchPointClamped,
    bool AtBdcWaitRobotGrip,
    bool RobotPermitMotion);

public sealed record Smc606StepRecipeDto(
    long RecipeSeqId,
    uint ExpectedCrc32,
    TriggerModeKind TriggerMode,
    int MuteYUm,
    int PinchPointYUm,
    bool PinchPauseEnable,
    int BackgaugeRetractXUm,
    int PressSpeedUmS,
    int DwellMs,
    int DecompDistUm,
    int DecompSpeedUmS,
    int ReturnYUm,
    int TorqueLimitPermille,
    int SheetThicknessUm,
    int DieVOpeningUm,
    IReadOnlyList<int> SlotTargetPosUm)
{
    public const int MinTorqueLimitPermille = 1;
    public const int MaxTorqueLimitPermille = 3500;

    public long RecipeSeqId { get; init => field = RequireMin(value, 1L, nameof(RecipeSeqId)); }
        = RequireMin(RecipeSeqId, 1L, nameof(RecipeSeqId));

    public TriggerModeKind TriggerMode { get; init => field = RequireDefined(value, nameof(TriggerMode)); }
        = RequireDefined(TriggerMode, nameof(TriggerMode));

    public int BackgaugeRetractXUm { get; init => field = RequireMin(value, 0, nameof(BackgaugeRetractXUm)); }
        = RequireMin(BackgaugeRetractXUm, 0, nameof(BackgaugeRetractXUm));

    public int PressSpeedUmS { get; init => field = RequireMin(value, 1, nameof(PressSpeedUmS)); }
        = RequireMin(PressSpeedUmS, 1, nameof(PressSpeedUmS));

    public int DwellMs { get; init => field = RequireMin(value, 0, nameof(DwellMs)); }
        = RequireMin(DwellMs, 0, nameof(DwellMs));

    public int DecompDistUm { get; init => field = RequireMin(value, 0, nameof(DecompDistUm)); }
        = RequireMin(DecompDistUm, 0, nameof(DecompDistUm));

    public int DecompSpeedUmS { get; init => field = RequireMin(value, 1, nameof(DecompSpeedUmS)); }
        = RequireMin(DecompSpeedUmS, 1, nameof(DecompSpeedUmS));

    public int TorqueLimitPermille { get; init => field = RequireTorque(value, nameof(TorqueLimitPermille)); }
        = RequireTorque(TorqueLimitPermille, nameof(TorqueLimitPermille));

    public int SheetThicknessUm { get; init => field = RequireMin(value, 0, nameof(SheetThicknessUm)); }
        = RequireMin(SheetThicknessUm, 0, nameof(SheetThicknessUm));

    public int DieVOpeningUm { get; init => field = RequireMin(value, 1, nameof(DieVOpeningUm)); }
        = RequireMin(DieVOpeningUm, 1, nameof(DieVOpeningUm));

    public IReadOnlyList<int> SlotTargetPosUm { get; init => field = SnapshotSlots(value, nameof(SlotTargetPosUm)); }
        = SnapshotSlots(SlotTargetPosUm, nameof(SlotTargetPosUm));

    public bool Equals(Smc606StepRecipeDto? other)
        => other is not null
        && RecipeSeqId == other.RecipeSeqId
        && ExpectedCrc32 == other.ExpectedCrc32
        && TriggerMode == other.TriggerMode
        && MuteYUm == other.MuteYUm
        && PinchPointYUm == other.PinchPointYUm
        && PinchPauseEnable == other.PinchPauseEnable
        && BackgaugeRetractXUm == other.BackgaugeRetractXUm
        && PressSpeedUmS == other.PressSpeedUmS
        && DwellMs == other.DwellMs
        && DecompDistUm == other.DecompDistUm
        && DecompSpeedUmS == other.DecompSpeedUmS
        && ReturnYUm == other.ReturnYUm
        && TorqueLimitPermille == other.TorqueLimitPermille
        && SheetThicknessUm == other.SheetThicknessUm
        && DieVOpeningUm == other.DieVOpeningUm
        && ContractGuard.SeqEq(SlotTargetPosUm, other.SlotTargetPosUm);

    public override int GetHashCode()
    {
        var hash = new HashCode();
        hash.Add(RecipeSeqId);
        hash.Add(ExpectedCrc32);
        hash.Add(TriggerMode);
        hash.Add(MuteYUm);
        hash.Add(PinchPointYUm);
        hash.Add(PinchPauseEnable);
        hash.Add(BackgaugeRetractXUm);
        hash.Add(PressSpeedUmS);
        hash.Add(DwellMs);
        hash.Add(DecompDistUm);
        hash.Add(DecompSpeedUmS);
        hash.Add(ReturnYUm);
        hash.Add(TorqueLimitPermille);
        hash.Add(SheetThicknessUm);
        hash.Add(DieVOpeningUm);
        ContractGuard.AddSeq(ref hash, SlotTargetPosUm);
        return hash.ToHashCode();
    }

    private static long RequireMin(long value, long min, string paramName)
        => value >= min ? value : throw new ArgumentOutOfRangeException(paramName, value, $"Value must be >= {min}.");

    private static int RequireMin(int value, int min, string paramName)
        => value >= min ? value : throw new ArgumentOutOfRangeException(paramName, value, $"Value must be >= {min}.");

    private static int RequireTorque(int value, string paramName)
        => value is >= MinTorqueLimitPermille and <= MaxTorqueLimitPermille
            ? value
            : throw new ArgumentOutOfRangeException(
                paramName, value, $"TorqueLimitPermille must be within [{MinTorqueLimitPermille}, {MaxTorqueLimitPermille}].");

    private static TriggerModeKind RequireDefined(TriggerModeKind value, string paramName)
        => Enum.IsDefined(value)
            ? value
            : throw new ArgumentOutOfRangeException(paramName, value, "TriggerMode must be a defined enum value.");

    private static IReadOnlyList<int> SnapshotSlots(IReadOnlyList<int> source, string paramName)
    {
        var snap = ContractGuard.Snapshot(source, paramName);
        if (snap.Count != Smc606RegisterMap.SlotCount)
        {
            throw new ArgumentOutOfRangeException(
                paramName, snap.Count, $"SlotTargetPosUm must contain exactly {Smc606RegisterMap.SlotCount} elements.");
        }
        return snap;
    }
}
