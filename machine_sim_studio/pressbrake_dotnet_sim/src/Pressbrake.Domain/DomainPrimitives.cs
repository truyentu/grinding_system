using System.Collections.ObjectModel;
using System.Security.Cryptography;
using System.Text;
using Pressbrake.Contracts.Dto;
using Pressbrake.Contracts.Protocol;

namespace Pressbrake.Domain;

public sealed class DomainException : Exception
{
    public string ErrorCode { get; }
    public DomainException(string errorCode, string message) : base(message)
        => ErrorCode = string.IsNullOrWhiteSpace(errorCode) ? throw new ArgumentException("Error code is required.", nameof(errorCode)) : errorCode;
}

internal static class DomainGuard
{
    public static string RequireText(string? v, string name, string code = "INVALID_DOMAIN_VALUE") => string.IsNullOrWhiteSpace(v) ? throw new DomainException(code, $"{name} is required.") : v;
    public static T RequireNotNull<T>(T? v, string name, string code = "INVALID_DOMAIN_VALUE") where T : class => v ?? throw new DomainException(code, $"{name} cannot be null.");
    public static long RequireMin(long v, long min, string name) => v < min ? throw new DomainException("INVALID_DOMAIN_VALUE", $"{name} must be >= {min}.") : v;
    public static int RequireMin(int v, int min, string name) => v < min ? throw new DomainException("INVALID_DOMAIN_VALUE", $"{name} must be >= {min}.") : v;
    public static double RequireFinite(double v, string name) => double.IsFinite(v) ? v : throw new DomainException("INVALID_DOMAIN_VALUE", $"{name} must be finite.");
    public static double? RequireFinite(double? v, string name) => !v.HasValue || double.IsFinite(v.Value) ? v : throw new DomainException("INVALID_DOMAIN_VALUE", $"{name} must be finite.");
    public static double RequirePositive(double v, string name) => RequireFinite(v, name) > 0.0 ? v : throw new DomainException("INVALID_DOMAIN_VALUE", $"{name} must be > 0.");
    public static double? RequirePositiveOrNull(double? v, string name) => v.HasValue ? RequirePositive(v.Value, name) : null;
    public static double RequireNonNegative(double v, string name) => RequireFinite(v, name) >= 0.0 ? v : throw new DomainException("INVALID_DOMAIN_VALUE", $"{name} must be >= 0.");
    public static double RequireOpenRange(double v, double min, double max, string name, string code) => RequireFinite(v, name) > min && v < max ? v : throw new DomainException(code, $"{name} out of range.");
    public static string RequireChoice(string? v, string a, string b, string code, string name) => string.Equals(v, a, StringComparison.Ordinal) || string.Equals(v, b, StringComparison.Ordinal) ? v! : throw new DomainException(code, $"Invalid {name}.");

    public static IReadOnlyList<T> Snapshot<T>(IReadOnlyList<T>? items, string name)
    {
        if (items is null) throw new DomainException("INVALID_DOMAIN_VALUE", $"{name} cannot be null.");
        if (items.Count == 0) return ReadOnlyCollection<T>.Empty;
        var copy = new T[items.Count];
        for (int i = 0; i < items.Count; i++) copy[i] = items[i] ?? throw new DomainException("INVALID_DOMAIN_VALUE", $"{name}[{i}] is null.");
        return Array.AsReadOnly(copy);
    }

    public static void AddSeq<T>(ref HashCode hash, IReadOnlyList<T> items) { hash.Add(items.Count); for (int i = 0; i < items.Count; i++) hash.Add(items[i]); }
}

public sealed record RequestKey(string Token, string OwnerScope, string RequestDigest)
{
    public string Token { get; init => field = DomainGuard.RequireText(value, nameof(Token), "INVALID_REQUEST_KEY"); } = DomainGuard.RequireText(Token, nameof(Token), "INVALID_REQUEST_KEY");
    public string OwnerScope { get; init => field = DomainGuard.RequireText(value, nameof(OwnerScope), "INVALID_REQUEST_KEY"); } = DomainGuard.RequireText(OwnerScope, nameof(OwnerScope), "INVALID_REQUEST_KEY");
    public string RequestDigest { get; init => field = DomainGuard.RequireText(value, nameof(RequestDigest), "INVALID_REQUEST_KEY"); } = DomainGuard.RequireText(RequestDigest, nameof(RequestDigest), "INVALID_REQUEST_KEY");

    public static RequestKey Create(string token, string ownerScope, string action, string? canonicalPayloadJson)
    {
        DomainGuard.RequireText(token, nameof(token), "INVALID_REQUEST_KEY");
        DomainGuard.RequireText(ownerScope, nameof(ownerScope), "INVALID_REQUEST_KEY");
        DomainGuard.RequireText(action, nameof(action), "INVALID_REQUEST_KEY");
        var bytes = Encoding.UTF8.GetBytes(string.Concat(action, "\n", canonicalPayloadJson ?? string.Empty));
        return new RequestKey(token, ownerScope, "sha256:" + Convert.ToHexStringLower(SHA256.HashData(bytes)));
    }
}

public enum ReceiptDecisionKind { ProceedNew = 0, IdempotentReplay = 1, TokenDigestMismatch = 2, RevisionConflict = 3 }
public sealed record ReceiptDecision(ReceiptDecisionKind Kind, string? ErrorCode, OperationReceipt? ReplayReceipt);

public static class ReceiptEvaluator
{
    public static ReceiptDecision Evaluate(RequestKey incoming, long currentRevision, long expectedRevision, OperationReceipt? existingForToken)
    {
        DomainGuard.RequireNotNull(incoming, nameof(incoming));
        DomainGuard.RequireMin(currentRevision, 0, nameof(currentRevision));
        DomainGuard.RequireMin(expectedRevision, 0, nameof(expectedRevision));
        if (existingForToken is not null)
        {
            if (!string.Equals(existingForToken.Token, incoming.Token, StringComparison.Ordinal)) throw new DomainException("RECEIPT_TOKEN_MISMATCH", "Receipt token mismatch.");
            return string.Equals(existingForToken.RequestDigest, incoming.RequestDigest, StringComparison.Ordinal)
                ? new ReceiptDecision(ReceiptDecisionKind.IdempotentReplay, null, existingForToken)
                : new ReceiptDecision(ReceiptDecisionKind.TokenDigestMismatch, IpcProtocolV1.TokenDigestMismatchCode, null);
        }
        return expectedRevision != currentRevision
            ? new ReceiptDecision(ReceiptDecisionKind.RevisionConflict, IpcProtocolV1.RevisionConflictCode, null)
            : new ReceiptDecision(ReceiptDecisionKind.ProceedNew, null, null);
    }
}

public sealed record ReturnTicket(
    string CallerRoute, string PartId, string? BendId, MachineProfileKind ProfileKind,
    long WorkRevision, int ScrollIndex, string? FocusedField = null, string? RawBuffer = null)
{
    public string CallerRoute { get; init => field = DomainGuard.RequireText(value, nameof(CallerRoute)); } = DomainGuard.RequireText(CallerRoute, nameof(CallerRoute));
    public string PartId { get; init => field = DomainGuard.RequireText(value, nameof(PartId)); } = DomainGuard.RequireText(PartId, nameof(PartId));
    public MachineProfileKind ProfileKind { get; init => field = MachineProfileState.RequireValidKind(value); } = MachineProfileState.RequireValidKind(ProfileKind);
    public long WorkRevision { get; init => field = DomainGuard.RequireMin(value, 0, nameof(WorkRevision)); } = DomainGuard.RequireMin(WorkRevision, 0, nameof(WorkRevision));
    public int ScrollIndex { get; init => field = DomainGuard.RequireMin(value, 0, nameof(ScrollIndex)); } = DomainGuard.RequireMin(ScrollIndex, 0, nameof(ScrollIndex));

    public string? ResolveSurvivingBendId(IReadOnlyList<string> survivingBendIds, IReadOnlyList<string> priorOrderedBendIds)
        => ResolveNearestSurvivor(BendId, survivingBendIds, priorOrderedBendIds);

    internal static string? ResolveNearestSurvivor(string? targetBendId, IReadOnlyList<string> survivingBendIds, IReadOnlyList<string> priorOrderedBendIds)
    {
        DomainGuard.RequireNotNull(survivingBendIds, nameof(survivingBendIds));
        DomainGuard.RequireNotNull(priorOrderedBendIds, nameof(priorOrderedBendIds));
        if (survivingBendIds.Count == 0) return null;
        var surviving = new HashSet<string>(survivingBendIds, StringComparer.Ordinal);
        if (!string.IsNullOrWhiteSpace(targetBendId))
        {
            if (surviving.Contains(targetBendId)) return targetBendId;
            int idx = -1;
            for (int i = 0; i < priorOrderedBendIds.Count; i++) if (string.Equals(priorOrderedBendIds[i], targetBendId, StringComparison.Ordinal)) { idx = i; break; }
            for (int off = 1; idx >= 0 && (idx + off < priorOrderedBendIds.Count || idx - off >= 0); off++)
            {
                if (idx + off < priorOrderedBendIds.Count && surviving.Contains(priorOrderedBendIds[idx + off])) return priorOrderedBendIds[idx + off];
                if (idx - off >= 0 && surviving.Contains(priorOrderedBendIds[idx - off])) return priorOrderedBendIds[idx - off];
            }
        }
        return survivingBendIds[0];
    }
}

public sealed record AxisDatum(double Y0Mm, double D0Mm, int Sign)
{
    public double Y0Mm { get; init => field = DomainGuard.RequireFinite(value, nameof(Y0Mm)); } = DomainGuard.RequireFinite(Y0Mm, nameof(Y0Mm));
    public double D0Mm { get; init => field = DomainGuard.RequireFinite(value, nameof(D0Mm)); } = DomainGuard.RequireFinite(D0Mm, nameof(D0Mm));
    public int Sign { get; init => field = RequireSign(value); } = RequireSign(Sign);
    private static int RequireSign(int sign) => sign is -1 or 1 ? sign : throw new DomainException("INVALID_DATUM_SIGN", "Datum sign must be -1 or +1.");
}

public sealed record MachineProfileState(
    string MachineId, MachineProfileKind Kind, long ProfileRevision, double MaxForceTon, double BedLengthMm,
    IReadOnlyList<string> ActiveAxes, AxisDatum? LeftDatum = null, AxisDatum? RightDatum = null)
{
    private static readonly string[] SingleYAxes = ["Y1", "X", "R", "Z1", "Z2"];
    private static readonly string[] DualY1Y2Axes = ["Y1", "Y2", "X", "R", "Z1", "Z2"];

    public string MachineId { get; init => field = DomainGuard.RequireText(value, nameof(MachineId)); } = DomainGuard.RequireText(MachineId, nameof(MachineId));
    public MachineProfileKind Kind
    {
        get;
        init
        {
            field = RequireValidKind(value);
            if (field == MachineProfileKind.SingleY && RightDatum is not null) throw new DomainException("SINGLE_Y_RIGHT_DATUM_FORBIDDEN", "SingleY cannot have RightDatum.");
            if (field == MachineProfileKind.SingleY && ActiveAxes is not null && ActiveAxes.Contains("Y2", StringComparer.Ordinal)) throw new DomainException("SINGLE_Y_AXIS_FORBIDDEN", "SingleY cannot include Y2.");
        }
    } = RequireValidKind(Kind);
    public long ProfileRevision { get; init => field = DomainGuard.RequireMin(value, 1, nameof(ProfileRevision)); } = DomainGuard.RequireMin(ProfileRevision, 1, nameof(ProfileRevision));
    public double MaxForceTon { get; init => field = DomainGuard.RequirePositive(value, nameof(MaxForceTon)); } = DomainGuard.RequirePositive(MaxForceTon, nameof(MaxForceTon));
    public double BedLengthMm { get; init => field = DomainGuard.RequirePositive(value, nameof(BedLengthMm)); } = DomainGuard.RequirePositive(BedLengthMm, nameof(BedLengthMm));
    public IReadOnlyList<string> ActiveAxes { get; init => field = RequireAxes(value, Kind); } = RequireAxes(ActiveAxes, Kind);
    public AxisDatum? RightDatum { get; init => field = ValidateRight(value, Kind); } = ValidateRight(RightDatum, Kind);

    internal static MachineProfileKind RequireValidKind(MachineProfileKind kind) => kind is MachineProfileKind.SingleY or MachineProfileKind.DualY1Y2 ? kind : throw new DomainException("INVALID_MACHINE_PROFILE", $"Invalid profile: {kind}.");
    private static AxisDatum? ValidateRight(AxisDatum? right, MachineProfileKind kind) => kind == MachineProfileKind.SingleY && right is not null ? throw new DomainException("SINGLE_Y_RIGHT_DATUM_FORBIDDEN", "SingleY cannot have RightDatum.") : right;
    private static IReadOnlyList<string> RequireAxes(IReadOnlyList<string> axes, MachineProfileKind kind)
    {
        var snap = DomainGuard.Snapshot(axes, nameof(ActiveAxes));
        if (snap.Count == 0) throw new DomainException("INVALID_DOMAIN_VALUE", "ActiveAxes cannot be empty.");
        var seen = new HashSet<string>(StringComparer.Ordinal);
        for (int i = 0; i < snap.Count; i++)
        {
            DomainGuard.RequireText(snap[i], $"{nameof(ActiveAxes)}[{i}]");
            if (!seen.Add(snap[i])) throw new DomainException("DUPLICATE_AXIS", $"Duplicate axis '{snap[i]}'.");
            if (kind == MachineProfileKind.SingleY && string.Equals(snap[i], "Y2", StringComparison.Ordinal)) throw new DomainException("SINGLE_Y_AXIS_FORBIDDEN", "SingleY cannot include Y2.");
        }
        return snap;
    }

    public static MachineProfileState CreateDefaultSingleY(string machineId, double bedLengthMm = 1000.0) => new(machineId, MachineProfileKind.SingleY, 1, 6.0, bedLengthMm, SingleYAxes);
    public static MachineProfileState CreateDefaultDualY1Y2(string machineId, double bedLengthMm = 1250.0) => new(machineId, MachineProfileKind.DualY1Y2, 1, 12.0, bedLengthMm, DualY1Y2Axes);

    public (MachineProfileState Profile, bool InvalidatedReady) SwitchProfile(MachineProfileKind nextKind, bool machineStopped, bool hasOpenOperations)
    {
        if (!machineStopped) throw new DomainException(IpcProtocolV1.MachineNotStoppedCode, "Machine must be STOPPED.");
        if (hasOpenOperations) throw new DomainException("DOMAIN_OPEN_OPERATION_ACTIVE", "Open operations are active.");
        RequireValidKind(nextKind);
        if (nextKind == Kind) return (this, false);
        bool s = nextKind == MachineProfileKind.SingleY;
        return (new MachineProfileState(MachineId, nextKind, ProfileRevision + 1, s ? 6.0 : 12.0, BedLengthMm, s ? SingleYAxes : DualY1Y2Axes, LeftDatum, s ? null : RightDatum), true);
    }

    public MachineProfileDto ToDto() => new(MachineId, Kind, ProfileRevision, MaxForceTon, BedLengthMm, ActiveAxes, LeftDatum?.Y0Mm, LeftDatum?.D0Mm, LeftDatum?.Sign, RightDatum?.Y0Mm, RightDatum?.D0Mm, RightDatum?.Sign);

    public bool Equals(MachineProfileState? o) => o is not null && string.Equals(MachineId, o.MachineId, StringComparison.Ordinal) && Kind == o.Kind && ProfileRevision == o.ProfileRevision
        && MaxForceTon == o.MaxForceTon && BedLengthMm == o.BedLengthMm && ActiveAxes.SequenceEqual(o.ActiveAxes) && LeftDatum == o.LeftDatum && RightDatum == o.RightDatum;

    public override int GetHashCode()
    {
        var h = new HashCode();
        h.Add(MachineId, StringComparer.Ordinal); h.Add(Kind); h.Add(ProfileRevision); h.Add(MaxForceTon); h.Add(BedLengthMm);
        DomainGuard.AddSeq(ref h, ActiveAxes); h.Add(LeftDatum); h.Add(RightDatum);
        return h.ToHashCode();
    }
}
