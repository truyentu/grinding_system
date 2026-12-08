namespace Pressbrake.Contracts.Protocol;

public sealed record ProtocolVersion(int Major, int Minor)
{
    public const string MismatchRejectionCode = "PROTOCOL_VERSION_MISMATCH";

    public static readonly ProtocolVersion Current = new(1, 1);

    public static ProtocolCompatibilityResult CheckCompatibility(
        ProtocolVersion? serverVersion,
        ProtocolVersion? clientVersion)
    {
        if (serverVersion is null
            || clientVersion is null
            || serverVersion.Major <= 0
            || serverVersion.Minor < 0
            || clientVersion.Major <= 0
            || clientVersion.Minor < 0
            || clientVersion.Major != serverVersion.Major
            || clientVersion.Minor > serverVersion.Minor)
        {
            return new ProtocolCompatibilityResult(false, MismatchRejectionCode);
        }

        return new ProtocolCompatibilityResult(true, null);
    }
}

public sealed record ProtocolCompatibilityResult(bool IsCompatible, string? RejectionCode);
