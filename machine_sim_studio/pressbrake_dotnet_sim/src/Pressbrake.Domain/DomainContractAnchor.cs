using Pressbrake.Contracts.Dto;
using Pressbrake.Contracts.Protocol;

namespace Pressbrake.Domain;

public static class DomainContractAnchor
{
    public static ProtocolVersion SupportedProtocol => ProtocolVersion.Current;

    public static string RequiredForceBadge => ForceAdvisoryDto.RequiredBadge;

    public static string RequiredCollisionBadge => RenderSceneDto.RequiredCollisionBadge;

    public static ProtocolCompatibilityResult CheckClientProtocol(ProtocolVersion? clientVersion)
        => ProtocolVersion.CheckCompatibility(SupportedProtocol, clientVersion);
}
