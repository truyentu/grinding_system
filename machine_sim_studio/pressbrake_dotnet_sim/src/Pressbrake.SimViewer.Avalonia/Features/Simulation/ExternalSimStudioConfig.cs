using System.Net;

namespace Pressbrake.Hmi.Avalonia.Features.Simulation;

/// <summary>
/// Loopback-guarded configuration for native embedded 3D Pressbrake sidecar streaming
/// and companion mode from Pressbrake.Hmi.Avalonia.
/// </summary>
public sealed record ExternalSimStudioConfig
{
    public const string DefaultMachineVariantId = "electric_servo_pressbrake_7axis";
    public const string DefaultCameraPreset = "ISO_FRONT_RIGHT";
    public const string DefaultFrameMode = "XRAY_GHOST";
    public const string DefaultHudMode = "minimal";
    public const string EnvUrlKey = "PRESSBRAKE_SIM_STUDIO_URL";
    public const string EnvVariantKey = "PRESSBRAKE_SIM_VARIANT";
    public const string EnvSidecarCmdKey = "PRESSBRAKE_SIM_SIDECAR_CMD";

    private static ExternalSimStudioConfig _current = new(false, null, DefaultMachineVariantId);

    private ExternalSimStudioConfig(
        bool enabled,
        Uri? baseUri,
        string machineVariantId,
        string cameraPreset = DefaultCameraPreset,
        string frameMode = DefaultFrameMode,
        string hudMode = DefaultHudMode,
        bool hardwareAuthorized = false,
        string? sidecarCommand = null)
    {
        Enabled = enabled;
        BaseUri = baseUri;
        MachineVariantId = machineVariantId;
        CameraPreset = cameraPreset;
        FrameMode = frameMode;
        HudMode = hudMode;
        HardwareAuthorized = hardwareAuthorized;
        SidecarCommand = sidecarCommand;
    }

    public bool Enabled { get; }
    public Uri? BaseUri { get; }
    public string MachineVariantId { get; }
    public string CameraPreset { get; }
    public string FrameMode { get; }
    public string HudMode { get; }
    public bool HardwareAuthorized { get; }
    public string? SidecarCommand { get; }

    public static ExternalSimStudioConfig Disabled { get; } = new(false, null, DefaultMachineVariantId);

    public static ExternalSimStudioConfig Current
    {
        get => Volatile.Read(ref _current);
        set => Volatile.Write(ref _current, value ?? Disabled);
    }

    public static ExternalSimStudioConfig CreateLoopback(
        Uri baseUri,
        string? machineVariantId = null,
        string cameraPreset = DefaultCameraPreset,
        string frameMode = DefaultFrameMode,
        string hudMode = DefaultHudMode,
        bool hardwareAuthorized = false,
        string? sidecarCommand = null)
    {
        ArgumentNullException.ThrowIfNull(baseUri);
        if (!baseUri.IsAbsoluteUri || (baseUri.Scheme != Uri.UriSchemeHttp && baseUri.Scheme != Uri.UriSchemeHttps))
            throw new ArgumentException("BaseUri must be an absolute http/https URI.", nameof(baseUri));
        if (!hardwareAuthorized && !IsLoopbackHost(baseUri.Host))
            throw new InvalidOperationException(
                $"HARDWARE_TRANSPORT_FORBIDDEN: Non-loopback Sim Studio URI '{baseUri}' rejected.");

        string safeId = SanitizeMachineId(machineVariantId);
        return new ExternalSimStudioConfig(
            true, baseUri, safeId, cameraPreset, frameMode, hudMode, hardwareAuthorized, NonEmpty(sidecarCommand));
    }

    public static bool TryFromArgsAndEnvironment(
        IReadOnlyList<string>? args,
        Func<string, string?>? getEnv,
        out ExternalSimStudioConfig config,
        out string? errorCode)
    {
        config = Disabled;
        errorCode = null;
        Func<string, string?> env = getEnv ?? Environment.GetEnvironmentVariable;
        string? rawUrl = ReadArg(args, "--sim-studio-url=") ?? NonEmpty(env(EnvUrlKey));
        if (string.IsNullOrWhiteSpace(rawUrl)) return true;

        if (!Uri.TryCreate(rawUrl.Trim(), UriKind.Absolute, out Uri? uri)
            || (uri.Scheme != Uri.UriSchemeHttp && uri.Scheme != Uri.UriSchemeHttps))
        {
            errorCode = "INVALID_SIM_STUDIO_URL";
            return false;
        }
        if (!IsLoopbackHost(uri.Host))
        {
            errorCode = "HARDWARE_TRANSPORT_FORBIDDEN";
            return false;
        }

        string? rawVariant = ReadArg(args, "--sim-variant=") ?? NonEmpty(env(EnvVariantKey));
        string? sidecarCmd = ReadArg(args, "--sim-sidecar-cmd=") ?? NonEmpty(env(EnvSidecarCmdKey));
        try
        {
            config = CreateLoopback(uri, rawVariant, sidecarCommand: sidecarCmd);
            return true;
        }
        catch (ArgumentException)
        {
            errorCode = "INVALID_SIM_MACHINE_ID";
            return false;
        }
    }

    public Uri BuildEmbedUri()
    {
        EnsureLoopbackEnabled();
        var ub = new UriBuilder(BaseUri!)
        {
            Path = "/",
            Query = $"embed=true&machine={Uri.EscapeDataString(MachineVariantId)}" +
                    $"&camera={Uri.EscapeDataString(CameraPreset)}" +
                    $"&frameMode={Uri.EscapeDataString(FrameMode)}" +
                    $"&hud={Uri.EscapeDataString(HudMode)}",
        };
        return ub.Uri;
    }

    public Uri BuildHealthUri() => BuildApiUri("/api/pressbrake/health");
    public Uri BuildMachinesFallbackUri() => BuildApiUri("/api/machines");

    public Uri BuildSceneBundleUri(string? variantId = null)
    {
        string safe = SanitizeMachineId(variantId ?? MachineVariantId);
        return BuildApiUri($"/api/pressbrake/machines/{Uri.EscapeDataString(safe)}/scene-bundle");
    }

    public Uri BuildSimWebSocketUri()
    {
        EnsureLoopbackEnabled();
        var ub = new UriBuilder(BaseUri!)
        {
            Scheme = BaseUri!.Scheme.Equals("https", StringComparison.OrdinalIgnoreCase) ? "wss" : "ws",
            Path = "/ws/sim",
            Query = string.Empty,
        };
        return ub.Uri;
    }

    public Uri BuildApiUri(string relativePath)
    {
        EnsureLoopbackEnabled();
        if (string.IsNullOrWhiteSpace(relativePath) || !relativePath.StartsWith("/", StringComparison.Ordinal))
            throw new ArgumentException("API path must start with '/'.", nameof(relativePath));
        return new Uri(BaseUri!, relativePath);
    }

    private void EnsureLoopbackEnabled()
    {
        if (!Enabled || BaseUri is null)
            throw new InvalidOperationException("ExternalSimStudioConfig is disabled.");
        if (!HardwareAuthorized && !IsLoopbackHost(BaseUri.Host))
            throw new InvalidOperationException("HARDWARE_TRANSPORT_FORBIDDEN");
    }

    public static bool IsLoopbackHost(string? host)
    {
        if (string.IsNullOrWhiteSpace(host)) return false;
        string clean = host.Trim().Trim('[', ']');
        if (string.Equals(clean, "localhost", StringComparison.OrdinalIgnoreCase)) return true;
        if (!IPAddress.TryParse(clean, out IPAddress? ip)) return false;
        IPAddress norm = ip.IsIPv4MappedToIPv6 ? ip.MapToIPv4() : ip;
        return IPAddress.IsLoopback(norm);
    }

    public static string SanitizeMachineId(string? raw)
    {
        if (string.IsNullOrWhiteSpace(raw)) return DefaultMachineVariantId;
        string trimmed = raw.Trim();
        if (trimmed.Length > 128 || trimmed.Contains("..", StringComparison.Ordinal))
            throw new ArgumentException($"Invalid machine id '{raw}'.", nameof(raw));
        foreach (char c in trimmed)
        {
            if (!(char.IsAsciiLetterOrDigit(c) || c is '_' or '-' or '.'))
                throw new ArgumentException($"Invalid machine id '{raw}'.", nameof(raw));
        }
        return trimmed;
    }

    private static string? ReadArg(IReadOnlyList<string>? args, string prefix)
    {
        if (args is null) return null;
        for (int i = 0; i < args.Count; i++)
        {
            string a = args[i] ?? string.Empty;
            if (a.StartsWith(prefix, StringComparison.OrdinalIgnoreCase))
                return NonEmpty(a[prefix.Length..]);
        }
        return null;
    }

    private static string? NonEmpty(string? value) => string.IsNullOrWhiteSpace(value) ? null : value.Trim();
}
