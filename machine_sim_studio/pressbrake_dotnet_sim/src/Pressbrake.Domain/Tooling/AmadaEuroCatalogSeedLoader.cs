using System.Reflection;
using System.Text.Json;
using Pressbrake.Contracts.Dto;

namespace Pressbrake.Domain.Tooling;

/// <summary>
/// Loads the canonical 28-tool Amada-Promecam / Wila catalog seed (<c>15</c> punches, <c>13</c> dies,
/// <c>3</c> intermediate clamp holders, <c>4</c> die risers) from embedded <c>amada_euro_catalog_seed.json</c>
/// (<c>kb/08</c>, <c>T08-5</c>). Zero external file-path dependency.
/// </summary>
public static class AmadaEuroCatalogSeedLoader
{
    public const string ResourceName = "Pressbrake.Tooling.amada_euro_catalog_seed.json";

    public static readonly IReadOnlyDictionary<int, int> EuStandardStock = new Dictionary<int, int>
    {
        [415] = 2, [200] = 2, [100] = 2, [50] = 2, [40] = 2, [20] = 2, [15] = 2, [10] = 2,
    };

    private static readonly Dictionary<string, string> LegacyAliases = new(StringComparer.OrdinalIgnoreCase)
    {
        ["WILA-BIU014"] = "AMADA-AFH-HORN86-H120",
        ["BIU-014"] = "AMADA-AFH-HORN86-H120",
        ["WILA-BIU013"] = "WILA-BIU013-GOOSE86-H170",
        ["BIU-013"] = "WILA-BIU013-GOOSE86-H170",
        ["WILA-BIU011"] = "WILA-BIU011-STR86-H170",
        ["BIU-011"] = "WILA-BIU011-STR86-H170",
        ["WILA-BIU031"] = "WILA-BIU031-ACUTE28-H170",
        ["BIU-031"] = "WILA-BIU031-ACUTE28-H170",
        ["WILA-OZU013"] = "AMADA-DIE-V16-85-H60",
        ["OZU-013"] = "AMADA-DIE-V16-85-H60",
        ["OZU-024"] = "AMADA-DIE-V24-85-H60",
        ["PUNCH-STD-86"] = "AMADA-AFH-STR86-H120",
        ["PUNCH-GOOSE-86"] = "AMADA-AFH-GOOSE86-H120",
        ["PUNCH-GOOSE-DEEP-86"] = "AMADA-AFH-DEEPGOOSE-H120",
        ["PUNCH-ACUTE-30"] = "AMADA-AFH-ACUTE30-H120",
        ["PUNCH-ACUTE-24"] = "AMADA-AFH-HEM26-H120",
        ["PUNCH-HORN-86"] = "AMADA-AFH-HORN86-H120",
        ["PUNCH-WILA-STD-H170"] = "WILA-BIU011-STR86-H170",
        ["PUNCH-GOOSE-H170"] = "WILA-BIU013-GOOSE86-H170",
        ["PUNCH-GOOSE-DEEP-H170"] = "AMADA-AFH-GOOSE86-H160",
        ["PUNCH-ACUTE-28-H170"] = "WILA-BIU031-ACUTE28-H170",
        ["DIE-V12-85"] = "AMADA-DIE-V12-85-H60",
        ["DIE-V16-85"] = "AMADA-DIE-V16-85-H60",
        ["DIE-V16-NARROW"] = "AMADA-DIE-V16-NARROW-H60",
        ["DIE-V16-30"] = "AMADA-DIE-V16-30-H60",
        ["DIE-V16-24"] = "AMADA-SPRING-HEM-H60",
        ["DIE-V24-88"] = "AMADA-DIE-V24-85-H60",
        ["DIE-V32-86"] = "AMADA-DIE-V32-85-H60",
    };

    private static readonly Lazy<ToolCatalogBundleDto> CachedDefaultSeed = new(() => ParseSeed(ReadEmbeddedSeedJson()));

    public static string? ResolveLegacyAlias(string? toolId)
        => !string.IsNullOrWhiteSpace(toolId) && LegacyAliases.TryGetValue(toolId.Trim(), out string? target) ? target : null;

    public static ToolCatalogBundleDto LoadSeed(string? overrideJson = null)
        => overrideJson is null ? CachedDefaultSeed.Value : ParseSeed(overrideJson);

    private static ToolCatalogBundleDto ParseSeed(string json)
    {
        using var doc = JsonDocument.Parse(json);
        var root = doc.RootElement;

        var holders = new List<ToolHolderSpecDto>();
        if (root.TryGetProperty("holders", out var hArr))
        {
            foreach (var h in hArr.EnumerateArray())
            {
                holders.Add(new ToolHolderSpecDto(
                    Str(h, "holderId"), Str(h, "name"), Str(h, "clampingStandard", "AMADA_PROMECAM"),
                    Dbl(h, "heightMm", 100.0), Dbl(h, "frontProtrusionXMm", 26.0),
                    Dbl(h, "rearProtrusionXMm", 20.0), Dbl(h, "tangSlotWidthMm", 13.0),
                    Dbl(h, "maxLoadKnPerM", 1000.0)));
            }
        }

        var risers = new List<DieRiserSpecDto>();
        if (root.TryGetProperty("dieRisers", out var rArr))
        {
            foreach (var r in rArr.EnumerateArray())
            {
                risers.Add(new DieRiserSpecDto(
                    Str(r, "riserId"), Str(r, "name"), Dbl(r, "heightMm", 20.0),
                    Dbl(r, "halfWidthMm", 30.0), Dbl(r, "maxLoadKnPerM", 1100.0)));
            }
        }

        var tools = new List<ToolCatalogEntryDto>();
        if (root.TryGetProperty("tools", out var tArr))
        {
            foreach (var t in tArr.EnumerateArray())
            {
                double workH = Dbl(t, "workingHeightMm", 120.0);
                double measH = Dbl(t, "measuredHeightMm", workH);
                var cFeats = new List<PunchCFeatureDto>();
                if (t.TryGetProperty("cFeatures", out var cfArr))
                {
                    foreach (var cf in cfArr.EnumerateArray())
                    {
                        cFeats.Add(new PunchCFeatureDto(
                            cf.GetProperty("cSide").GetInt32(),
                            Dbl(cf, "cDepthMm"), Dbl(cf, "cLowMm"), Dbl(cf, "cHighMm")));
                    }
                }

                var contour = new List<Point2DDto>();
                if (t.TryGetProperty("contour2DMm", out var cArr))
                {
                    foreach (var pt in cArr.EnumerateArray())
                        contour.Add(new Point2DDto(pt[0].GetDouble(), pt[1].GetDouble()));
                }

                var ext = new ToolCatalogExtendedMetadataDto(
                    Str(t, "clampingStandard", "AMADA_PROMECAM"),
                    Dbl(t, "tipOffsetXMm", 0.0),
                    workH,
                    measH,
                    Str(t, "toolCategory", "AIR_BEND"),
                    Dbl(t, "tonnageMultiplier", 1.0),
                    OptDbl(t, "minOutsideFlangeMm"),
                    OptDbl(t, "multiVBlockWidthMm"),
                    Dbl(t, "multiVGrooveOffsetXMm", 0.0),
                    OptDbl(t, "springHemStrokeMm"),
                    OptDbl(t, "hornEarHeightMm"),
                    OptDbl(t, "hornReliefWidthMm"));

                tools.Add(new ToolCatalogEntryDto(
                    Str(t, "toolId"), Str(t, "name"), Str(t, "vendor", "AMADA_EURO_COMPAT"),
                    Str(t, "kind", "PUNCH"), Str(t, "shape", "STRAIGHT"),
                    Dbl(t, "tipAngleDeg", 86.0), Dbl(t, "tipRadiusMm", 1.0),
                    OptDbl(t, "dieOpeningVMm"), workH, Dbl(t, "bodyHalfWidthMm", 14.0),
                    Dbl(t, "maxLoadKnPerM", 800.0),
                    t.TryGetProperty("hasHornEndSegments", out var hornEl) && hornEl.GetBoolean(),
                    Dbl(t, "hornLengthMm", 0.0), Dbl(t, "shopPreferenceScore", 0.8),
                    cFeats, EuStandardStock, contour, ext));
            }
        }

        return new ToolCatalogBundleDto(tools, holders, risers);
    }

    public static string ReadEmbeddedSeedJson()
    {
        var asm = typeof(AmadaEuroCatalogSeedLoader).Assembly;
        using Stream? s = asm.GetManifestResourceStream(ResourceName);
        if (s is null)
            throw new InvalidOperationException($"Missing embedded tooling catalog seed resource '{ResourceName}'.");
        using var sr = new StreamReader(s);
        return sr.ReadToEnd();
    }

    private static string Str(JsonElement el, string prop, string fallback = "")
        => el.TryGetProperty(prop, out var v) && v.ValueKind == JsonValueKind.String ? (v.GetString() ?? fallback) : fallback;

    private static double Dbl(JsonElement el, string prop, double fallback = 0.0)
        => el.TryGetProperty(prop, out var v) && v.ValueKind == JsonValueKind.Number ? v.GetDouble() : fallback;

    private static double? OptDbl(JsonElement el, string prop)
        => el.TryGetProperty(prop, out var v) && v.ValueKind == JsonValueKind.Number ? v.GetDouble() : null;
}
