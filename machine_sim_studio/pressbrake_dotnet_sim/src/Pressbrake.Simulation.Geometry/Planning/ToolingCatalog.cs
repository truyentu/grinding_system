using System.Text.Json;
using Pressbrake.Contracts.Dto;
using Pressbrake.Contracts.Protocol;
using Pressbrake.Domain;
using Pressbrake.Domain.Tooling;

namespace Pressbrake.Simulation.Geometry.Planning;

/// <summary>
/// Commercial pressbrake punch &amp; die catalog (28+ Amada-Promecam / Wila seed tools + 3 Holders + 4 Die Risers
/// + legacy compatibility IDs) with <c>C-Feature</c> cavities, closed CCW <c>ProfileContour2D</c>,
/// <c>Common Shut-Height</c>, <c>TipOffsetX</c>, and standard shop segment stock.
/// </summary>
public sealed class ToolingCatalog
{
    public static readonly IReadOnlyDictionary<int, int> EuStandardStock = AmadaEuroCatalogSeedLoader.EuStandardStock;
    public static readonly IReadOnlyDictionary<int, int> CoreStandardStock = new Dictionary<int, int>
    {
        [500] = 2, [200] = 2, [100] = 2, [50] = 2, [25] = 2, [15] = 2, [10] = 2,
    };

    private static readonly JsonSerializerOptions JsonOpts = new(ContractJson.DefaultOptions)
    {
        PropertyNameCaseInsensitive = true,
    };

    private readonly object _sync = new();
    private readonly Dictionary<string, ToolCatalogEntryDto> _entries = new(StringComparer.OrdinalIgnoreCase);
    private readonly Dictionary<string, ToolHolderSpecDto> _holders = new(StringComparer.OrdinalIgnoreCase);
    private readonly Dictionary<string, DieRiserSpecDto> _risers = new(StringComparer.OrdinalIgnoreCase);

    public ToolingCatalog(
        IEnumerable<ToolCatalogEntryDto>? initialEntries = null,
        IEnumerable<ToolHolderSpecDto>? initialHolders = null,
        IEnumerable<DieRiserSpecDto>? initialRisers = null)
    {
        var seed = AmadaEuroCatalogSeedLoader.LoadSeed();
        foreach (var h in initialHolders ?? seed.Holders) _holders[h.HolderId] = h;
        foreach (var r in initialRisers ?? seed.DieRisers) _risers[r.RiserId] = r;
        foreach (var e in initialEntries ?? BuildCombinedDefaultEntries(seed))
            _entries[e.ToolId] = e;
    }

    public static ToolingCatalog CreateCommercialDefault() => new();

    public void SyncFromBundle(ToolCatalogBundleDto bundle, bool preserveLegacyAliases = true)
    {
        ArgumentNullException.ThrowIfNull(bundle);
        lock (_sync)
        {
            _entries.Clear();
            _holders.Clear();
            _risers.Clear();
            foreach (var h in bundle.Holders) _holders[h.HolderId] = h;
            foreach (var r in bundle.DieRisers) _risers[r.RiserId] = r;
            foreach (var t in bundle.Tools) _entries[t.ToolId] = t;
            if (preserveLegacyAliases)
            {
                foreach (var leg in BuildLegacyCompatibilityEntries())
                    _entries.TryAdd(leg.ToolId, leg);
            }
        }
    }

    public IReadOnlyList<ToolCatalogEntryDto> ListAll()
    {
        lock (_sync) return _entries.Values.OrderBy(e => e.Kind, StringComparer.Ordinal).ThenBy(e => e.ToolId, StringComparer.Ordinal).ToArray();
    }

    public IReadOnlyList<ToolCatalogEntryDto> ListPunches()
    {
        lock (_sync) return _entries.Values.Where(e => e.Kind == "PUNCH").OrderByDescending(e => e.ShopPreferenceScore).ThenBy(e => e.ToolId, StringComparer.Ordinal).ToArray();
    }

    public IReadOnlyList<ToolCatalogEntryDto> ListDies()
    {
        lock (_sync) return _entries.Values.Where(e => e.Kind == "DIE").OrderBy(e => e.DieOpeningVMm ?? 999.0).ThenByDescending(e => e.ShopPreferenceScore).ToArray();
    }

    public IReadOnlyList<ToolHolderSpecDto> ListHolders()
    {
        lock (_sync) return _holders.Values.OrderBy(h => h.HolderId, StringComparer.Ordinal).ToArray();
    }

    public IReadOnlyList<DieRiserSpecDto> ListDieRisers()
    {
        lock (_sync) return _risers.Values.OrderBy(r => r.HeightMm).ToArray();
    }

    public ToolHolderSpecDto? FindHolder(string? holderId)
    {
        if (string.IsNullOrWhiteSpace(holderId)) return null;
        lock (_sync) return _holders.TryGetValue(holderId.Trim(), out var h) ? h : null;
    }

    public DieRiserSpecDto? FindDieRiser(string? riserId)
    {
        if (string.IsNullOrWhiteSpace(riserId)) return null;
        lock (_sync) return _risers.TryGetValue(riserId.Trim(), out var r) ? r : null;
    }

    public ToolCatalogEntryDto? FindById(string? toolId)
    {
        if (string.IsNullOrWhiteSpace(toolId)) return null;
        string key = toolId.Trim();
        lock (_sync)
        {
            if (_entries.TryGetValue(key, out var e)) return e;
            if (AmadaEuroCatalogSeedLoader.ResolveLegacyAlias(key) is { } alias && _entries.TryGetValue(alias, out var ae))
                return ae;
            return null;
        }
    }

    public void Upsert(ToolCatalogEntryDto entry)
    {
        ArgumentNullException.ThrowIfNull(entry);
        lock (_sync) _entries[entry.ToolId] = entry;
    }

    public bool Remove(string toolId)
    {
        if (string.IsNullOrWhiteSpace(toolId)) return false;
        lock (_sync) return _entries.Remove(toolId.Trim());
    }

    public int ImportFromJson(string jsonText) => ImportEntriesFromJson(jsonText).Count;

    public static IReadOnlyList<ToolCatalogEntryDto> ParseEntriesFromJson(string jsonText)
    {
        ArgumentException.ThrowIfNullOrWhiteSpace(jsonText);
        var trimmed = jsonText.TrimStart();
        if (trimmed.StartsWith('['))
            return JsonSerializer.Deserialize<List<ToolCatalogEntryDto>>(jsonText, JsonOpts) ?? [];
        var single = JsonSerializer.Deserialize<ToolCatalogEntryDto>(jsonText, JsonOpts)
            ?? throw new InvalidOperationException("INVALID_TOOL_CATALOG_JSON");
        return [single];
    }

    public IReadOnlyList<ToolCatalogEntryDto> ImportEntriesFromJson(string jsonText)
    {
        var entries = ParseEntriesFromJson(jsonText);
        foreach (var item in entries) Upsert(item);
        return entries;
    }

    public ToolCatalogEntryDto ImportFromDxfContour(
        string toolId, string name, string vendor, string kind, IReadOnlyList<Point2DDto> contourMm,
        double maxLoadKnPerM = 600.0, double? dieOpeningVMm = null, bool hasHornEndSegments = true, double hornLengthMm = 100.0)
    {
        var outcome = ToolDxfAndStlImporter.BuildToolEntryFromContour(
            contourMm, toolId, name, kind, vendor, maxLoadKnPerM, dieOpeningVMm, hasHornEndSegments, hornLengthMm);
        if (!outcome.Succeeded || outcome.Entry is null)
            throw new InvalidOperationException(outcome.ErrorCode ?? "INVALID_DXF_TOOL_CONTOUR");
        Upsert(outcome.Entry);
        return outcome.Entry;
    }

    public static PunchSnapshot ToPunchSnapshot(ToolCatalogEntryDto e) => new(
        e.ToolId, e.Name, 1, e.WorkingHeightMm, e.TipRadiusMm, e.TipAngleDeg,
        Math.Round(e.MaxLoadKnPerM / 9.80665, 2), true, $"CATALOG_{e.Vendor}");

    public static DieSnapshot ToDieSnapshot(ToolCatalogEntryDto e) => new(
        e.ToolId, e.Name, 1, e.DieOpeningVMm ?? 16.0, e.WorkingHeightMm, e.TipRadiusMm, e.TipAngleDeg,
        Math.Round(e.MaxLoadKnPerM / 9.80665, 2), true, $"CATALOG_{e.Vendor}");

    public static ToolCatalogEntryDto ResolvePunchEntry(PunchSnapshot punch, ToolingCatalog? catalog = null)
    {
        if (catalog?.FindById(punch.PunchId) is { Kind: "PUNCH" } hit) return hit;
        if (DefaultInstance.FindById(punch.PunchId) is { Kind: "PUNCH" } defHit) return defHit;
        bool isGoose = punch.PunchId.Contains("GOOSE", StringComparison.OrdinalIgnoreCase)
            || punch.Name.Contains("Goose", StringComparison.OrdinalIgnoreCase)
            || punch.AngleDeg <= 35.0;
        double h = Math.Max(65.0, punch.HeightMm);
        IReadOnlyList<PunchCFeatureDto> cFeats = isGoose
            ? [new PunchCFeatureDto(-1, 4.0, 20.0, Math.Max(48.0, h - 24.0))] : [];
        return new ToolCatalogEntryDto(
            punch.PunchId, punch.Name, "SHOP", "PUNCH", isGoose ? "GOOSENECK" : "STRAIGHT",
            punch.AngleDeg, punch.RadiusMm, null, h, isGoose ? 16.0 : 14.0,
            (punch.MaxLoadTonPerMeter ?? 80.0) * 9.80665, isGoose, 100.0, isGoose ? 0.72 : 0.90,
            cFeats, EuStandardStock, null, ToolCatalogExtendedMetadataDto.CreateDefault(h));
    }

    private static readonly ToolingCatalog DefaultInstance = new();

    private static IReadOnlyList<ToolCatalogEntryDto> BuildCombinedDefaultEntries(ToolCatalogBundleDto seed)
    {
        var list = new List<ToolCatalogEntryDto>(seed.Tools.Count + 16);
        list.AddRange(seed.Tools);
        foreach (var leg in BuildLegacyCompatibilityEntries())
            if (!list.Any(x => string.Equals(x.ToolId, leg.ToolId, StringComparison.OrdinalIgnoreCase)))
                list.Add(leg);
        return list;
    }

    private static ToolCatalogEntryDto[] BuildLegacyCompatibilityEntries() =>
    [
        new("PUNCH-STD-86", "Wila BIU-011 Straight 86° H120", "WILA", "PUNCH", "STRAIGHT", 86.0, 1.0, null, 120.0, 14.0, 1000.0, false, 0.0, 0.96, [], EuStandardStock,
            [new(0,0), new(14,15), new(14,100), new(6.5,100), new(6.5,120), new(-6.5,120), new(-6.5,100), new(-14,100), new(-14,15)], ToolCatalogExtendedMetadataDto.CreateDefault(120.0, "WILA_NEW_STANDARD")),
        new("PUNCH-GOOSE-86", "Wila BIU-013 Gooseneck 86° H120", "WILA", "PUNCH", "GOOSENECK", 86.0, 1.0, null, 120.0, 9.4, 500.0, true, 100.0, 0.73,
            [new PunchCFeatureDto(-1, 4.8, 20.0, 96.0)], EuStandardStock,
            [new(0,0), new(9.4,12), new(16,20), new(16,96), new(10,100), new(10,120), new(-10,120), new(-10,100), new(-12,96), new(4.8,96), new(4.8,20), new(-9.4,12)], ToolCatalogExtendedMetadataDto.CreateDefault(120.0, "WILA_NEW_STANDARD")),
        new("PUNCH-HORN-86", "Wila BIU-014 Box Horn 86° H120", "WILA", "PUNCH", "HORN", 86.0, 1.0, null, 120.0, 9.4, 750.0, true, 100.0, 0.86,
            [new PunchCFeatureDto(-1, 4.8, 20.0, 96.0)], EuStandardStock,
            [new(0,0), new(9.4,12), new(15,20), new(15,96), new(10,100), new(10,120), new(-10,120), new(-10,100), new(-12,96), new(4.8,96), new(4.8,20), new(-9.4,12)], ToolCatalogExtendedMetadataDto.CreateDefault(120.0, "WILA_NEW_STANDARD")),
        new("PUNCH-GOOSE-H170", "Wila BIU-013 Gooseneck 86° H170", "WILA", "PUNCH", "GOOSENECK", 86.0, 1.0, null, 170.0, 9.4, 550.0, true, 100.0, 0.77,
            [new PunchCFeatureDto(-1, 4.8, 20.0, 128.0)], EuStandardStock,
            [new(0,0), new(9.4,12), new(16,20), new(16,128), new(10,150), new(10,170), new(-10,170), new(-10,150), new(-14,128), new(4.8,128), new(4.8,20), new(-9.4,12)], ToolCatalogExtendedMetadataDto.CreateDefault(170.0, "WILA_NEW_STANDARD")),
        new("PUNCH-WILA-STD-H170", "Wila BIU-011 Straight 86° H170", "WILA", "PUNCH", "STRAIGHT", 86.0, 1.0, null, 170.0, 14.0, 1000.0, false, 0.0, 0.92, [], EuStandardStock,
            [new(0,0), new(14,15), new(14,150), new(10,150), new(10,170), new(-10,170), new(-10,150), new(-14,150), new(-14,15)], ToolCatalogExtendedMetadataDto.CreateDefault(170.0, "WILA_NEW_STANDARD")),
        new("PUNCH-ACUTE-28-H170", "Delem 05 H170-A28-R10 Gooseneck", "WILA", "PUNCH", "ACUTE", 28.0, 1.0, null, 170.0, 9.4, 700.0, true, 100.0, 0.80,
            [new PunchCFeatureDto(-1, 4.8, 20.0, 128.0)], EuStandardStock,
            [new(0,0), new(6,22), new(18,30), new(18,144), new(10,150), new(10,170), new(-10,170), new(-10,150), new(-14,128), new(4.8,128), new(4.8,24), new(-6,22)], ToolCatalogExtendedMetadataDto.CreateDefault(170.0, "WILA_NEW_STANDARD")),
        new("DIE-V12-85", "Wila OZU-012 V12 85° H60", "WILA", "DIE", "V_DIE", 85.0, 1.5, 12.0, 60.0, 24.0, 1000.0, false, 0.0, 0.86, [], EuStandardStock,
            [new(-24,0), new(-24,-60), new(24,-60), new(24,0), new(6,0), new(0,-6.55), new(-6,0)], ToolCatalogExtendedMetadataDto.CreateDefault(60.0, "WILA_NEW_STANDARD")),
        new("DIE-V16-85", "Wila OZU-013 V16 85° H60", "WILA", "DIE", "V_DIE", 85.0, 2.0, 16.0, 60.0, 28.0, 1100.0, false, 0.0, 0.96, [], EuStandardStock,
            [new(-28,0), new(-28,-60), new(28,-60), new(28,0), new(8,0), new(0,-8.73), new(-8,0)], ToolCatalogExtendedMetadataDto.CreateDefault(60.0, "WILA_NEW_STANDARD")),
        new("DIE-V16-NARROW", "Promecam Narrow V16 85° H60", "PROMECAM", "DIE", "NARROW_DIE", 85.0, 1.5, 16.0, 60.0, 14.0, 800.0, false, 0.0, 0.78, [], EuStandardStock,
            [new(-14,0), new(-14,-44), new(-6.5,-44), new(-6.5,-60), new(6.5,-60), new(6.5,-44), new(14,-44), new(14,0), new(8,0), new(0,-8.73), new(-8,0)], ToolCatalogExtendedMetadataDto.CreateDefault(60.0, "AMADA_PROMECAM")),
        new("DIE-V16-30", "Amada Acute V16 30° H60", "AMADA", "DIE", "V_DIE", 30.0, 1.5, 16.0, 60.0, 28.0, 750.0, false, 0.0, 0.82, [], EuStandardStock,
            [new(-28,0), new(-28,-60), new(28,-60), new(28,0), new(8,0), new(0,-29.86), new(-8,0)], ToolCatalogExtendedMetadataDto.CreateDefault(60.0, "AMADA_PROMECAM")),
        new("DIE-V16-24", "Wila OZU-031 Acute Hem V16 24° H60", "WILA", "DIE", "V_DIE", 24.0, 1.5, 16.0, 60.0, 28.0, 750.0, false, 0.0, 0.85, [], EuStandardStock,
            [new(-28,0), new(-28,-60), new(28,-60), new(28,0), new(8,0), new(0,-37.6), new(-8,0)], ToolCatalogExtendedMetadataDto.CreateDefault(60.0, "WILA_NEW_STANDARD")),
        new("DIE-V24-88", "Wila OZU-015 V24 88° H60", "WILA", "DIE", "V_DIE", 88.0, 2.0, 24.0, 60.0, 32.0, 1200.0, false, 0.0, 0.92, [], EuStandardStock,
            [new(-32,0), new(-32,-60), new(32,-60), new(32,0), new(12,0), new(0,-12.4), new(-12,0)], ToolCatalogExtendedMetadataDto.CreateDefault(60.0, "WILA_NEW_STANDARD")),
        new("DIE-V32-86", "Wila OZU-016 V32 86° H60", "WILA", "DIE", "V_DIE", 86.0, 3.0, 32.0, 60.0, 40.0, 1400.0, false, 0.0, 0.85, [], EuStandardStock,
            [new(-40,0), new(-40,-60), new(40,-60), new(40,0), new(16,0), new(0,-17.1), new(-16,0)], ToolCatalogExtendedMetadataDto.CreateDefault(60.0, "WILA_NEW_STANDARD")),
    ];
}
