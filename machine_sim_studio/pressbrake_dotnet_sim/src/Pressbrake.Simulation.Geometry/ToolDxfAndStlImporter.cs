using System.Buffers.Binary;
using System.Globalization;
using System.Numerics;
using System.Text;
using Pressbrake.Contracts.Dto;
using Pressbrake.Domain.Tooling;
using Pressbrake.Simulation.Geometry.Planning;

namespace Pressbrake.Simulation.Geometry;

/// <summary>
/// Pure .NET 10 (<c>0 LGPL</c>) importer for external 2D <c>.DXF</c> (<c>LINE</c>/<c>LWPOLYLINE</c>/<c>ARC</c>)
/// and 3D Binary/ASCII <c>.STL</c> tool profiles (<c>kb/08 §1</c>): slices mid-Z cross-section, anchors
/// canonical origin <c>(0, 0)</c> at punch tip (<c>+Y</c> up) or die V-mouth (<c>-Y</c> down), enforces CCW,
/// and extracts <c>C-Feature</c> concave cavities.
/// </summary>
public static class ToolDxfAndStlImporter
{
    public sealed record ToolImportOutcome(bool Succeeded, string? ErrorCode, ToolCatalogEntryDto? Entry);

    public static ToolImportOutcome ImportFromStl(
        ReadOnlySpan<byte> stlBytes,
        string toolId,
        string name,
        string kind,
        string vendor = "CUSTOM",
        double maxLoadKnPerM = 600.0,
        double? dieOpeningVMm = null,
        bool hasHornEndSegments = true,
        double hornLengthMm = 100.0)
    {
        if (stlBytes.Length < 80 || string.IsNullOrWhiteSpace(toolId) || string.IsNullOrWhiteSpace(name))
            return new(false, "INVALID_STL_TOOL_PAYLOAD", null);

        if (!TryParseStlTriangles(stlBytes, out var tris) || tris.Count < 4)
            return new(false, "STL_MALFORMED_OR_EMPTY", null);

        float zMin = float.PositiveInfinity, zMax = float.NegativeInfinity;
        foreach (var t in tris)
        {
            zMin = MathF.Min(zMin, MathF.Min(t.V0.Z, MathF.Min(t.V1.Z, t.V2.Z)));
            zMax = MathF.Max(zMax, MathF.Max(t.V0.Z, MathF.Max(t.V1.Z, t.V2.Z)));
        }
        if (!float.IsFinite(zMin) || zMax <= zMin + 1e-3f)
            return new(false, "STL_ZERO_Z_EXTENT", null);

        List<Point2DDto>? rawContour = null;
        foreach (float frac in new[] { 0.503f, 0.253f, 0.747f, 0.50f })
        {
            var segs = SliceTrianglesAtZ(tris, zMin + frac * (zMax - zMin));
            if (segs.Count >= 3 && ToolImportGeometryHelper.TryChainSegmentsToClosedLoop(segs, out var loop))
            {
                rawContour = loop;
                break;
            }
        }
        if (rawContour is null)
            return new(false, "STL_OPEN_OR_NONMANIFOLD_SLICE", null);

        return BuildToolEntryFromContour(rawContour, toolId, name, kind, vendor, maxLoadKnPerM, dieOpeningVMm, hasHornEndSegments, hornLengthMm);
    }

    public static ToolImportOutcome BuildToolEntryFromContour(
        IReadOnlyList<Point2DDto> rawContour,
        string toolId,
        string name,
        string kind,
        string vendor = "CUSTOM",
        double maxLoadKnPerM = 600.0,
        double? dieOpeningVMm = null,
        bool hasHornEndSegments = true,
        double hornLengthMm = 100.0)
    {
        if (rawContour.Count < 3 || string.IsNullOrWhiteSpace(toolId) || string.IsNullOrWhiteSpace(name))
            return new(false, "INVALID_TOOL_CONTOUR", null);

        string normKind = string.Equals(kind, "DIE", StringComparison.OrdinalIgnoreCase) ? "DIE" : "PUNCH";
        IReadOnlyList<Point2DDto> anchored;
        try
        {
            var ccw = ToolGeometryExtruder.NormalizeCcwAndValidate(rawContour, out _);
            anchored = AnchorOrigin(ccw, normKind);
            anchored = ToolGeometryExtruder.NormalizeCcwAndValidate(anchored, out _);
        }
        catch (Exception)
        {
            return new(false, "TOOL_CONTOUR_INVALID_OR_SELF_INTERSECTING", null);
        }

        IReadOnlyList<PunchCFeatureDto> cFeats;
        double workH, halfW, tipAng;
        double? detectedV = null;
        if (normKind == "PUNCH")
        {
            cFeats = ToolingDxfCFeatureExtractor.ExtractFromContour2D(anchored, out workH, out halfW, out tipAng);
        }
        else
        {
            ToolImportGeometryHelper.MeasureDieGeometry(anchored, out workH, out halfW, out double detV, out tipAng);
            detectedV = detV;
            cFeats = [];
        }

        string shape = normKind == "DIE"
            ? (halfW <= 16.0 ? "NARROW_DIE" : "V_DIE")
            : (cFeats.Count > 0 ? "GOOSENECK" : (tipAng <= 35.0 ? "ACUTE" : "STRAIGHT"));
        double? vOpen = normKind == "DIE" ? (dieOpeningVMm ?? detectedV ?? Math.Round(Math.Max(6.0, halfW * 0.65), 1)) : null;
        var ext = new ToolCatalogExtendedMetadataDto(
            "AMADA_PROMECAM", 0.0, workH, workH, "AIR_BEND", 1.0,
            HornEarHeightMm: hasHornEndSegments && normKind == "PUNCH" ? 36.0 : null,
            HornReliefWidthMm: hasHornEndSegments && normKind == "PUNCH" ? 28.0 : null);

        var entry = new ToolCatalogEntryDto(
            toolId.Trim(), name.Trim(), string.IsNullOrWhiteSpace(vendor) ? "CUSTOM" : vendor.Trim().ToUpperInvariant(),
            normKind, shape, tipAng, 1.0, vOpen, workH, halfW, Math.Max(50.0, maxLoadKnPerM),
            normKind == "PUNCH" && hasHornEndSegments, hornLengthMm, 0.78,
            cFeats, AmadaEuroCatalogSeedLoader.EuStandardStock, anchored, ext);
        return new(true, null, entry);
    }

    public static IReadOnlyList<Point2DDto> AnchorOrigin(IReadOnlyList<Point2DDto> ccw, string kind)
        => ToolImportGeometryHelper.AnchorOrigin(ccw, kind);

    private static bool TryParseStlTriangles(ReadOnlySpan<byte> bytes, out List<ToolGeometryExtruder.Triangle3D> tris)
    {
        tris = [];
        if (bytes.Length >= 84)
        {
            uint count = BinaryPrimitives.ReadUInt32LittleEndian(bytes.Slice(80, 4));
            if (count > 0 && count <= 500_000 && 84L + count * 50L == bytes.Length)
            {
                tris.Capacity = (int)count;
                int pos = 84;
                for (uint i = 0; i < count; i++)
                {
                    pos += 12; // skip normal
                    var v0 = ReadVec3(bytes.Slice(pos, 12)); pos += 12;
                    var v1 = ReadVec3(bytes.Slice(pos, 12)); pos += 12;
                    var v2 = ReadVec3(bytes.Slice(pos, 12)); pos += 12;
                    pos += 2;  // attr
                    if (IsFinite(v0) && IsFinite(v1) && IsFinite(v2))
                        tris.Add(new(v0, v1, v2));
                }
                return tris.Count > 0;
            }
        }

        // ASCII STL fallback
        string text = Encoding.UTF8.GetString(bytes);
        if (!text.Contains("facet", StringComparison.OrdinalIgnoreCase) || !text.Contains("vertex", StringComparison.OrdinalIgnoreCase))
            return false;
        var verts = new List<Vector3>(3);
        foreach (string rawLine in text.Split('\n'))
        {
            string line = rawLine.Trim();
            if (!line.StartsWith("vertex", StringComparison.OrdinalIgnoreCase)) continue;
            var parts = line.Split([' ', '\t'], StringSplitOptions.RemoveEmptyEntries);
            if (parts.Length >= 4
                && float.TryParse(parts[1], NumberStyles.Float, CultureInfo.InvariantCulture, out float x)
                && float.TryParse(parts[2], NumberStyles.Float, CultureInfo.InvariantCulture, out float y)
                && float.TryParse(parts[3], NumberStyles.Float, CultureInfo.InvariantCulture, out float z))
            {
                verts.Add(new(x, y, z));
                if (verts.Count == 3) { tris.Add(new(verts[0], verts[1], verts[2])); verts.Clear(); }
            }
        }
        return tris.Count > 0;
    }

    private static List<(Point2DDto A, Point2DDto B)> SliceTrianglesAtZ(List<ToolGeometryExtruder.Triangle3D> tris, float zPlane)
    {
        var segs = new List<(Point2DDto, Point2DDto)>();
        var hits = new List<Point2DDto>(3);
        foreach (var t in tris)
        {
            hits.Clear();
            TryIntersectEdgeZ(t.V0, t.V1, zPlane, hits);
            TryIntersectEdgeZ(t.V1, t.V2, zPlane, hits);
            TryIntersectEdgeZ(t.V2, t.V0, zPlane, hits);
            if (hits.Count >= 2)
            {
                var p0 = hits[0];
                Point2DDto? p1 = hits.Skip(1).FirstOrDefault(h => double.Hypot(h.XMm - p0.XMm, h.YMm - p0.YMm) > 1e-4);
                if (p1 is not null) segs.Add((p0, p1));
            }
        }
        return segs;
    }

    private static void TryIntersectEdgeZ(Vector3 a, Vector3 b, float zPlane, List<Point2DDto> hits)
    {
        float da = a.Z - zPlane, db = b.Z - zPlane;
        if ((da < 0f && db < 0f) || (da > 0f && db > 0f) || MathF.Abs(da - db) < 1e-7f) return;
        float t = Math.Clamp(da / (da - db), 0f, 1f);
        var pt = new Point2DDto(a.X + t * (b.X - a.X), a.Y + t * (b.Y - a.Y));
        if (!hits.Any(h => double.Hypot(h.XMm - pt.XMm, h.YMm - pt.YMm) <= 1e-4))
            hits.Add(pt);
    }

    private static Vector3 ReadVec3(ReadOnlySpan<byte> s) => new(
        BinaryPrimitives.ReadSingleLittleEndian(s[0..4]),
        BinaryPrimitives.ReadSingleLittleEndian(s[4..8]),
        BinaryPrimitives.ReadSingleLittleEndian(s[8..12]));
    private static bool IsFinite(Vector3 v) => float.IsFinite(v.X) && float.IsFinite(v.Y) && float.IsFinite(v.Z);
}
