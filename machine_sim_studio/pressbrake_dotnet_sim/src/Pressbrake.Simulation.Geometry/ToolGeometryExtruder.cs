using System.Buffers.Binary;
using System.Numerics;
using System.Text;
using Pressbrake.Contracts.Dto;

namespace Pressbrake.Simulation.Geometry;

/// <summary>
/// Pure .NET 10 (<c>0 LGPL</c>) 2D-Contour → watertight 3D Mesh &amp; Binary <c>.STL</c> extruder
/// (<c>kb/08 §2.5</c>, <c>T08-5</c>): enforces <c>CCW</c> orientation (<c>Area &gt; 0</c>), zero
/// self-intersections, ear-clipping caps (<c>4n - 4</c> manifold triangles), stepped <c>Left/Right Horn</c>
/// ears, and exact signed volume verification (<c>V = A · L</c>).
/// </summary>
public static class ToolGeometryExtruder
{
    public readonly record struct Triangle3D(Vector3 V0, Vector3 V1, Vector3 V2)
    {
        public Vector3 Normal { get { var n = Vector3.Cross(V1 - V0, V2 - V0); float len = n.Length(); return len > 1e-8f ? n / len : Vector3.UnitZ; } }
    }

    public sealed record ExtrudedToolMesh(
        IReadOnlyList<Point2DDto> NormalizedCcwContour, IReadOnlyList<Triangle3D> Triangles,
        double Area2DMm2, double SignedVolumeMm3, bool IsManifoldWatertight);

    public static IReadOnlyList<Point2DDto> NormalizeCcwAndValidate(IReadOnlyList<Point2DDto> rawContour, out double areaMm2)
    {
        ArgumentNullException.ThrowIfNull(rawContour);
        var pts = new List<Point2DDto>(rawContour.Count);
        foreach (var p in rawContour)
            if (pts.Count == 0 || Dist(pts[^1], p) > 1e-6) pts.Add(p);
        if (pts.Count > 1 && Dist(pts[0], pts[^1]) <= 1e-6) pts.RemoveAt(pts.Count - 1);
        if (pts.Count < 3) throw new InvalidOperationException("TOOL_CONTOUR_TOO_FEW_VERTICES");

        double signed = ComputeSignedArea(pts);
        if (Math.Abs(signed) <= 1e-4) throw new InvalidOperationException("TOOL_CONTOUR_DEGENERATE_AREA");
        if (signed < 0.0) { pts.Reverse(); signed = -signed; }

        int n = pts.Count;
        for (int i = 0; i < n; i++)
        {
            var a1 = pts[i]; var a2 = pts[(i + 1) % n];
            if (Dist(a1, a2) <= 1e-6) throw new InvalidOperationException("TOOL_CONTOUR_ZERO_LENGTH_EDGE");
            for (int j = i + 2; j < n; j++)
            {
                if (i == 0 && j == n - 1) continue;
                if (SegmentsIntersect(a1, a2, pts[j], pts[(j + 1) % n]))
                    throw new InvalidOperationException($"TOOL_CONTOUR_SELF_INTERSECTION:{i}:{j}");
            }
        }
        areaMm2 = signed;
        return pts;
    }

    public static double ComputeSignedArea(IReadOnlyList<Point2DDto> pts)
    {
        double area2 = 0.0;
        for (int i = 0; i < pts.Count; i++)
        {
            var a = pts[i]; var b = pts[(i + 1) % pts.Count];
            area2 += a.XMm * b.YMm - b.XMm * a.YMm;
        }
        return 0.5 * area2;
    }

    public static IReadOnlyList<(int I0, int I1, int I2)> EarClipCcw(IReadOnlyList<Point2DDto> pts)
    {
        var idx = Enumerable.Range(0, pts.Count).ToList();
        var tris = new List<(int, int, int)>(Math.Max(1, pts.Count - 2));
        int guard = 0, limit = Math.Max(64, pts.Count * pts.Count * 4);
        while (idx.Count > 3 && guard++ < limit)
        {
            bool clipped = false;
            int m = idx.Count;
            for (int k = 0; k < m; k++)
            {
                int iPrev = idx[(k - 1 + m) % m], iCurr = idx[k], iNext = idx[(k + 1) % m];
                var a = pts[iPrev]; var b = pts[iCurr]; var c = pts[iNext];
                if (Orient2D(a, b, c) <= 1e-9) continue;
                bool inside = false;
                for (int j = 0; j < m; j++)
                {
                    int vIdx = idx[j];
                    if (vIdx != iPrev && vIdx != iCurr && vIdx != iNext && PointInTriCcw(pts[vIdx], a, b, c)) { inside = true; break; }
                }
                if (!inside) { tris.Add((iPrev, iCurr, iNext)); idx.RemoveAt(k); clipped = true; break; }
            }
            if (!clipped) throw new InvalidOperationException("TOOL_EAR_CLIPPING_FAILED");
        }
        if (idx.Count == 3) tris.Add((idx[0], idx[1], idx[2]));
        return tris;
    }

    public static ExtrudedToolMesh ExtrudeSegment(
        IReadOnlyList<Point2DDto> rawContour, double z0Mm, double z1Mm,
        string hornSide = "NONE", double hornEarHeightMm = 36.0, double hornReliefWidthMm = 28.0)
    {
        if (!double.IsFinite(z0Mm) || !double.IsFinite(z1Mm) || z1Mm <= z0Mm + 1e-4)
            throw new ArgumentOutOfRangeException(nameof(z1Mm), "z1Mm must be strictly greater than z0Mm.");
        var ccw = NormalizeCcwAndValidate(rawContour, out double area2D);
        string hs = (hornSide ?? "NONE").Trim().ToUpperInvariant();
        double len = z1Mm - z0Mm;
        var tris = new List<Triangle3D>(Math.Max(16, (4 * ccw.Count - 4) * 2));

        bool doHorn = hs is "LEFT" or "RIGHT" or "BOTH" && hornReliefWidthMm > 1.0
            && len > (hs == "BOTH" ? 2.0 * hornReliefWidthMm + 4.0 : hornReliefWidthMm + 4.0);
        if (doHorn && TrySplitAtHorizontalY(ccw, hornEarHeightMm, out var lo, out var hi))
        {
            double uz0 = hs is "LEFT" or "BOTH" ? z0Mm + hornReliefWidthMm : z0Mm;
            double uz1 = hs is "RIGHT" or "BOTH" ? z1Mm - hornReliefWidthMm : z1Mm;
            AppendSteppedHornSolid(lo, hi, hornEarHeightMm, z0Mm, uz0, uz1, z1Mm, tris);
        }
        else
        {
            AppendPrism(ccw, z0Mm, z1Mm, tris);
        }
        return new ExtrudedToolMesh(ccw, tris, area2D, ComputeSignedVolume(tris), IsManifoldWatertight(tris));
    }

    public static byte[] WriteBinaryStl(IReadOnlyList<Triangle3D> triangles, string headerLabel = "Pressbrake Tooling STL")
    {
        ArgumentNullException.ThrowIfNull(triangles);
        byte[] buf = new byte[84 + triangles.Count * 50];
        Encoding.ASCII.GetBytes(headerLabel.Length > 79 ? headerLabel[..79] : headerLabel).CopyTo(buf, 0);
        BinaryPrimitives.WriteUInt32LittleEndian(buf.AsSpan(80, 4), (uint)triangles.Count);
        int pos = 84;
        for (int i = 0; i < triangles.Count; i++)
        {
            var t = triangles[i];
            WriteVec3(buf.AsSpan(pos, 12), t.Normal); WriteVec3(buf.AsSpan(pos + 12, 12), t.V0);
            WriteVec3(buf.AsSpan(pos + 24, 12), t.V1); WriteVec3(buf.AsSpan(pos + 36, 12), t.V2);
            pos += 50;
        }
        return buf;
    }

    public static bool IsManifoldWatertight(IReadOnlyList<Triangle3D> triangles)
    {
        if (triangles.Count < 4) return false;
        var directed = new Dictionary<(long, long, long, long, long, long), int>(triangles.Count * 3);
        foreach (var t in triangles)
        {
            var a = Quant(t.V0); var b = Quant(t.V1); var c = Quant(t.V2);
            AddEdge(directed, a, b); AddEdge(directed, b, c); AddEdge(directed, c, a);
        }
        foreach (var kv in directed)
        {
            var rev = (kv.Key.Item4, kv.Key.Item5, kv.Key.Item6, kv.Key.Item1, kv.Key.Item2, kv.Key.Item3);
            if (kv.Value != 1 || !directed.TryGetValue(rev, out int revCnt) || revCnt != 1) return false;
        }
        return true;
    }

    public static double ComputeSignedVolume(IReadOnlyList<Triangle3D> triangles)
    {
        double vol6 = 0.0;
        foreach (var t in triangles)
        {
            double cx = (double)t.V1.Y * t.V2.Z - (double)t.V1.Z * t.V2.Y;
            double cy = (double)t.V1.Z * t.V2.X - (double)t.V1.X * t.V2.Z;
            double cz = (double)t.V1.X * t.V2.Y - (double)t.V1.Y * t.V2.X;
            vol6 += t.V0.X * cx + t.V0.Y * cy + t.V0.Z * cz;
        }
        return vol6 / 6.0;
    }

    private static void AppendPrism(IReadOnlyList<Point2DDto> ccw, double z0, double z1, List<Triangle3D> tris)
    {
        AppendCap(ccw, z0, false, tris); AppendCap(ccw, z1, true, tris); AppendSideWall(ccw, z0, z1, null, tris);
    }

    private static void AppendSteppedHornSolid(
        IReadOnlyList<Point2DDto> lo, IReadOnlyList<Point2DDto> hi, double yCut,
        double z0, double uz0, double uz1, double z1, List<Triangle3D> tris)
    {
        AppendCap(lo, z0, false, tris);
        if (uz0 > z0 + 1e-4) { AppendSideWall(lo, z0, uz0, null, tris); AppendCap(hi, uz0, false, tris); }
        else AppendCap(hi, z0, false, tris);
        AppendSideWall(lo, uz0, uz1, yCut, tris);
        AppendSideWall(hi, uz0, uz1, yCut, tris);
        if (uz1 < z1 - 1e-4) { AppendCap(hi, uz1, true, tris); AppendSideWall(lo, uz1, z1, null, tris); }
        else AppendCap(hi, z1, true, tris);
        AppendCap(lo, z1, true, tris);
    }

    private static void AppendCap(IReadOnlyList<Point2DDto> ccw, double z, bool plusZ, List<Triangle3D> tris)
    {
        float fz = (float)z;
        foreach (var (i0, i1, i2) in EarClipCcw(ccw))
            tris.Add(plusZ ? new(P(ccw[i0], fz), P(ccw[i1], fz), P(ccw[i2], fz)) : new(P(ccw[i0], fz), P(ccw[i2], fz), P(ccw[i1], fz)));
    }

    private static void AppendSideWall(IReadOnlyList<Point2DDto> ccw, double z0, double z1, double? skipY, List<Triangle3D> tris)
    {
        float fz0 = (float)z0, fz1 = (float)z1;
        for (int i = 0; i < ccw.Count; i++)
        {
            var pa = ccw[i]; var pb = ccw[(i + 1) % ccw.Count];
            if (skipY is double yc && Math.Abs(pa.YMm - yc) <= 1e-5 && Math.Abs(pb.YMm - yc) <= 1e-5) continue;
            var a0 = P(pa, fz0); var b0 = P(pb, fz0); var b1 = P(pb, fz1); var a1 = P(pa, fz1);
            tris.Add(new(a0, b0, b1)); tris.Add(new(a0, b1, a1));
        }
    }

    private static bool TrySplitAtHorizontalY(
        IReadOnlyList<Point2DDto> ccw, double yCut, out IReadOnlyList<Point2DDto> lower, out IReadOnlyList<Point2DDto> upper)
    {
        lower = []; upper = [];
        double minY = ccw.Min(p => p.YMm), maxY = ccw.Max(p => p.YMm);
        if (yCut <= minY + 4.0 || yCut >= maxY - 4.0) return false;
        var lo = ClipHalfPlaneY(ccw, yCut, true); var hi = ClipHalfPlaneY(ccw, yCut, false);
        try
        {
            if (lo.Count >= 3 && hi.Count >= 3)
            {
                lower = NormalizeCcwAndValidate(lo, out double aLo); upper = NormalizeCcwAndValidate(hi, out double aHi);
                if (aLo > 1.0 && aHi > 1.0 && HasSingleSharedCutChord(lower, upper, yCut)) return true;
            }
        }
        catch { }
        return false;
    }

    private static bool HasSingleSharedCutChord(IReadOnlyList<Point2DDto> lo, IReadOnlyList<Point2DDto> hi, double yCut)
    {
        (Point2DDto A, Point2DDto B)? loCut = null, hiCut = null;
        int loCnt = 0, hiCnt = 0;
        for (int i = 0; i < lo.Count; i++) { var a = lo[i]; var b = lo[(i + 1) % lo.Count]; if (Math.Abs(a.YMm - yCut) <= 1e-5 && Math.Abs(b.YMm - yCut) <= 1e-5) { loCut = (a, b); loCnt++; } }
        for (int i = 0; i < hi.Count; i++) { var a = hi[i]; var b = hi[(i + 1) % hi.Count]; if (Math.Abs(a.YMm - yCut) <= 1e-5 && Math.Abs(b.YMm - yCut) <= 1e-5) { hiCut = (a, b); hiCnt++; } }
        return loCnt == 1 && hiCnt == 1 && loCut is { } lc && hiCut is { } hc && Dist(lc.A, hc.B) <= 1e-4 && Dist(lc.B, hc.A) <= 1e-4;
    }

    private static List<Point2DDto> ClipHalfPlaneY(IReadOnlyList<Point2DDto> poly, double yCut, bool keepBelow)
    {
        var outPts = new List<Point2DDto>(poly.Count + 2);
        bool Inside(Point2DDto p) => keepBelow ? p.YMm <= yCut + 1e-7 : p.YMm >= yCut - 1e-7;
        for (int i = 0; i < poly.Count; i++)
        {
            var a = poly[i]; var b = poly[(i + 1) % poly.Count];
            bool aIn = Inside(a), bIn = Inside(b);
            if (aIn && bIn) outPts.Add(b);
            else if (aIn && !bIn) outPts.Add(IntersectY(a, b, yCut));
            else if (!aIn && bIn) { outPts.Add(IntersectY(a, b, yCut)); outPts.Add(b); }
        }
        return outPts;
    }

    private static Point2DDto IntersectY(Point2DDto a, Point2DDto b, double yCut)
    {
        double dy = b.YMm - a.YMm;
        double t = Math.Abs(dy) > 1e-12 ? Math.Clamp((yCut - a.YMm) / dy, 0.0, 1.0) : 0.0;
        return new(a.XMm + t * (b.XMm - a.XMm), yCut);
    }

    private static void WriteVec3(Span<byte> dst, Vector3 v)
    {
        BinaryPrimitives.WriteSingleLittleEndian(dst[0..4], v.X); BinaryPrimitives.WriteSingleLittleEndian(dst[4..8], v.Y); BinaryPrimitives.WriteSingleLittleEndian(dst[8..12], v.Z);
    }

    private static (long, long, long) Quant(Vector3 v) => ((long)Math.Round(v.X * 1000.0), (long)Math.Round(v.Y * 1000.0), (long)Math.Round(v.Z * 1000.0));
    private static void AddEdge(Dictionary<(long, long, long, long, long, long), int> d, (long, long, long) a, (long, long, long) b)
    { var k = (a.Item1, a.Item2, a.Item3, b.Item1, b.Item2, b.Item3); d[k] = d.TryGetValue(k, out int c) ? c + 1 : 1; }
    private static Vector3 P(Point2DDto p, float z) => new((float)p.XMm, (float)p.YMm, z);
    private static double Dist(Point2DDto a, Point2DDto b) => double.Hypot(b.XMm - a.XMm, b.YMm - a.YMm);
    private static double Orient2D(Point2DDto a, Point2DDto b, Point2DDto c) => (b.XMm - a.XMm) * (c.YMm - a.YMm) - (b.YMm - a.YMm) * (c.XMm - a.XMm);
    private static bool PointInTriCcw(Point2DDto p, Point2DDto a, Point2DDto b, Point2DDto c) => Orient2D(a, b, p) >= -1e-9 && Orient2D(b, c, p) >= -1e-9 && Orient2D(c, a, p) >= -1e-9;
    private static bool OnSeg(Point2DDto a, Point2DDto b, Point2DDto p)
        => p.XMm >= Math.Min(a.XMm, b.XMm) - 1e-9 && p.XMm <= Math.Max(a.XMm, b.XMm) + 1e-9
        && p.YMm >= Math.Min(a.YMm, b.YMm) - 1e-9 && p.YMm <= Math.Max(a.YMm, b.YMm) + 1e-9;
    private static bool SegmentsIntersect(Point2DDto a1, Point2DDto a2, Point2DDto b1, Point2DDto b2)
    {
        const double eps = 1e-9;
        double o1 = Orient2D(a1, a2, b1), o2 = Orient2D(a1, a2, b2), o3 = Orient2D(b1, b2, a1), o4 = Orient2D(b1, b2, a2);
        if (((o1 > eps && o2 < -eps) || (o1 < -eps && o2 > eps)) && ((o3 > eps && o4 < -eps) || (o3 < -eps && o4 > eps))) return true;
        return (Math.Abs(o1) <= eps && OnSeg(a1, a2, b1)) || (Math.Abs(o2) <= eps && OnSeg(a1, a2, b2))
            || (Math.Abs(o3) <= eps && OnSeg(b1, b2, a1)) || (Math.Abs(o4) <= eps && OnSeg(b1, b2, a2));
    }
}
