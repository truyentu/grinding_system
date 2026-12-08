using System.Collections.Concurrent;
using System.Numerics;
using Pressbrake.Contracts.Dto;

namespace Pressbrake.Hmi.Avalonia.Rendering;

/// <summary>
/// Allocation-free static geometry &amp; bounded extruded 2D-to-3D contour mesh cache for
/// <see cref="FoilOpenGlRenderer"/>. Eliminates per-frame O(n^2) ear-clipping and GC array
/// churn during 60 fps simulation (<c>yOffset</c> is applied via GPU MVP translation).
/// </summary>
public static class FoilToolingMeshCache
{
    public sealed record ExtrudedMeshBuffers(float[] InterleavedPosNorm, uint[] Indices);

    private readonly record struct CacheKey(int ContourHash, int VertexCount, int Z0Tenths, int Z1Tenths, bool FlipX);

    private static readonly ConcurrentDictionary<CacheKey, ExtrudedMeshBuffers> Cache = new();
    private const int MaxEntries = 96;

    /// <summary>Unit cube centered at origin with side length 1.0 (strict outward CCW winding).</summary>
    public static readonly float[] UnitCubeVerts =
    [
        -0.5f,-0.5f, 0.5f, 0, 0, 1,   0.5f,-0.5f, 0.5f, 0, 0, 1,   0.5f, 0.5f, 0.5f, 0, 0, 1,  -0.5f, 0.5f, 0.5f, 0, 0, 1,
         0.5f,-0.5f,-0.5f, 0, 0,-1,  -0.5f,-0.5f,-0.5f, 0, 0,-1,  -0.5f, 0.5f,-0.5f, 0, 0,-1,   0.5f, 0.5f,-0.5f, 0, 0,-1,
        -0.5f, 0.5f, 0.5f, 0, 1, 0,   0.5f, 0.5f, 0.5f, 0, 1, 0,   0.5f, 0.5f,-0.5f, 0, 1, 0,  -0.5f, 0.5f,-0.5f, 0, 1, 0,
        -0.5f,-0.5f,-0.5f, 0,-1, 0,   0.5f,-0.5f,-0.5f, 0,-1, 0,   0.5f,-0.5f, 0.5f, 0,-1, 0,  -0.5f,-0.5f, 0.5f, 0,-1, 0,
         0.5f,-0.5f, 0.5f, 1, 0, 0,   0.5f,-0.5f,-0.5f, 1, 0, 0,   0.5f, 0.5f,-0.5f, 1, 0, 0,   0.5f, 0.5f, 0.5f, 1, 0, 0,
        -0.5f,-0.5f,-0.5f,-1, 0, 0,  -0.5f,-0.5f, 0.5f,-1, 0, 0,  -0.5f, 0.5f, 0.5f,-1, 0, 0,  -0.5f, 0.5f,-0.5f,-1, 0, 0,
    ];

    public static readonly uint[] UnitCubeIndices =
    [
        0,1,2, 0,2,3, 4,5,6, 4,6,7, 8,9,10, 8,10,11,
        12,13,14, 12,14,15, 16,17,18, 16,18,19, 20,21,22, 20,22,23,
    ];

    public static double ComputeFlatReferenceSpanMm(FoilHingeTreeDto tree, double stationLengthMm)
    {
        float mnX = float.PositiveInfinity, mnY = float.PositiveInfinity, mxX = float.NegativeInfinity, mxY = float.NegativeInfinity;
        foreach (var fl in tree.Flanges)
            foreach (var v in fl.FlatVertices)
            { mnX = MathF.Min(mnX, (float)v.X); mnY = MathF.Min(mnY, (float)v.Y); mxX = MathF.Max(mxX, (float)v.X); mxY = MathF.Max(mxY, (float)v.Y); }
        double flatSpan = float.IsFinite(mnX) ? Math.Max(mxX - mnX, mxY - mnY) : 200.0;
        return Math.Max(180.0, Math.Max(flatSpan, Math.Min(stationLengthMm, 450.0)));
    }

    public static ExtrudedMeshBuffers? GetOrBuildExtrudedContour(
        IReadOnlyList<Point2DDto> rawContour, float z0, float z1, bool flipX)
    {
        if (z1 - z0 < 0.5f || rawContour.Count < 3) return null;
        var key = new CacheKey(ComputeContourHash(rawContour), rawContour.Count, (int)MathF.Round(z0 * 10f), (int)MathF.Round(z1 * 10f), flipX);
        if (Cache.TryGetValue(key, out var hit)) return hit;

        var built = BuildExtrudedMesh(rawContour, z0, z1, flipX);
        if (built is null) return null;
        if (Cache.Count >= MaxEntries) Cache.Clear();
        return Cache.GetOrAdd(key, built);
    }

    private static int ComputeContourHash(IReadOnlyList<Point2DDto> pts)
    {
        var hc = new HashCode();
        hc.Add(pts.Count);
        for (int i = 0; i < pts.Count; i++)
        {
            hc.Add((int)Math.Round(pts[i].XMm * 100.0));
            hc.Add((int)Math.Round(pts[i].YMm * 100.0));
        }
        return hc.ToHashCode();
    }

    private static ExtrudedMeshBuffers? BuildExtrudedMesh(IReadOnlyList<Point2DDto> rawContour, float z0, float z1, bool flipX)
    {
        float sx = flipX ? -1f : 1f;
        var poly = new List<Vector2>(rawContour.Count);
        foreach (var p in rawContour) poly.Add(new((float)p.XMm * sx, (float)p.YMm));
        if (SignedArea2D(poly) < 0f) poly.Reverse();
        var capTris = TriangulateEarClipping(poly);
        if (capTris.Count < 3) return null;

        int n = poly.Count;
        int capTriCount = capTris.Count / 3;
        int totalVerts = (capTriCount * 2 * 3) + (n * 4);
        var vBuf = new float[totalVerts * 6];
        var iBuf = new uint[(capTriCount * 2 + n * 2) * 3];
        int vo = 0, io = 0; uint vIdx = 0;

        for (int t = 0; t + 2 < capTris.Count; t += 3)
        {
            var a = poly[capTris[t]]; var b = poly[capTris[t + 1]]; var c = poly[capTris[t + 2]];
            vIdx = EmitTri(vBuf, iBuf, ref vo, ref io, vIdx, new(a.X, a.Y, z1), new(b.X, b.Y, z1), new(c.X, c.Y, z1), Vector3.UnitZ);
            vIdx = EmitTri(vBuf, iBuf, ref vo, ref io, vIdx, new(a.X, a.Y, z0), new(c.X, c.Y, z0), new(b.X, b.Y, z0), -Vector3.UnitZ);
        }

        for (int i = 0; i < n; i++)
        {
            var a = poly[i]; var b = poly[(i + 1) % n];
            var e = b - a;
            var nrm = new Vector3(e.Y, -e.X, 0f);
            float nl = nrm.Length();
            nrm = nl > 1e-6f ? nrm / nl : Vector3.UnitX;
            uint baseV = vIdx;
            WriteV(vBuf, ref vo, a.X, a.Y, z0, nrm); vIdx++;
            WriteV(vBuf, ref vo, b.X, b.Y, z0, nrm); vIdx++;
            WriteV(vBuf, ref vo, b.X, b.Y, z1, nrm); vIdx++;
            WriteV(vBuf, ref vo, a.X, a.Y, z1, nrm); vIdx++;
            iBuf[io++] = baseV; iBuf[io++] = baseV + 1; iBuf[io++] = baseV + 2;
            iBuf[io++] = baseV; iBuf[io++] = baseV + 2; iBuf[io++] = baseV + 3;
        }
        return new ExtrudedMeshBuffers(vBuf, iBuf);
    }

    private static uint EmitTri(float[] v, uint[] idx, ref int vo, ref int io, uint vi, Vector3 a, Vector3 b, Vector3 c, Vector3 n)
    {
        WriteV(v, ref vo, a.X, a.Y, a.Z, n); WriteV(v, ref vo, b.X, b.Y, b.Z, n); WriteV(v, ref vo, c.X, c.Y, c.Z, n);
        idx[io++] = vi; idx[io++] = vi + 1; idx[io++] = vi + 2;
        return vi + 3;
    }

    private static void WriteV(float[] v, ref int o, float x, float y, float z, Vector3 n)
    { v[o++] = x; v[o++] = y; v[o++] = z; v[o++] = n.X; v[o++] = n.Y; v[o++] = n.Z; }

    private static float SignedArea2D(List<Vector2> p)
    {
        float sum = 0f;
        for (int i = 0; i < p.Count; i++) { var a = p[i]; var b = p[(i + 1) % p.Count]; sum += a.X * b.Y - b.X * a.Y; }
        return 0.5f * sum;
    }

    private static List<int> TriangulateEarClipping(List<Vector2> poly)
    {
        var idx = Enumerable.Range(0, poly.Count).ToList();
        var tris = new List<int>((poly.Count - 2) * 3);
        int guard = poly.Count * poly.Count + 16;
        while (idx.Count > 3 && guard-- > 0)
        {
            bool clipped = false;
            for (int i = 0; i < idx.Count; i++)
            {
                int i0 = idx[(i - 1 + idx.Count) % idx.Count], i1 = idx[i], i2 = idx[(i + 1) % idx.Count];
                Vector2 a = poly[i0], b = poly[i1], c = poly[i2];
                if (Cross2(b - a, c - a) <= 1e-5f) continue;
                bool inside = false;
                for (int k = 0; k < idx.Count; k++)
                {
                    int ik = idx[k];
                    if (ik == i0 || ik == i1 || ik == i2) continue;
                    if (PointInTri(poly[ik], a, b, c)) { inside = true; break; }
                }
                if (inside) continue;
                tris.Add(i0); tris.Add(i1); tris.Add(i2);
                idx.RemoveAt(i); clipped = true; break;
            }
            if (!clipped) break;
        }
        if (idx.Count == 3) { tris.Add(idx[0]); tris.Add(idx[1]); tris.Add(idx[2]); }
        return tris;
    }

    private static float Cross2(Vector2 u, Vector2 v) => u.X * v.Y - u.Y * v.X;
    private static bool PointInTri(Vector2 p, Vector2 a, Vector2 b, Vector2 c)
        => Cross2(b - a, p - a) >= -1e-4f && Cross2(c - b, p - b) >= -1e-4f && Cross2(a - c, p - c) >= -1e-4f;
}
