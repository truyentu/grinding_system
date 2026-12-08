using Pressbrake.Contracts.Dto;

namespace Pressbrake.Hmi.Avalonia.Rendering;

public sealed record Mesh3DBufferResult(float[] Vertices, uint[] Indices, int TriangleCount, long EstimatedGpuBytes, bool BudgetExceeded);

public static class Mesh3DBufferBuilder
{
    private const int MaxPolygonVertices = 4096;
    private static readonly object CacheSync = new();
    private static WeakReference<RenderSceneDto>? _cachedSceneRef;
    private static long _cachedRev = long.MinValue, _cachedCap = -1;
    private static Mesh3DBufferResult? _cachedResult;

    private sealed record PreMesh(string Role, double Z0, double Z1, IReadOnlyList<Point2DDto> Pts);

    public static Mesh3DBufferResult BuildTriangulatedBuffers(RenderSceneDto? scene, long budgetCapBytes = GpuResourceBudget.MaxGpuResourceSizeBytes)
    {
        if (budgetCapBytes <= 0) return new([], [], 0, 0, true);
        if (scene is null || scene.Meshes3D.Count == 0) return new([], [], 0, 0, false);
        lock (CacheSync)
        {
            if (_cachedResult is not null && _cachedCap == budgetCapBytes && _cachedRev == scene.RenderSceneRevision && _cachedSceneRef is not null && _cachedSceneRef.TryGetTarget(out var prev) && (ReferenceEquals(prev, scene) || prev.Equals(scene)))
                return _cachedResult;
        }
        var res = BuildCore(scene, budgetCapBytes);
        lock (CacheSync) { _cachedSceneRef = new(scene); _cachedRev = scene.RenderSceneRevision; _cachedCap = budgetCapBytes; _cachedResult = res; }
        return res;
    }

    private static Mesh3DBufferResult BuildCore(RenderSceneDto scene, long budgetCapBytes)
    {
        var pre = new List<PreMesh>(scene.Meshes3D.Count);
        long totalVerts = 0, totalIdx = 0;
        double minX = double.PositiveInfinity, maxX = double.NegativeInfinity, minY = double.PositiveInfinity, maxY = double.NegativeInfinity, minZ = double.PositiveInfinity, maxZ = double.NegativeInfinity;
        try
        {
            foreach (var m in scene.Meshes3D)
            {
                if (m?.CrossSection is not { Count: >= 3 } || !SkiaScene2DRenderer.IsValidMm(m.ZStartMm) || !SkiaScene2DRenderer.IsValidMm(m.ZEndMm) || Math.Abs(m.ZEndMm - m.ZStartMm) <= 1e-6) continue;
                if (m.CrossSection.Count > MaxPolygonVertices) { if (checked(6L * m.CrossSection.Count * 36L) > budgetCapBytes) return new([], [], 0, long.MaxValue, true); continue; }
                var pts = CleanPolygon(m.CrossSection); if (pts.Count < 3 || pts.Count > MaxPolygonVertices) continue;
                int n = pts.Count;
                totalVerts = checked(totalVerts + 6L * n); totalIdx = checked(totalIdx + 12L * n - 12L);
                long runBytes = checked(totalVerts * 9L * sizeof(float) + totalIdx * sizeof(uint));
                if (runBytes > budgetCapBytes || totalVerts * 9L > Array.MaxLength || totalIdx > Array.MaxLength || totalVerts > uint.MaxValue) return new([], [], 0, runBytes, true);
                double z0 = Math.Min(m.ZStartMm, m.ZEndMm), z1 = Math.Max(m.ZStartMm, m.ZEndMm);
                minZ = Math.Min(minZ, z0); maxZ = Math.Max(maxZ, z1);
                foreach (var p in pts) { minX = Math.Min(minX, p.XMm); maxX = Math.Max(maxX, p.XMm); minY = Math.Min(minY, p.YMm); maxY = Math.Max(maxY, p.YMm); }
                pre.Add(new(m.Role, z0, z1, pts));
            }
            if (pre.Count == 0) return new([], [], 0, 0, false);
            long estBytes = checked(totalVerts * 9L * sizeof(float) + totalIdx * sizeof(uint));
            float cx = (float)((minX + maxX) * 0.5), cy = (float)((minY + maxY) * 0.5), cz = (float)((minZ + maxZ) * 0.5);
            float invSpan = (float)(1.6 / Math.Max(10.0, Math.Max(maxX - minX, Math.Max(maxY - minY, maxZ - minZ))));
            var verts = new float[totalVerts * 9]; var idx = new uint[totalIdx];
            uint vCur = 0; int iCur = 0;
            void PutV(double x, double y, double z, float nx, float ny, float nz, float r, float g, float b) { int o = (int)vCur++ * 9; verts[o] = ((float)x - cx) * invSpan; verts[o + 1] = ((float)y - cy) * invSpan; verts[o + 2] = ((float)z - cz) * invSpan; verts[o + 3] = nx; verts[o + 4] = ny; verts[o + 5] = nz; verts[o + 6] = r; verts[o + 7] = g; verts[o + 8] = b; }
            foreach (var m in pre)
            {
                var tris = EarClipCcw(m.Pts); if (tris.Length == 0) continue;
                var (r, g, b, _) = SkiaScene2DRenderer.RoleColor(m.Role); int n = m.Pts.Count;
                for (int i = 0; i < n; i++)
                {
                    var a = m.Pts[i]; var nxPt = m.Pts[(i + 1) % n];
                    double dx = nxPt.XMm - a.XMm, dy = nxPt.YMm - a.YMm, len = Math.Sqrt(dx * dx + dy * dy);
                    float nx = len > 1e-6 ? (float)(dy / len) : 0f, ny = len > 1e-6 ? (float)(-dx / len) : 1f; uint b0 = vCur;
                    PutV(a.XMm, a.YMm, m.Z0, nx, ny, 0f, r, g, b); PutV(nxPt.XMm, nxPt.YMm, m.Z0, nx, ny, 0f, r, g, b);
                    PutV(nxPt.XMm, nxPt.YMm, m.Z1, nx, ny, 0f, r, g, b); PutV(a.XMm, a.YMm, m.Z1, nx, ny, 0f, r, g, b);
                    idx[iCur++] = b0; idx[iCur++] = b0 + 1; idx[iCur++] = b0 + 2; idx[iCur++] = b0; idx[iCur++] = b0 + 2; idx[iCur++] = b0 + 3;
                }
                uint c0 = vCur; for (int i = 0; i < n; i++) PutV(m.Pts[i].XMm, m.Pts[i].YMm, m.Z0, 0f, 0f, -1f, r, g, b);
                uint c1 = vCur; for (int i = 0; i < n; i++) PutV(m.Pts[i].XMm, m.Pts[i].YMm, m.Z1, 0f, 0f, 1f, r, g, b);
                foreach (var (ta, tb, tc) in tris) { idx[iCur++] = c0 + (uint)ta; idx[iCur++] = c0 + (uint)tc; idx[iCur++] = c0 + (uint)tb; idx[iCur++] = c1 + (uint)ta; idx[iCur++] = c1 + (uint)tb; idx[iCur++] = c1 + (uint)tc; }
            }
            return new(verts, iCur == idx.Length ? idx : idx[..iCur], iCur / 3, estBytes, false);
        }
        catch (OverflowException) { return new([], [], 0, long.MaxValue, true); }
    }

    private static List<Point2DDto> CleanPolygon(IReadOnlyList<Point2DDto> raw)
    {
        var pts = new List<Point2DDto>(raw.Count);
        foreach (var p in raw) if (p is not null && SkiaScene2DRenderer.IsValidMm(p.XMm) && SkiaScene2DRenderer.IsValidMm(p.YMm) && (pts.Count == 0 || Math.Abs(pts[^1].XMm - p.XMm) > 1e-6 || Math.Abs(pts[^1].YMm - p.YMm) > 1e-6)) pts.Add(p);
        while (pts.Count >= 3 && Math.Abs(pts[0].XMm - pts[^1].XMm) <= 1e-6 && Math.Abs(pts[0].YMm - pts[^1].YMm) <= 1e-6) pts.RemoveAt(pts.Count - 1);
        double area = 0; for (int i = 0; i < pts.Count; i++) { var a = pts[i]; var b = pts[(i + 1) % pts.Count]; area += a.XMm * b.YMm - b.XMm * a.YMm; }
        if (Math.Abs(area) <= 1e-6) return [];
        if (area < 0) pts.Reverse();
        return pts;
    }

    private static (int A, int B, int C)[] EarClipCcw(IReadOnlyList<Point2DDto> pts)
    {
        var rem = Enumerable.Range(0, pts.Count).ToList(); var tris = new List<(int, int, int)>(pts.Count - 2);
        static double Cross(Point2DDto a, Point2DDto b, Point2DDto c) => (b.XMm - a.XMm) * (c.YMm - a.YMm) - (b.YMm - a.YMm) * (c.XMm - a.XMm);
        static bool InTri(Point2DDto p, Point2DDto a, Point2DDto b, Point2DDto c) => Cross(a, b, p) >= -1e-7 && Cross(b, c, p) >= -1e-7 && Cross(c, a, p) >= -1e-7;
        for (long guard = (long)rem.Count * rem.Count + 4L; rem.Count > 3 && guard > 0; guard--)
        {
            bool clipped = false;
            for (int i = 0; i < rem.Count; i++)
            {
                int ia = rem[(i - 1 + rem.Count) % rem.Count], ib = rem[i], ic = rem[(i + 1) % rem.Count];
                var a = pts[ia]; var b = pts[ib]; var c = pts[ic];
                if (Cross(a, b, c) <= 1e-7 || rem.Any(k => k != ia && k != ib && k != ic && InTri(pts[k], a, b, c))) continue;
                tris.Add((ia, ib, ic)); rem.RemoveAt(i); clipped = true; break;
            }
            if (!clipped) { tris.Add((rem[0], rem[1], rem[2])); rem.RemoveAt(1); }
        }
        if (rem.Count == 3) tris.Add((rem[0], rem[1], rem[2]));
        return tris.ToArray();
    }
}
