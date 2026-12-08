using System.Numerics;

namespace Pressbrake.Simulation.Geometry;

/// <summary>
/// Pure .NET 10 4-Level <c>AABB-BVH</c> (<c>P15_Prasanth2018</c>, <c>kb/03 §2.1</c>):
/// <c>Level 0 (Part) → Level 1 (Flange) → Level 2 (Surface Sub-cluster) → Level 3 (Triangle ± t/2)</c>.
/// Supports fast SAT Triangle-AABB obstacle collision &amp; Triangle-Triangle self-collision.
/// </summary>
public sealed class AabbBvh4Level
{
    public readonly record struct Aabb3(Vector3 Min, Vector3 Max)
    {
        public static Aabb3 Empty => new(
            new(float.PositiveInfinity, float.PositiveInfinity, float.PositiveInfinity),
            new(float.NegativeInfinity, float.NegativeInfinity, float.NegativeInfinity));

        public bool IsValid => Min.X <= Max.X && Min.Y <= Max.Y && Min.Z <= Max.Z;
        public Vector3 Center => 0.5f * (Min + Max);
        public Vector3 HalfExtents => 0.5f * (Max - Min);

        public Aabb3 Expand(Vector3 p) => new(Vector3.Min(Min, p), Vector3.Max(Max, p));
        public Aabb3 Merge(Aabb3 o) => !IsValid ? o : (!o.IsValid ? this : new(Vector3.Min(Min, o.Min), Vector3.Max(Max, o.Max)));
        public Aabb3 Inflate(float pad) => new(Min - new Vector3(pad), Max + new Vector3(pad));

        public bool Overlaps(in Aabb3 o) =>
            Min.X <= o.Max.X && Max.X >= o.Min.X
            && Min.Y <= o.Max.Y && Max.Y >= o.Min.Y
            && Min.Z <= o.Max.Z && Max.Z >= o.Min.Z;

        public Aabb3 Intersect(in Aabb3 o) => new(Vector3.Max(Min, o.Min), Vector3.Min(Max, o.Max));

        public float SignedDistanceTo(in Aabb3 o)
        {
            float dx = MathF.Max(0f, MathF.Max(Min.X - o.Max.X, o.Min.X - Max.X));
            float dy = MathF.Max(0f, MathF.Max(Min.Y - o.Max.Y, o.Min.Y - Max.Y));
            float dz = MathF.Max(0f, MathF.Max(Min.Z - o.Max.Z, o.Min.Z - Max.Z));
            if (dx > 0f || dy > 0f || dz > 0f) return MathF.Sqrt(dx * dx + dy * dy + dz * dz);
            float ox = MathF.Min(Max.X, o.Max.X) - MathF.Max(Min.X, o.Min.X);
            float oy = MathF.Min(Max.Y, o.Max.Y) - MathF.Max(Min.Y, o.Min.Y);
            float oz = MathF.Min(Max.Z, o.Max.Z) - MathF.Max(Min.Z, o.Min.Z);
            return -MathF.Min(ox, MathF.Min(oy, oz));
        }
    }

    public readonly record struct LeafTriangle(Vector3 V0, Vector3 V1, Vector3 V2, Aabb3 Bounds);
    public sealed record SurfaceClusterNode(Aabb3 Bounds, LeafTriangle[] Triangles);
    public sealed record FlangeBvhNode(int FlangeId, bool IsOnParentSide, bool IsActiveAdjacent, Aabb3 Bounds, SurfaceClusterNode[] Clusters);
    public sealed record HitResult(bool Hit, int FlangeId, Aabb3 InterferenceRegion, float MinClearanceMm);

    public Aabb3 RootBounds { get; }
    public FlangeBvhNode[] FlangeNodes { get; }

    private AabbBvh4Level(Aabb3 root, FlangeBvhNode[] flanges)
    {
        RootBounds = root;
        FlangeNodes = flanges;
    }

    /// <summary>Build/refit a 4-level AABB-BVH from re-indexed world-space foil flanges.</summary>
    public static AabbBvh4Level Build(IReadOnlyList<FoilKinematicsSolver.FoilWorldFlange> flanges, double inflateHalfThicknessMm)
    {
        float pad = (float)Math.Max(0.1, inflateHalfThicknessMm);
        var root = Aabb3.Empty;
        var fNodes = new List<FlangeBvhNode>(flanges.Count);

        foreach (var fl in flanges)
        {
            var tris = new List<LeafTriangle>(fl.TriangleIndices.Length / 3);
            var fBox = Aabb3.Empty;
            for (int i = 0; i + 2 < fl.TriangleIndices.Length; i += 3)
            {
                int i0 = fl.TriangleIndices[i], i1 = fl.TriangleIndices[i + 1], i2 = fl.TriangleIndices[i + 2];
                if (i0 < 0 || i1 < 0 || i2 < 0 || i0 >= fl.WorldVertices.Length || i1 >= fl.WorldVertices.Length || i2 >= fl.WorldVertices.Length)
                    continue;
                Vector3 a = fl.WorldVertices[i0], b = fl.WorldVertices[i1], c = fl.WorldVertices[i2];
                var tb = new Aabb3(Vector3.Min(a, Vector3.Min(b, c)), Vector3.Max(a, Vector3.Max(b, c))).Inflate(pad);
                tris.Add(new LeafTriangle(a, b, c, tb));
                fBox = fBox.Merge(tb);
            }
            if (tris.Count == 0) continue;
            var clusters = SplitIntoSurfaceClusters(tris, fBox);
            fNodes.Add(new FlangeBvhNode(fl.FlangeId, fl.IsOnParentSide, fl.IsActiveAdjacent, fBox, clusters));
            root = root.Merge(fBox);
        }
        return new AabbBvh4Level(root, [.. fNodes]);
    }

    private static SurfaceClusterNode[] SplitIntoSurfaceClusters(List<LeafTriangle> tris, Aabb3 fBox, int depth = 0)
    {
        if (tris.Count <= 8 || depth >= 3) return [new SurfaceClusterNode(fBox, [.. tris])];
        Vector3 span = fBox.Max - fBox.Min;
        int axis = span.X >= span.Y && span.X >= span.Z ? 0 : (span.Y >= span.Z ? 1 : 2);
        tris.Sort((a, b) => GetComp(a.Bounds.Center, axis).CompareTo(GetComp(b.Bounds.Center, axis)));
        int mid = tris.Count / 2;
        var left = tris.GetRange(0, mid);
        var right = tris.GetRange(mid, tris.Count - mid);
        var lBox = ComputeBounds(left);
        var rBox = ComputeBounds(right);
        return [.. SplitIntoSurfaceClusters(left, lBox, depth + 1), .. SplitIntoSurfaceClusters(right, rBox, depth + 1)];
    }

    private static Aabb3 ComputeBounds(List<LeafTriangle> tris)
    {
        var box = Aabb3.Empty;
        foreach (var t in tris) box = box.Merge(t.Bounds);
        return box;
    }

    /// <summary>Query the 4-level BVH against a machine obstacle AABB (excluding only active contact zone).</summary>
    public HitResult QueryObstacle(in Aabb3 obstacle, in Aabb3? activeContactExclusion, bool excludeAdjacentInZone)
    {
        if (!RootBounds.IsValid) return new(false, -1, Aabb3.Empty, float.PositiveInfinity);
        float rootDist = RootBounds.SignedDistanceTo(obstacle);
        if (!RootBounds.Overlaps(obstacle)) return new(false, -1, Aabb3.Empty, rootDist);

        float minClear = float.PositiveInfinity;
        foreach (var fn in FlangeNodes)
        {
            float fd = fn.Bounds.SignedDistanceTo(obstacle);
            if (!fn.Bounds.Overlaps(obstacle)) { if (fd < minClear) minClear = fd; continue; }
            bool useExc = excludeAdjacentInZone && fn.IsActiveAdjacent && activeContactExclusion is not null;
            if (useExc && IsAabbInsideExclusion(obstacle, activeContactExclusion!.Value)) continue;
            foreach (var cl in fn.Clusters)
            {
                if (!cl.Bounds.Overlaps(obstacle)) continue;
                foreach (var tri in cl.Triangles)
                {
                    if (!tri.Bounds.Overlaps(obstacle)) continue;
                    if (TriangleIntersectsAabb(tri.V0, tri.V1, tri.V2, obstacle))
                    {
                        var inter = tri.Bounds.Intersect(obstacle);
                        if (useExc && IsIntersectionInActiveContactZone(inter, activeContactExclusion!.Value, obstacle))
                            continue;
                        float pen = inter.IsValid ? -MathF.Min(inter.Max.X - inter.Min.X, MathF.Min(inter.Max.Y - inter.Min.Y, inter.Max.Z - inter.Min.Z)) : -0.1f;
                        return new(true, fn.FlangeId, inter, MathF.Min(-0.05f, pen));
                    }
                    float td = tri.Bounds.SignedDistanceTo(obstacle);
                    if (td < minClear) minClear = td;
                }
            }
        }
        return new(false, -1, Aabb3.Empty, minClear);
    }

    /// <summary>Detect self-collision between non-adjacent ParentSide vs ChildSide flanges (<c>kb/03 §2.1</c>).</summary>
    public HitResult QuerySelfCollision(float padMm)
    {
        var shrink = -MathF.Max(0.6f, padMm);
        foreach (var a in FlangeNodes)
        {
            if (!a.IsOnParentSide) continue;
            foreach (var b in FlangeNodes)
            {
                if (b.IsOnParentSide || (a.IsActiveAdjacent && b.IsActiveAdjacent)) continue;
                if (!a.Bounds.Overlaps(b.Bounds)) continue;
                foreach (var ca in a.Clusters)
                    foreach (var cb in b.Clusters)
                    {
                        if (!ca.Bounds.Overlaps(cb.Bounds)) continue;
                        foreach (var ta in ca.Triangles)
                        {
                            var taBox = ta.Bounds.Inflate(shrink);
                            if (!taBox.IsValid) continue;
                            foreach (var tb in cb.Triangles)
                            {
                                var tbBox = tb.Bounds.Inflate(shrink);
                                if (!tbBox.IsValid || !taBox.Overlaps(tbBox)) continue;
                                if (TriangleIntersectsAabb(ta.V0, ta.V1, ta.V2, tbBox) && TriangleIntersectsAabb(tb.V0, tb.V1, tb.V2, taBox))
                                    return new(true, b.FlangeId, taBox.Intersect(tbBox), -0.5f);
                            }
                        }
                    }
            }
        }
        return new(false, -1, Aabb3.Empty, float.PositiveInfinity);
    }

    private static bool IsAabbInsideExclusion(in Aabb3 box, in Aabb3 exc) =>
        box.Min.X >= exc.Min.X - 0.5f && box.Max.X <= exc.Max.X + 0.5f
        && box.Min.Y >= exc.Min.Y - 0.5f && box.Max.Y <= exc.Max.Y + 0.5f;

    private static bool IsIntersectionInActiveContactZone(in Aabb3 inter, in Aabb3 exc, in Aabb3 obs)
    {
        // Ignore overlap confined inside the V-die/V-nose contact exclusion zone;
        // also ignore die-shoulder top grazing (Y <= 0) while catching acute active-flange punch-body hits above exc.Max.Y!
        if (IsAabbInsideExclusion(inter, exc)) return true;
        return obs.Max.Y <= 0f && inter.Min.Y >= exc.Min.Y - 1.0f;
    }

    /// <summary>Exact 13-axis Akenine-Möller Separating Axis Theorem test for Triangle vs AABB.</summary>
    public static bool TriangleIntersectsAabb(Vector3 v0, Vector3 v1, Vector3 v2, in Aabb3 box)
    {
        Vector3 c = box.Center, e = box.HalfExtents;
        Vector3 a = v0 - c, b = v1 - c, d = v2 - c;
        Vector3 f0 = b - a, f1 = d - b, f2 = a - d;

        if (!AxisTest(new(0, -f0.Z, f0.Y), a, b, d, e) || !AxisTest(new(0, -f1.Z, f1.Y), a, b, d, e) || !AxisTest(new(0, -f2.Z, f2.Y), a, b, d, e)) return false;
        if (!AxisTest(new(f0.Z, 0, -f0.X), a, b, d, e) || !AxisTest(new(f1.Z, 0, -f1.X), a, b, d, e) || !AxisTest(new(f2.Z, 0, -f2.X), a, b, d, e)) return false;
        if (!AxisTest(new(-f0.Y, f0.X, 0), a, b, d, e) || !AxisTest(new(-f1.Y, f1.X, 0), a, b, d, e) || !AxisTest(new(-f2.Y, f2.X, 0), a, b, d, e)) return false;

        if (MathF.Max(a.X, MathF.Max(b.X, d.X)) < -e.X || MathF.Min(a.X, MathF.Min(b.X, d.X)) > e.X) return false;
        if (MathF.Max(a.Y, MathF.Max(b.Y, d.Y)) < -e.Y || MathF.Min(a.Y, MathF.Min(b.Y, d.Y)) > e.Y) return false;
        if (MathF.Max(a.Z, MathF.Max(b.Z, d.Z)) < -e.Z || MathF.Min(a.Z, MathF.Min(b.Z, d.Z)) > e.Z) return false;

        Vector3 n = Vector3.Cross(f0, f1);
        float r = e.X * MathF.Abs(n.X) + e.Y * MathF.Abs(n.Y) + e.Z * MathF.Abs(n.Z);
        return MathF.Abs(Vector3.Dot(n, a)) <= r;
    }

    private static bool AxisTest(Vector3 ax, Vector3 a, Vector3 b, Vector3 d, Vector3 e)
    {
        if (ax.LengthSquared() < 1e-10f) return true;
        float p0 = Vector3.Dot(a, ax), p1 = Vector3.Dot(b, ax), p2 = Vector3.Dot(d, ax);
        float r = e.X * MathF.Abs(ax.X) + e.Y * MathF.Abs(ax.Y) + e.Z * MathF.Abs(ax.Z);
        return MathF.Max(-MathF.Max(p0, MathF.Max(p1, p2)), MathF.Min(p0, MathF.Min(p1, p2))) <= r;
    }

    private static float GetComp(Vector3 v, int axis) => axis == 0 ? v.X : (axis == 1 ? v.Y : v.Z);
}
