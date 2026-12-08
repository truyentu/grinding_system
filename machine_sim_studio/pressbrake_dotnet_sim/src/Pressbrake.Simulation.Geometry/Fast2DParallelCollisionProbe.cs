using System.Numerics;
using Aabb3 = Pressbrake.Simulation.Geometry.AabbBvh4Level.Aabb3;

namespace Pressbrake.Simulation.Geometry;

/// <summary>
/// Fast 2D XY-profile + Z-interval collision probe for parallel bend lines (<c>P14_Salem2017</c>,
/// <c>kb/03 §2.1</c>). Projects each rigid planar flange to its exact 2D cross-section segment
/// <c>(P0, P1)</c> inflated by <c>±t/2</c> and tests Liang-Barsky 2D segment-vs-AABB against all
/// 6 machine groups plus 2D segment-vs-segment self-intersection in <c>O(N_flanges)</c>.
/// </summary>
public static class Fast2DParallelCollisionProbe
{
    public readonly record struct Fast2DHit(
        bool HasCollision,
        string Group,
        int FlangeId,
        Aabb3 Interference,
        double MinClearanceMm);

    private readonly record struct FlangeSegment2D(
        int FlangeId,
        bool IsOnParentSide,
        bool IsActiveAdjacent,
        Vector2 A,
        Vector2 B,
        float ZMin,
        float ZMax,
        Aabb3 Bounds);

    public static Fast2DHit Probe(
        FoilKinematicsSolver.ReindexedFoilPose pose,
        PressbrakeMachineScene3D scene,
        double thicknessMm)
    {
        float pad = (float)Math.Max(0.15, 0.5 * thicknessMm);
        var segs = BuildFlangeSegments(pose.Flanges, pad);
        if (segs.Count == 0) return new(false, "NONE", -1, Aabb3.Empty, 99.0);

        double minClear = double.PositiveInfinity;
        var exc = scene.ActiveContactZone;

        foreach (var obs in scene.Obstacles)
        {
            var ob = obs.Bounds;
            var obPad = new Aabb3(ob.Min - new Vector3(pad, pad, 0f), ob.Max + new Vector3(pad, pad, 0f));
            foreach (var seg in segs)
            {
                if (seg.ZMax < ob.Min.Z || seg.ZMin > ob.Max.Z) continue;
                float d = seg.Bounds.SignedDistanceTo(ob);
                if (d < minClear) minClear = d;
                if (!seg.Bounds.Overlaps(ob)) continue;

                if (ClipSegment2DToBox(seg.A, seg.B, obPad.Min.X, obPad.Min.Y, obPad.Max.X, obPad.Max.Y, out var c0, out var c1))
                {
                    var inter = new Aabb3(
                        new(MathF.Min(c0.X, c1.X) - pad, MathF.Min(c0.Y, c1.Y) - pad, MathF.Max(seg.ZMin, ob.Min.Z)),
                        new(MathF.Max(c0.X, c1.X) + pad, MathF.Max(c0.Y, c1.Y) + pad, MathF.Min(seg.ZMax, ob.Max.Z)));
                    if (obs.ExcludeAdjacentInContactZone && seg.IsActiveAdjacent && IsInActiveContactZone(inter, exc, ob))
                        continue;
                    float pen = -MathF.Max(0.05f, MathF.Min(inter.Max.X - inter.Min.X, inter.Max.Y - inter.Min.Y));
                    return new(true, obs.Group, seg.FlangeId, inter, pen);
                }
            }
        }

        // Fast 2D segment-vs-segment SELF collision between non-adjacent ParentSide vs ChildSide flanges
        float selfMargin = MathF.Max(0.8f, pad * 1.2f);
        foreach (var a in segs)
        {
            if (!a.IsOnParentSide) continue;
            foreach (var b in segs)
            {
                if (b.IsOnParentSide || (a.IsActiveAdjacent && b.IsActiveAdjacent)) continue;
                if (a.ZMax < b.ZMin || a.ZMin > b.ZMax) continue;
                if (!a.Bounds.Overlaps(b.Bounds)) continue;
                if (Segments2DIntersectOrNear(a.A, a.B, b.A, b.B, selfMargin, out var hitPt))
                {
                    var inter = new Aabb3(
                        new(hitPt.X - pad, hitPt.Y - pad, MathF.Max(a.ZMin, b.ZMin)),
                        new(hitPt.X + pad, hitPt.Y + pad, MathF.Min(a.ZMax, b.ZMax)));
                    return new(true, "SELF", b.FlangeId, inter, -0.5);
                }
            }
        }

        return new(false, "NONE", -1, Aabb3.Empty, double.IsFinite(minClear) ? minClear : 99.0);
    }

    private static List<FlangeSegment2D> BuildFlangeSegments(
        IReadOnlyList<FoilKinematicsSolver.FoilWorldFlange> flanges, float pad)
    {
        var list = new List<FlangeSegment2D>(flanges.Count);
        foreach (var fl in flanges)
        {
            if (fl.WorldVertices.Length == 0) continue;
            float zMin = float.PositiveInfinity, zMax = float.NegativeInfinity;
            Vector2 mean = Vector2.Zero;
            for (int i = 0; i < fl.WorldVertices.Length; i++)
            {
                var v = fl.WorldVertices[i];
                if (v.Z < zMin) zMin = v.Z;
                if (v.Z > zMax) zMax = v.Z;
                mean += new Vector2(v.X, v.Y);
            }
            mean /= fl.WorldVertices.Length;

            // Find principal 2D flange axis from vertex furthest from centroid (exact for planar parallel flanges)
            Vector2 dir = Vector2.UnitX;
            float bestD2 = -1f;
            for (int i = 0; i < fl.WorldVertices.Length; i++)
            {
                var d = new Vector2(fl.WorldVertices[i].X, fl.WorldVertices[i].Y) - mean;
                float l2 = d.LengthSquared();
                if (l2 > bestD2) { bestD2 = l2; dir = l2 > 1e-8f ? Vector2.Normalize(d) : Vector2.UnitX; }
            }
            float sMin = float.PositiveInfinity, sMax = float.NegativeInfinity;
            Vector2 pMin = mean, pMax = mean;
            for (int i = 0; i < fl.WorldVertices.Length; i++)
            {
                var p = new Vector2(fl.WorldVertices[i].X, fl.WorldVertices[i].Y);
                float s = Vector2.Dot(p - mean, dir);
                if (s < sMin) { sMin = s; pMin = p; }
                if (s > sMax) { sMax = s; pMax = p; }
            }
            var box = new Aabb3(
                new(MathF.Min(pMin.X, pMax.X) - pad, MathF.Min(pMin.Y, pMax.Y) - pad, zMin),
                new(MathF.Max(pMin.X, pMax.X) + pad, MathF.Max(pMin.Y, pMax.Y) + pad, zMax));
            list.Add(new(fl.FlangeId, fl.IsOnParentSide, fl.IsActiveAdjacent, pMin, pMax, zMin, zMax, box));
        }
        return list;
    }

    private static bool IsInActiveContactZone(in Aabb3 inter, in Aabb3 exc, in Aabb3 obs)
    {
        if (inter.Min.X >= exc.Min.X - 0.5f && inter.Max.X <= exc.Max.X + 0.5f
            && inter.Min.Y >= exc.Min.Y - 0.5f && inter.Max.Y <= exc.Max.Y + 0.5f)
            return true;
        return obs.Max.Y <= 0f && inter.Min.Y >= exc.Min.Y - 1.0f;
    }

    private static bool ClipSegment2DToBox(
        Vector2 p0, Vector2 p1, float minX, float minY, float maxX, float maxY, out Vector2 c0, out Vector2 c1)
    {
        Vector2 d = p1 - p0;
        float t0 = 0f, t1 = 1f;
        if (!Slab(d.X, p0.X, minX, maxX, ref t0, ref t1) || !Slab(d.Y, p0.Y, minY, maxY, ref t0, ref t1))
        {
            c0 = c1 = Vector2.Zero;
            return false;
        }
        c0 = p0 + d * t0;
        c1 = p0 + d * t1;
        return true;
    }

    private static bool Slab(float dir, float orig, float mn, float mx, ref float t0, ref float t1)
    {
        if (MathF.Abs(dir) < 1e-8f) return orig >= mn && orig <= mx;
        float inv = 1f / dir;
        float a = (mn - orig) * inv, b = (mx - orig) * inv;
        if (a > b) (a, b) = (b, a);
        t0 = MathF.Max(t0, a);
        t1 = MathF.Min(t1, b);
        return t0 <= t1;
    }

    private static bool Segments2DIntersectOrNear(Vector2 a0, Vector2 a1, Vector2 b0, Vector2 b1, float tol, out Vector2 pt)
    {
        // Shrink both segments slightly at endpoints to avoid false hits at shared bend vertices
        Vector2 da = a1 - a0, db = b1 - b0;
        float la = da.Length(), lb = db.Length();
        if (la <= 2f * tol || lb <= 2f * tol) { pt = Vector2.Zero; return false; }
        Vector2 p0 = a0 + da * (tol / la), p1 = a1 - da * (tol / la);
        Vector2 q0 = b0 + db * (tol / lb), q1 = b1 - db * (tol / lb);
        Vector2 r = p1 - p0, s = q1 - q0;
        float denom = r.X * s.Y - r.Y * s.X;
        if (MathF.Abs(denom) > 1e-6f)
        {
            Vector2 qp = q0 - p0;
            float t = (qp.X * s.Y - qp.Y * s.X) / denom;
            float u = (qp.X * r.Y - qp.Y * r.X) / denom;
            if (t >= 0f && t <= 1f && u >= 0f && u <= 1f) { pt = p0 + r * t; return true; }
        }
        pt = Vector2.Zero;
        return false;
    }
}
