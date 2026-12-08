using Pressbrake.Contracts.Dto;

namespace Pressbrake.Simulation.Geometry;

public static class PolygonCollision2D
{
    public static bool TrySegmentIntersection(
        Point2DDto a1, Point2DDto a2, Point2DDto b1, Point2DDto b2, double clearanceEpsMm, out Point2DDto contactPoint)
    {
        ArgumentNullException.ThrowIfNull(a1); ArgumentNullException.ThrowIfNull(a2);
        ArgumentNullException.ThrowIfNull(b1); ArgumentNullException.ThrowIfNull(b2);
        if (!double.IsFinite(clearanceEpsMm) || clearanceEpsMm < 0.0)
            throw new ArgumentOutOfRangeException(nameof(clearanceEpsMm), clearanceEpsMm, "Clearance tolerance must be finite and >= 0.");

        double hrx = 0.5 * a2.XMm - 0.5 * a1.XMm, hry = 0.5 * a2.YMm - 0.5 * a1.YMm, hLenR = Hypot(hrx, hry);
        double hsx = 0.5 * b2.XMm - 0.5 * b1.XMm, hsy = 0.5 * b2.YMm - 0.5 * b1.YMm, hLenS = Hypot(hsx, hsy);

        if (hLenR > 0.0 && hLenS > 0.0)
        {
            double ux = hrx / hLenR, uy = hry / hLenR;
            double vx = hsx / hLenS, vy = hsy / hLenS;
            double sinTheta = ux * vy - uy * vx;
            double hqx = 0.5 * b1.XMm - 0.5 * a1.XMm, hqy = 0.5 * b1.YMm - 0.5 * a1.YMm;

            if (Math.Abs(sinTheta) > 1e-12)
            {
                double t = ((hqx / hLenR) * vy - (hqy / hLenR) * vx) / sinTheta;
                double u = ((hqx / hLenS) * uy - (hqy / hLenS) * ux) / sinTheta;
                if (t is >= 0.0 and <= 1.0 && u is >= 0.0 and <= 1.0)
                {
                    contactPoint = Lerp(a1, a2, t);
                    return true;
                }
            }
            else
            {
                double t1 = (hqx / hLenR) * ux + (hqy / hLenR) * uy;
                double hq2x = 0.5 * b2.XMm - 0.5 * a1.XMm, hq2y = 0.5 * b2.YMm - 0.5 * a1.YMm;
                double t2 = (hq2x / hLenR) * ux + (hq2y / hLenR) * uy;
                double overlapLo = Math.Max(0.0, Math.Min(t1, t2)), overlapHi = Math.Min(1.0, Math.Max(t1, t2));
                if (overlapHi >= overlapLo)
                {
                    var pALo = Lerp(a1, a2, overlapLo); var pBLo = ClosestPointOnSegment(pALo, b1, b2);
                    var pAHi = Lerp(a1, a2, overlapHi); var pBHi = ClosestPointOnSegment(pAHi, b1, b2);
                    double dLo = SignedNormalOffset(pALo, pBLo, -uy, ux);
                    double dHi = SignedNormalOffset(pAHi, pBHi, -uy, ux);
                    if ((dLo <= 0.0 && dHi >= 0.0) || (dLo >= 0.0 && dHi <= 0.0))
                    {
                        double denom = dHi - dLo;
                        double frac = denom == 0.0 ? 0.5 : Math.Clamp(-dLo / denom, 0.0, 1.0);
                        var pAZ = Lerp(a1, a2, overlapLo + frac * (overlapHi - overlapLo));
                        var pBZ = ClosestPointOnSegment(pAZ, b1, b2);
                        if (PointDistance(pAZ, pBZ) <= clearanceEpsMm + 1e-12)
                        {
                            contactPoint = Midpoint(pAZ, pBZ);
                            return true;
                        }
                    }

                    var pAMid = Lerp(a1, a2, 0.5 * overlapLo + 0.5 * overlapHi);
                    var pBMid = ClosestPointOnSegment(pAMid, b1, b2);
                    if (PointDistance(pAMid, pBMid) <= clearanceEpsMm + 1e-12)
                    {
                        contactPoint = Midpoint(pAMid, pBMid);
                        return true;
                    }
                }
            }
        }

        Span<(Point2DDto A, Point2DDto B)> candidates =
        [
            (a1, ClosestPointOnSegment(a1, b1, b2)),
            (a2, ClosestPointOnSegment(a2, b1, b2)),
            (ClosestPointOnSegment(b1, a1, a2), b1),
            (ClosestPointOnSegment(b2, a1, a2), b2)
        ];

        double bestDist = double.PositiveInfinity;
        var best = candidates[0];
        for (int i = 0; i < candidates.Length; i++)
        {
            double d = PointDistance(candidates[i].A, candidates[i].B);
            if (d < bestDist) { bestDist = d; best = candidates[i]; }
        }

        if (bestDist <= clearanceEpsMm + 1e-12)
        {
            contactPoint = Midpoint(best.A, best.B);
            return true;
        }

        contactPoint = new Point2DDto(0.0, 0.0);
        return false;
    }

    public static bool IsPointStrictlyInsidePolygon(Point2DDto point, IReadOnlyList<Point2DDto> polygon, double epsMm)
    {
        ArgumentNullException.ThrowIfNull(point);
        ArgumentNullException.ThrowIfNull(polygon);
        if (!double.IsFinite(epsMm) || epsMm < 0.0)
            throw new ArgumentOutOfRangeException(nameof(epsMm), epsMm, "Polygon boundary tolerance must be finite and >= 0.");
        ValidateVertices(polygon, nameof(polygon));
        if (polygon.Count < 3) return false;

        int n = polygon.Count;
        for (int i = 0; i < n; i++)
            if (PointDistance(point, ClosestPointOnSegment(point, polygon[i], polygon[(i + 1) % n])) <= epsMm + 1e-12)
                return false;

        bool inside = false;
        for (int i = 0, j = n - 1; i < n; j = i++)
        {
            var vi = polygon[i];
            var vj = polygon[j];
            if ((vi.YMm > point.YMm) != (vj.YMm > point.YMm))
            {
                var low = vi.YMm < vj.YMm ? vi : vj;
                var high = vi.YMm < vj.YMm ? vj : vi;
                double xIntersect = low.XMm + (point.YMm - low.YMm) / (high.YMm - low.YMm) * (high.XMm - low.XMm);
                if (point.XMm < xIntersect) inside = !inside;
            }
        }
        return inside;
    }

    public static bool FindPolygonCollision(
        Polygon2DDto polyA, Polygon2DDto polyB, double penetrationToleranceMm, out Point2DDto contactPoint)
    {
        ArgumentNullException.ThrowIfNull(polyA);
        ArgumentNullException.ThrowIfNull(polyB);
        if (!double.IsFinite(penetrationToleranceMm) || penetrationToleranceMm < 0.0)
            throw new ArgumentOutOfRangeException(nameof(penetrationToleranceMm), penetrationToleranceMm, "Penetration tolerance must be finite and >= 0.");

        contactPoint = new Point2DDto(0.0, 0.0);
        var ptsA = polyA.Points;
        var ptsB = polyB.Points;
        ValidateVertices(ptsA, nameof(polyA));
        ValidateVertices(ptsB, nameof(polyB));
        if (ptsA.Count < 3 || ptsB.Count < 3) return false;

        var (minAx, maxAx, minAy, maxAy) = ComputeBounds(ptsA);
        var (minBx, maxBx, minBy, maxBy) = ComputeBounds(ptsB);
        double ovMinX = Math.Max(minAx, minBx), ovMaxX = Math.Min(maxAx, maxBx);
        double ovMinY = Math.Max(minAy, minBy), ovMaxY = Math.Min(maxAy, maxBy);
        if (ovMaxX <= ovMinX + penetrationToleranceMm || ovMaxY <= ovMinY + penetrationToleranceMm)
            return false;

        for (int i = 0; i < ptsA.Count; i++)
            if (IsPointStrictlyInsidePolygon(ptsA[i], ptsB, penetrationToleranceMm)) { contactPoint = ptsA[i]; return true; }
        for (int i = 0; i < ptsB.Count; i++)
            if (IsPointStrictlyInsidePolygon(ptsB[i], ptsA, penetrationToleranceMm)) { contactPoint = ptsB[i]; return true; }

        return HasPenetratingEdgeChord(ptsA, ptsB, penetrationToleranceMm, out contactPoint)
            || HasPenetratingEdgeChord(ptsB, ptsA, penetrationToleranceMm, out contactPoint)
            || HasInteriorSlabWitness(ptsA, ptsB, ovMinX, ovMaxX, penetrationToleranceMm, out contactPoint);
    }

    private static bool HasInteriorSlabWitness(
        IReadOnlyList<Point2DDto> ptsA, IReadOnlyList<Point2DDto> ptsB, double ovMinX, double ovMaxX, double tolMm, out Point2DDto contactPoint)
    {
        var xs = new List<double>(ptsA.Count + ptsB.Count + 2) { ovMinX, ovMaxX };
        for (int i = 0; i < ptsA.Count; i++) if (ptsA[i].XMm > ovMinX && ptsA[i].XMm < ovMaxX) xs.Add(ptsA[i].XMm);
        for (int i = 0; i < ptsB.Count; i++) if (ptsB[i].XMm > ovMinX && ptsB[i].XMm < ovMaxX) xs.Add(ptsB[i].XMm);
        xs.Sort();

        double halfTol = 0.5 * tolMm;
        var ysA = new List<double>(8);
        var ysB = new List<double>(8);
        for (int k = 0; k < xs.Count - 1; k++)
        {
            double x0 = xs[k], x1 = xs[k + 1];
            if (x1 - x0 <= 1e-9) continue;
            double xMid = 0.5 * x0 + 0.5 * x1;
            CollectVerticalCuts(ptsA, xMid, ysA);
            CollectVerticalCuts(ptsB, xMid, ysB);
            for (int r = 0; r + 1 < ysA.Count; r += 2)
            {
                for (int s = 0; s + 1 < ysB.Count; s += 2)
                {
                    double lo = Math.Max(ysA[r], ysB[s]), hi = Math.Min(ysA[r + 1], ysB[s + 1]);
                    if (hi <= lo + tolMm) continue;
                    var pt = new Point2DDto(xMid, 0.5 * lo + 0.5 * hi);
                    if (IsPointStrictlyInsidePolygon(pt, ptsA, halfTol) && IsPointStrictlyInsidePolygon(pt, ptsB, halfTol))
                    {
                        contactPoint = pt;
                        return true;
                    }
                }
            }
        }

        contactPoint = new Point2DDto(0.0, 0.0);
        return false;
    }

    private static void CollectVerticalCuts(IReadOnlyList<Point2DDto> poly, double x, List<double> ys)
    {
        ys.Clear();
        int n = poly.Count;
        for (int i = 0, j = n - 1; i < n; j = i++)
        {
            var vi = poly[i];
            var vj = poly[j];
            if ((vi.XMm > x) != (vj.XMm > x))
            {
                var low = vi.XMm < vj.XMm ? vi : vj;
                var high = vi.XMm < vj.XMm ? vj : vi;
                ys.Add(low.YMm + (x - low.XMm) / (high.XMm - low.XMm) * (high.YMm - low.YMm));
            }
        }
        ys.Sort();
    }

    private static bool HasPenetratingEdgeChord(
        IReadOnlyList<Point2DDto> edgeSource, IReadOnlyList<Point2DDto> targetPoly, double tolMm, out Point2DDto contactPoint)
    {
        var cuts = new List<double>(8);
        int nA = edgeSource.Count, nB = targetPoly.Count;
        for (int i = 0; i < nA; i++)
        {
            var a1 = edgeSource[i];
            var a2 = edgeSource[(i + 1) % nA];
            double hrx = 0.5 * a2.XMm - 0.5 * a1.XMm, hry = 0.5 * a2.YMm - 0.5 * a1.YMm, hLenR = Hypot(hrx, hry);
            if (hLenR <= 1e-12) continue;
            double ux = hrx / hLenR, uy = hry / hLenR;

            cuts.Clear(); cuts.Add(0.0); cuts.Add(1.0);
            for (int j = 0; j < nB; j++)
            {
                var b1 = targetPoly[j];
                var b2 = targetPoly[(j + 1) % nB];
                double hsx = 0.5 * b2.XMm - 0.5 * b1.XMm, hsy = 0.5 * b2.YMm - 0.5 * b1.YMm, hLenS = Hypot(hsx, hsy);
                if (hLenS > 1e-12)
                {
                    double vx = hsx / hLenS, vy = hsy / hLenS;
                    double sinTheta = ux * vy - uy * vx;
                    if (Math.Abs(sinTheta) > 1e-12)
                    {
                        double hqx = 0.5 * b1.XMm - 0.5 * a1.XMm, hqy = 0.5 * b1.YMm - 0.5 * a1.YMm;
                        double t = ((hqx / hLenR) * vy - (hqy / hLenR) * vx) / sinTheta;
                        double u = ((hqx / hLenS) * uy - (hqy / hLenS) * ux) / sinTheta;
                        if (t is >= -1e-7 and <= 1.0 + 1e-7 && u is >= -1e-7 and <= 1.0 + 1e-7)
                            cuts.Add(Math.Clamp(t, 0.0, 1.0));
                    }
                }
                AddProjectedEndpointCut(a1, a2, hLenR, ux, uy, b1, cuts);
                AddProjectedEndpointCut(a1, a2, hLenR, ux, uy, b2, cuts);
            }

            cuts.Sort();
            for (int k = 0; k < cuts.Count - 1; k++)
            {
                double t0 = cuts[k], t1 = cuts[k + 1];
                if (t1 - t0 <= 1e-7) continue;
                ReadOnlySpan<double> samples = [0.5 * (t0 + t1), t0 + 0.25 * (t1 - t0), t0 + 0.75 * (t1 - t0)];
                for (int s = 0; s < samples.Length; s++)
                {
                    var probe = Lerp(a1, a2, samples[s]);
                    if (IsPointStrictlyInsidePolygon(probe, targetPoly, tolMm)) { contactPoint = probe; return true; }
                }
            }
        }

        contactPoint = new Point2DDto(0.0, 0.0);
        return false;
    }

    private static void AddProjectedEndpointCut(Point2DDto a1, Point2DDto a2, double hLenR, double ux, double uy, Point2DDto p, List<double> cuts)
    {
        double hpx = 0.5 * p.XMm - 0.5 * a1.XMm, hpy = 0.5 * p.YMm - 0.5 * a1.YMm;
        double t = (hpx / hLenR) * ux + (hpy / hLenR) * uy;
        if (t is >= 0.0 and <= 1.0 && PointDistance(Lerp(a1, a2, t), p) <= 1e-5) cuts.Add(t);
    }

    private static void ValidateVertices(IReadOnlyList<Point2DDto> pts, string paramName)
    {
        for (int i = 0; i < pts.Count; i++)
            if (pts[i] is null) throw new ArgumentException("Polygon vertex cannot be null.", paramName);
    }

    private static (double MinX, double MaxX, double MinY, double MaxY) ComputeBounds(IReadOnlyList<Point2DDto> pts)
    {
        double minX = pts[0].XMm, maxX = minX, minY = pts[0].YMm, maxY = minY;
        for (int i = 1; i < pts.Count; i++)
        {
            double x = pts[i].XMm, y = pts[i].YMm;
            if (x < minX) minX = x; else if (x > maxX) maxX = x;
            if (y < minY) minY = y; else if (y > maxY) maxY = y;
        }
        return (minX, maxX, minY, maxY);
    }

    private static Point2DDto ClosestPointOnSegment(Point2DDto p, Point2DDto s1, Point2DDto s2)
    {
        double hdx = 0.5 * s2.XMm - 0.5 * s1.XMm, hdy = 0.5 * s2.YMm - 0.5 * s1.YMm, hLen = Hypot(hdx, hdy);
        if (hLen == 0.0) return s1;
        double ux = hdx / hLen, uy = hdy / hLen;
        double hpx = 0.5 * p.XMm - 0.5 * s1.XMm, hpy = 0.5 * p.YMm - 0.5 * s1.YMm;
        return Lerp(s1, s2, Math.Clamp((hpx / hLen) * ux + (hpy / hLen) * uy, 0.0, 1.0));
    }

    private static double SignedNormalOffset(Point2DDto a, Point2DDto b, double nx, double ny)
        => 2.0 * ((0.5 * b.XMm - 0.5 * a.XMm) * nx + (0.5 * b.YMm - 0.5 * a.YMm) * ny);

    private static Point2DDto Lerp(Point2DDto a, Point2DDto b, double t)
        => new((1.0 - t) * a.XMm + t * b.XMm, (1.0 - t) * a.YMm + t * b.YMm);

    private static Point2DDto Midpoint(Point2DDto a, Point2DDto b) => new(0.5 * a.XMm + 0.5 * b.XMm, 0.5 * a.YMm + 0.5 * b.YMm);

    private static double PointDistance(Point2DDto a, Point2DDto b)
    {
        double dx = a.XMm - b.XMm, dy = a.YMm - b.YMm;
        return double.IsInfinity(dx) || double.IsInfinity(dy)
            ? 2.0 * Hypot(0.5 * a.XMm - 0.5 * b.XMm, 0.5 * a.YMm - 0.5 * b.YMm)
            : Hypot(dx, dy);
    }

    private static double Hypot(double dx, double dy)
    {
        double ax = Math.Abs(dx), ay = Math.Abs(dy), hi = Math.Max(ax, ay);
        if (hi == 0.0) return 0.0;
        double r = Math.Min(ax, ay) / hi;
        return hi * Math.Sqrt(1.0 + r * r);
    }
}
