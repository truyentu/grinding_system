using Pressbrake.Contracts.Dto;

namespace Pressbrake.Simulation.Geometry;

/// <summary>
/// Geometry helpers for <see cref="ToolDxfAndStlImporter"/>: strict closed-loop segment chaining,
/// canonical origin anchoring (<c>(0,0)</c> at punch tip or die V-mouth center), and real V-groove
/// opening/angle extraction from imported 2D <c>.DXF</c>/<c>.STL</c> die contours.
/// </summary>
internal static class ToolImportGeometryHelper
{
    public static IReadOnlyList<Point2DDto> AnchorOrigin(IReadOnlyList<Point2DDto> ccw, string kind)
    {
        double minY = ccw.Min(p => p.YMm), maxY = ccw.Max(p => p.YMm);
        double anchorX, anchorY;
        if (kind == "PUNCH")
        {
            anchorY = minY;
            if (Math.Abs(minY) <= 1e-3 && ccw.Any(p => Math.Abs(p.XMm) <= 1e-3 && Math.Abs(p.YMm) <= 1e-3))
                anchorX = 0.0;
            else
            {
                var tipPts = ccw.Where(p => p.YMm <= minY + 0.5).ToArray();
                double tipSpan = tipPts.Length > 0 ? tipPts.Max(p => p.XMm) - tipPts.Min(p => p.XMm) : 0.0;
                anchorX = tipPts.Length > 0 && tipSpan <= 4.0
                    ? tipPts.Average(p => p.XMm)
                    : (tipPts.Length > 0 ? tipPts.OrderBy(p => Math.Abs(p.XMm)).First().XMm : 0.5 * (ccw.Min(p => p.XMm) + ccw.Max(p => p.XMm)));
            }
        }
        else
        {
            anchorY = maxY;
            anchorX = DetectDieGrooveCenterX(ccw, minY, maxY);
        }
        return ccw.Select(p => new Point2DDto(Math.Round(p.XMm - anchorX, 4), Math.Round(p.YMm - anchorY, 4))).ToArray();
    }

    public static void MeasureDieGeometry(
        IReadOnlyList<Point2DDto> anchored,
        out double workingHeightMm,
        out double bodyHalfWidthMm,
        out double detectedVOpeningMm,
        out double detectedTipAngleDeg)
    {
        double minY = anchored.Min(p => p.YMm), maxY = anchored.Max(p => p.YMm);
        double minX = anchored.Min(p => p.XMm), maxX = anchored.Max(p => p.XMm);
        workingHeightMm = Math.Max(30.0, Math.Round(maxY - minY, 3));
        bodyHalfWidthMm = Math.Max(8.0, Math.Round(0.5 * (maxX - minX), 3));
        detectedVOpeningMm = Math.Round(Math.Max(6.0, bodyHalfWidthMm * 0.65), 1);
        detectedTipAngleDeg = 85.0;

        // Detect top V-groove pocket: interior vertex below top shoulder (y < maxY - 1.5) above bottom (y > minY + 2.0)
        // flanked by top shoulder vertices at y ≈ maxY (0.0)
        int apexIdx = FindDieGrooveApexIndex(anchored, minY, maxY);
        if (apexIdx < 0) return;

        var apex = anchored[apexIdx];
        double grooveDepth = maxY - apex.YMm;
        if (grooveDepth < 1.5) return;

        // Walk both directions along polygon from apex until reaching top face (y >= maxY - 0.5)
        var leftMouth = WalkToTopShoulder(anchored, apexIdx, +1, maxY);
        var rightMouth = WalkToTopShoulder(anchored, apexIdx, -1, maxY);
        if (leftMouth is { } lm && rightMouth is { } rm)
        {
            double vSpan = Math.Abs(rm.XMm - lm.XMm);
            if (vSpan >= 3.0 && vSpan <= (maxX - minX) * 0.95)
            {
                detectedVOpeningMm = Math.Round(vSpan, 2);
                double ang = 2.0 * Math.Atan2(0.5 * vSpan, grooveDepth) * (180.0 / Math.PI);
                detectedTipAngleDeg = Math.Round(Math.Clamp(ang, 15.0, 120.0), 1);
            }
        }
    }

    public static bool TryChainSegmentsToClosedLoop(List<(Point2DDto A, Point2DDto B)> segs, out List<Point2DDto> bestLoop)
    {
        bestLoop = [];
        var used = new bool[segs.Count];
        double bestArea = 0.0;
        const double joinTol = 0.25;

        for (int s = 0; s < segs.Count; s++)
        {
            if (used[s]) continue;
            used[s] = true;
            var chain = new List<Point2DDto> { segs[s].A, segs[s].B };
            bool closed = false;
            while (true)
            {
                var tail = chain[^1];
                int bestIdx = -1; bool rev = false; double bestD = joinTol;
                for (int j = 0; j < segs.Count; j++)
                {
                    if (used[j]) continue;
                    double dA = double.Hypot(segs[j].A.XMm - tail.XMm, segs[j].A.YMm - tail.YMm);
                    double dB = double.Hypot(segs[j].B.XMm - tail.XMm, segs[j].B.YMm - tail.YMm);
                    if (dA < bestD) { bestD = dA; bestIdx = j; rev = false; }
                    if (dB < bestD) { bestD = dB; bestIdx = j; rev = true; }
                }
                if (bestIdx < 0) break;
                used[bestIdx] = true;
                var nextPt = rev ? segs[bestIdx].A : segs[bestIdx].B;
                if (double.Hypot(nextPt.XMm - chain[0].XMm, nextPt.YMm - chain[0].YMm) <= joinTol && chain.Count >= 3)
                {
                    closed = true;
                    break;
                }
                chain.Add(nextPt);
            }
            if (!closed && double.Hypot(chain[^1].XMm - chain[0].XMm, chain[^1].YMm - chain[0].YMm) <= joinTol && chain.Count >= 4)
                closed = true;
            if (!closed) continue;

            var simplified = RemoveCollinearVertices(chain);
            if (simplified.Count >= 3)
            {
                double area = Math.Abs(ToolGeometryExtruder.ComputeSignedArea(simplified));
                if (area > bestArea) { bestArea = area; bestLoop = simplified; }
            }
        }
        return bestLoop.Count >= 3 && bestArea > 1.0;
    }

    private static double DetectDieGrooveCenterX(IReadOnlyList<Point2DDto> ccw, double minY, double maxY)
    {
        int apexIdx = FindDieGrooveApexIndex(ccw, minY, maxY);
        if (apexIdx >= 0) return ccw[apexIdx].XMm;
        return 0.5 * (ccw.Min(p => p.XMm) + ccw.Max(p => p.XMm));
    }

    private static int FindDieGrooveApexIndex(IReadOnlyList<Point2DDto> poly, double minY, double maxY)
    {
        double minX = poly.Min(p => p.XMm), maxX = poly.Max(p => p.XMm);
        double wallMargin = Math.Max(1.0, (maxX - minX) * 0.08);
        int bestIdx = -1;
        double deepestY = maxY;
        for (int i = 0; i < poly.Count; i++)
        {
            var p = poly[i];
            if (p.YMm < maxY - 1.5 && p.YMm > minY + 2.0 && p.XMm > minX + wallMargin && p.XMm < maxX - wallMargin)
            {
                var prev = poly[(i - 1 + poly.Count) % poly.Count];
                var next = poly[(i + 1) % poly.Count];
                // Local groove bottom: both neighbors rise toward top face or stay >= apex Y
                if (prev.YMm >= p.YMm - 0.1 && next.YMm >= p.YMm - 0.1 && p.YMm < deepestY)
                {
                    deepestY = p.YMm;
                    bestIdx = i;
                }
            }
        }
        return bestIdx;
    }

    private static Point2DDto? WalkToTopShoulder(IReadOnlyList<Point2DDto> poly, int startIdx, int dir, double maxY)
    {
        int n = poly.Count;
        for (int step = 1; step < n; step++)
        {
            var p = poly[(startIdx + dir * step + n) % n];
            if (p.YMm >= maxY - 0.5) return p;
        }
        return null;
    }

    public static List<Point2DDto> RemoveCollinearVertices(List<Point2DDto> pts)
    {
        var clean = new List<Point2DDto>(pts.Count);
        foreach (var p in pts)
            if (clean.Count == 0 || double.Hypot(p.XMm - clean[^1].XMm, p.YMm - clean[^1].YMm) > 1e-3) clean.Add(p);
        if (clean.Count > 1 && double.Hypot(clean[0].XMm - clean[^1].XMm, clean[0].YMm - clean[^1].YMm) <= 1e-3)
            clean.RemoveAt(clean.Count - 1);
        var res = new List<Point2DDto>(clean.Count);
        int n = clean.Count;
        for (int i = 0; i < n; i++)
        {
            var a = clean[(i - 1 + n) % n]; var b = clean[i]; var c = clean[(i + 1) % n];
            double cross = Math.Abs((b.XMm - a.XMm) * (c.YMm - b.YMm) - (b.YMm - a.YMm) * (c.XMm - b.XMm));
            double scale = double.Hypot(b.XMm - a.XMm, b.YMm - a.YMm) * double.Hypot(c.XMm - b.XMm, c.YMm - b.YMm);
            if (scale > 1e-8 && cross / scale > 1e-3) res.Add(b);
        }
        return res.Count >= 3 ? res : clean;
    }
}
