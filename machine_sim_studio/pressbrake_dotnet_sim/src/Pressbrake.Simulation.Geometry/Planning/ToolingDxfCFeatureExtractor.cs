using Pressbrake.Contracts.Dto;

namespace Pressbrake.Simulation.Geometry.Planning;

/// <summary>
/// Pure .NET 10 concave-cavity <c>C-Feature</c> extractor from 2D punch polygon contours (<c>.DXF</c>/JSON)
/// and exact <c>P23_Duflou2005CIRP</c> interference-vs-recess clearance query (<c>kb/05 §2.1 &amp; T05-4</c>).
/// </summary>
public static class ToolingDxfCFeatureExtractor
{
    /// <summary>
    /// Extract gooseneck concave <c>C-Feature</c> cavities from a closed 2D punch contour in mm.
    /// Canonical tool frame: tip at <c>(X=0, Y=0)</c>, punch extends upward to <c>+Y = WorkingHeight</c>,
    /// <c>C-side = -1</c> faces operator (<c>-X</c>), <c>C-side = +1</c> faces backgauge (<c>+X</c>).
    /// </summary>
    public static IReadOnlyList<PunchCFeatureDto> ExtractFromContour2D(
        IReadOnlyList<Point2DDto> rawContour,
        out double workingHeightMm,
        out double bodyHalfWidthMm,
        out double tipAngleDeg)
    {
        ArgumentNullException.ThrowIfNull(rawContour);
        if (rawContour.Count < 3)
        {
            workingHeightMm = 120.0; bodyHalfWidthMm = 14.0; tipAngleDeg = 86.0;
            return [];
        }

        // Normalize so minimum Y (punch tip) sits at Y = 0 and tip X sits at X = 0
        double minY = rawContour.Min(p => p.YMm);
        double maxY = rawContour.Max(p => p.YMm);
        workingHeightMm = Math.Max(40.0, Math.Round(maxY - minY, 3));

        var tipPts = rawContour.Where(p => p.YMm <= minY + 1.5).ToArray();
        double tipX = tipPts.Length > 0 ? tipPts.Average(p => p.XMm) : 0.5 * (rawContour.Min(p => p.XMm) + rawContour.Max(p => p.XMm));
        var pts = rawContour.Select(p => new Point2DDto(p.XMm - tipX, p.YMm - minY)).ToArray();

        double minX = pts.Min(p => p.XMm), maxX = pts.Max(p => p.XMm);
        bodyHalfWidthMm = Math.Max(6.0, Math.Round(0.5 * (maxX - minX), 3));
        tipAngleDeg = EstimateTipAngleDeg(pts, workingHeightMm);

        // Slice horizontal scanlines across [10% .. 90%] of punch height to find concave X recesses above the lower V-nose
        int slices = 64;
        double yStart = Math.Min(10.0, workingHeightMm * 0.10);
        double yEnd = Math.Max(yStart + 10.0, workingHeightMm - Math.Min(14.0, workingHeightMm * 0.12));
        double[] leftX = new double[slices];
        double[] rightX = new double[slices];
        double[] yVals = new double[slices];

        for (int i = 0; i < slices; i++)
        {
            double y = yStart + (yEnd - yStart) * i / (slices - 1);
            yVals[i] = y;
            (leftX[i], rightX[i]) = SliceXSpan(pts, y);
        }

        // Locate lower V-nose outward shoulder (within lower max(22 mm, 28% of working height)) as reference for upper concave recess
        double noseCapY = Math.Min(workingHeightMm * 0.34, Math.Max(22.0, workingHeightMm * 0.28));
        int noseBandEnd = Math.Clamp((int)Math.Ceiling((noseCapY - yStart) / Math.Max(1.0, yEnd - yStart) * (slices - 1)), 2, slices / 3);
        int leftNoseIdx = 0, rightNoseIdx = 0;
        for (int i = 1; i < noseBandEnd; i++)
        {
            if (leftX[i] < leftX[leftNoseIdx]) leftNoseIdx = i;
            if (rightX[i] > rightX[rightNoseIdx]) rightNoseIdx = i;
        }
        var features = new List<PunchCFeatureDto>(2);

        // C-side = -1 (cavity cut inward from left/-X nose shoulder toward +X above y_nose)
        TryExtractSideRecess(yVals, leftX, leftNoseIdx + 1, leftX[leftNoseIdx], cSide: -1, features);
        // C-side = +1 (cavity cut inward from right/+X nose shoulder toward -X above y_nose)
        TryExtractSideRecess(yVals, rightX, rightNoseIdx + 1, rightX[rightNoseIdx], cSide: +1, features);
        return features;
    }

    /// <summary>
    /// Apply horizontal flip (<c>FlippedOrientation</c>) to a <c>C-Feature</c>: mirrors <c>X -> -X</c>,
    /// inverting both <c>CSide</c> and signed <c>CDepthMm</c>.
    /// </summary>
    public static PunchCFeatureDto ApplyFlip(PunchCFeatureDto f, bool flipped) =>
        flipped ? new PunchCFeatureDto(-f.CSide, -f.CDepthMm, f.CLowMm, f.CHighMm) : f;

    /// <summary>
    /// Exact <c>P23_Duflou2005CIRP</c> (<c>kb/05 §2.1 &amp; T05-4</c>) recess containment check:
    /// <c>[(C-side == -1) AND (C-depth >= X_max) AND (C-low &lt;= Y_min) AND (C-high >= Y_max)]</c>
    /// OR <c>[(C-side == +1) AND (C-depth &lt;= X_min) AND (C-low &lt;= Y_min) AND (C-high >= Y_max)]</c>.
    /// Coordinates <paramref name="relYMin"/>/<paramref name="relYMax"/> are relative to punch tip (<c>Y - punchTipY</c>).
    /// </summary>
    public static bool QueryCFeatureClears(
        PunchCFeatureDto rawFeature,
        bool flippedOrientation,
        double interferenceXMin,
        double interferenceXMax,
        double relYMin,
        double relYMax,
        double toleranceMm = 0.05)
    {
        var f = ApplyFlip(rawFeature, flippedOrientation);
        if (f.CLowMm > relYMin + toleranceMm || f.CHighMm < relYMax - toleranceMm)
            return false;
        if (f.CSide < 0)
            return f.CDepthMm >= interferenceXMax - toleranceMm;
        return f.CDepthMm <= interferenceXMin + toleranceMm;
    }

    private static void TryExtractSideRecess(
        double[] yVals, double[] sideX, int scanStartIdx, double noseShoulderRefX, int cSide, List<PunchCFeatureDto> output)
    {
        // A recess exists above the lower nose shoulder where the profile indents inward by >= 3.0 mm
        const double minIndentMm = 3.0;
        int bestStart = -1, bestEnd = -1, curStart = -1;
        for (int i = Math.Max(0, scanStartIdx); i < sideX.Length; i++)
        {
            double indent = cSide < 0 ? (sideX[i] - noseShoulderRefX) : (noseShoulderRefX - sideX[i]);
            if (indent >= minIndentMm)
            {
                if (curStart < 0) curStart = i;
                if (i - curStart >= bestEnd - bestStart) { bestStart = curStart; bestEnd = i; }
            }
            else
            {
                curStart = -1;
            }
        }
        if (bestStart < 0 || bestEnd - bestStart < 2) return;

        // Search candidate relative thresholds so rectangular steps keep 100% depth AND curved arc goosenecks preserve usable vertical cavity height
        double peakIndent = 0.0;
        for (int i = bestStart; i <= bestEnd; i++)
        {
            double ind = cSide < 0 ? (sideX[i] - noseShoulderRefX) : (noseShoulderRefX - sideX[i]);
            if (ind > peakIndent) peakIndent = ind;
        }
        int coreStart = bestStart, coreEnd = bestEnd;
        double bestArea = -1.0;
        foreach (double frac in new[] { 0.85, 0.72, 0.58, 0.45 })
        {
            double thresh = Math.Max(minIndentMm, frac * peakIndent);
            int sCur = -1, sBest = -1, eBest = -1;
            for (int i = bestStart; i <= bestEnd; i++)
            {
                double ind = cSide < 0 ? (sideX[i] - noseShoulderRefX) : (noseShoulderRefX - sideX[i]);
                if (ind >= thresh)
                {
                    if (sCur < 0) sCur = i;
                    if (i - sCur >= eBest - sBest) { sBest = sCur; eBest = i; }
                }
                else sCur = -1;
            }
            if (sBest < 0 || eBest - sBest < 2) continue;
            double hSpan = yVals[eBest] - yVals[sBest];
            if (hSpan < 8.0) continue;
            double dMin = cSide < 0 ? sideX[sBest..(eBest + 1)].Min() - noseShoulderRefX : noseShoulderRefX - sideX[sBest..(eBest + 1)].Max();
            double area = hSpan * Math.Max(0.0, dMin) * (frac >= 0.80 ? 1.08 : 1.0);
            if (area > bestArea) { bestArea = area; coreStart = sBest; coreEnd = eBest; }
        }

        double cDepth = cSide < 0
            ? sideX[coreStart..(coreEnd + 1)].Min()
            : sideX[coreStart..(coreEnd + 1)].Max();
        double cLow = Math.Round(yVals[coreStart], 2);
        double cHigh = Math.Round(yVals[coreEnd], 2);
        if (cHigh - cLow >= 8.0)
            output.Add(new PunchCFeatureDto(cSide, Math.Round(cDepth, 2), cLow, cHigh));
    }

    private static (double MinX, double MaxX) SliceXSpan(Point2DDto[] poly, double y)
    {
        double mn = double.PositiveInfinity, mx = double.NegativeInfinity;
        int n = poly.Length;
        for (int i = 0; i < n; i++)
        {
            var a = poly[i];
            var b = poly[(i + 1) % n];
            if ((a.YMm <= y && b.YMm > y) || (b.YMm <= y && a.YMm > y))
            {
                double t = (y - a.YMm) / (b.YMm - a.YMm);
                double x = a.XMm + t * (b.XMm - a.XMm);
                if (x < mn) mn = x;
                if (x > mx) mx = x;
            }
        }
        if (!double.IsFinite(mn))
        {
            mn = poly.Min(p => p.XMm);
            mx = poly.Max(p => p.XMm);
        }
        return (mn, mx);
    }

    private static double EstimateTipAngleDeg(Point2DDto[] pts, double h)
    {
        double probeY = Math.Min(14.0, h * 0.14);
        var (lx, rx) = SliceXSpan(pts, probeY);
        double halfW = Math.Max(0.5, 0.5 * (rx - lx));
        double deg = 2.0 * Math.Atan2(halfW, probeY) * (180.0 / Math.PI);
        return Math.Round(Math.Clamp(deg, 24.0, 90.0), 1);
    }
}
