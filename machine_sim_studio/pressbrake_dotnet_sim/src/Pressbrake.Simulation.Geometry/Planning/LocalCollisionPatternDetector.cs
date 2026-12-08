using System.Numerics;
using Pressbrake.Contracts.Dto;

namespace Pressbrake.Simulation.Geometry.Planning;

/// <summary>
/// Recognizes the 5 local collision patterns (<c>P23_Duflou2005CIRP</c>, <c>kb/05 §2.1</c>) on a
/// <see cref="FoilHingeTreeDto"/>: <c>Z</c>, <c>U</c>, <c>Inner face</c>, <c>Ω (Omega)</c>, and
/// <c>Hidden corner</c> (4-wall boxes), plus detects inner box width <c>W_box</c> for Horn segmentation.
/// </summary>
public static class LocalCollisionPatternDetector
{
    public const string PatternZ = "PATTERN_Z";
    public const string PatternU = "PATTERN_U";
    public const string PatternInner = "PATTERN_INNER";
    public const string PatternOmega = "PATTERN_OMEGA";
    public const string PatternHiddenCorner = "PATTERN_HIDDEN_CORNER";

    public sealed record BendPatternInfo(
        string BendId,
        IReadOnlyList<string> Patterns,
        double? EnclosingBoxWidthMm,
        bool NeedsGooseneck,
        bool NeedsNarrowDie,
        bool NeedsHorns);

    public sealed record PartPatternSummary(
        IReadOnlyList<string> AllPatterns,
        IReadOnlyDictionary<string, BendPatternInfo> ByBendId,
        bool IsFourWallBox);

    public static PartPatternSummary Analyze(FoilHingeTreeDto tree)
    {
        ArgumentNullException.ThrowIfNull(tree);
        var flangeSpanById = ComputeFlangeSpans(tree);
        var byFlange = new Dictionary<int, List<FoilHingeJointDto>>();
        foreach (var h in tree.Hinges)
        {
            if (!byFlange.TryGetValue(h.ParentFlangeId, out var lp)) byFlange[h.ParentFlangeId] = lp = [];
            lp.Add(h);
            if (!byFlange.TryGetValue(h.ChildFlangeId, out var lc)) byFlange[h.ChildFlangeId] = lc = [];
            lc.Add(h);
        }

        var patternsPerBend = tree.Hinges.ToDictionary(h => h.BendId, _ => new HashSet<string>(StringComparer.Ordinal), StringComparer.Ordinal);
        var boxWidthPerBend = new Dictionary<string, double?>(StringComparer.Ordinal);

        // 1. Pairwise adjacent bends sharing a flange: Z (α*β < 0), U (α*β > 0), Hidden Corner (non-parallel <= 90°)
        foreach (var (flangeId, adj) in byFlange)
        {
            if (adj.Count < 2) continue;
            var span = flangeSpanById.GetValueOrDefault(flangeId);
            for (int i = 0; i < adj.Count; i++)
            {
                for (int j = i + 1; j < adj.Count; j++)
                {
                    var a = adj[i];
                    var b = adj[j];
                    var axA = SafeUnit2D(a.HingeAxisFlat);
                    var axB = SafeUnit2D(b.HingeAxisFlat);
                    double absDot = Math.Abs(Vector2.Dot(axA, axB));

                    if (absDot >= 0.985)
                    {
                        // Parallel adjacent bends
                        int prod = a.DirectionSign * b.DirectionSign;
                        double dist = DistanceBetweenHinges(a, b);
                        if (prod < 0)
                        {
                            // Opposite directions -> Z-pattern (die/table pre-bend clearance risk)
                            patternsPerBend[a.BendId].Add(PatternZ);
                            patternsPerBend[b.BendId].Add(PatternZ);
                        }
                        else if (prod > 0 && dist <= 130.0)
                        {
                            // Same direction across compact web -> U / return-flange pattern (punch-back risk)
                            patternsPerBend[a.BendId].Add(PatternU);
                            patternsPerBend[b.BendId].Add(PatternU);
                        }
                    }
                    else
                    {
                        // Non-parallel bends on same base flange with same bend sign -> Hidden corner / Box wall!
                        if (a.DirectionSign == b.DirectionSign)
                        {
                            patternsPerBend[a.BendId].Add(PatternHiddenCorner);
                            patternsPerBend[b.BendId].Add(PatternHiddenCorner);
                        }
                    }
                }
            }

            // Detect 4-wall box inner clearance width for bends attached to base web with orthogonal neighbors
            if (adj.Count >= 3 && !tree.AllBendsParallel)
            {
                foreach (var h in adj)
                {
                    double wallSpan = MeasurePerpendicularBoxWidth(h, adj, span);
                    if (wallSpan > 20.0)
                        boxWidthPerBend[h.BendId] = Math.Round(wallSpan, 2);
                }
            }
        }

        // 2. Omega (Ω) / Hat-Channel detection: >= 3 parallel bends having both Z-transitions and a U-interior
        var parallelChain = tree.Hinges.Where(h => tree.AllBendsParallel).OrderBy(h => h.BendOrder).ToArray();
        if (parallelChain.Length >= 4)
        {
            bool hasNeg = false, hasPos = false;
            for (int k = 0; k + 1 < parallelChain.Length; k++)
            {
                if (parallelChain[k].DirectionSign * parallelChain[k + 1].DirectionSign < 0) hasNeg = true;
                else hasPos = true;
            }
            if (hasNeg && hasPos)
                foreach (var h in parallelChain) patternsPerBend[h.BendId].Add(PatternOmega);
        }

        // 3. Inner face / window bend detection: bend line significantly shorter than host flange along hinge axis
        foreach (var h in tree.Hinges)
        {
            if (flangeSpanById.TryGetValue(h.ParentFlangeId, out var hostSpan))
            {
                double hostAlongHinge = MeasureSpanAlongAxis(tree, h.ParentFlangeId, SafeUnit2D(h.HingeAxisFlat));
                if (hostAlongHinge > h.BendLengthMm + 25.0 && h.BendLengthMm < 0.72 * hostAlongHinge)
                    patternsPerBend[h.BendId].Add(PatternInner);
            }
        }

        // 4. Deep return chain (3+ parallel same-sign bends like L4_05) also needs gooseneck
        if (parallelChain.Length >= 3 && parallelChain.All(h => h.DirectionSign == parallelChain[0].DirectionSign))
            foreach (var h in parallelChain) patternsPerBend[h.BendId].Add(PatternU);

        var all = new SortedSet<string>(StringComparer.Ordinal);
        var byBend = new Dictionary<string, BendPatternInfo>(StringComparer.Ordinal);
        foreach (var h in tree.Hinges)
        {
            var pList = patternsPerBend[h.BendId].OrderBy(x => x, StringComparer.Ordinal).ToArray();
            foreach (var p in pList) all.Add(p);
            bool needGoose = pList.Contains(PatternU) || pList.Contains(PatternOmega);
            bool needNarrowDie = pList.Contains(PatternZ) || pList.Contains(PatternOmega);
            bool needHorns = pList.Contains(PatternHiddenCorner) || pList.Contains(PatternInner);
            boxWidthPerBend.TryGetValue(h.BendId, out double? wBox);
            byBend[h.BendId] = new BendPatternInfo(h.BendId, pList, wBox, needGoose, needNarrowDie, needHorns);
        }

        bool is4WallBox = !tree.AllBendsParallel && all.Contains(PatternHiddenCorner) && tree.Hinges.Count >= 4;
        return new PartPatternSummary([.. all], byBend, is4WallBox);
    }

    private static double MeasurePerpendicularBoxWidth(
        FoilHingeJointDto h, List<FoilHingeJointDto> siblings, (double WidthX, double HeightY) span)
    {
        var ax = SafeUnit2D(h.HingeAxisFlat);
        // Find opposing orthogonal walls flanking h along its axis
        var orth = siblings.Where(o => o.BendId != h.BendId && Math.Abs(Vector2.Dot(ax, SafeUnit2D(o.HingeAxisFlat))) < 0.25).ToArray();
        if (orth.Length >= 2)
        {
            var projs = orth.Select(o => Vector2.Dot(new((float)o.HingeOriginFlat.X, (float)o.HingeOriginFlat.Y), ax)).OrderBy(x => x).ToArray();
            double d = Math.Abs(projs[^1] - projs[0]);
            if (d >= 20.0) return d;
        }
        return Math.Max(h.BendLengthMm + 6.0, Math.Min(span.WidthX, span.HeightY));
    }

    private static double MeasureSpanAlongAxis(FoilHingeTreeDto tree, int flangeId, Vector2 ax)
    {
        var fl = tree.Flanges.FirstOrDefault(f => f.FlangeId == flangeId);
        if (fl is null || fl.FlatVertices.Count == 0) return 0.0;
        double mn = double.PositiveInfinity, mx = double.NegativeInfinity;
        foreach (var v in fl.FlatVertices)
        {
            double s = v.X * ax.X + v.Y * ax.Y;
            if (s < mn) mn = s;
            if (s > mx) mx = s;
        }
        return double.IsFinite(mn) ? mx - mn : 0.0;
    }

    private static Dictionary<int, (double WidthX, double HeightY)> ComputeFlangeSpans(FoilHingeTreeDto tree)
    {
        var map = new Dictionary<int, (double, double)>(tree.Flanges.Count);
        foreach (var fl in tree.Flanges)
        {
            if (fl.FlatVertices.Count == 0) { map[fl.FlangeId] = (0, 0); continue; }
            double dx = fl.FlatVertices.Max(v => v.X) - fl.FlatVertices.Min(v => v.X);
            double dy = fl.FlatVertices.Max(v => v.Y) - fl.FlatVertices.Min(v => v.Y);
            map[fl.FlangeId] = (dx, dy);
        }
        return map;
    }

    private static double DistanceBetweenHinges(FoilHingeJointDto a, FoilHingeJointDto b)
    {
        var ax = SafeUnit2D(a.HingeAxisFlat);
        var perp = new Vector2(-ax.Y, ax.X);
        var diff = new Vector2((float)(b.HingeOriginFlat.X - a.HingeOriginFlat.X), (float)(b.HingeOriginFlat.Y - a.HingeOriginFlat.Y));
        return Math.Abs(Vector2.Dot(diff, perp));
    }

    private static Vector2 SafeUnit2D(Vec3Dto v)
    {
        var d = new Vector2((float)v.X, (float)v.Y);
        return d.LengthSquared() > 1e-8f ? Vector2.Normalize(d) : Vector2.UnitY;
    }
}
