using System.Globalization;
using System.Numerics;
using System.Text.RegularExpressions;
using Pressbrake.Contracts.Dto;

namespace Pressbrake.Simulation.Geometry;

/// <summary>
/// Pure C# ISO-10303-21 (.STEP/.STP) B-Rep sheet-metal recognizer and neutral-axis flat-pattern
/// unfolder (<c>UP-01</c> / <c>GB-02</c>). Supports single- and multi-axis sheet-metal trees,
/// exact acute &amp; obtuse bend angles (<c>0°..180°</c>), and fails closed with
/// <see cref="StepUnfoldResultDto.NonSheetMetalErrorCode"/> (<c>ERR_NON_SHEET_METAL</c>) on non-sheet solids.
/// </summary>
public static partial class StepSheetMetalUnfolder
{
    public const string InvalidStepErrorCode = "ERR_INVALID_STEP_GEOMETRY";
    private static readonly Regex EntityRx = new(@"#(\d+)\s*=\s*([^;]+);", RegexOptions.Compiled);
    private static readonly Regex CylRx = new(
        @"CYLINDRICAL_SURFACE\s*\(\s*'[^']*'\s*,\s*#(\d+)\s*,\s*([+-]?\d+(?:\.\d+)?(?:[Ee][+-]?\d+)?)\s*\)",
        RegexOptions.Compiled | RegexOptions.IgnoreCase);
    private static readonly Regex ProdRx = new(
        @"PRODUCT\s*\(\s*'([^']*)'\s*,\s*'([^']*)'",
        RegexOptions.Compiled | RegexOptions.IgnoreCase);
    private static readonly Regex InchUnitRx = new(
        @"(?:'INCH'|\.INCH\.|\bCONVERSION_BASED_UNIT\s*\(\s*'INCH')",
        RegexOptions.Compiled | RegexOptions.IgnoreCase);

    private sealed record PlanarCluster(
        Vector3 Normal, double Offset, double Area, Vector3 Centroid, List<Vector3> Points);
    private sealed record SheetWeb(
        Vector3 Normal, double Thickness, double Area, Vector3 Centroid, List<Vector3> Points);
    private sealed record BendEdgeCand(
        double Score, int U, int V, double MinDist, Vector3 Axis, Vector3 JointPt, bool IsHem = false, double HemGapMm = 0.0);

    public static StepUnfoldResultDto UnfoldStepContent(
        string? stepText, string fileName = "imported_part.step", double kFactor = 0.44,
        double defaultVOpeningMm = 24.0, string materialId = "MAT-S235-3MM",
        string punchId = "PUNCH-STD-86", string dieId = "DIE-V24-88")
    {
        string partStem = Path.GetFileNameWithoutExtension(fileName);
        if (string.IsNullOrWhiteSpace(partStem)) partStem = "STEP_PART";
        double safeK = double.IsFinite(kFactor) ? Math.Clamp(kFactor, 0.20, 0.50) : 0.44;
        if (string.IsNullOrWhiteSpace(stepText)
            || !stepText.Contains("ISO-10303-21", StringComparison.OrdinalIgnoreCase)
            || !stepText.Contains("DATA;", StringComparison.OrdinalIgnoreCase))
            return Fail(InvalidStepErrorCode, partStem, safeK);

        double unitScale = DetectUnitScaleToMm(stepText);
        var prodMatch = ProdRx.Match(stepText);
        if (prodMatch.Success && !string.IsNullOrWhiteSpace(prodMatch.Groups[2].Value)
            && prodMatch.Groups[2].Value != "Part")
            partStem = prodMatch.Groups[2].Value.Trim();

        var entities = new Dictionary<int, string>();
        foreach (Match m in EntityRx.Matches(stepText))
            if (int.TryParse(m.Groups[1].Value, NumberStyles.Integer, CultureInfo.InvariantCulture, out int id))
                entities[id] = m.Groups[2].Value.Trim();

        var points = ParseVec3Table(entities, "CARTESIAN_POINT", (float)unitScale);
        var dirs = ParseVec3Table(entities, "DIRECTION", 1.0f);
        var verts = ParseSingleRefTable(entities, "VERTEX_POINT");
        var edges = ParseEdgeTable(entities, verts);
        var oEdges = ParseOrientedEdgeTable(entities, edges);
        var loops = ParseRefListTable(entities, "EDGE_LOOP");
        var bounds = ParseSingleRefTable(entities, "FACE_OUTER_BOUND");
        var axes = ParseAxis2Table(entities, points, dirs);
        var planes = ParseSingleRefTable(entities, "PLANE");

        var rawFaces = ExtractPlanarFaces(entities, bounds, loops, oEdges, points, planes, axes);
        if (rawFaces.Count < 2) return Fail(InvalidStepErrorCode, partStem, safeK);

        var allPts = points.Values.ToList();
        if (allPts.Count < 4) return Fail(InvalidStepErrorCode, partStem, safeK);
        var (minB, maxB) = ComputeBounds(allPts);
        Vector3 ext = maxB - minB;
        double maxSpan = Math.Max(ext.X, Math.Max(ext.Y, ext.Z));

        var clusters = ClusterCoplanarFaces(rawFaces);
        if (!TryFindUniformWebs(clusters, maxSpan, out double thicknessMm, out var webs))
            return Fail(StepUnfoldResultDto.NonSheetMetalErrorCode, partStem, safeK);

        var cylRadii = ExtractCylindricalRadiiMm(stepText, unitScale);
        double innerR = ResolveInnerRadius(cylRadii, thicknessMm, defaultVOpeningMm);
        var bfsEdges = BuildBendSpanningTree(webs, allPts, thicknessMm, 2.6 * (innerR + thicknessMm) + 2.0, out int startWeb, out bool isClosedTube);
        if (isClosedTube) return Fail(StepUnfoldResultDto.NonSheetMetalErrorCode, partStem, safeK);

        Vector3 domAxis = bfsEdges.Count > 0 ? bfsEdges[0].Axis : Vector3.UnitZ;
        double minProj = double.PositiveInfinity, maxProj = double.NegativeInfinity;
        foreach (var p in allPts)
        {
            double pr = DotD(p, domAxis);
            if (pr < minProj) minProj = pr;
            if (pr > maxProj) maxProj = pr;
        }
        double bendLenMm = Math.Round(Math.Max(1.0, maxProj - minProj), 3);

        var orientedNormals = new Dictionary<int, Vector3>();
        if (bfsEdges.Count > 0)
        {
            var e0 = bfsEdges[0];
            Vector3 tv0 = InteriorTangent(e0.Axis, webs[e0.V], e0.JointPt);
            Vector3 n0 = webs[e0.U].Normal;
            orientedNormals[e0.U] = DotD(tv0, n0) >= 0.0 ? n0 : -n0;
        }
        else orientedNormals[startWeb] = webs[startWeb].Normal;

        var legDeduct = new double[webs.Count];
        var legAxes = new Dictionary<int, Vector3>();
        var bendsOut = new List<StepBendFeatureDto>(bfsEdges.Count);
        double totalBa = 0.0;

        for (int idx = 0; idx < bfsEdges.Count; idx++)
        {
            var e = bfsEdges[idx];
            Vector3 tu = InteriorTangent(e.Axis, webs[e.U], e.JointPt);
            Vector3 tv = InteriorTangent(e.Axis, webs[e.V], e.JointPt);
            legAxes.TryAdd(e.U, e.Axis);
            legAxes.TryAdd(e.V, e.Axis);

            double includedDeg = e.IsHem ? 0.0
                : Math.Round(Math.Acos(Math.Clamp(DotD(tu, tv), -1.0, 1.0)) * (180.0 / Math.PI), 3);
            double edgeInnerR = e.IsHem ? Math.Round(0.5 * e.HemGapMm, 4) : innerR;
            var comp = Pressbrake.Calculation.BendCompensationMath.ComputeIsoBend(
                edgeInnerR, thicknessMm, includedDeg, safeK, hemGapMm: e.IsHem ? e.HemGapMm : 0.0);
            double baMm = comp.BendAllowanceMm, ossb = comp.OutsideSetbackMm, bdMm = comp.BendDeductionMm;
            if (!e.IsHem && e.MinDist < 0.06)
            {
                legDeduct[e.U] += ossb;
                legDeduct[e.V] += ossb;
            }

            Vector3 nu = orientedNormals.TryGetValue(e.U, out var nPrev) ? nPrev : webs[e.U].Normal;
            bool isUp = e.IsHem ? DotD(webs[e.V].Centroid - webs[e.U].Centroid, nu) >= 0.0 : DotD(tv, nu) >= -1e-6;
            if (e.IsHem) orientedNormals[e.V] = -nu;
            else
            {
                Vector3 bRot = Vector3.Cross(-tu, tv);
                if (bRot.LengthSquared() > 1e-8f)
                {
                    Vector3 bHat = Vector3.Normalize(bRot);
                    Vector3 nv = isUp ? Vector3.Cross(bHat, tv) : -Vector3.Cross(bHat, tv);
                    orientedNormals[e.V] = nv.LengthSquared() > 1e-8f ? Vector3.Normalize(nv) : nu;
                }
                else orientedNormals[e.V] = nu;
            }

            double eMin = double.PositiveInfinity, eMax = double.NegativeInfinity;
            foreach (var pt in webs[e.U].Points.Concat(webs[e.V].Points))
            {
                double s = DotD(pt, e.Axis);
                if (s < eMin) eMin = s;
                if (s > eMax) eMax = s;
            }
            double edgeLen = Math.Round(Math.Max(1.0, eMax - eMin), 3);
            bendsOut.Add(new StepBendFeatureDto(
                idx + 1, includedDeg, Math.Round(edgeInnerR, 4), edgeLen, 0.0,
                Math.Round(baMm, 4), Math.Round(bdMm, 4), isUp ? "UP" : "DOWN"));
            totalBa += baMm;
        }

        var orderedNodes = new List<int>(1 + bfsEdges.Count) { startWeb };
        orderedNodes.AddRange(bfsEdges.Select(e => e.V));
        var straightLegs = new double[orderedNodes.Count];
        for (int i = 0; i < orderedNodes.Count; i++)
        {
            int k = orderedNodes[i];
            Vector3 ax = legAxes.TryGetValue(k, out var la) ? la : domAxis;
            Vector3 tan = SafeCrossNorm(ax, webs[k].Normal);
            double sMin = double.PositiveInfinity, sMax = double.NegativeInfinity;
            foreach (var p in webs[k].Points)
            {
                double s = DotD(p, tan);
                if (s < sMin) sMin = s;
                if (s > sMax) sMax = s;
            }
            straightLegs[i] = Math.Max(0.5, (sMax - sMin) - legDeduct[k]);
        }

        double runPos = straightLegs.Length > 0 ? straightLegs[0] : 0.0;
        for (int i = 0; i < bendsOut.Count; i++)
        {
            bendsOut[i] = bendsOut[i] with
            {
                BendPositionMm = Math.Round(runPos + 0.5 * bendsOut[i].BendAllowanceMm, 3)
            };
            if (i + 1 < straightLegs.Length)
                runPos += bendsOut[i].BendAllowanceMm + straightLegs[i + 1];
        }

        double flatLenMm = Math.Round(straightLegs.Sum() + totalBa, 4);
        Point2DDto[] contour = [new(0, 0), new(flatLenMm, 0), new(flatLenMm, bendLenMm), new(0, bendLenMm)];
        var genSteps = bendsOut.Count > 0
            ? bendsOut.Select((b, idx) =>
            {
                bool isHemStep = b.BendAngleDeg < 5.0;
                double ossb = Pressbrake.Calculation.BendCompensationMath.ComputeIsoBend(b.InnerRadiusMm, thicknessMm, b.BendAngleDeg, safeK, hemGapMm: isHemStep ? Math.Max(0.0, 2.0 * b.InnerRadiusMm) : 0.0).OutsideSetbackMm;
                double outerLeg = Math.Round(straightLegs[idx] + ossb, 3);
                double zSpan = Math.Max(40.0, b.BendLengthMm);
                double stepAngle = isHemStep ? Pressbrake.Calculation.HemmingAndBumpPlanner.DefaultPreHemIncludedBetaDeg : Math.Clamp(b.BendAngleDeg, 15.0, 179.0);
                return new BendStepDto(
                    idx + 1, stepAngle, b.BendLengthMm, Math.Max(15.0, outerLeg), 0.0,
                    Math.Round(zSpan * 0.2, 2), Math.Round(zSpan * 0.8, 2), 35.0, 10.0, 200,
                    0.0, 0.0, null, null, 1, b.Direction, null);
            }).ToArray()
            : [new BendStepDto(
                1, 90.0, bendLenMm, Math.Max(20.0, flatLenMm * 0.5), 0.0, 40.0,
                Math.Max(80.0, bendLenMm - 40.0), 35.0, 10.0, 200, 0.0, 0.0, null, null, 1, "UP", null)];

        var genPart = new PartProgramDto(
            $"STEP-{SanitizeId(partStem)}", partStem, 1, materialId, Math.Round(thicknessMm, 3),
            punchId, dieId, "VI", false, genSteps);
        var (flat2d, foilTree) = BuildFlatAndFoilFromLegs(partStem, Math.Round(thicknessMm, 4), bendLenMm, straightLegs, bendsOut);
        return new StepUnfoldResultDto(
            true, null, partStem, Math.Round(thicknessMm, 4), flatLenMm, bendLenMm,
            safeK, contour, bendsOut, genPart, flat2d, foilTree,
            bendsOut.Count == 0 ? "FLAT_PLATE" : "BENT_SHEET", []);
    }

    private static StepUnfoldResultDto Fail(string err, string name, double k) =>
        new(false, err, name, 0.0, 0.0, 0.0, k, [], [], null);

    private static string SanitizeId(string s)
    {
        var chars = s.Where(c => char.IsLetterOrDigit(c) || c is '-' or '_').Take(24).ToArray();
        return chars.Length == 0 ? "IMPORT" : new string(chars).ToUpperInvariant();
    }

    private static double DetectUnitScaleToMm(string txt) =>
        InchUnitRx.IsMatch(txt) ? 25.4
        : txt.Contains(".MILLI.", StringComparison.OrdinalIgnoreCase) ? 1.0
        : txt.Contains("SI_UNIT($,.METRE.)", StringComparison.OrdinalIgnoreCase) ? 1000.0 : 1.0;

    private static List<double> ExtractCylindricalRadiiMm(string txt, double scale)
    {
        var list = new SortedSet<double>();
        foreach (Match m in CylRx.Matches(txt))
            if (double.TryParse(m.Groups[2].Value, NumberStyles.Float, CultureInfo.InvariantCulture, out double v))
            {
                double mm = Math.Round(v * scale, 5);
                if (mm is >= 0.05 and <= 500.0) list.Add(mm);
            }
        return list.ToList();
    }

    private static double ResolveInnerRadius(List<double> radii, double t, double vOpen)
    {
        foreach (double rIn in radii)
            foreach (double rOut in radii)
                if (Math.Abs((rOut - rIn) - t) <= 0.18) return rIn;
        var small = radii.Where(r => r <= 20.0).ToList();
        return small.Count > 0 ? small.Min() : Math.Round(0.16 * vOpen, 4);
    }

    private static double DotD(Vector3 a, Vector3 b) =>
        (double)a.X * b.X + (double)a.Y * b.Y + (double)a.Z * b.Z;

    private static Vector3 SafeCrossNorm(Vector3 a, Vector3 b)
    {
        Vector3 c = Vector3.Cross(a, b);
        return c.LengthSquared() < 1e-8f ? Vector3.UnitX : Vector3.Normalize(c);
    }

    private static Vector3 InteriorTangent(Vector3 axis, SheetWeb web, Vector3 jointPt)
    {
        Vector3 t = SafeCrossNorm(axis, web.Normal);
        return DotD(t, web.Centroid - jointPt) >= 0.0 ? t : -t;
    }

    private static (Vector3 Min, Vector3 Max) ComputeBounds(List<Vector3> pts)
    {
        Vector3 mn = pts[0], mx = pts[0];
        foreach (var p in pts) { mn = Vector3.Min(mn, p); mx = Vector3.Max(mx, p); }
        return (mn, mx);
    }
}
