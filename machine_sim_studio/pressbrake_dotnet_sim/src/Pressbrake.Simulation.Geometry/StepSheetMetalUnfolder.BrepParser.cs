using System.Globalization;
using System.Numerics;
using System.Text.RegularExpressions;

namespace Pressbrake.Simulation.Geometry;

public static partial class StepSheetMetalUnfolder
{
    private static readonly Regex RefIdRx = new(@"#(\d+)", RegexOptions.Compiled);
    private static readonly Regex NumRx = new(
        @"[+-]?\d+(?:\.\d*)?(?:[Ee][+-]?\d+)?|[+-]?\.\d+(?:[Ee][+-]?\d+)?",
        RegexOptions.Compiled);

    private static Dictionary<int, Vector3> ParseVec3Table(Dictionary<int, string> ents, string prefix, float scale)
    {
        var res = new Dictionary<int, Vector3>();
        foreach (var (id, body) in ents)
        {
            if (!body.StartsWith(prefix, StringComparison.OrdinalIgnoreCase)) continue;
            int lp = body.LastIndexOf('('), rp = body.IndexOf(')', Math.Max(0, lp));
            if (lp < 0 || rp <= lp) continue;
            var mc = NumRx.Matches(body[(lp + 1)..rp]);
            if (mc.Count < 3) continue;
            if (float.TryParse(mc[0].Value, NumberStyles.Float, CultureInfo.InvariantCulture, out float x) &&
                float.TryParse(mc[1].Value, NumberStyles.Float, CultureInfo.InvariantCulture, out float y) &&
                float.TryParse(mc[2].Value, NumberStyles.Float, CultureInfo.InvariantCulture, out float z) &&
                float.IsFinite(x) && float.IsFinite(y) && float.IsFinite(z))
                res[id] = new Vector3(x * scale, y * scale, z * scale);
        }
        return res;
    }

    private static Dictionary<int, int> ParseSingleRefTable(Dictionary<int, string> ents, string prefix)
    {
        var res = new Dictionary<int, int>();
        foreach (var (id, body) in ents)
        {
            if (!body.StartsWith(prefix, StringComparison.OrdinalIgnoreCase)) continue;
            var m = RefIdRx.Match(body);
            if (m.Success && int.TryParse(m.Groups[1].Value, NumberStyles.Integer, CultureInfo.InvariantCulture, out int r))
                res[id] = r;
        }
        return res;
    }

    private static Dictionary<int, (int V1, int V2)> ParseEdgeTable(Dictionary<int, string> ents, Dictionary<int, int> verts)
    {
        var res = new Dictionary<int, (int, int)>();
        foreach (var (id, body) in ents)
        {
            if (!body.StartsWith("EDGE_CURVE", StringComparison.OrdinalIgnoreCase)) continue;
            var mc = RefIdRx.Matches(body);
            if (mc.Count < 2) continue;
            if (int.TryParse(mc[0].Groups[1].Value, NumberStyles.Integer, CultureInfo.InvariantCulture, out int rv1) &&
                int.TryParse(mc[1].Groups[1].Value, NumberStyles.Integer, CultureInfo.InvariantCulture, out int rv2) &&
                verts.TryGetValue(rv1, out int p1) && verts.TryGetValue(rv2, out int p2))
                res[id] = (p1, p2);
        }
        return res;
    }

    private static Dictionary<int, (int P1, int P2)> ParseOrientedEdgeTable(
        Dictionary<int, string> ents, Dictionary<int, (int V1, int V2)> edges)
    {
        var res = new Dictionary<int, (int, int)>();
        foreach (var (id, body) in ents)
        {
            if (!body.StartsWith("ORIENTED_EDGE", StringComparison.OrdinalIgnoreCase)) continue;
            var mc = RefIdRx.Matches(body);
            if (mc.Count == 0) continue;
            int eId = int.Parse(mc[^1].Groups[1].Value, CultureInfo.InvariantCulture);
            if (!edges.TryGetValue(eId, out var pair)) continue;
            bool sense = !body.EndsWith(".F.)", StringComparison.OrdinalIgnoreCase);
            res[id] = sense ? pair : (pair.V2, pair.V1);
        }
        return res;
    }

    private static Dictionary<int, List<int>> ParseRefListTable(Dictionary<int, string> ents, string prefix)
    {
        var res = new Dictionary<int, List<int>>();
        foreach (var (id, body) in ents)
        {
            if (!body.StartsWith(prefix, StringComparison.OrdinalIgnoreCase)) continue;
            var list = new List<int>();
            foreach (Match m in RefIdRx.Matches(body))
                if (int.TryParse(m.Groups[1].Value, NumberStyles.Integer, CultureInfo.InvariantCulture, out int r)) list.Add(r);
            if (list.Count > 0) res[id] = list;
        }
        return res;
    }

    private static Dictionary<int, (Vector3 Origin, Vector3 Normal)> ParseAxis2Table(
        Dictionary<int, string> ents, Dictionary<int, Vector3> pts, Dictionary<int, Vector3> dirs)
    {
        var res = new Dictionary<int, (Vector3, Vector3)>();
        foreach (var (id, body) in ents)
        {
            if (!body.StartsWith("AXIS2_PLACEMENT_3D", StringComparison.OrdinalIgnoreCase)) continue;
            var mc = RefIdRx.Matches(body);
            if (mc.Count < 2) continue;
            int pId = int.Parse(mc[0].Groups[1].Value, CultureInfo.InvariantCulture);
            int dId = int.Parse(mc[1].Groups[1].Value, CultureInfo.InvariantCulture);
            if (pts.TryGetValue(pId, out var o) && dirs.TryGetValue(dId, out var d) && d.LengthSquared() > 1e-8f)
                res[id] = (o, Vector3.Normalize(d));
        }
        return res;
    }

    private static List<PlanarCluster> ExtractPlanarFaces(
        Dictionary<int, string> ents, Dictionary<int, int> bounds, Dictionary<int, List<int>> loops,
        Dictionary<int, (int P1, int P2)> oEdges, Dictionary<int, Vector3> pts,
        Dictionary<int, int> planes, Dictionary<int, (Vector3 Origin, Vector3 Normal)> axes)
    {
        var faces = new List<PlanarCluster>();
        foreach (var (_, body) in ents)
        {
            if (!body.StartsWith("ADVANCED_FACE", StringComparison.OrdinalIgnoreCase)) continue;
            var mc = RefIdRx.Matches(body);
            if (mc.Count < 2) continue;
            int surfId = int.Parse(mc[^1].Groups[1].Value, CultureInfo.InvariantCulture);
            if (!planes.TryGetValue(surfId, out int axId) || !axes.TryGetValue(axId, out var ax)) continue;
            bool sameSense = !body.EndsWith(".F.)", StringComparison.OrdinalIgnoreCase);
            Vector3 normal = sameSense ? ax.Normal : -ax.Normal;

            var poly = new List<Vector3>();
            int bId = int.Parse(mc[0].Groups[1].Value, CultureInfo.InvariantCulture);
            if (bounds.TryGetValue(bId, out int lId) && loops.TryGetValue(lId, out var oeIds))
                foreach (int oe in oeIds)
                    if (oEdges.TryGetValue(oe, out var ep) && pts.TryGetValue(ep.P1, out var v)) poly.Add(v);
            if (poly.Count < 3) continue;

            Vector3 crossSum = Vector3.Zero, cent = Vector3.Zero;
            for (int i = 1; i < poly.Count - 1; i++) crossSum += Vector3.Cross(poly[i] - poly[0], poly[i + 1] - poly[0]);
            double area = 0.5 * crossSum.Length();
            if (area < 5.0) continue;
            foreach (var v in poly) cent += v;
            cent /= poly.Count;
            faces.Add(new PlanarCluster(normal, DotD(normal, cent), area, cent, poly));
        }
        return faces;
    }

    private static List<PlanarCluster> ClusterCoplanarFaces(List<PlanarCluster> raw)
    {
        var sorted = raw.OrderByDescending(f => f.Area).ToList();
        var used = new bool[sorted.Count];
        var res = new List<PlanarCluster>();
        for (int i = 0; i < sorted.Count; i++)
        {
            if (used[i]) continue;
            used[i] = true;
            var seed = sorted[i];
            double areaSum = seed.Area;
            Vector3 nSum = seed.Normal * (float)seed.Area, cSum = seed.Centroid * (float)seed.Area;
            var pts = new List<Vector3>(seed.Points);
            bool mergedAny = true;
            while (mergedAny)
            {
                mergedAny = false;
                for (int j = i + 1; j < sorted.Count; j++)
                {
                    if (used[j] || DotD(seed.Normal, sorted[j].Normal) <= 0.996 || Math.Abs(seed.Offset - sorted[j].Offset) >= 0.08)
                        continue;
                    if (MinPointDist(pts, sorted[j].Points, out _) > 0.5) continue;
                    used[j] = true; mergedAny = true;
                    areaSum += sorted[j].Area;
                    nSum += sorted[j].Normal * (float)sorted[j].Area;
                    cSum += sorted[j].Centroid * (float)sorted[j].Area;
                    pts.AddRange(sorted[j].Points);
                }
            }
            if (areaSum < 15.0 || nSum.LengthSquared() < 1e-8f) continue;
            var nUnit = Vector3.Normalize(nSum);
            var cAvg = cSum / (float)areaSum;
            res.Add(new PlanarCluster(nUnit, DotD(nUnit, cAvg), areaSum, cAvg, pts));
        }
        return res.OrderByDescending(c => c.Area).ToList();
    }

    private static bool TryFindUniformWebs(
        List<PlanarCluster> clusters, double maxSpan, out double thicknessMm, out List<SheetWeb> webs)
    {
        thicknessMm = 0.0; webs = [];
        if (clusters.Count < 2) return false;
        double minWebArea = Math.Max(35.0, 0.02 * clusters.Sum(c => c.Area));
        var candPairs = new List<(double Score, int I, int J, double TVal)>();
        for (int i = 0; i < clusters.Count; i++)
        {
            if (clusters[i].Area < minWebArea) continue;
            for (int j = i + 1; j < clusters.Count; j++)
            {
                if (clusters[j].Area < minWebArea * 0.40) continue;
                if (DotD(clusters[i].Normal, clusters[j].Normal) > -0.994) continue;
                Vector3 dc = clusters[j].Centroid - clusters[i].Centroid;
                double signedProj = DotD(dc, clusters[i].Normal);
                if (signedProj > 0.05) continue; // outward normals of same wall face away from metal
                double tCand = Math.Abs(signedProj);
                if (tCand is < 0.3 or > 25.0) continue;
                if (Math.Min(clusters[i].Area, clusters[j].Area) / Math.Max(clusters[i].Area, clusters[j].Area) < 0.40) continue;
                double tang = (dc - (float)signedProj * clusters[i].Normal).Length();
                if (tang > Math.Max(4.0 * tCand, 0.22 * maxSpan)) continue;
                candPairs.Add((3.0 * tCand + 0.15 * tang, i, j, tCand));
            }
        }
        candPairs.Sort((a, b) => a.Score.CompareTo(b.Score));
        var paired = new HashSet<int>();
        foreach (var (_, i, j, tVal) in candPairs)
        {
            if (!paired.Add(i) || !paired.Add(j)) continue;
            var merged = new List<Vector3>(clusters[i].Points.Count + clusters[j].Points.Count);
            merged.AddRange(clusters[i].Points); merged.AddRange(clusters[j].Points);
            webs.Add(new SheetWeb(clusters[i].Normal, tVal, 0.5 * (clusters[i].Area + clusters[j].Area),
                0.5f * (clusters[i].Centroid + clusters[j].Centroid), merged));
        }
        if (webs.Count == 0) return false;
        var sortedT = webs.Select(w => w.Thickness).OrderBy(x => x).ToArray();
        double tMed = sortedT[sortedT.Length / 2];
        if (maxSpan / Math.Max(tMed, 1e-6) < 4.0 || sortedT.Any(t => Math.Abs(t - tMed) > Math.Max(0.18, 0.06 * tMed)))
            return false;
        thicknessMm = Math.Round(tMed, 4);
        return true;
    }
}
