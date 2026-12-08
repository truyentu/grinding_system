using System.Globalization;
using System.Numerics;
using System.Text;

namespace Pressbrake.Simulation.Geometry;

public static partial class StepSheetMetalUnfolder
{
    private static List<BendEdgeCand> BuildBendSpanningTree(
        List<SheetWeb> webs, List<Vector3> allPts, double thicknessMm, double gapLimit, out int startWeb, out bool isClosedTube)
    {
        isClosedTube = false;
        var cands = new List<BendEdgeCand>();
        for (int i = 0; i < webs.Count; i++)
            for (int j = i + 1; j < webs.Count; j++)
            {
                Vector3 cr = Vector3.Cross(webs[i].Normal, webs[j].Normal);
                if (cr.Length() < 0.08f) continue;
                Vector3 ax = CanonicalAxis(Vector3.Normalize(cr));
                double minD = MinPointDist(webs[i].Points, webs[j].Points, out Vector3 jp);
                if (minD > gapLimit) continue;
                double aMin = webs[i].Points.Min(p => DotD(p, ax)), aMax = webs[i].Points.Max(p => DotD(p, ax));
                double bMin = webs[j].Points.Min(p => DotD(p, ax)), bMax = webs[j].Points.Max(p => DotD(p, ax));
                double overlap = Math.Min(aMax, bMax) - Math.Max(aMin, bMin);
                if (overlap >= 5.0) cands.Add(new BendEdgeCand(overlap - 0.5 * minD, i, j, minD, ax, jp));
            }
        AppendHemCandidates(webs, allPts, thicknessMm, cands);
        cands.Sort((a, b) => b.Score.CompareTo(a.Score));
        isClosedTube = IsClosedTubeGraph(webs, cands);
        if (isClosedTube) { startWeb = 0; return []; }

        int[] uf = Enumerable.Range(0, webs.Count).ToArray();
        int Find(int x) { while (uf[x] != x) { uf[x] = uf[uf[x]]; x = uf[x]; } return x; }
        var adj = Enumerable.Range(0, webs.Count).Select(_ => new List<BendEdgeCand>()).ToArray();
        foreach (var c in cands)
        {
            int ru = Find(c.U), rv = Find(c.V);
            if (ru == rv) continue;
            uf[ru] = rv;
            adj[c.U].Add(c);
            adj[c.V].Add(c with { U = c.V, V = c.U });
        }

        int maxDeg = adj.Max(l => l.Count);
        startWeb = webs.Count >= 2 && maxDeg <= 2
            ? Enumerable.Range(0, webs.Count).Where(k => adj[k].Count == 1)
                .OrderByDescending(k => webs[k].Area).ThenBy(k => Math.Round(webs[k].Centroid.X, 2))
                .DefaultIfEmpty(0).First()
            : Enumerable.Range(0, webs.Count).MaxBy(k => webs[k].Area);

        var visited = new HashSet<int> { startWeb };
        var q = new Queue<int>([startWeb]);
        var bfs = new List<BendEdgeCand>();
        while (q.Count > 0)
        {
            int u = q.Dequeue();
            foreach (var e in adj[u])
                if (visited.Add(e.V)) { bfs.Add(e); q.Enqueue(e.V); }
        }
        return bfs;
    }

    private static Vector3 CanonicalAxis(Vector3 ax)
    {
        float dom = MathF.Abs(ax.Z) >= MathF.Abs(ax.X) && MathF.Abs(ax.Z) >= MathF.Abs(ax.Y) ? ax.Z
            : (MathF.Abs(ax.X) >= MathF.Abs(ax.Y) ? ax.X : ax.Y);
        return dom < 0f ? -ax : ax;
    }

    private static void AppendHemCandidates(
        List<SheetWeb> webs, List<Vector3> allPts, double tMm, List<BendEdgeCand> cands)
    {
        for (int i = 0; i < webs.Count; i++)
            for (int j = i + 1; j < webs.Count; j++)
            {
                Vector3 na = webs[i].Normal;
                if (Math.Abs(DotD(na, webs[j].Normal)) < 0.992) continue;
                double dPlane = Math.Abs(DotD(na, webs[j].Centroid - webs[i].Centroid));
                if (dPlane < 0.85 * tMm || dPlane > 4.5 * tMm) continue;
                double gapMm = Math.Max(0.0, dPlane - tMm);
                Vector3 u0 = SafeCrossNorm(na, MathF.Abs(na.X) < 0.85f ? Vector3.UnitX : Vector3.UnitY);
                Vector3 v0 = SafeCrossNorm(na, u0);
                double ovU = Math.Min(webs[i].Points.Max(p => DotD(p, u0)), webs[j].Points.Max(p => DotD(p, u0)))
                    - Math.Max(webs[i].Points.Min(p => DotD(p, u0)), webs[j].Points.Min(p => DotD(p, u0)));
                double ovV = Math.Min(webs[i].Points.Max(p => DotD(p, v0)), webs[j].Points.Max(p => DotD(p, v0)))
                    - Math.Max(webs[i].Points.Min(p => DotD(p, v0)), webs[j].Points.Min(p => DotD(p, v0)));
                if (ovU < 4.0 || ovV < 4.0) continue;

                double cMidN = 0.5 * DotD(webs[i].Centroid + webs[j].Centroid, na);
                (Vector3 Ax, Vector3 Perp, float Sign)[] sides = [(v0, u0, 1f), (v0, u0, -1f), (u0, v0, 1f), (u0, v0, -1f)];
                BendEdgeCand? best = null;
                foreach (var (axDir, perpDir, sign) in sides)
                {
                    double ea = webs[i].Points.Max(p => DotD(p, perpDir) * sign);
                    double eb = webs[j].Points.Max(p => DotD(p, perpDir) * sign);
                    if (Math.Abs(ea - eb) > Math.Max(2.5 * tMm + gapMm, 3.5)) continue;
                    double edgePos = Math.Max(ea, eb);
                    var bridge = allPts.Where(p =>
                    {
                        double vp = DotD(p, perpDir) * sign;
                        return vp >= edgePos - 0.5 && vp <= edgePos + 2.5 * tMm + gapMm + 1.5
                            && Math.Abs(DotD(p, na) - cMidN) <= 0.5 * dPlane + tMm;
                    }).ToList();
                    if (bridge.Count < 4) continue;
                    Vector3 ax = CanonicalAxis(axDir);
                    double ovAx = Math.Min(webs[i].Points.Max(p => DotD(p, ax)), webs[j].Points.Max(p => DotD(p, ax)))
                        - Math.Max(webs[i].Points.Min(p => DotD(p, ax)), webs[j].Points.Min(p => DotD(p, ax)));
                    if (ovAx < 4.0) continue;
                    Vector3 jp = bridge.Aggregate(Vector3.Zero, (a, b) => a + b) / bridge.Count;
                    double sc = ovAx + 0.5 * bridge.Count;
                    if (best is null || sc > best.Score)
                        best = new BendEdgeCand(sc, i, j, dPlane, ax, jp, IsHem: true, HemGapMm: gapMm);
                }
                if (best is not null) cands.Add(best);
            }
    }

    private static bool IsClosedTubeGraph(List<SheetWeb> webs, List<BendEdgeCand> cands)
    {
        if (webs.Count < 3 || cands.Count < 3) return false;
        foreach (var seed in cands)
        {
            var gEdges = cands.Where(c => MathF.Abs(Vector3.Dot(c.Axis, seed.Axis)) > 0.985f).ToList();
            var nodes = gEdges.SelectMany(e => new[] { e.U, e.V }).Distinct().ToList();
            if (nodes.Count < 3 || gEdges.Count < nodes.Count || nodes.Count != webs.Count) continue;
            Vector3 ax = seed.Axis;
            Vector3 u1 = SafeCrossNorm(ax, MathF.Abs(ax.Z) < 0.9f ? Vector3.UnitZ : Vector3.UnitX);
            Vector3 u2 = SafeCrossNorm(ax, u1);
            Vector3 ctr = nodes.Aggregate(Vector3.Zero, (acc, id) => acc + webs[id].Centroid) / nodes.Count;
            var angs = nodes.Select(id => Math.Atan2(DotD(webs[id].Centroid - ctr, u2), DotD(webs[id].Centroid - ctr, u1))).OrderBy(a => a).ToArray();
            double maxGap = (angs[0] + 2.0 * Math.PI) - angs[^1];
            for (int i = 1; i < angs.Length; i++) maxGap = Math.Max(maxGap, angs[i] - angs[i - 1]);
            if (maxGap < 175.0 * Math.PI / 180.0) return true;
        }
        return false;
    }

    private static double MinPointDist(List<Vector3> a, List<Vector3> b, out Vector3 mid)
    {
        double best = double.PositiveInfinity; mid = Vector3.Zero;
        foreach (var pa in a)
            foreach (var pb in b)
            {
                double d = Vector3.Distance(pa, pb);
                if (d < best) { best = d; mid = 0.5f * (pa + pb); }
            }
        return best;
    }

    public static string BuildExtrudedPolygonStep(
        IReadOnlyList<(double X, double Y)> polyXy, double extrudeZMm,
        string partName = "U_Channel_100x50x3mm", IReadOnlyList<double>? cylRadiiHintMm = null)
    {
        var sb = new StringBuilder(4096);
        sb.AppendLine("ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION(('Pressbrake Sheet Metal'),'2;1');");
        sb.AppendLine($"FILE_NAME('{partName}.step','2026-12-06T00:00:00',('PB'),('PB'),'PB','PB','');");
        sb.AppendLine("FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));\nENDSEC;\nDATA;");
        sb.AppendLine($"#7 = PRODUCT('{partName}','{partName}','',(#8));");
        sb.AppendLine("#12 = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );");
        int eid = 30, n = polyXy.Count;
        int Add(string expr)
        {
            eid++; sb.Append('#').Append(eid).Append(" = ").Append(expr).AppendLine(";"); return eid;
        }
        string F(double v) => v.ToString("F6", CultureInfo.InvariantCulture);

        var bPts = polyXy.Select(p => Add($"CARTESIAN_POINT('',({F(p.X)},{F(p.Y)},0.0))")).ToArray();
        var tPts = polyXy.Select(p => Add($"CARTESIAN_POINT('',({F(p.X)},{F(p.Y)},{F(extrudeZMm)}))")).ToArray();
        var bV = bPts.Select(p => Add($"VERTEX_POINT('',#{p})")).ToArray();
        var tV = tPts.Select(p => Add($"VERTEX_POINT('',#{p})")).ToArray();
        int dirZ = Add("DIRECTION('',(0.,0.,1.))"), dirNz = Add("DIRECTION('',(0.,0.,-1.))");
        int dirX = Add("DIRECTION('',(1.,0.,0.))");
        int MakeEdge(int v1, int v2) => Add($"EDGE_CURVE('',#{v1},#{v2},#{dirX},.T.)");
        var bE = Enumerable.Range(0, n).Select(i => MakeEdge(bV[i], bV[(i + 1) % n])).ToArray();
        var tE = Enumerable.Range(0, n).Select(i => MakeEdge(tV[i], tV[(i + 1) % n])).ToArray();
        var vE = Enumerable.Range(0, n).Select(i => MakeEdge(bV[i], tV[i])).ToArray();

        for (int i = 0; i < n; i++)
        {
            int j = (i + 1) % n;
            double dx = polyXy[j].X - polyXy[i].X, dy = polyXy[j].Y - polyXy[i].Y;
            double len = Math.Sqrt(dx * dx + dy * dy);
            int oe1 = Add($"ORIENTED_EDGE('',*,*,#{bE[i]},.T.)"), oe2 = Add($"ORIENTED_EDGE('',*,*,#{vE[j]},.T.)");
            int oe3 = Add($"ORIENTED_EDGE('',*,*,#{tE[i]},.F.)"), oe4 = Add($"ORIENTED_EDGE('',*,*,#{vE[i]},.F.)");
            int el = Add($"EDGE_LOOP('',(#{oe1},#{oe2},#{oe3},#{oe4}))");
            int fb = Add($"FACE_OUTER_BOUND('',#{el},.T.)");
            int dn = Add($"DIRECTION('',({F(dy / len)},{F(-dx / len)},0.0))");
            int pl = Add($"PLANE('',#{Add($"AXIS2_PLACEMENT_3D('',#{bPts[i]},#{dn},#{dirZ})")})");
            Add($"ADVANCED_FACE('',(#{fb}),#{pl},.T.)");
        }
        string bLoop = string.Join(",", Enumerable.Range(0, n).Reverse()
            .Select(i => "#" + Add($"ORIENTED_EDGE('',*,*,#{bE[i]},.F.)")));
        int bBound = Add($"FACE_OUTER_BOUND('',#{Add($"EDGE_LOOP('',({bLoop}))")},.T.)");
        int bPlane = Add($"PLANE('',#{Add($"AXIS2_PLACEMENT_3D('',#{bPts[0]},#{dirNz},#{dirX})")})");
        Add($"ADVANCED_FACE('',(#{bBound}),#{bPlane},.T.)");

        string tLoop = string.Join(",", Enumerable.Range(0, n)
            .Select(i => "#" + Add($"ORIENTED_EDGE('',*,*,#{tE[i]},.T.)")));
        int tBound = Add($"FACE_OUTER_BOUND('',#{Add($"EDGE_LOOP('',({tLoop}))")},.T.)");
        int tPlane = Add($"PLANE('',#{Add($"AXIS2_PLACEMENT_3D('',#{tPts[0]},#{dirZ},#{dirX})")})");
        Add($"ADVANCED_FACE('',(#{tBound}),#{tPlane},.T.)");

        if (cylRadiiHintMm is not null)
            foreach (double r in cylRadiiHintMm)
                Add($"CYLINDRICAL_SURFACE('',#{Add($"AXIS2_PLACEMENT_3D('',#{bPts[0]},#{dirZ},#{dirX})")},{F(r)})");
        sb.AppendLine("ENDSEC;\nEND-ISO-10303-21;");
        return sb.ToString();
    }
}
