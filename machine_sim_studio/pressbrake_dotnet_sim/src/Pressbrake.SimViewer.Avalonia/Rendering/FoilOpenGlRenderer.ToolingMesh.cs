using System.Numerics;
using System.Runtime.CompilerServices;
using Pressbrake.Contracts.Dto;
using Silk.NET.OpenGL;

namespace Pressbrake.Hmi.Avalonia.Rendering;

/// <summary>
/// Station-level 3D extruded tooling visual descriptor attached to <see cref="FoilHingeKinematicsClient.FoilRenderFrame"/>.
/// </summary>
public sealed record FoilStationMeshSpec(
    int StationNumber,
    bool IsActiveStation,
    double ZStartMm,
    double LengthMm,
    bool PunchFlipped,
    bool HasLeftHorn,
    bool HasRightHorn,
    double HornClearanceMm,
    double HornEarHeightMm,
    double PunchHeightMm,
    double DieHeightMm,
    double HolderHeightMm,
    double HolderFrontXMm,
    double HolderRearXMm,
    double RiserHeightMm,
    double RiserHalfWidthMm,
    IReadOnlyList<Point2DDto> PunchContour2D,
    IReadOnlyList<Point2DDto> DieContour2D);

public sealed record FoilToolingRenderData(IReadOnlyList<FoilStationMeshSpec> Stations);

/// <summary>
/// Pure <c>.NET 10</c> real 2D-to-3D extruded mesh renderer for <see cref="FoilOpenGlRenderer"/> (<c>TOOLING-U7</c>):
/// triangulates arbitrary CCW <c>Contour2DMm</c> profiles via ear-clipping, extrudes closed 3D meshes along
/// every multi-station <c>z_i</c> span with stepped <c>Left/Right Horn</c> reliefs, renders asymmetric
/// <c>HOLDER</c> clamp blocks (red on <c>COLLISION_HOLDER</c>), and renders <c>Die Riser</c> adapters.
/// </summary>
public sealed partial class FoilOpenGlRenderer
{
    private static readonly Vector3 HolderSteelCol = new(0.68f, 0.45f, 0.16f);
    private static readonly Vector3 RiserTealCol = new(0.14f, 0.52f, 0.50f);
    private uint _cubeVao, _cubeVbo, _cubeEbo;
    private readonly Dictionary<FoilToolingMeshCache.ExtrudedMeshBuffers, (uint Vao, uint Vbo, uint Ebo, uint Count)> _gpuMeshCache = new();

    private void InitializeStaticToolingGpuBuffers(GL api) =>
        (_cubeVao, _cubeVbo, _cubeEbo, _) = UploadStaticMesh(api, FoilToolingMeshCache.UnitCubeVerts, FoilToolingMeshCache.UnitCubeIndices);

    private static (uint Vao, uint Vbo, uint Ebo, uint Count) UploadStaticMesh(GL api, float[] posNorm, uint[] indices)
    {
        uint vao = api.GenVertexArray(), vbo = api.GenBuffer(), ebo = api.GenBuffer();
        api.BindVertexArray(vao);
        api.BindBuffer(BufferTargetARB.ArrayBuffer, vbo);
        api.BufferData<float>(BufferTargetARB.ArrayBuffer, (nuint)(posNorm.Length * sizeof(float)), posNorm.AsSpan(), BufferUsageARB.StaticDraw);
        api.BindBuffer(BufferTargetARB.ElementArrayBuffer, ebo);
        api.BufferData<uint>(BufferTargetARB.ElementArrayBuffer, (nuint)(indices.Length * sizeof(uint)), indices.AsSpan(), BufferUsageARB.StaticDraw);
        api.EnableVertexAttribArray(0); api.VertexAttribPointer(0, 3, GLEnum.Float, false, 6 * sizeof(float), 0);
        api.EnableVertexAttribArray(1); api.VertexAttribPointer(1, 3, GLEnum.Float, false, 6 * sizeof(float), 3 * sizeof(float));
        api.BindVertexArray(0);
        return (vao, vbo, ebo, (uint)indices.Length);
    }

    private void DrawStaticMesh(GL api, uint vao, uint indexCount, Vector3 col, float alpha)
    {
        if (vao == 0 || indexCount == 0) return;
        if (_triColLoc >= 0) api.Uniform3(_triColLoc, col.X, col.Y, col.Z);
        if (_triAlphaLoc >= 0) api.Uniform1(_triAlphaLoc, alpha);
        api.BindVertexArray(vao);
        api.DrawElements(PrimitiveType.Triangles, indexCount, DrawElementsType.UnsignedInt, in Unsafe.NullRef<byte>());
    }

    private void ReleaseToolingGpuBuffers(GL? api, bool keepCube = false)
    {
        if (api is not null)
        {
            foreach (var g in _gpuMeshCache.Values) { api.DeleteVertexArray(g.Vao); api.DeleteBuffer(g.Vbo); api.DeleteBuffer(g.Ebo); }
            if (!keepCube)
            {
                if (_cubeVao != 0) api.DeleteVertexArray(_cubeVao);
                if (_cubeVbo != 0) api.DeleteBuffer(_cubeVbo);
                if (_cubeEbo != 0) api.DeleteBuffer(_cubeEbo);
            }
        }
        _gpuMeshCache.Clear();
        if (!keepCube) _cubeVao = _cubeVbo = _cubeEbo = 0;
    }

    private bool TryDrawExtrudedDieStations(GL api, FoilHingeKinematicsClient.FoilRenderFrame frame, float zc, float spanZ)
    {
        if (frame.ToolingVisuals is not { Stations.Count: > 0 } tv) return false;
        bool dieHit = frame.HasCollision && frame.CollidingGroup is "DIE" or "TABLE";
        float minTableTopY = -60f;
        float bedZMin = zc - 0.72f * spanZ, bedZMax = zc + 0.72f * spanZ;

        foreach (var st in tv.Stations)
        {
            float z0 = (float)st.ZStartMm, z1 = (float)(st.ZStartMm + Math.Max(20.0, st.LengthMm));
            bedZMin = MathF.Min(bedZMin, z0 - 40f);
            bedZMax = MathF.Max(bedZMax, z1 + 40f);
            var col = st.IsActiveStation && dieHit ? SheetColRed : (st.IsActiveStation ? DieSteelCol : DieSteelCol * 0.78f);

            if (st.DieContour2D.Count >= 3)
                DrawExtrudedContour2D(api, st.DieContour2D, 0f, z0, z1, flipX: false, col, 1.0f);
            else
                DrawBox(api, new(-28f, (float)-st.DieHeightMm, z0), new(28f, -1.5f, z1), col, 1.0f);

            float dieBottomY = (float)-Math.Max(40.0, st.DieHeightMm);
            if (st.RiserHeightMm > 0.5)
            {
                float rHw = (float)Math.Max(10.0, st.RiserHalfWidthMm);
                float rBotY = dieBottomY - (float)st.RiserHeightMm;
                DrawBox(api, new(-rHw, rBotY, z0), new(rHw, dieBottomY, z1), st.IsActiveStation && dieHit ? SheetColRed : RiserTealCol, 1.0f);
                minTableTopY = MathF.Min(minTableTopY, rBotY);
            }
            else
                minTableTopY = MathF.Min(minTableTopY, dieBottomY);
        }

        DrawBox(api, new(-82f, minTableTopY - 80f, bedZMin), new(82f, minTableTopY, bedZMax), TableBlueCol, 1.0f);
        return true;
    }

    private bool TryDrawExtrudedPunchStations(
        GL api, FoilHingeKinematicsClient.FoilRenderFrame frame, float zc, float spanZ, bool ghostUpperTool)
    {
        if (frame.ToolingVisuals is not { Stations.Count: > 0 } tv) return false;
        float pTip = (float)frame.PunchTipYMm;
        float pAlpha = ghostUpperTool ? 0.38f : 0.92f;
        bool pHit = frame.HasCollision && frame.CollidingGroup is "PUNCH" or "EXTRACTION";
        bool hHit = frame.HasCollision && frame.CollidingGroup == "HOLDER";
        bool rHit = frame.HasCollision && frame.CollidingGroup == "RAM";

        float maxRamBottomY = pTip + (float)Math.Max(65.0, frame.PunchHeightMm);
        float bedZMin = zc - 0.72f * spanZ, bedZMax = zc + 0.72f * spanZ;

        foreach (var st in tv.Stations)
        {
            float z0 = (float)st.ZStartMm, len = (float)Math.Max(20.0, st.LengthMm), z1 = z0 + len;
            bedZMin = MathF.Min(bedZMin, z0 - 40f);
            bedZMax = MathF.Max(bedZMax, z1 + 40f);
            float alpha = st.IsActiveStation ? pAlpha : pAlpha * 0.65f;
            var pCol = st.IsActiveStation && pHit ? SheetColRed : PunchSteelCol;
            var hornCol = st.IsActiveStation && pHit ? SheetColRed : HornSteelCol;

            float hornCut = (st.HasLeftHorn || st.HasRightHorn) && len > 65f
                ? MathF.Min((float)Math.Max(24.0, st.HornClearanceMm), 0.25f * len) : 0f;
            float uz0 = st.HasLeftHorn ? z0 + hornCut : z0;
            float uz1 = st.HasRightHorn ? z1 - hornCut : z1;

            if (st.PunchContour2D.Count >= 3)
            {
                // Extrude main full-height profile along [uz0, uz1]
                DrawExtrudedContour2D(api, st.PunchContour2D, pTip, uz0, uz1, st.PunchFlipped, pCol, alpha);
                // Extrude stepped lower Horn ears along [z0, uz0] and [uz1, z1] (clipped at HornEarHeightMm)
                if (st.HasLeftHorn && hornCut > 2f)
                    DrawClippedHornEar(api, st.PunchContour2D, pTip, z0, uz0, (float)st.HornEarHeightMm, st.PunchFlipped, hornCol, MathF.Min(0.95f, alpha + 0.14f));
                if (st.HasRightHorn && hornCut > 2f)
                    DrawClippedHornEar(api, st.PunchContour2D, pTip, uz1, z1, (float)st.HornEarHeightMm, st.PunchFlipped, hornCol, MathF.Min(0.95f, alpha + 0.14f));
            }
            else
                DrawBox(api, new(-14f, pTip, uz0), new(14f, pTip + (float)st.PunchHeightMm, uz1), pCol, alpha);

            float pTop = pTip + (float)Math.Max(65.0, st.PunchHeightMm);
            float hTop = pTop;
            if (st.HolderHeightMm > 1.0)
            {
                hTop = pTop + (float)st.HolderHeightMm;
                var hCol = st.IsActiveStation && hHit ? SheetColRed : HolderSteelCol;
                DrawBox(api, new((float)-Math.Max(10.0, st.HolderFrontXMm), pTop, uz0),
                    new((float)Math.Max(10.0, st.HolderRearXMm), hTop, uz1), hCol, MathF.Min(0.92f, alpha + 0.12f));
            }
            maxRamBottomY = MathF.Max(maxRamBottomY, hTop);
        }

        DrawBox(api, new(-48f, maxRamBottomY, bedZMin), new(48f, maxRamBottomY + 65f, bedZMax),
            rHit ? SheetColRed : DieSteelCol, pAlpha * 0.85f);
        return true;
    }

    private void DrawClippedHornEar(
        GL api, IReadOnlyList<Point2DDto> contour, float yOffset, float z0, float z1, float earH, bool flipX, Vector3 col, float alpha)
    {
        var clipped = ClipContourBelowY(contour, Math.Max(22.0, earH));
        if (clipped.Count >= 3)
            DrawExtrudedContour2D(api, clipped, yOffset, z0, z1, flipX, col, alpha);
    }

    public static List<Point2DDto> ClipContourBelowY(IReadOnlyList<Point2DDto> contour, double yCut)
    {
        if (contour.Count < 3) return [];
        var outPts = new List<Point2DDto>(contour.Count + 2);
        for (int i = 0; i < contour.Count; i++)
        {
            var a = contour[i]; var b = contour[(i + 1) % contour.Count];
            bool aIn = a.YMm <= yCut + 1e-6, bIn = b.YMm <= yCut + 1e-6;
            if (aIn && bIn) outPts.Add(b);
            else if (aIn != bIn && Math.Abs(b.YMm - a.YMm) > 1e-9)
            {
                double t = (yCut - a.YMm) / (b.YMm - a.YMm);
                outPts.Add(new(a.XMm + t * (b.XMm - a.XMm), yCut));
                if (bIn) outPts.Add(b);
            }
        }
        var cleaned = DeduplicateClosePoints(outPts);
        if (cleaned.Count < 3) return [];
        double area2 = 0.0;
        for (int i = 0; i < cleaned.Count; i++)
        { var p = cleaned[i]; var q = cleaned[(i + 1) % cleaned.Count]; area2 += p.XMm * q.YMm - q.XMm * p.YMm; }
        if (area2 < 0.0) cleaned.Reverse();
        return Math.Abs(area2) > 2.0 ? cleaned : [];
    }

    private void DrawExtrudedContour2D(
        GL api, IReadOnlyList<Point2DDto> rawContour, float yOffset, float z0, float z1, bool flipX, Vector3 col, float alpha)
    {
        var cached = FoilToolingMeshCache.GetOrBuildExtrudedContour(rawContour, z0, z1, flipX);
        if (cached is null) return;
        if (!_gpuMeshCache.TryGetValue(cached, out var gpu))
        {
            if (_gpuMeshCache.Count >= 32) ReleaseToolingGpuBuffers(api, keepCube: true);
            gpu = UploadStaticMesh(api, cached.InterleavedPosNorm, cached.Indices);
            _gpuMeshCache[cached] = gpu;
        }
        SetModelTransform(api, MathF.Abs(yOffset) > 1e-4f ? Matrix4x4.CreateTranslation(0f, yOffset, 0f) : Matrix4x4.Identity);
        DrawStaticMesh(api, gpu.Vao, gpu.Count, col, alpha);
    }

    private static List<Point2DDto> DeduplicateClosePoints(List<Point2DDto> pts)
    {
        var outList = new List<Point2DDto>(pts.Count);
        foreach (var p in pts)
            if (outList.Count == 0 || Math.Abs(p.XMm - outList[^1].XMm) + Math.Abs(p.YMm - outList[^1].YMm) > 0.05)
                outList.Add(p);
        if (outList.Count > 2 && Math.Abs(outList[0].XMm - outList[^1].XMm) + Math.Abs(outList[0].YMm - outList[^1].YMm) <= 0.05)
            outList.RemoveAt(outList.Count - 1);
        return outList;
    }
}
