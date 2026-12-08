using System.Numerics;
using Silk.NET.OpenGL;

namespace Pressbrake.Hmi.Avalonia.Rendering;

/// <summary>
/// Multi-prism 3D tooling geometry for <see cref="FoilOpenGlRenderer"/>: renders true hollow
/// <c>C-Feature</c> Gooseneck punches (nose + lower neck + offset back spine + clamp collar with open
/// recess cavity), stepped <c>Left/Right Horn</c> end ears, V-die, and 2-point CPF backgauge fingers.
/// </summary>
public sealed partial class FoilOpenGlRenderer
{
    private void DrawLowerDieTableAndBackgauge(
        GL api, FoilHingeKinematicsClient.FoilRenderFrame frame, float zc, float spanZ)
    {
        float z0 = zc - 0.5f * spanZ, z1 = zc + 0.5f * spanZ;
        if (!TryDrawExtrudedDieStations(api, frame, zc, spanZ))
        {
            bool dieHit = frame.HasCollision && frame.CollidingGroup is "DIE" or "TABLE";
            float halfV = (float)Math.Max(5.0, frame.DieOpeningVMm * 0.5);
            var dieCol = dieHit ? SheetColRed : DieSteelCol;
            DrawBox(api, new(-34f, -58f, z0), new(-halfV, -1.2f, z1), dieCol, 1f);
            DrawBox(api, new(halfV, -58f, z0), new(34f, -1.2f, z1), dieCol, 1f);
            DrawBox(api, new(-34f, -58f, z0), new(34f, -(halfV * 0.9f + 4f), z1), dieCol, 1f);
            DrawBox(api, new(-75f, -135f, zc - 0.72f * spanZ), new(75f, -58f, zc + 0.72f * spanZ), TableBlueCol, 1f);
        }

        // 2-point CPF Backgauge fingers at actual (X1, Z1) & (X2, Z2) and height R (+ amber Retract tint)
        bool bgHit = frame.HasCollision && frame.CollidingGroup == "BACKGAUGE";
        var bgCol = bgHit ? SheetColRed : (frame.RetractEnabled ? BackgaugeRetractAmber : BackgaugeOrange);
        float bgx1 = (float)Math.Max(12.0, frame.BackgaugeXMm);
        float bgx2 = (float)Math.Max(12.0, frame.BackgaugeX2Mm > 1.0 ? frame.BackgaugeX2Mm : frame.BackgaugeXMm);
        float bgr = (float)frame.BackgaugeRMm;
        float fz1 = frame.FingerZ1Mm > 1.0 && frame.FingerZ2Mm > frame.FingerZ1Mm + 5.0
            ? (float)frame.FingerZ1Mm : zc - 0.30f * spanZ;
        float fz2 = frame.FingerZ1Mm > 1.0 && frame.FingerZ2Mm > frame.FingerZ1Mm + 5.0
            ? (float)frame.FingerZ2Mm : zc + 0.30f * spanZ;

        DrawBox(api, new(bgx1 + 2f, bgr - 16f, fz1 - 9f), new(bgx1 + 34f, bgr - 1f, fz1 + 9f), bgCol, 1f);
        DrawBox(api, new(bgx2 + 2f, bgr - 16f, fz2 - 9f), new(bgx2 + 34f, bgr - 1f, fz2 + 9f), bgCol, 1f);
        float beamX = MathF.Max(bgx1, bgx2) + 34f;
        DrawBox(api, new(beamX, bgr - 30f, MathF.Min(z0, fz1 - 20f)), new(beamX + 26f, bgr - 8f, MathF.Max(z1, fz2 + 20f)), DieSteelCol, 1f);
    }

    private void DrawUpperPunchAndRam(
        GL api, FoilHingeKinematicsClient.FoilRenderFrame frame, float zc, float spanZ, bool ghostUpperTool)
    {
        if (TryDrawExtrudedPunchStations(api, frame, zc, spanZ, ghostUpperTool)) return;
        float pTip = (float)frame.PunchTipYMm;
        float pH = (float)Math.Max(65.0, frame.PunchHeightMm);
        float pTop = pTip + pH;
        float pAlpha = ghostUpperTool ? 0.38f : 0.92f;
        bool pHit = frame.HasCollision && frame.CollidingGroup is "PUNCH" or "EXTRACTION";
        bool rHit = frame.HasCollision && frame.CollidingGroup == "RAM";
        float z0 = zc - 0.5f * spanZ, z1 = zc + 0.5f * spanZ;
        var pCol = pHit ? SheetColRed : PunchSteelCol;
        var hornCol = pHit ? SheetColRed : HornSteelCol;

        // Stepped Left/Right Horn relief notches upper body inward while keeping horn ear at lower nose
        float hornCut = (frame.HasLeftHorn || frame.HasRightHorn) && spanZ > 80f
            ? MathF.Min((float)Math.Max(22.0, frame.HornClearanceMm), 0.24f * spanZ) : 0f;
        float uz0 = frame.HasLeftHorn ? z0 + hornCut : z0;
        float uz1 = frame.HasRightHorn ? z1 - hornCut : z1;

        var cFeats = frame.PunchCFeatures;
        bool isGoose = (cFeats is { Count: > 0 })
            || string.Equals(frame.PunchShape, "GOOSENECK", StringComparison.OrdinalIgnoreCase)
            || string.Equals(frame.PunchShape, "ACUTE", StringComparison.OrdinalIgnoreCase);

        if (isGoose)
        {
            // Real hollow C-Feature multi-prism Gooseneck / Dual-Cavity Omega: V-nose + lower neck + offset spine + clamp
            var effFeats = (cFeats is { Count: > 0 } ? cFeats : [new Pressbrake.Contracts.Dto.PunchCFeatureDto(-1, 4.8, 20.0, Math.Max(48.0, pH - 28.0))])
                .Select(f => frame.PunchFlipped ? new Pressbrake.Contracts.Dto.PunchCFeatureDto(-f.CSide, -f.CDepthMm, f.CLowMm, f.CHighMm) : f)
                .ToArray();
            var negCf = effFeats.FirstOrDefault(f => f.CSide < 0);
            var posCf = effFeats.FirstOrDefault(f => f.CSide > 0);
            float rawLow = (float)(negCf is not null && posCf is not null ? Math.Min(negCf.CLowMm, posCf.CLowMm) : (negCf ?? posCf)!.CLowMm);
            float rawHigh = (float)(negCf is not null && posCf is not null ? Math.Max(negCf.CHighMm, posCf.CHighMm) : (negCf ?? posCf)!.CHighMm);
            float cLowY = pTip + MathF.Min(pH - 28f, MathF.Max(18f, rawLow));
            float cHighY = pTip + MathF.Min(pH - 18f, MathF.Max(cLowY - pTip + 14f, rawHigh));

            // 1. Lower V-nose + optional Left/Right Horn cheek ears
            DrawPunchNosePrism(api, pTip, pTip + 18f, 9.5f, z0, z1, pCol, pAlpha);
            if (cLowY > pTip + 18.2f)
                DrawBox(api, new(-9.5f, pTip + 18f, z0), new(9.5f, cLowY, z1), pCol, pAlpha);

            // 2. Solid spine strictly OUTSIDE hollow C-Feature cavity(ies)
            float spineMinX, spineMaxX;
            if (negCf is not null && posCf is not null)
            {
                spineMinX = (float)negCf.CDepthMm;
                spineMaxX = (float)posCf.CDepthMm;
                if (spineMaxX - spineMinX < 4.0f) { float mid = 0.5f * (spineMinX + spineMaxX); spineMinX = mid - 2f; spineMaxX = mid + 2f; }
            }
            else if (negCf is not null)
            {
                spineMinX = (float)negCf.CDepthMm; spineMaxX = spineMinX + 6.0f;
            }
            else
            {
                spineMaxX = (float)posCf!.CDepthMm; spineMinX = spineMaxX - 6.0f;
            }
            DrawBox(api, new(spineMinX, cLowY, uz0), new(spineMaxX, cHighY, uz1), pCol, pAlpha);

            // 3. Upper transition shoulder + clamp collar above C-high (hollow cavity below remains open!)
            DrawBox(api, new(-20f, cHighY, uz0), new(20f, pTop, uz1), pCol, pAlpha);
        }
        else
        {
            DrawPunchNosePrism(api, pTip, pTip + 18f, 14f, z0, z1, pCol, pAlpha);
            DrawBox(api, new(-14f, pTip + 18f, uz0), new(14f, pTop, uz1), pCol, pAlpha);
        }

        // Visually highlight Left/Right Horn end ears at z0 / z1 for instant operator verification
        if (frame.HasLeftHorn && hornCut > 2f)
            DrawBox(api, new(-10f, pTip + 16f, z0), new(10f, pTip + 38f, z0 + hornCut), hornCol, MathF.Min(0.95f, pAlpha + 0.14f));
        if (frame.HasRightHorn && hornCut > 2f)
            DrawBox(api, new(-10f, pTip + 16f, z1 - hornCut), new(10f, pTip + 38f, z1), hornCol, MathF.Min(0.95f, pAlpha + 0.14f));

        // Upper Ram beam
        DrawBox(api, new(-45f, pTop, zc - 0.72f * spanZ), new(45f, pTop + 65f, zc + 0.72f * spanZ),
            rHit ? SheetColRed : DieSteelCol, pAlpha * 0.85f);
    }

    private void DrawBox(GL api, Vector3 mn, Vector3 mx, Vector3 col, float alpha)
    {
        var size = mx - mn;
        var center = 0.5f * (mn + mx);
        SetModelTransform(api, Matrix4x4.CreateScale(size) * Matrix4x4.CreateTranslation(center));
        DrawStaticMesh(api, _cubeVao, (uint)FoilToolingMeshCache.UnitCubeIndices.Length, col, alpha);
    }

    private void DrawPunchNosePrism(GL api, float yTip, float ySh, float hw, float z0, float z1, Vector3 col, float alpha)
    {
        SetModelTransform(api, Matrix4x4.Identity);
        float[] v = [
            0,yTip,z0,-0.78f,-0.62f,0, -hw,ySh,z0,-0.78f,-0.62f,0, -hw,ySh,z1,-0.78f,-0.62f,0, 0,yTip,z1,-0.78f,-0.62f,0,
            0,yTip,z1, 0.78f,-0.62f,0,  hw,ySh,z1, 0.78f,-0.62f,0,  hw,ySh,z0, 0.78f,-0.62f,0, 0,yTip,z0, 0.78f,-0.62f,0,
            0,yTip,z1,0,0,1, hw,ySh,z1,0,0,1, -hw,ySh,z1,0,0,1, 0,yTip,z0,0,0,-1, -hw,ySh,z0,0,0,-1, hw,ySh,z0,0,0,-1];
        uint[] idx = [0,1,2,0,2,3, 4,5,6,4,6,7, 8,9,10, 11,12,13];
        DrawTriangles(api, v, idx, col, alpha);
    }
}
