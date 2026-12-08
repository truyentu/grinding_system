using System.Numerics;
using System.Runtime.CompilerServices;
using Silk.NET.OpenGL;

namespace Pressbrake.Hmi.Avalonia.Rendering;

public sealed partial class PressbrakeGlMeshRenderer
{
    private void DrawLink(GL api, NativeLinkRenderItem link, Matrix4x4 vp, Vector3 color, float alpha)
    {
        if (!_slots.TryGetValue(link.LinkId, out var slot) || slot.Vao == 0 || slot.IndexCount == 0) return;
        var model = Matrix4x4.CreateScale(link.Scale) * link.WorldMatrix;
        SetUniforms(api, model, model * vp, color, alpha);
        api.BindVertexArray(slot.Vao);
        api.DrawElements(PrimitiveType.Triangles, slot.IndexCount, DrawElementsType.UnsignedInt, in Unsafe.NullRef<byte>());
    }

    private void DrawFloorGrid(GL api, Matrix4x4 vp, NativeSceneEnvelope env)
    {
        if (_gridVao == 0 || _gridVertCount == 0) return;
        float span = (float)Math.Clamp(env.BendingLengthMm * 1.4, 800.0, 9000.0);
        var model = Matrix4x4.CreateScale(span, 1f, span)
            * Matrix4x4.CreateTranslation(0f, -940f, (float)(env.BendingLengthMm * 0.5));
        SetUniforms(api, model, model * vp, GridCol, 1.0f);
        api.BindVertexArray(_gridVao); api.DrawArrays(PrimitiveType.Lines, 0, _gridVertCount);
    }

    private void DrawCreaseRibbons(GL api, Matrix4x4 vp, NativeSceneSnapshot snap)
    {
        if (_gridVao == 0 || _gridVertCount == 0) return;
        float cz = (float)(snap.Envelope.BendingLengthMm * 0.5), spanZ = 900f, yTop = 6.5f;
        var wp = snap.Links.FirstOrDefault(l => l.ElementCode == "E22" && l.IsVisible);
        if (wp is not null)
        {
            yTop = Math.Max(4.0f, wp.WorldMatrix.M42 + 4.5f);
            cz = wp.WorldMatrix.M43 > 10f ? wp.WorldMatrix.M43 : cz;
        }
        api.BindVertexArray(_gridVao);
        var activeMod = Matrix4x4.CreateScale(7.5f, 1f, spanZ) * Matrix4x4.CreateTranslation(0f, yTop, cz);
        SetUniforms(api, activeMod, activeMod * vp, ActiveCreaseCol, 1.0f);
        api.DrawArrays(PrimitiveType.Triangles, (int)_gridVertCount, 6);
        var doneMod = Matrix4x4.CreateScale(6.0f, 1f, spanZ) * Matrix4x4.CreateTranslation(-68f, yTop, cz);
        SetUniforms(api, doneMod, doneMod * vp, DoneCreaseCol, 1.0f);
        api.DrawArrays(PrimitiveType.Triangles, (int)_gridVertCount, 6);
    }

    private void SetUniforms(GL api, Matrix4x4 model, Matrix4x4 mvp, Vector3 color, float alpha)
    {
        Span<float> mvpA = stackalloc float[16], modA = stackalloc float[16], nrmA = stackalloc float[9];
        WriteMat4(mvp, mvpA); WriteMat4(model, modA); WriteNormalMat3(model, nrmA);
        if (_mvpLoc >= 0) api.UniformMatrix4(_mvpLoc, 1, false, (ReadOnlySpan<float>)mvpA);
        if (_modelLoc >= 0) api.UniformMatrix4(_modelLoc, 1, false, (ReadOnlySpan<float>)modA);
        if (_normLoc >= 0) api.UniformMatrix3(_normLoc, 1, false, (ReadOnlySpan<float>)nrmA);
        if (_colorLoc >= 0) api.Uniform3(_colorLoc, color.X, color.Y, color.Z);
        if (_alphaLoc >= 0) api.Uniform1(_alphaLoc, alpha);
    }

    private void InitFloorGrid(GL api)
    {
        if (!_budget.TryReserve(FloorGridBytes)) return;
        _gridReserved = FloorGridBytes; TotalReservedBytes += FloorGridBytes;
        const int half = 6;
        var v = new List<float>((half * 2 + 1) * 24 + 36);
        for (int i = -half; i <= half; i++)
        {
            float t = (float)i / half;
            v.AddRange([t, 0f, -1f, 0f, 1f, 0f, t, 0f, 1f, 0f, 1f, 0f]);
            v.AddRange([-1f, 0f, t, 0f, 1f, 0f, 1f, 0f, t, 0f, 1f, 0f]);
        }
        _gridVertCount = (uint)(v.Count / 6);
        v.AddRange([
            -0.5f, 0f, -0.5f, 0f, 1f, 0f,  0.5f, 0f, -0.5f, 0f, 1f, 0f,  0.5f, 0f, 0.5f, 0f, 1f, 0f,
            -0.5f, 0f, -0.5f, 0f, 1f, 0f,  0.5f, 0f,  0.5f, 0f, 1f, 0f, -0.5f, 0f, 0.5f, 0f, 1f, 0f]);
        var arr = v.ToArray();
        _gridVao = api.GenVertexArray(); _gridVbo = api.GenBuffer();
        api.BindVertexArray(_gridVao); api.BindBuffer(BufferTargetARB.ArrayBuffer, _gridVbo);
        api.BufferData<float>(BufferTargetARB.ArrayBuffer,
            (nuint)(arr.Length * sizeof(float)), arr.AsSpan(), BufferUsageARB.StaticDraw);
        api.EnableVertexAttribArray(0); api.VertexAttribPointer(0, 3, GLEnum.Float, false, 6 * sizeof(float), 0);
        api.EnableVertexAttribArray(1); api.VertexAttribPointer(1, 3, GLEnum.Float, false, 6 * sizeof(float), 3 * sizeof(float));
        api.BindVertexArray(0);
    }

    private void ReleaseSlot(GL? api, LinkGpuSlot slot)
    {
        if (api is not null)
        {
            if (slot.Vao != 0) api.DeleteVertexArray(slot.Vao);
            if (slot.Vbo != 0) api.DeleteBuffer(slot.Vbo);
            if (slot.Ebo != 0) api.DeleteBuffer(slot.Ebo);
        }
        if (slot.ReservedBytes > 0)
        {
            _budget.Release(slot.ReservedBytes);
            TotalReservedBytes = Math.Max(0L, TotalReservedBytes - slot.ReservedBytes);
            slot.ReservedBytes = 0;
        }
        slot.Vao = slot.Vbo = slot.Ebo = slot.IndexCount = 0; slot.MeshVersion = -1;
    }

    private static Vector3 ResolveColor(NativeLinkRenderItem link, bool tripped)
    {
        if (string.Equals(link.LinkId, "E12_aopd_laser_guard", StringComparison.OrdinalIgnoreCase))
            return tripped ? AopdTripCol : AopdArmedCol;
        return link.Collision switch
        {
            CollisionSeverityKind.Critical => CriticalCol,
            CollisionSeverityKind.Warning => WarningCol,
            _ => link.BaseColorRgb,
        };
    }

    public static void BuildCameraMatrices(
        NativeSceneEnvelope env, SceneCameraState cam, int w, int h, out Matrix4x4 view, out Matrix4x4 proj)
    {
        float span = (float)Math.Clamp(env.BendingLengthMm, 300.0, 6000.0);
        float dist = span * 1.55f / (float)Math.Clamp(cam.Zoom, 0.25, 8.0);
        float yaw = (float)(cam.YawDeg * Math.PI / 180.0);
        float pitch = (float)(Math.Clamp(cam.PitchDeg, -85.0, 85.0) * Math.PI / 180.0);
        float px = float.IsFinite((float)cam.PanX) ? (float)cam.PanX * 2.0f : 0f;
        float py = float.IsFinite((float)cam.PanY) ? (float)cam.PanY * 2.0f : 0f;
        var target = new Vector3(150f + px, 280f + py, (float)(env.BendingLengthMm * 0.5));
        var eye = target + new Vector3(
            dist * MathF.Cos(pitch) * MathF.Sin(yaw),
            dist * MathF.Sin(pitch),
            dist * MathF.Cos(pitch) * MathF.Cos(yaw));
        view = Matrix4x4.CreateLookAt(eye, target, Vector3.UnitY);
        float f = 1f / MathF.Tan(MathF.PI / 8.0f), nf = 1f / (20f - 30000f);
        proj = new(f / Math.Max(0.2f, (float)w / Math.Max(1, h)), 0f, 0f, 0f,
            0f, f, 0f, 0f, 0f, 0f, 30020f * nf, -1f, 0f, 0f, 2f * 30000f * 20f * nf, 0f);
    }

    private static void WriteMat4(in Matrix4x4 m, Span<float> d)
    {
        d[0] = m.M11; d[1] = m.M12; d[2] = m.M13; d[3] = m.M14;
        d[4] = m.M21; d[5] = m.M22; d[6] = m.M23; d[7] = m.M24;
        d[8] = m.M31; d[9] = m.M32; d[10] = m.M33; d[11] = m.M34;
        d[12] = m.M41; d[13] = m.M42; d[14] = m.M43; d[15] = m.M44;
    }

    private static void WriteNormalMat3(in Matrix4x4 model, Span<float> d)
    {
        if (!Matrix4x4.Invert(model, out var inv)) inv = Matrix4x4.Identity;
        d[0] = inv.M11; d[1] = inv.M21; d[2] = inv.M31;
        d[3] = inv.M12; d[4] = inv.M22; d[5] = inv.M32;
        d[6] = inv.M13; d[7] = inv.M23; d[8] = inv.M33;
    }

    private static uint CompileShader(GL api, ShaderType type, string src)
    {
        uint s = api.CreateShader(type); api.ShaderSource(s, src); api.CompileShader(s);
        api.GetShader(s, ShaderParameterName.CompileStatus, out int ok);
        if (ok != 0) return s;
        api.DeleteShader(s); throw new InvalidOperationException("NATIVE_GL_SHADER_COMPILE_FAILED");
    }
}
