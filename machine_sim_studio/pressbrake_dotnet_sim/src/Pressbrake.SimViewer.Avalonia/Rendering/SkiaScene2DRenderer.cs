using Pressbrake.Contracts.Dto;
using SkiaSharp;

namespace Pressbrake.Hmi.Avalonia.Rendering;

public static class SkiaScene2DRenderer
{
    public static readonly SKColor BackgroundColor = new(18, 22, 30);
    internal static bool IsValidMm(double v) => double.IsFinite(v) && Math.Abs(v) <= 1_000_000.0;

    internal static (float R, float G, float B, SKColor Sk) RoleColor(string? role) => role switch
    {
        "UPPER_BEAM" => (0.30f, 0.38f, 0.50f, new(76, 98, 128)), "PUNCH" => (0.23f, 0.64f, 0.89f, new(58, 162, 228)),
        "SHEET" => (0.92f, 0.77f, 0.28f, new(235, 196, 72)), "DIE" => (0.36f, 0.72f, 0.54f, new(92, 184, 138)),
        "LOWER_BED" => (0.35f, 0.38f, 0.43f, new(88, 96, 110)), "BACKGAUGE_FINGER" => (0.73f, 0.49f, 0.91f, new(186, 124, 232)),
        _ => (0.54f, 0.58f, 0.63f, new(138, 148, 160))
    };

    private static (double Cx, double Cy, double Scale) ComputeTransform(RenderSceneDto? scene, int w, int h, SceneCameraState cam)
    {
        double minX = double.PositiveInfinity, maxX = double.NegativeInfinity, minY = double.PositiveInfinity, maxY = double.NegativeInfinity;
        if (scene is not null)
        {
            foreach (var poly in scene.Polygons2D) if (poly?.Points is not null) foreach (var pt in poly.Points) if (pt is not null && IsValidMm(pt.XMm) && IsValidMm(pt.YMm)) { minX = Math.Min(minX, pt.XMm); maxX = Math.Max(maxX, pt.XMm); minY = Math.Min(minY, pt.YMm); maxY = Math.Max(maxY, pt.YMm); }
            foreach (var mk in scene.CollisionMarkers) if (mk?.ContactPoint is { } cp && IsValidMm(cp.XMm) && IsValidMm(cp.YMm)) { minX = Math.Min(minX, cp.XMm); maxX = Math.Max(maxX, cp.XMm); minY = Math.Min(minY, cp.YMm); maxY = Math.Max(maxY, cp.YMm); }
        }
        if (!double.IsFinite(minX) || !double.IsFinite(maxX)) { minX = -50; maxX = 50; minY = -50; maxY = 50; }
        double cx = (minX + maxX) * 0.5 - (IsValidMm(cam.PanX) ? cam.PanX : 0.0), cy = (minY + maxY) * 0.5 - (IsValidMm(cam.PanY) ? cam.PanY : 0.0);
        double zoom = Math.Clamp(double.IsFinite(cam.Zoom) && cam.Zoom > 0 ? cam.Zoom : 1.0, 0.25, 8.0);
        return (cx, cy, Math.Min(Math.Max(16.0, w - 56.0) / Math.Max(10.0, maxX - minX), Math.Max(16.0, h - 72.0) / Math.Max(10.0, maxY - minY)) * zoom);
    }

    public static (float X, float Y) ProjectPoint(RenderSceneDto? scene, Point2DDto pt, int width, int height, SceneCameraState cam)
    {
        int w = Math.Clamp(width, 16, 4096), h = Math.Clamp(height, 16, 4096);
        var (cx, cy, scale) = ComputeTransform(scene, w, h, cam);
        double px = IsValidMm(pt.XMm) ? pt.XMm : 0.0, py = IsValidMm(pt.YMm) ? pt.YMm : 0.0;
        return ((float)(w * 0.5 + (px - cx) * scale), (float)(h * 0.5 - (py - cy) * scale));
    }

    public static SKBitmap RenderToBitmap(RenderSceneDto? scene, int width, int height, SceneCameraState cam)
    {
        int w = Math.Clamp(width, 16, 4096), h = Math.Clamp(height, 16, 4096);
        var bmp = new SKBitmap(w, h, SKColorType.Bgra8888, SKAlphaType.Premul);
        try
        {
            using var canvas = new SKCanvas(bmp); canvas.Clear(BackgroundColor);
            var (cx, cy, scale) = ComputeTransform(scene, w, h, cam);
            SKPoint Map(Point2DDto p) => new((float)(w * 0.5 + (p.XMm - cx) * scale), (float)(h * 0.5 - (p.YMm - cy) * scale));
            if (scene is not null)
            {
                foreach (var poly in scene.Polygons2D)
                {
                    if (poly?.Points is not { Count: >= 3 }) continue;
                    var valid = poly.Points.Where(p => p is not null && IsValidMm(p.XMm) && IsValidMm(p.YMm)).ToArray();
                    if (valid.Length < 3) continue;
                    var col = RoleColor(poly.Role).Sk;
                    using var path = new SKPath(); path.MoveTo(Map(valid[0]));
                    for (int i = 1; i < valid.Length; i++) path.LineTo(Map(valid[i]));
                    path.Close();
                    using var fill = new SKPaint { Color = col, Style = SKPaintStyle.Fill, IsAntialias = true };
                    using var stroke = new SKPaint { Color = new((byte)Math.Min(255, col.Red + 30), (byte)Math.Min(255, col.Green + 30), (byte)Math.Min(255, col.Blue + 30)), Style = SKPaintStyle.Stroke, StrokeWidth = 1.5f, IsAntialias = true };
                    canvas.DrawPath(path, fill); canvas.DrawPath(path, stroke);
                }
                foreach (var mk in scene.CollisionMarkers)
                {
                    if (mk?.ContactPoint is not { } cp || !IsValidMm(cp.XMm) || !IsValidMm(cp.YMm)) continue;
                    var sp = Map(cp);
                    SKColor mc = mk.Severity switch { "COLLISION_CRITICAL" => new(242, 42, 42), "UNVERIFIED_GEOMETRY" => new(245, 214, 66), _ => new(245, 148, 36) };
                    using var mp = new SKPaint { Color = mc, Style = SKPaintStyle.Fill, IsAntialias = true };
                    using var mr = new SKPaint { Color = mc, Style = SKPaintStyle.Stroke, StrokeWidth = 2f, IsAntialias = true };
                    canvas.DrawCircle(sp, 5.5f, mp); canvas.DrawCircle(sp, 10.5f, mr);
                    canvas.DrawLine(sp.X - 13f, sp.Y, sp.X + 13f, sp.Y, mr); canvas.DrawLine(sp.X, sp.Y - 13f, sp.X, sp.Y + 13f, mr);
                }
            }
            string badge = scene?.CollisionBadge ?? RenderSceneDto.RequiredCollisionBadge;
            using var bgPaint = new SKPaint { Color = new(28, 38, 52, 230), Style = SKPaintStyle.Fill };
            using var txtPaint = new SKPaint { Color = new(235, 242, 250), TextSize = 13f, IsAntialias = true };
            canvas.DrawRect(8f, 6f, 232f, 20f, bgPaint); canvas.DrawText(badge, 14f, 20f, txtPaint);
            if (scene is null) { canvas.DrawRect(8f, 28f, 108f, 20f, bgPaint); canvas.DrawText("NO_SCENE", 14f, 42f, txtPaint); }
            return bmp;
        }
        catch { bmp.Dispose(); throw; }
    }
}
