// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System.Globalization;
using System.Text.RegularExpressions;
using AgOpenWeb.Models.Base;
using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Services.Coverage;
using NUnit.Framework;
using SkiaSharp;

namespace AgOpenWeb.RemoteServer.Tests;

/// <summary>
/// The painted area's edge is cut sharp in the page (js/map-layers.js, <c>COV_HALF</c>; fork only): a cell of the
/// coverage image holds the share of it painted as its alpha, and the page draws the painted area where that alpha,
/// sampled between the cells, is at least the alpha the host gives a cell half painted. The host's alpha is not the
/// share itself (a cell 75 % painted is sent whole, <see cref="CoverageMapService.GetDisplayCellAlpha255"/>), so the
/// page's number must follow it: cut at another alpha, every edge would move in or out by part of a cell.
/// </summary>
[TestFixture, NonParallelizable]
public class PaintedAreaEdgeTests
{
    [Test]
    public void The_page_cuts_the_painted_area_where_the_host_says_a_cell_is_half_painted()
    {
        var store = new ConfigurationStore();
        ConfigurationStore.SetInstance(store);
        store.Display.DisplayResolutionMultiplier = 2.0; // 0.2 m cells: two by two detection cells each
        store.Tool.CoverageMargin = 0;                   // cm: the strip's edges as given
        var svc = new CoverageMapService(store);
        svc.SetFieldBounds(-200, 200, -200, 200); // the strip far from its edges: the grid does not grow

        // A strip whose left edge runs through the middle of a column of cells (10.0 to 10.2 m): each of them is
        // half painted, its right detection cell in, its left one out.
        svc.StartMapping(0, new Vec2(10.1, 0), new Vec2(20, 0));
        for (double n = 0.5; n <= 10; n += 0.5) svc.AddCoveragePoint(0, new Vec2(10.1, n), new Vec2(20, n));
        svc.StopMapping(0);
        Assume.That(svc.DisplayDimensions!.Value.CellSize, Is.EqualTo(0.2).Within(1e-9));

        var cells = svc.GetPaintedDisplayCells();
        int leftColumn = cells.Min(c => c.X);
        var edge = cells.Where(c => c.X == leftColumn).Select(c => c.Alpha).Distinct().ToList();
        var inside = cells.Where(c => c.X == leftColumn + 2).Select(c => c.Alpha).Distinct().ToList();
        double pageCut = PageCut();
        Assert.Multiple(() =>
        {
            Assert.That(inside, Is.EqualTo(new[] { 255 }), "the cells inside the strip are whole");
            Assert.That(edge, Has.Count.EqualTo(1), "every cell of the edge column is painted alike");
            Assert.That(edge[0] / 255.0, Is.EqualTo(pageCut).Within(1.0 / 255), "a cell half painted is cut at its own alpha");
        });
    }

    /// <summary>
    /// The number above is only half of it: the shader must cut there, in every look. The page's own shader
    /// (COV_WORK_SKSL, COV_HALF put in as the page puts it) is run here in Skia, the same engine the page's CanvasKit is
    /// built from: a cell painted a little less than half comes out clear, a little more comes out whole, in the texture,
    /// the colour with the pattern and the plain colour. A cut moved, left out or overwritten fails here, and so does a
    /// draw that stops giving the shader its softness.
    /// </summary>
    [TestCase(0, TestName = "The_shader_cuts_the_painted_area_at_that_alpha(texture)")]
    [TestCase(1, TestName = "The_shader_cuts_the_painted_area_at_that_alpha(colour with pattern)")]
    [TestCase(2, TestName = "The_shader_cuts_the_painted_area_at_that_alpha(plain colour)")]
    public void The_shader_cuts_the_painted_area_at_that_alpha(int mode)
    {
        double cut = PageCut();
        var sksl = Regex.Match(MapLayersJs(), @"const COV_WORK_SKSL = `(.*?)`;", RegexOptions.Singleline);
        Assert.That(sksl.Success, "COV_WORK_SKSL in js/map-layers.js");
        string source = sksl.Groups[1].Value.Replace("${COV_HALF}", cut.ToString("R", CultureInfo.InvariantCulture));
        Assert.That(source, Does.Not.Contain("${"), "the shader uses no other value of the page");
        using var effect = SKRuntimeEffect.CreateShader(source, out string errors);
        Assert.That(effect, Is.Not.Null, "the page's shader compiles in Skia: " + errors);

        byte below = (byte)Math.Floor((cut - 0.08) * 255), at = (byte)Math.Round(cut * 255), above = (byte)Math.Ceiling((cut + 0.08) * 255);
        Assert.Multiple(() =>
        {
            Assert.That(Drawn(effect!, mode, below), Is.EqualTo(0), "a cell painted a little less than half is not drawn");
            Assert.That(Drawn(effect!, mode, at), Is.InRange(64, 192), "the cut is at the host's half-painted alpha");
            Assert.That(Drawn(effect!, mode, above), Is.EqualTo(255), "a cell painted a little more than half is drawn whole");
            Assert.That(Drawn(effect!, mode, 255), Is.EqualTo(255), "a whole cell is drawn whole");
            Assert.That(Drawn(effect!, mode, 0), Is.EqualTo(0), "an empty cell is not drawn");
        });
    }

    /// <summary>Both draws give the shader its softness: the plain colour as its mode 2, the texture as the work's look.</summary>
    [Test]
    public void Both_painted_area_draws_go_through_the_cut()
    {
        var js = MapLayersJs();
        Assert.Multiple(() =>
        {
            Assert.That(js, Does.Contain("covWorkFx.makeShaderWithChildren([2, 1, covEdgeSoftness()]"),
                "the plain colour is drawn through the cut (mode 2)");
            Assert.That(js, Does.Contain("covWorkFx.makeShaderWithChildren([look.mode, t.luma, covEdgeSoftness()]"),
                "the texture is drawn through the cut");
            Assert.That(js, Does.Contain("if (drawCoverageSharpSk(canvas, minE, minN, maxE, maxN)) return;"),
                "the painted area's draw asks for the sharp one before the bilinear image");
        });
    }

    // The alpha the shader draws for a coverage cell of this alpha (the coverage colour green, a grey tile), one pixel.
    private static byte Drawn(SKRuntimeEffect effect, int mode, byte coverageAlpha)
    {
        var uniforms = new SKRuntimeEffectUniforms(effect) { ["mode"] = (float)mode, ["luma"] = 0.5f, ["soft"] = 0.02f };
        using var cov = SKShader.CreateColor(new SKColor(40, 160, 60, coverageAlpha));
        using var tex = SKShader.CreateColor(new SKColor(128, 128, 128));
        var children = new SKRuntimeEffectChildren(effect) { ["cov"] = cov, ["tex"] = tex };
        using var shader = effect.ToShader(uniforms, children);
        using var surface = SKSurface.Create(new SKImageInfo(1, 1, SKColorType.Rgba8888, SKAlphaType.Premul));
        surface.Canvas.Clear(SKColors.Transparent);
        using var paint = new SKPaint { Shader = shader, BlendMode = SKBlendMode.Src };
        surface.Canvas.DrawRect(0, 0, 1, 1, paint);
        using var pixmap = surface.PeekPixels();
        return pixmap.GetPixelColor(0, 0).Alpha;
    }

    private static string MapLayersJs() => File.ReadAllText(Path.Combine(WwwRoot(), "js", "map-layers.js"));

    // COV_HALF in js/map-layers.js: "a / b" or a number, in brackets or not.
    private static double PageCut()
    {
        var m = Regex.Match(MapLayersJs(), @"^const COV_HALF = \(?\s*([0-9.]+)(?:\s*/\s*([0-9.]+))?\s*\)?\s*;",
            RegexOptions.Multiline);
        Assert.That(m.Success, "COV_HALF in js/map-layers.js");
        double a = double.Parse(m.Groups[1].Value, CultureInfo.InvariantCulture);
        return m.Groups[2].Success ? a / double.Parse(m.Groups[2].Value, CultureInfo.InvariantCulture) : a;
    }

    private static string WwwRoot()
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir != null && !File.Exists(Path.Combine(dir.FullName, "AgOpenWeb.sln"))) dir = dir.Parent;
        Assert.That(dir, Is.Not.Null, "Could not locate repo root (AgOpenWeb.sln) from test base dir.");
        return Path.Combine(dir!.FullName, "Shared", "AgOpenWeb.RemoteServer", "wwwroot");
    }
}
