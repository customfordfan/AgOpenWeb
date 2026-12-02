// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System.Globalization;
using System.Text.RegularExpressions;
using AgOpenWeb.Models.Base;
using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Services.Coverage;
using NUnit.Framework;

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
    /// The number above is only half of it: the shader must cut there, in every look. The page's shader (COV_WORK_SKSL)
    /// takes its alpha from a smoothstep about COV_HALF, every look returns that alpha and not the coverage's own, and both
    /// draws give it the softness (the plain colour as its mode 2). A cut moved, left out or bypassed fails here.
    /// </summary>
    [Test]
    public void The_shader_cuts_the_painted_area_at_that_alpha_in_every_look()
    {
        var js = MapLayersJs();
        var sksl = Regex.Match(js, @"const COV_WORK_SKSL = `(.*?)`;", RegexOptions.Singleline);
        Assert.That(sksl.Success, "COV_WORK_SKSL in js/map-layers.js");
        var body = sksl.Groups[1].Value;
        var looks = Regex.Matches(body, @"return half4\((.*)\);").Select(m => m.Groups[1].Value)
            .Where(r => r != "0.0").ToList();
        Assert.Multiple(() =>
        {
            Assert.That(body, Does.Contain("half a = smoothstep(half(${COV_HALF}) - s, half(${COV_HALF}) + s, c.a);"),
                "the alpha is cut where the host says a cell is half painted");
            Assert.That(looks, Has.Count.EqualTo(3), "the texture, the colour with the pattern and the plain colour");
            Assert.That(looks, Has.All.EndsWith(", a"), "every look returns the cut alpha");
            Assert.That(js, Does.Contain("covWorkFx.makeShaderWithChildren([2, 1, covEdgeSoftness()]"),
                "the plain colour is drawn through the cut (mode 2)");
            Assert.That(js, Does.Contain("covWorkFx.makeShaderWithChildren([look.mode, t.luma, covEdgeSoftness()]"),
                "the texture is drawn through the cut");
            Assert.That(js, Does.Contain("if (drawCoverageSharpSk(canvas, minE, minN, maxE, maxN)) return;"),
                "the painted area's draw asks for the sharp one before the bilinear image");
        });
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
