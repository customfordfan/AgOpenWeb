// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using AgOpenWeb.SlideSimulator;
using static AgOpenWeb.SlideSimulator.Tests.ImplementLineGateTests;
using static AgOpenWeb.SlideSimulator.Tests.MapPreviewGateTests;

namespace AgOpenWeb.SlideSimulator.Tests;

/// <summary>
/// Phase 8's gate of AgOpenGPS's elevation files (T, 9 Dec 2026: "make sure that elevation files logged with AgOpenGPS
/// aren't causing us any issues accuracy-wise"): a field whose earlier seasons were logged by AgOpenGPS, with an IMU's roll
/// or from a receiver with no tilt sensor, imported and read by the app, costs no precision against the same seasons logged
/// by this app, and never makes the implement worse than with no map at all.
/// </summary>
public class AgOpenGpsElevationGateTests
{
    private static Func<Course>[] Sloped => [() => Courses.SideHill(8), () => Courses.TerraceCurve(),
        () => Courses.SlopeChangesSides(), () => Courses.IowaTerracesCoves()];

    /// <summary>A look: each file's map against no map and tractor-only (<c>MAP</c>: a map's name).</summary>
    [Test, Explicit("a look")]
    public void Look()
    {
        var map = Environment.GetEnvironmentVariable("MAP") ?? "agopengps roll";
        var cases = Compare(Sloped, [6, 12], map, WorldNamed("first"), 2);
        TestContext.Out.WriteLine($"LOOK {map}: map / no map mean {GeoMean(cases.Select(c => c.MapMean / c.P5Mean)):0.000} " +
            $"p95 {GeoMean(cases.Select(c => c.MapP95 / c.P5P95)):0.000}");
    }

    /// <summary>A file with roll is as good as this app's own. A file with no roll has no side slope in it (each pass
    /// is a run of its own, whose height the map does not compare with the next pass's), so the map is not made from it
    /// and the implement steers as with no map: never worse, and no better (look of 9 Dec 2026: map / no map 1.000).</summary>
    [TestCase("agopengps roll", true)]
    [TestCase("agopengps no roll", false)]
    [Category("MapPreview")]
    public void An_AgOpenGPS_file_costs_no_precision_against_this_apps_own(string map, bool hasRoll)
    {
        var aog = Compare(Sloped, [6, 12], map, WorldNamed("first"), HardeningGateTests.Seeds);
        var against = hasRoll ? Compare(Sloped, [6, 12], "app file", WorldNamed("first"), HardeningGateTests.Seeds) : null;
        double mean = against is null ? GeoMean(aog.Select(c => c.MapMean / c.P5Mean))
            : GeoMean(aog.Zip(against, (a, o) => a.MapMean / o.MapMean));
        double p95 = against is null ? GeoMean(aog.Select(c => c.MapP95 / c.P5P95))
            : GeoMean(aog.Zip(against, (a, o) => a.MapP95 / o.MapP95));
        TestContext.Out.WriteLine($"{map} / {(hasRoll ? "this app's file" : "no map")}: mean {mean:0.000} p95 {p95:0.000}");
        Assert.Multiple(() =>
        {
            Assert.That(mean, Is.LessThanOrEqualTo(hasRoll ? 1.01 : 1.0), hasRoll ? "mean, against this app's own file" : "mean, against no map");
            Assert.That(p95, Is.LessThanOrEqualTo(hasRoll ? 1.01 : 1.0), hasRoll ? "p95, against this app's own file" : "p95, against no map");
            Assert.That(aog.Where(c => !c.TractorLost && (c.MapMean > c.TractorMean + TieM || c.MapP95 > c.TractorP95 + TieM))
                .Select(c => c.Name), Is.Empty, "worse than tractor-only");
            Assert.That(aog.Where(c => c.MapMean > c.P5Mean + MeanAllowanceM || c.MapP95 > c.P5P95 + P95AllowanceM)
                .Select(c => c.Name), Is.Empty, "worse than no map past T's allowance");
        });
    }

    internal static double GeoMean(IEnumerable<double> ratios)
    {
        var l = ratios.ToList();
        return Math.Exp(l.Sum(Math.Log) / Math.Max(1, l.Count));
    }
}
