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

    [TestCase("agopengps roll")]
    [TestCase("agopengps no roll")]
    [Category("MapPreview")]
    public void An_AgOpenGPS_file_costs_no_precision_against_this_apps_own(string map)
    {
        var own = Compare(Sloped, [6, 12], "app file", WorldNamed("first"), HardeningGateTests.Seeds);
        var aog = Compare(Sloped, [6, 12], map, WorldNamed("first"), HardeningGateTests.Seeds);
        double mean = GeoMean(aog.Zip(own, (a, o) => a.MapMean / o.MapMean));
        double p95 = GeoMean(aog.Zip(own, (a, o) => a.MapP95 / o.MapP95));
        TestContext.Out.WriteLine($"{map} / this app's file: mean {mean:0.000} p95 {p95:0.000}");
        Assert.Multiple(() =>
        {
            Assert.That(mean, Is.LessThanOrEqualTo(1.01), "mean, against this app's own file");
            Assert.That(p95, Is.LessThanOrEqualTo(1.01), "p95, against this app's own file");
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
