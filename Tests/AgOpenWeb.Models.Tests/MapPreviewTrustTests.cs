// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using AgOpenWeb.Models.ImplementSteer;
using NUnit.Framework;

namespace AgOpenWeb.Models.Tests;

/// <summary>Phase 6 of the plan for steering a passive implement (the map preview): how far the map is trusted, and the
/// map's slope read along the line. The simulator's terraced fields hold the gate (<c>MapPreviewGateTests</c>); these hold
/// each rule to a plane.</summary>
public class MapPreviewTrustTests
{
    private const double Deg = Math.PI / 180;

    /// <summary>A plane falling <paramref name="slopeDeg"/> towards the east, logged on passes north and south.</summary>
    private static TerrainSurface EastFallingPlane(double slopeDeg)
    {
        var b = new TerrainSurfaceBuilder();
        double t = Math.Tan(slopeDeg * Deg);
        var g = new GroundGradient(-t, 0);
        for (double e = -10; e <= 10; e += 3)
            for (double n = -5; n <= 120; n += 1)
            {
                double h = ((int)Math.Round(e / 3) & 1) == 0 ? 0 : Math.PI;
                b.Add(new TerrainPoint(e, n, 100 - t * e, h, g.RollDeg(h), g.PitchDeg(h), 1));
            }
        return b.Build();
    }

    /// <summary>A tractor driving north up the middle, its IMU reading <paramref name="reads"/> at each northing; the trust
    /// after each metre.</summary>
    private static List<double> DriveNorth(TerrainSurface map, Func<double, (double Roll, double Pitch)> reads, double to = 100)
    {
        var t = new MapPreviewTrust();
        var seen = new List<double>();
        for (double n = 0; n <= to; n += 0.5)
        {
            var (r, p) = reads(n);
            seen.Add(t.Look(map, 0, n, 0, r, p, 3, 2.5));
        }
        return seen;
    }

    [Test]
    public void A_map_the_tractor_agrees_with_is_trusted_once_checked_over_10_m()
    {
        var map = EastFallingPlane(5);
        var g = new GroundGradient(-Math.Tan(5 * Deg), 0);
        var seen = DriveNorth(map, _ => (g.RollDeg(0), g.PitchDeg(0)));
        Assert.That(seen[10], Is.EqualTo(0), "not trusted before 10 m checked");
        Assert.That(seen[^1], Is.EqualTo(1).Within(1e-9));
    }

    [Test]
    public void A_map_off_by_the_same_slope_everywhere_is_trusted_the_planner_takes_the_difference_out()
    {
        // the map 5°, the ground 6.5°: a survey's tilt, the same everywhere
        var map = EastFallingPlane(5);
        var g = new GroundGradient(-Math.Tan(6.5 * Deg), 0);
        Assert.That(DriveNorth(map, _ => (g.RollDeg(0), g.PitchDeg(0)))[^1], Is.EqualTo(1).Within(1e-9));
    }

    [Test]
    public void A_map_of_other_ground_is_not_trusted()
    {
        // the map falls east 5°, the ground west 5° (another field's file)
        var map = EastFallingPlane(5);
        var g = new GroundGradient(Math.Tan(5 * Deg), 0);
        Assert.That(DriveNorth(map, _ => (g.RollDeg(0), g.PitchDeg(0))).Max(), Is.EqualTo(0));
    }

    [Test]
    public void A_map_the_tractor_disagrees_with_from_place_to_place_is_not_trusted()
    {
        // the ground rolls ±2° about the map's every 6 m: a map that no longer shows this ground's shape
        var map = EastFallingPlane(5);
        var seen = DriveNorth(map, n =>
        {
            var g = new GroundGradient(-Math.Tan((5 + 2 * Math.Sin(2 * Math.PI * n / 6)) * Deg), 0);
            return (g.RollDeg(0), g.PitchDeg(0));
        });
        Assert.That(seen.Skip(60).Max(), Is.EqualTo(0));
    }

    [Test]
    public void Standing_still_nothing_is_learnt()
    {
        var map = EastFallingPlane(5);
        var g = new GroundGradient(-Math.Tan(5 * Deg), 0);
        var t = new MapPreviewTrust();
        for (int i = 0; i < 200; i++) t.Look(map, 0, 10, 0, g.RollDeg(0), g.PitchDeg(0), 0.1, 2.5);
        Assert.That(t.Trust, Is.EqualTo(0));
        Assert.That(t.CheckedM, Is.EqualTo(0));
    }

    [Test]
    public void The_line_reads_the_maps_slope_at_its_points_and_none_where_the_map_has_none()
    {
        var map = EastFallingPlane(5);
        var line = new LinePreview();
        line.Clear(0);
        for (double n = 0; n < 200; n += LinePreview.Spacing) line.Add(0, n, 0, 0);
        line.TakeGroundFrom(map);
        Assert.That(line.GroundAt(50, out var g), Is.True);
        Assert.That(g.RollDeg(0), Is.EqualTo(5).Within(0.05), "+ right side down: the ground falls east");
        Assert.That(line.GroundAt(180, out _), Is.False, "past the map's end");
    }
}
