// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System.Collections.Generic;
using AgOpenWeb.Models.Base;
using AgOpenWeb.Models.ImplementSteer;
using NUnit.Framework;

namespace AgOpenWeb.Models.Tests;

/// <summary>Passive implement steering, phase 8: the line the app steers read for the planner (<see cref="LineWindow"/>).</summary>
public class LineWindowTests
{
    private static List<Vec3> North(double fromN, double toN, double e = 0) =>
        new() { new Vec3(e, fromN, 0), new Vec3(e, toN, 0) };

    [Test]
    public void A_line_is_read_round_the_tractor_the_way_it_is_driven()
    {
        var w = new LineWindow(); var line = new LinePreview();
        Assert.That(w.Fill(North(0, 500), false, true, 0, 0, 1.0, 100, line, out bool moved), Is.True);
        Assert.That(moved, Is.True);
        Assert.That(w.PivotStation, Is.EqualTo(100).Within(1e-9));
        Assert.That(w.PivotLateral, Is.EqualTo(1.0).Within(1e-9), "+ right of the way driven");
        Assert.That(line.Start, Is.LessThanOrEqualTo(100 - LineWindow.Behind));
        Assert.That(line.End, Is.GreaterThanOrEqualTo(100 + LineWindow.Ahead - 1));
        for (int i = 0; i < line.Count; i++)
        {
            Assert.That(line.E(i), Is.EqualTo(0).Within(1e-9));
            Assert.That(line.N(i), Is.EqualTo(line.Start + i * LinePreview.Spacing).Within(1e-9));
            Assert.That(line.Heading(i), Is.EqualTo(0).Within(1e-9));
            Assert.That(line.Curvature(i), Is.EqualTo(0).Within(1e-9));
        }

        // the same line at the next fix: not moved, stations carried on
        w.Fill(North(0, 500), false, true, 0, 0, 1.0, 101, line, out moved);
        Assert.That(moved, Is.False);
        Assert.That(w.PivotStation, Is.EqualTo(101).Within(1e-9));
    }

    [Test]
    public void Driven_the_other_way_the_stations_and_sides_turn_round()
    {
        var w = new LineWindow(); var line = new LinePreview();
        w.Fill(North(0, 500), false, false, 0, 0, 1.0, 100, line, out _);
        Assert.That(w.PivotStation, Is.EqualTo(-100).Within(1e-9));
        Assert.That(w.PivotLateral, Is.EqualTo(-1.0).Within(1e-9), "east is left going south");
        Assert.That(line.Heading(0), Is.EqualTo(System.Math.PI).Within(1e-9).Or.EqualTo(-System.Math.PI).Within(1e-9));
        Assert.That(line.N(1), Is.LessThan(line.N(0)));
    }

    [Test]
    public void Past_an_open_lines_end_it_runs_on_straight()
    {
        var w = new LineWindow(); var line = new LinePreview();
        w.Fill(North(0, 20), false, true, 0, 0, 0, 10, line, out _);
        Assert.That(line.N(0), Is.LessThan(0));
        Assert.That(line.N(line.Count - 1), Is.GreaterThan(60));
        Assert.That(line.E(line.Count - 1), Is.EqualTo(0).Within(1e-9));
    }

    [Test]
    public void A_shift_moves_the_line_and_not_its_stations()
    {
        var w = new LineWindow(); var line = new LinePreview();
        w.Fill(North(0, 500), false, true, 0.3, 0, 0.3, 100, line, out _);
        Assert.That(w.PivotLateral, Is.EqualTo(0).Within(1e-9));
        Assert.That(line.E(0), Is.EqualTo(0.3).Within(1e-9));
        w.Fill(North(0, 500), false, true, 0.4, 0, 0.3, 100, line, out bool moved);
        Assert.That(moved, Is.True, "another shift is another line");
    }

    [Test]
    public void A_curve_reads_its_bend()
    {
        // a circle of 50 m radius, driven anticlockwise as its points go: turning left, curvature -1/50
        var pts = new List<Vec3>();
        for (int i = 0; i < 360; i++)
        {
            double a = i * System.Math.PI / 180;
            pts.Add(new Vec3(50 * System.Math.Cos(a), 50 * System.Math.Sin(a), 0));
        }
        var w = new LineWindow(); var line = new LinePreview();
        Assert.That(w.Fill(pts, true, true, 0, 0, 50, 0, line, out _), Is.True);
        for (int i = 0; i < line.Count; i++)
            Assert.That(line.Curvature(i), Is.EqualTo(-1.0 / 50).Within(0.002));
    }

    [Test]
    public void A_closed_lines_laps_count_on()
    {
        var pts = new List<Vec3> { new(0, 0, 0), new(0, 100, 0), new(100, 100, 0), new(100, 0, 0) };   // clockwise, 400 m
        var w = new LineWindow(); var line = new LinePreview();
        w.Fill(pts, true, true, 0, 0, 50, -0.01, line, out _);   // on the last side, near its end
        double s0 = w.PivotStation;
        Assert.That(s0, Is.EqualTo(350).Within(0.1));
        w.Fill(pts, true, true, 0, 0, 0, 5, line, out _);   // past the seam: the next lap
        Assert.That(w.PivotStation, Is.EqualTo(405).Within(0.1));
    }

    [Test]
    public void A_line_of_one_point_is_no_line()
    {
        var w = new LineWindow(); var line = new LinePreview();
        Assert.That(w.Fill(new List<Vec3> { new(0, 0, 0) }, false, true, 0, 0, 0, 0, line, out _), Is.False);
    }
}
