// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using System.Collections.Generic;
using AgOpenWeb.Models.Base;
using AgOpenWeb.Models.ImplementSteer;
using NUnit.Framework;

namespace AgOpenWeb.Models.Tests;

/// <summary>Passive implement steering, phase 9: on a path planned for the tractor (a U-turn, a way onto a pass) the
/// working point is held where that path puts it (<see cref="PlannedPathTarget"/>), read onto the line the planner
/// is given (<see cref="LinePreview"/>'s target).</summary>
public class PlannedPathTargetTests
{
    private static ChainGeometry Trailed => new()
    {
        Wheelbase = 3, AntennaAhead = 1.5, AntennaHeight = 3, Kind = ChainKind.Trailed,
        PinBehind = 1.3, ToolToAxle = 5, ToolToWork = 4,
        ImplementAntenna = new AntennaPlace(4.5, 0, 2),
    };

    /// <summary>A path every 0.5 m from (0, 0) north: <paramref name="straight"/> m, then (radius &gt; 0) a half circle
    /// of that radius turning right and as far south; the path and the line read from it, station 0 at its start.</summary>
    private static (List<Vec3> path, LinePreview line) Path(double straight, double radius = 0, double arcShare = 1)
    {
        var path = new List<Vec3>();
        var line = new LinePreview(1200);
        line.Clear(0);
        void Add(double e, double n, double h, double k) { path.Add(new Vec3(e, n, h)); line.Add(e, n, h, k); }
        for (double s = 0; s < straight; s += LinePreview.Spacing) Add(0, s, 0, 0);
        if (radius > 0)
        {
            double arc = Math.PI * radius * arcShare;
            for (double s = 0; s < arc; s += LinePreview.Spacing)
            {
                double a = s / radius;
                Add(radius - radius * Math.Cos(a), straight + radius * Math.Sin(a), a, 1 / radius);
            }
            if (arcShare >= 1)
                for (double s = 0; s <= straight; s += LinePreview.Spacing) Add(2 * radius, straight - s, Math.PI, 0);
        }
        else Add(0, straight, 0, 0);
        return (path, line);
    }

    private static ChainState InLineAt(double e, double n, double heading) =>
        new() { E = e, N = n, Heading = heading, Psi1 = double.NaN, Psi2 = double.NaN, Speed = 2, Eta = 1 };

    [Test]
    public void On_a_straight_path_the_working_point_is_held_on_it_as_on_a_line()
    {
        var (path, line) = Path(150);
        var target = new PlannedPathTarget();
        Assert.That(target.Build(path, 0, 0, InLineAt(0, 20, 0), Trailed), Is.True);
        target.Fill(line);
        Assert.That(line.HasTarget, Is.False, "no target at all: the planner reads the path as a line, to the last digit");
        for (double s = 0; s <= 140; s += 5)
        {
            Assert.That(line.TargetAt(s), Is.EqualTo(0).Within(1e-3), $"at {s} m");
            Assert.That(line.TargetHeadingAt(s), Is.EqualTo(0).Within(1e-3), $"at {s} m");
        }
    }

    [Test]
    public void On_a_bend_a_trailed_implement_is_held_inside_as_it_follows()
    {
        // A long right bend of 30 m: the trailed working point settles inside the tractor's path (right of it).
        var (path, line) = Path(20, radius: 30, arcShare: 0.9);
        var target = new PlannedPathTarget();
        target.Build(path, 0, 0, InLineAt(0, 0, 0), Trailed);
        target.Fill(line);
        double settled = line.TargetAt(60);
        Assert.Multiple(() =>
        {
            Assert.That(line.TargetAt(5), Is.EqualTo(0).Within(1e-3), "in line on the straight");
            Assert.That(settled, Is.GreaterThan(0.05).And.LessThan(0.5), "inside the bend");
            Assert.That(line.TargetAt(70), Is.EqualTo(settled).Within(0.01), "steady on a steady bend");
        });
    }

    [Test]
    public void A_U_turn_is_read_on_its_own_leg_never_on_the_other()
    {
        // North 60 m, a half circle of 6 m, south 60 m: the two legs 12 m apart. The working point on the way back is
        // read on the way back (near 0 once settled), not on the way out 12 m beside it.
        var (path, line) = Path(60, radius: 6);
        var target = new PlannedPathTarget();
        target.Build(path, 0, 0, InLineAt(0, 40, 0), Trailed);
        target.Fill(line);
        double back = 60 + Math.PI * 6;
        for (double s = back + 30; s <= back + 55; s += 5)
            Assert.That(Math.Abs(line.TargetAt(s)), Is.LessThan(0.05), $"at {s - back:F0} m down the way back");
    }

    [Test]
    public void The_line_is_read_from_its_anchor_not_its_start()
    {
        var (_, line) = Path(60, radius: 6);
        line.Anchor = 100;
        Assert.That(line.AnchorHint, Is.EqualTo(line.HintAt(100)));
        line.Clear(0);
        Assert.Multiple(() =>
        {
            Assert.That(line.Anchor, Is.EqualTo(0), "a new line is anchored at its start");
            Assert.That(line.HasTarget, Is.False, "and has no target");
        });
    }
}
