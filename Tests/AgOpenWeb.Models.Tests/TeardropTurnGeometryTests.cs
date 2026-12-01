// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using System.Linq;
using AgOpenWeb.Models.Base;
using AgOpenWeb.Models.YouTurn;
using NUnit.Framework;

namespace AgOpenWeb.Models.Tests;

/// <summary>
/// The teardrop U-turn (<see cref="TeardropTurnGeometry"/>): from the end of a pass it loops the
/// other way, into the room beside, crosses its own pass behind and lands on the pass beside heading
/// back. It reaches one radius past its start, where a sagitta turn reaches further. A tester's rig
/// (Couto da Ribeira, 27 Nov 2026): 8 m passes, a 5.4 m radius, and the 7.16 m his front boom turns
/// on when the turn is planned for it. Fork only.
/// </summary>
[TestFixture]
public class TeardropTurnGeometryTests
{
    private static double Deg(double rad) => rad * 180.0 / Math.PI;

    private static double Wrap(double a)
    {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a < -Math.PI) a += 2 * Math.PI;
        return a;
    }

    [TestCase(5.4, 8.0, true)]
    [TestCase(5.4, 8.0, false)]
    [TestCase(7.16, 8.0, true)]
    [TestCase(6.0, 3.0, false)]
    [TestCase(6.0, 11.0, true)]
    public void It_lands_on_the_pass_beside_heading_back_behind_where_it_starts(double radius, double lateral, bool right)
    {
        // North along x = 0 from the origin; the next pass `lateral` m to the right (east) or left.
        var path = TeardropTurnGeometry.Build(new Vec3(0, 0, 0), 0, right, radius, lateral);
        var end = path[^1];

        Assert.That(end.Easting, Is.EqualTo(right ? lateral : -lateral).Within(0.05), "on the next pass");
        Assert.That(Math.Abs(Wrap(end.Heading - Math.PI)), Is.LessThan(0.01), "heading back");
        Assert.That(-end.Northing, Is.EqualTo(TeardropTurnGeometry.LandsBehind(radius, lateral)).Within(0.05),
            "behind the start by LandsBehind");
        Assert.That(path.Max(p => p.Northing), Is.EqualTo(radius).Within(0.05), "one radius past the start, no further");
        // The loop is on the other side of the pass from the next one: 2R out.
        double away = right ? -path.Min(p => p.Easting) : path.Max(p => p.Easting);
        Assert.That(away, Is.EqualTo(2 * radius).Within(0.05), "the loop is on the free side");
    }

    [Test]
    public void The_straight_between_the_loop_and_the_last_arc_is_half_a_radius()
    {
        double r = 5.4, d = 8.0;
        double angle = TeardropTurnGeometry.Angle(r, d);
        Assert.That(TeardropTurnGeometry.Straight(r, d, angle), Is.EqualTo(TeardropTurnGeometry.MinStraightShare * r).Within(1e-6));
        // The largest such angle: the turn lands as near the end of the next pass as it can with that straight.
        Assert.That(TeardropTurnGeometry.Straight(r, d, angle + 0.01), Is.LessThan(TeardropTurnGeometry.MinStraightShare * r));
        Assert.That(Deg(angle), Is.InRange(110, 130));
        Assert.That(Deg(TeardropTurnGeometry.TotalTurn(r, d)), Is.EqualTo(180 + 2 * Deg(angle)).Within(1e-6));
    }

    [Test]
    public void It_turns_the_whole_way_it_says_and_crosses_its_own_pass_behind_the_start()
    {
        double r = 5.4, d = 8.0;
        var path = TeardropTurnGeometry.Build(new Vec3(0, 0, 0), 0, true, r, d);
        double total = 0;
        for (int i = 2; i < path.Count; i++)
        {
            double h0 = Math.Atan2(path[i - 1].Easting - path[i - 2].Easting, path[i - 1].Northing - path[i - 2].Northing);
            double h1 = Math.Atan2(path[i].Easting - path[i - 1].Easting, path[i].Northing - path[i - 1].Northing);
            total += Math.Abs(Wrap(h1 - h0));
        }
        Assert.That(Deg(total), Is.EqualTo(Deg(TeardropTurnGeometry.TotalTurn(r, d))).Within(8));

        // Where it crosses x = 0 on the way back: behind the start, R cot(angle / 2) back.
        double angle = TeardropTurnGeometry.Angle(r, d);
        int k = Enumerable.Range(1, path.Count - 1).First(i => path[i - 1].Easting < 0 && path[i].Easting >= 0);
        Assert.That(path[k].Northing, Is.EqualTo(-r / Math.Tan(angle / 2)).Within(0.3));
    }

    [Test]
    public void There_is_none_onto_a_pass_twice_the_radius_away_or_further()
    {
        Assert.That(TeardropTurnGeometry.Build(new Vec3(0, 0, 0), 0, true, 5.0, 10.0), Is.Empty);
        Assert.That(TeardropTurnGeometry.Build(new Vec3(0, 0, 0), 0, true, 5.0, 14.0), Is.Empty);
        Assert.That(double.IsNaN(TeardropTurnGeometry.Angle(0, 3)), Is.True);
    }

    [Test]
    public void It_starts_where_it_is_put_and_turns_with_the_pass()
    {
        // The same turn on a pass heading east from (100, 50): rotated and moved.
        var north = TeardropTurnGeometry.Build(new Vec3(0, 0, 0), 0, true, 5.4, 8.0);
        var east = TeardropTurnGeometry.Build(new Vec3(100, 50, 0), Math.PI / 2, true, 5.4, 8.0);
        Assert.That(east.Count, Is.EqualTo(north.Count));
        for (int i = 0; i < north.Count; i++)
        {
            // Turned 90° clockwise: (e, n) -> (n, -e).
            Assert.That(east[i].Easting, Is.EqualTo(100 + north[i].Northing).Within(1e-6));
            Assert.That(east[i].Northing, Is.EqualTo(50 - north[i].Easting).Within(1e-6));
        }
    }
}
