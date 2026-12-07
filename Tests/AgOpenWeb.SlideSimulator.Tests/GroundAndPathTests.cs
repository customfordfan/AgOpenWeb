// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using AgOpenWeb.Models.GPS;
using AgOpenWeb.SlideSimulator;

namespace AgOpenWeb.SlideSimulator.Tests;

public class GroundAndPathTests
{
    [Test]
    public void A_point_beside_an_arc_projects_onto_it_with_its_station_and_side()
    {
        // north 50 m, then a 40 m left turn of 90°: the arc's centre is (-40, 50)
        var path = GuidePath.From(0, 0, 0).Straight(50).Arc(40, -90).Straight(50);
        double a = 45 * Math.PI / 180;                       // half way round
        double e = -40 + Math.Cos(a) * 42, n = 50 + Math.Sin(a) * 42; // 2 m outside the arc: right of a left turn
        var p = path.Project(e, n);
        Assert.Multiple(() =>
        {
            Assert.That(p.Station, Is.EqualTo(50 + 40 * Math.PI / 4).Within(1e-6));
            Assert.That(p.Lateral, Is.EqualTo(2).Within(1e-6));
            Assert.That(p.Curvature, Is.EqualTo(-1.0 / 40).Within(1e-9));
            Assert.That(p.Heading, Is.EqualTo(-45 * Math.PI / 180).Within(1e-9));
        });
        var end = path.End;
        Assert.That(end.E, Is.EqualTo(-90).Within(1e-6));
        Assert.That(end.N, Is.EqualTo(90).Within(1e-6));
        var back = path.At(p.Station);
        Assert.That(Math.Sqrt(Math.Pow(back.E - p.E, 2) + Math.Pow(back.N - p.N, 2)), Is.LessThan(1e-6));
    }

    [Test]
    public void The_terrace_curve_falls_8_degrees_across_and_4_percent_along_all_the_way_round()
    {
        var c = Courses.TerraceCurve();
        foreach (double s in new[] { 40.0, 100, 150, 200 })
        {
            var p = c.Path.At(s);
            double re = Math.Cos(p.Heading), rn = -Math.Sin(p.Heading), fe = Math.Sin(p.Heading), fn = Math.Cos(p.Heading);
            double across = c.Terrain.Height(p.E - re, p.N - rn) - c.Terrain.Height(p.E + re, p.N + rn);
            double along = c.Terrain.Height(p.E - fe, p.N - fn) - c.Terrain.Height(p.E + fe, p.N + fn);
            Assert.That(Math.Atan(across / 2) * Drive.Deg, Is.EqualTo(8).Within(0.1), $"station {s}");
            Assert.That(along / 2 * 100, Is.EqualTo(4).Within(0.2), $"station {s}");
        }
    }

    [Test]
    public void The_Iowa_contour_pass_goes_round_the_spurs_nose_on_a_40_m_curve_with_the_hill_falling_to_its_right()
    {
        var c = Courses.IowaTerraces();
        var field = (TerraceField)c.Terrain;
        var nose = c.Path.At(field.SpurLength + 40 * Math.PI / 2);   // half way round the nose
        Assert.That(nose.Curvature, Is.EqualTo(-1.0 / 40).Within(1e-9));
        Assert.That(field.FromRidge(nose.E, nose.N), Is.EqualTo(40).Within(1e-6));
        var (_, rec) = Drive.Run(c, ImplementSpec.DrawbarPlanter, Units.Mph(6), seconds: 2000);
        var rolls = rec.Truths.Where(t => t.Station > 30).Select(t => t.RollDeg).ToList();
        Assert.That(rolls.Mean(), Is.InRange(5.0, 11.0), "the ground falls to the right all the way, about 8°");
    }

    [Test]
    public void A_wide_implement_on_a_terrace_ridge_rolls_differently_from_the_tractor()
    {
        // a contour pass along a terrace ridge: the 3 m planter wheels and the 1.93 m tractor wheels sit on different
        // parts of the ridge's sides
        var field = new TerraceField();
        var c = new Course("on the ridge", field, field.ContourPass(field.FirstTerrace + field.Spacing + 2.0));
        var (_, rec) = Drive.Run(c, ImplementSpec.DrawbarPlanter, Units.Mph(6), seconds: 2000);
        double worst = rec.Truths.Where(t => t.Station > 30).Max(t => Math.Abs(t.ImplementRollDeg - t.RollDeg));
        Assert.That(worst, Is.GreaterThan(1.0));
    }

    [Test]
    public void The_antenna_is_placed_so_that_the_apps_ground_point_takes_it_back_to_the_tractors_ground()
    {
        // on a terrace with roll and pitch, noise free: the app's GroundPoint (phase 1) and the simulator agree
        var field = new TerraceField();
        var c = new Course("terrace", field, field.ContourPass(55));
        var sim = Sim.On(c, ImplementSpec.DrawbarPlanter, 3);
        for (int k = 0; k < 20; k++)
        {
            sim.Run(5);
            var rig = sim.Rig;
            var (ae, an, au) = rig.TractorAntenna;
            var (roll, pitch) = rig.TractorAttitude;
            var (de, dn, du) = GroundPoint.FromAntenna(rig.Heading, roll, pitch, rig.Tractor.AntennaHeight);
            double fe = Math.Sin(rig.Heading), fn = Math.Cos(rig.Heading);
            Assert.That(ae + de, Is.EqualTo(rig.E + fe * rig.Tractor.AntennaAhead).Within(1e-6));
            Assert.That(an + dn, Is.EqualTo(rig.N + fn * rig.Tractor.AntennaAhead).Within(1e-6));
            Assert.That(au + du, Is.EqualTo(rig.GroundUnderTractor(rig.Tractor.AntennaAhead, 0)).Within(1e-6));
        }
    }
}
