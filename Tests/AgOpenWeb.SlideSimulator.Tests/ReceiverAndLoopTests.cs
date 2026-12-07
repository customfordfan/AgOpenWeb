// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System.Diagnostics;
using AgOpenWeb.Models;
using AgOpenWeb.Models.GPS;
using AgOpenWeb.SlideSimulator;

namespace AgOpenWeb.SlideSimulator.Tests;

/// <summary>The receivers at any rate, with and without implement roll, and the standalone loop's speed.</summary>
public class ReceiverAndLoopTests
{
    [TestCase(10)]
    [TestCase(20)]
    [TestCase(50)]
    public void Each_receiver_gives_its_rate_timed_by_its_own_clock(double hz)
    {
        var sensors = new SensorSpec { TractorHz = hz, ImplementHz = hz };
        var rec = Drive.Run(Courses.Flat(), ImplementSpec.DrawbarPlanter, 4, sensors, seconds: 10).Rec;
        var tractor = rec.Frames.Where(f => f.HasTractor).Select(f => f.Tractor.TimeCs).ToList();
        var implement = rec.Frames.Where(f => f.HasImplement).Select(f => f.Implement.TimeCs).ToList();
        Assert.That(tractor, Has.Count.EqualTo((int)(10 * hz)));
        Assert.That(implement, Is.EqualTo(tractor), "both receivers on the same epochs");
        int step = (int)Math.Round(100 / hz);
        Assert.That(tractor.Zip(tractor.Skip(1), (a, b) => b - a).Distinct(), Is.EqualTo(new[] { step }));
    }

    [Test]
    public void Two_receivers_at_different_rates_share_the_epochs_they_have_in_common()
    {
        var sensors = new SensorSpec { TractorHz = 50, ImplementHz = 10 };
        var rec = Drive.Run(Courses.Flat(), ImplementSpec.DrawbarPlanter, 4, sensors, seconds: 10).Rec;
        Assert.That(rec.Frames.Count(f => f.HasTractor), Is.EqualTo(500));
        Assert.That(rec.Frames.Count(f => f.HasImplement), Is.EqualTo(100));
        Assert.That(rec.Frames.Where(f => f.HasImplement).All(f => f.HasTractor && f.Implement.TimeCs % 10 == 0), Is.True);
    }

    [Test]
    public void A_rate_that_is_not_a_whole_number_of_physics_steps_is_refused()
    {
        var rig = new SlidingRig(TractorSpec.RowCrop, ImplementSpec.DrawbarPlanter, PlaneGround.Flat());
        Assert.Throws<ArgumentException>(() => new SlideSimulation(rig, Courses.Flat().Path, new SensorSpec { TractorHz = 7 }));
    }

    [Test]
    public void The_implements_roll_is_sent_only_with_a_roll_sensor_and_stops_when_the_sensor_does()
    {
        var with = Drive.Run(Courses.SideHill(8), ImplementSpec.DrawbarPlanter, 4, new SensorSpec(), seconds: 30).Rec;
        var without = Drive.Run(Courses.SideHill(8), ImplementSpec.DrawbarPlanter, 4, new SensorSpec { ImplementRoll = false }, seconds: 30).Rec;
        var stops = Drive.Run(Courses.SideHill(8), ImplementSpec.DrawbarPlanter, 4,
            new SensorSpec { ImplementRollOutages = new[] { (10.0, 12.0) }, ImplementOutages = new[] { (20.0, 20.5) } }, seconds: 30).Rec;

        var fixes = with.Frames.Where(f => f.HasImplement).ToList();
        Assert.That(fixes.Average(f => f.Implement.RollDeg - f.Truth.ImplementRollDeg), Is.EqualTo(0).Within(0.05));
        Assert.That(without.Frames.Where(f => f.HasImplement).All(f => double.IsNaN(f.Implement.RollDeg)), Is.True);
        Assert.That(stops.Frames.Where(f => f.HasImplement && f.T >= 10 && f.T < 12).All(f => double.IsNaN(f.Implement.RollDeg)), Is.True);
        Assert.That(stops.Frames.Count(f => f.HasImplement && f.T >= 20 && f.T < 20.5), Is.EqualTo(0), "no implement fix");
        Assert.That(stops.Frames.Count(f => f.HasTractor && f.T >= 20 && f.T < 20.5), Is.EqualTo(5), "the tractor's go on");
    }

    [Test]
    public void One_seed_one_run()
    {
        string Csv(int seed)
        {
            var sim = Sim.On(Courses.SideHill(8), ImplementSpec.DrawbarPlanter, 4, new SensorSpec { Seed = seed });
            var w = new StringWriter();
            using (var log = new ImplementLogWriter(w, sim.Rig, sim.Path)) sim.Run(20, log);
            return w.ToString();
        }
        Assert.That(Csv(3), Is.EqualTo(Csv(3)));
        Assert.That(Csv(3), Is.Not.EqualTo(Csv(4)));
    }

    [Test]
    public void The_standalone_loop_runs_over_100_times_real_time_with_the_heaviest_rig_at_50_Hz()
    {
        var sim = Sim.On(Courses.IowaTerraces(), ImplementSpec.TowBetweenSeeder, Units.Mph(4),
            new SensorSpec { TractorHz = 50, ImplementHz = 50 });
        sim.Run(5); // compiled
        var clock = Stopwatch.StartNew();
        double ran = sim.Run(170, new Recording());
        double factor = ran / clock.Elapsed.TotalSeconds;
        TestContext.Out.WriteLine($"{ran:0} s in {clock.Elapsed.TotalSeconds:0.00} s: {factor:0}x");
        Assert.That(ran, Is.GreaterThan(160));
        Assert.That(factor, Is.GreaterThan(100));
    }

    [Test]
    public void Paced_it_runs_at_100_times_real_time()
    {
        var sim = Sim.On(Courses.Flat(), ImplementSpec.DrawbarPlanter, 4, realTimeFactor: 100);
        var clock = Stopwatch.StartNew();
        double ran = sim.Run(30);
        double wall = clock.Elapsed.TotalSeconds;
        Assert.That(ran, Is.EqualTo(30).Within(0.01));
        Assert.That(wall, Is.InRange(0.27, 0.6));
    }

    [Test]
    public void The_sentences_read_back_through_the_apps_own_parser_to_the_same_place()
    {
        var sentences = new Sentences();
        var plane = sentences.Plane;
        var rec = Drive.Run(Courses.SideHill(8), ImplementSpec.DrawbarPlanter, 4, new SensorSpec(), seconds: 5).Rec;
        foreach (var f in rec.Frames.Where(f => f.HasImplement).Take(20))
        {
            string impl = sentences.Implement(f.Implement);
            Assert.That(ImplementGpsSentence.TryParse(System.Text.Encoding.ASCII.GetBytes(impl), out var fix), Is.True, impl);
            var back = plane.ConvertWgs84ToGeoCoord(new Wgs84(fix.Latitude, fix.Longitude));
            Assert.That(back.Easting, Is.EqualTo(f.Implement.AntennaE).Within(0.002));
            Assert.That(back.Northing, Is.EqualTo(f.Implement.AntennaN).Within(0.002));
            Assert.That(fix.Roll, Is.EqualTo(f.Implement.RollDeg).Within(0.051));
            Assert.That(fix.WorkInput, Is.EqualTo(ImplementWorkInput.Closed));
            Assert.That(fix.TimeCentiseconds, Is.EqualTo(f.Implement.TimeCs));

            string tractor = sentences.Tractor(f.Tractor);
            Assert.That(ImplementGpsSentence.TryParse(System.Text.Encoding.ASCII.GetBytes(tractor), out var tfix), Is.True, tractor);
            Assert.That(tfix.IsPaogi && tfix.HasDualHeading, Is.True);
            Assert.That(tfix.Heading, Is.EqualTo(f.Tractor.HeadingDeg).Within(0.006));
            Assert.That(tfix.Roll, Is.EqualTo(f.Tractor.RollDeg).Within(0.006));
        }
    }
}
