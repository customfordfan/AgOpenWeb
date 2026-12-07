// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using AgOpenWeb.Models.GPS;
using AgOpenWeb.Models.ImplementSteer;
using AgOpenWeb.SlideSimulator;

namespace AgOpenWeb.SlideSimulator.Tests;

/// <summary>
/// Phase 3's gate (the plan for steering a passive implement, "Ground ahead"): the map's slope within 1° of the IMU on
/// 90 % of a mapped field, and the borrowed roll's error as the simulator gives it. On the slide simulator's SW Iowa
/// terrace field, every input from the simulated receivers (noise and all), never the truth, but for the score.
/// </summary>
public class GroundAheadGateTests
{
    /// <summary>A tractor fix taken to the ground: the point under the antenna and the rear axle's centre.</summary>
    internal static (double GroundE, double GroundN, double GroundUp, double PivotE, double PivotN, double Heading)
        Ground(in TractorFix f, TractorSpec t)
    {
        double h = f.HeadingDeg * Math.PI / 180;
        var (de, dn, du) = GroundPoint.FromAntenna(h, f.RollDeg, f.PitchDeg, t.AntennaHeight);
        double ge = f.AntennaE + de, gn = f.AntennaN + dn;
        double fe = Math.Sin(h), fn = Math.Cos(h), re = Math.Cos(h), rn = -Math.Sin(h);
        return (ge, gn, f.AntennaUp + du, ge - fe * t.AntennaAhead - re * t.AntennaRight,
            gn - fn * t.AntennaAhead - rn * t.AntennaRight, h);
    }

    /// <summary>Feeds the map with every tractor fix's ground point a quarter metre or more from the last.</summary>
    private sealed class MapFeed(TerrainSurfaceBuilder builder, TractorSpec tractor, byte source) : ISimObserver
    {
        private double _lastE = double.NaN, _lastN;
        public int Points;

        public void OnFrame(in SimFrame frame)
        {
            if (!frame.HasTractor || frame.Tractor.SpeedMs < 1) return;
            var f = frame.Tractor;
            var g = Ground(f, tractor);
            if (!double.IsNaN(_lastE) && Math.Pow(g.GroundE - _lastE, 2) + Math.Pow(g.GroundN - _lastN, 2) < 0.0625) return;
            _lastE = g.GroundE; _lastN = g.GroundN;
            builder.Add(new TerrainPoint(g.GroundE, g.GroundN, g.GroundUp, g.Heading, f.RollDeg, f.PitchDeg, source));
            Points++;
        }
    }

    /// <summary>The map against the IMU on a pass it was not built from.</summary>
    private sealed class MapScore(TerrainSurface map, TractorSpec tractor) : ISimObserver
    {
        public int Fixes, WithData, Within1, Over2;
        public readonly List<double> RollDiff = new(), PitchDiff = new();

        public void OnFrame(in SimFrame frame)
        {
            if (!frame.HasTractor || frame.Tractor.SpeedMs < 1) return;
            var f = frame.Tractor;
            var g = Ground(f, tractor);
            Fixes++;
            // the tractor's roll is its rear axle's, its pitch over the wheelbase: read the map half way along it
            double mid = tractor.Wheelbase / 2;
            if (!map.TryAttitude(g.PivotE + Math.Sin(g.Heading) * mid, g.PivotN + Math.Cos(g.Heading) * mid, g.Heading, out var at)) return;
            WithData++;
            double dr = at.RollDeg - f.RollDeg, dp = at.PitchDeg - f.PitchDeg;
            RollDiff.Add(dr); PitchDiff.Add(dp);
            if (Math.Abs(dr) <= 1 && Math.Abs(dp) <= 1) Within1++;
            if (Math.Abs(dr) > 2 || Math.Abs(dp) > 2) Over2++;
        }
    }

    /// <summary>
    /// A mapped field: four earlier seasons' elevation logs (a row every 2.9 m, as <c>ElevationLogService</c> writes them),
    /// each season's passes a planter's width apart (12.19 m) and a quarter of it over from the last season's, so the
    /// field is logged every 3 m or so across; each season a few centimetres higher or lower (another base station,
    /// another year's tillage). Checked against the IMU on this season's passes, which lie anywhere between.
    /// </summary>
    private static readonly double[] CheckPasses = { 31.0, 43.5, 50.2, 57.0, 59.3, 66.0, 78.0 };
    private static readonly double[] SeasonHeight = { 0.03, -0.02, 0.0, 0.05 };

    private static TerrainSurfaceBuilder MapFromSeasons(TerraceField field, TractorSpec tractor, double rowSpacing = 2.9)
    {
        var builder = new TerrainSurfaceBuilder();
        int seed = 100;
        for (int season = 0; season < 4; season++)
            for (double r = 24 + season * 12.19 / 4; r < 86; r += 12.19)
            {
                var course = new Course($"season {season}, {r:0.0} m", field, field.ContourPass(r));
                var sim = Sim.On(course, ImplementSpec.DrawbarPlanter, Units.Mph(6), new SensorSpec { Seed = seed++ }, tractor);
                sim.Run(320, new SeasonFeed(builder, tractor, (byte)season, SeasonHeight[season], rowSpacing));
            }
        return builder;
    }

    /// <summary>An elevation log as the app writes it: a row each time the tractor has gone <paramref name="spacing"/>.</summary>
    private sealed class SeasonFeed(TerrainSurfaceBuilder builder, TractorSpec tractor, byte source, double heightOffset,
        double spacing) : ISimObserver
    {
        private double _lastE = double.NaN, _lastN;

        public void OnFrame(in SimFrame frame)
        {
            if (!frame.HasTractor || frame.Tractor.SpeedMs < 1) return;
            var f = frame.Tractor;
            var g = Ground(f, tractor);
            if (!double.IsNaN(_lastE) && Math.Pow(g.GroundE - _lastE, 2) + Math.Pow(g.GroundN - _lastN, 2) < spacing * spacing) return;
            _lastE = g.GroundE; _lastN = g.GroundN;
            builder.Add(new TerrainPoint(g.GroundE, g.GroundN, g.GroundUp + heightOffset, g.Heading, f.RollDeg, f.PitchDeg, source));
        }
    }

    [Test]
    public void The_maps_slope_is_within_1_degree_of_the_IMU_on_90_percent_of_a_mapped_field()
    {
        var field = new TerraceField();
        var tractor = TractorSpec.RowCrop;
        var builder = MapFromSeasons(field, tractor);
        var map = builder.Build();

        int fixes = 0, withData = 0, within = 0, over2 = 0, seed = 1;
        var awayFromTerraces = new List<double>();
        var rolls = new List<double>(); var pitches = new List<double>();
        foreach (double r in CheckPasses)
        {
            var course = new Course($"check {r}", field, field.ContourPass(r));
            var sim = Sim.On(course, ImplementSpec.DrawbarPlanter, Units.Mph(6), new SensorSpec { Seed = seed++ }, tractor);
            var score = new MapScore(map, tractor);
            sim.Run(320, score);
            TestContext.Out.WriteLine($"  pass {r:0.0} m: map on {100.0 * score.WithData / score.Fixes:0} %, within 1° on " +
                $"{100.0 * score.Within1 / Math.Max(1, score.WithData):0} %, roll p95 {score.RollDiff.P95Abs():0.00}°");
            fixes += score.Fixes; withData += score.WithData; within += score.Within1; over2 += score.Over2;
            if (Math.Abs(r - 59.3) > 10 && Math.Abs(r - 22.7) > 6) awayFromTerraces.Add((double)score.WithData / score.Fixes);
            rolls.AddRange(score.RollDiff); pitches.AddRange(score.PitchDiff);
        }
        double share = (double)within / withData;
        TestContext.Out.WriteLine($"{builder.PointCount} points, {map.DataCells} cells with data; checked on {fixes} fixes " +
            $"of passes never mapped, map there on {100.0 * withData / fixes:0.0} %; within 1° on {100 * share:0.0} %; " +
            $"roll diff p95 {rolls.P95Abs():0.00}°, pitch diff p95 {pitches.P95Abs():0.00}°");
        Assert.Multiple(() =>
        {
            Assert.That(share, Is.GreaterThanOrEqualTo(0.9), "the gate: within 1° of the IMU on 90 % of the mapped field");
            // where the map is, it is not wrong: a terrace ridge between the passes logged is no data, not a wrong slope
            Assert.That((double)over2 / withData, Is.LessThan(0.03), "more than 2° off (the live check's limit) almost nowhere");
            Assert.That(awayFromTerraces.Min(), Is.GreaterThan(0.95), "away from the terraces the map covers this season's passes");
            Assert.That((double)withData / fixes, Is.GreaterThan(0.55), "and most of the field");
        });
    }

    /// <summary>The implement's place from its antenna, solved as the app solves it (<see cref="ImplementGpsGeometry"/>)
    /// with the roll the sensor would give (the truth), with the roll borrowed from the tractor's track, and with none.</summary>
    private sealed class BorrowedScore(SlidingRig rig) : ISimObserver
    {
        private readonly TractorTrack _track = new(rig.Implement.Antenna!.Behind + rig.PinBehind + rig.Tractor.AntennaAhead);
        private double _pinE = double.NaN, _pinN;
        public readonly List<double> SensorErr = new(), BorrowedErr = new(), NoneErr = new(), Extra = new(), Predicted = new(),
            RollErr = new();

        public void OnFrame(in SimFrame frame)
        {
            var t = rig.Tractor;
            if (frame.HasTractor)
            {
                var f = frame.Tractor;
                var g = Ground(f, t);
                _track.Add(g.PivotE, g.PivotN, g.GroundUp, g.Heading, f.RollDeg, f.PitchDeg);
                _pinE = g.PivotE - Math.Sin(g.Heading) * rig.PinBehind;
                _pinN = g.PivotN - Math.Cos(g.Heading) * rig.PinBehind;
            }
            if (!frame.HasImplement || double.IsNaN(_pinE) || _track.Newest.Along < 30) return;
            var x = frame.Implement;
            var tr = frame.Truth;
            // the implement's heading as the app has it live: pin to antenna, no roll
            var bare = Solve(x, double.NaN, tr);
            if (bare is null) return;
            if (!BorrowedRoll.TryAt(_track, x.AntennaE, x.AntennaN, bare.Value.HeadingRad, out var borrowed)) return;
            var withSensor = Solve(x, tr.ImplementRollDeg, tr);
            var withBorrowed = Solve(x, borrowed.RollDeg, tr);
            if (withSensor is null || withBorrowed is null) return;
            double s = Across(withSensor.Value, tr), b = Across(withBorrowed.Value, tr), n = Across(bare.Value, tr);
            SensorErr.Add(s); BorrowedErr.Add(b); NoneErr.Add(n);
            Extra.Add(b - s);
            RollErr.Add(borrowed.RollDeg - tr.ImplementRollDeg);
            // what the operator is told: antenna height × the roll's error, carried from the antenna to the working centre
            var a = rig.Implement.Antenna!;
            double lever = rig.Implement.ToWork / a.Behind;
            Predicted.Add(BorrowedRoll.LeanError(a.Height, borrowed.RollDeg - tr.ImplementRollDeg) * lever);
        }

        private ImplementGpsPose? Solve(in ImplementFix x, double rollDeg, in Truth tr)
        {
            var a = rig.Implement.Antenna!;
            return rig.Implement.Linkage == Linkage.TowBetween
                ? ImplementGpsGeometry.SolveTowBetween(x.AntennaE, x.AntennaN, rollDeg, double.NaN, _pinE, _pinN,
                    rig.Implement.Tank!.ToRearHitch, a.Behind, rig.Implement.ToWork, a.Height, a.Right, tr.WorkE, tr.WorkN, tr.WorkHeading)
                : ImplementGpsGeometry.Solve(x.AntennaE, x.AntennaN, rollDeg, double.NaN, _pinE, _pinN, rig.Implement.ToWork,
                    a.Height, a.Right, tr.WorkE, tr.WorkN, tr.WorkHeading);
        }

        /// <summary>The solved working centre right of the true one, metres.</summary>
        private static double Across(in ImplementGpsPose p, in Truth tr) =>
            (p.WorkE - tr.WorkE) * Math.Cos(tr.WorkHeading) - (p.WorkN - tr.WorkN) * Math.Sin(tr.WorkHeading);
    }

    private static BorrowedScore RunBorrowed(Course course, ImplementSpec implement, double seconds = 3000)
    {
        var sim = Sim.On(course, implement, Units.Mph(6), new SensorSpec { ImplementRoll = false, Seed = 7 });
        var score = new BorrowedScore(sim.Rig);
        sim.Run(seconds, score);
        return score;
    }

    private static void Report(string name, BorrowedScore s) =>
        TestContext.Out.WriteLine($"{name}: {s.Extra.Count} fixes; roll error p95 {s.RollErr.P95Abs():0.00}°; working centre " +
            $"off p95 with a sensor {s.SensorErr.P95Abs() * 100:0.0} cm, borrowed {s.BorrowedErr.P95Abs() * 100:0.0} cm, " +
            $"none {s.NoneErr.P95Abs() * 100:0.0} cm; borrowing adds p95 {s.Extra.P95Abs() * 100:0.0} cm, told " +
            $"{s.Predicted.P95Abs() * 100:0.0} cm");

    [Test]
    public void On_a_steady_side_hill_the_borrowed_roll_is_as_good_as_a_sensor()
    {
        var s = RunBorrowed(Courses.SideHill(8), ImplementSpec.DrawbarPlanter, 120);
        Report("side hill 8°, planter", s);
        Assert.Multiple(() =>
        {
            Assert.That(s.Extra, Has.Count.GreaterThan(500));
            Assert.That(s.RollErr.P95Abs(), Is.LessThan(0.4), "the tractor stood on the same slope");
            Assert.That(s.Extra.P95Abs(), Is.LessThan(0.02), "borrowing adds under 2 cm");
            Assert.That(s.NoneErr.P95Abs(), Is.GreaterThan(0.2), "no roll at all is 2.2 m × sin 8° off");
        });
    }

    /// <param name="fromRidge">The pass: 40 m is half way between two terraces; 57 m runs along a terrace's uphill side,
    /// where the tractor and the seeder's wheels (6 m apart) stand on different parts of the ridge.</param>
    [TestCase(Linkage.Drawbar, 40.0)]
    [TestCase(Linkage.TowBetween, 40.0)]
    [TestCase(Linkage.TowBetween, 57.0)]
    public void On_the_terraces_the_borrowed_roll_costs_what_the_operator_is_told(Linkage linkage, double fromRidge)
    {
        var implement = linkage == Linkage.TowBetween ? ImplementSpec.TowBetweenSeeder : ImplementSpec.DrawbarPlanter;
        var s = RunBorrowed(Courses.IowaTerraces(fromRidge), implement);
        Report($"Iowa terraces, pass {fromRidge} m, {implement.Name}", s);
        var diff = s.Extra.Zip(s.Predicted, (e, p) => Math.Abs(e) - p).ToList();
        Assert.Multiple(() =>
        {
            Assert.That(s.Extra, Has.Count.GreaterThan(2000));
            // fix by fix, what borrowing costs is the antenna height times the roll's error (carried to the working centre)
            Assert.That(diff.P95Abs(), Is.LessThan(0.005), "fix by fix within 5 mm");
            Assert.That(s.Extra.P95Abs(), Is.EqualTo(s.Predicted.P95Abs()).Within(0.1 * s.Predicted.P95Abs() + 0.003),
                "the 95th percentile as told");
            if (fromRidge == 40)   // half way between terraces it is far better than no roll at all
                Assert.That(s.BorrowedErr.P95Abs(), Is.LessThan(s.NoneErr.P95Abs() / 4));
            else                   // beside a ridge it costs as much as the plan warns (here worse than no roll at all)
                Assert.That(s.Extra.P95Abs(), Is.GreaterThan(0.10), "the warning is not idle");
        });
    }
}
