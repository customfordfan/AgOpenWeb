// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using AgOpenWeb.Models.ImplementSteer;
using AgOpenWeb.SlideSimulator;

namespace AgOpenWeb.SlideSimulator.Tests;

/// <summary>
/// Phase 4's gate (the plan for steering a passive implement, "Estimator"): the implement predicted 1 s ahead within
/// 3 cm on straights, and the steering slip η within 5 % in sand. The estimator reads only the simulated receivers, IMU
/// and wheel angle sensor (noise and all); the truth is used for the score alone.
/// </summary>
public class EstimatorGateTests
{
    /// <summary>The chain as the profiles would give it for a simulated machine.</summary>
    internal static ChainGeometry Geometry(TractorSpec t, ImplementSpec i) => MachineChain.Geometry(t, i);

    /// <summary>The simulator's steering, as the Steer Wizard would have measured it.</summary>
    internal static SteeringResponse Steering(TractorSpec t) => MachineChain.Steering(t);

    /// <summary>One tractor fix's estimate, kept to be scored once the run is over.</summary>
    internal readonly record struct Kept(double T, ChainState State, Truth Truth, double Eta, bool Measuring,
        double ImplementSlip, double RearSlip, bool Lost, double EtaSecondsRead);

    /// <summary>Runs the estimator on every frame and keeps its state at each tractor fix.</summary>
    internal sealed class EstimatorRun(ChainEstimator estimator) : ISimObserver
    {
        public readonly List<Kept> Kept = new();
        public readonly List<double> Commands = new();
        public bool UseHeading { get; init; } = true;

        public void OnFrame(in SimFrame frame)
        {
            if (frame.HasTractor)
            {
                var f = frame.Tractor;
                estimator.AddTractor(new TractorReading(f.T, f.AntennaE, f.AntennaN, f.SpeedMs, f.HeadingDeg,
                    f.RollDeg, f.PitchDeg, f.YawRateDegS, f.WheelDeg));
            }
            if (frame.HasImplement)
            {
                var i = frame.Implement;
                estimator.AddImplement(new ImplementReading(i.T, i.AntennaE, i.AntennaN, i.RollDeg, UseHeading ? i.HeadingDeg : double.NaN));
            }
            if (frame.HasTractor)
            {
                Kept.Add(new Kept(frame.T, estimator.State, frame.Truth, estimator.SteeringSlip.Eta,
                    estimator.SteeringSlip.Measuring, estimator.ImplementSlip, estimator.RearSlip,
                    estimator.ImplementLost(frame.T), estimator.SteeringSlip.SecondsRead));
                Commands.Add(frame.Truth.CommandDeg);
            }
        }
    }

    internal static (EstimatorRun Run, ChainEstimator Estimator, SlideSimulation Sim) Estimate(Course course,
        ImplementSpec implement, double speedMs, SensorSpec? sensors = null, double seconds = 600, ChainTuning? tuning = null,
        Func<ChainGeometry, ChainGeometry>? typed = null, bool heading = true, DynamicWorld? world = null)
    {
        var sim = Sim.On(course, implement, speedMs, sensors, world: world);
        var g = Geometry(sim.Rig.Tractor, implement);
        var est = new ChainEstimator(typed?.Invoke(g) ?? g, tuning: tuning);
        var run = new EstimatorRun(est) { UseHeading = heading };
        sim.Run(seconds, run);
        return (run, est, sim);
    }

    /// <summary>The working point predicted <paramref name="ahead"/> seconds on from each kept fix (from
    /// <paramref name="from"/> seconds into the run), against where it was then; only where the path is straight from the
    /// working point to 20 m ahead of the tractor.</summary>
    internal static List<double> PredictionErrors(EstimatorRun run, ChainEstimator est, GuidePath path,
        SteeringResponse steering, double ahead = 1.0, double from = 20, double straightBehind = 15)
    {
        var errors = new List<double>();
        var kept = run.Kept;
        for (int k = 0; k < kept.Count; k++)
        {
            var now = kept[k];
            if (now.T < from) continue;
            int j = k;
            while (j < kept.Count && kept[j].T < now.T + ahead - 1e-6) j++;
            if (j >= kept.Count) break;
            if (Math.Abs(kept[j].T - (now.T + ahead)) > 0.011) continue;
            if (!StraightAround(path, now.Truth.Station, -straightBehind, 20)) continue;
            double step = kept[Math.Min(k + 1, kept.Count - 1)].T - now.T;
            if (!(step > 0)) continue;
            var commands = run.Commands.GetRange(k + 1, j - k).ToArray();
            var s = ChainPredictor.Ahead(now.State, est.Geometry, est.Slips,
                steering, commands, step, ahead);
            var w = ChainModel.WorkingPoint(s, est.Geometry);
            var truth = kept[j].Truth;
            errors.Add(Math.Sqrt(Math.Pow(w.E - truth.WorkE, 2) + Math.Pow(w.N - truth.WorkN, 2)));
        }
        return errors;
    }

    private static bool StraightAround(GuidePath path, double station, double before, double after)
    {
        for (double s = station + before; s <= station + after; s += 1)
            if (path.At(s).Curvature != 0) return false;
        return true;
    }

    private static readonly ImplementSpec[] Implements =
        { ImplementSpec.ThreePointTool, ImplementSpec.DrawbarPlanter, ImplementSpec.TowBetweenSeeder };

    /// <summary>A report of what the estimator does on each course and machine (explicit: a look, not a gate).</summary>
    [Test, Explicit("a report")]
    public void Report()
    {
        foreach (var course in new[] { Courses.Flat(), Courses.SideHill(8), Courses.SlopeChangesSides(), Courses.SandyStrip() })
            foreach (var impl in Implements)
                foreach (double mph in new[] { 6.0, 12.0 })
                {
                    var (run, est, sim) = Estimate(course, impl, Units.Mph(mph));
                    var errs = PredictionErrors(run, est, course.Path, Steering(sim.Rig.Tractor));
                    var late = run.Kept.Where(k => k.T > 20).ToList();
                    double slipErr = late.Select(k => (k.ImplementSlip - k.Truth.ImplementSlip) * Drive.Deg).P95Abs();
                    double rearErr = late.Select(k => (k.RearSlip - k.Truth.RearSlip) * Drive.Deg).P95Abs();
                    double rearTrue = late.Select(k => k.Truth.RearSlip * Drive.Deg).Mean();
                    double implTrue = late.Select(k => k.Truth.ImplementSlip * Drive.Deg).Mean();
                    var workNow = late.Select(k =>
                    {
                        var w = ChainModel.WorkingPoint(k.State, est.Geometry);
                        return Math.Sqrt(Math.Pow(w.E - k.Truth.WorkE, 2) + Math.Pow(w.N - k.Truth.WorkN, 2));
                    }).P95Abs();
                    TestContext.Out.WriteLine($"{course.Name,-22} {impl.Name,-24} {mph,4} mph: 1 s ahead p95 " +
                        $"{errs.P95Abs() * 100:0.0} cm (n {errs.Count}), now p95 {workNow * 100:0.0} cm; impl slip true " +
                        $"{implTrue:0.00}° err p95 {slipErr:0.00}°; rear slip true {rearTrue:0.00}° err p95 {rearErr:0.00}°");
                }
    }

    private sealed class FitLog(SlideSimulation sim, List<double[]>[] rows) : ISimObserver
    {
        private int _n;
        private readonly double[] _lastPsi = { double.NaN, double.NaN };
        private double _lastT = double.NaN;
        public void OnFrame(in SimFrame frame)
        {
            if (!frame.HasTractor) return;
            var r = sim.Rig;
            double dt = frame.T - _lastT; _lastT = frame.T;
            var rates = new double[2];
            for (int b = 0; b < r.TrailedBodies; b++)
            {
                double psi = r.BodyHeading(b);
                rates[b] = dt > 0 && double.IsFinite(_lastPsi[b]) ? GuidePath.Wrap(psi - _lastPsi[b]) / dt : 0;
                _lastPsi[b] = psi;
            }
            if (frame.T < 10 || _n++ % 5 != 0) return;
            double v = r.Speed, k = v > 0.5 ? r.YawRate / v : 0, vk = v * v * k;
            var (tr, tp) = r.TractorAttitude;
            rows[0].Add(Row(tr, tp, vk, k, r.RearSlip));
            for (int b = 0; b < r.TrailedBodies; b++)
            {
                var (br, bp) = r.BodyAttitude(b);
                rows[1 + b].Add(Row(br, bp, vk, v > 0.5 ? rates[b] / v : 0, r.BodySlip(b)));
            }
        }
        private static double[] Row(double roll, double pitch, double vk, double rate, double y)
        {
            double c = Math.Sin(roll * Math.PI / 180), d = Math.Max(0, -Math.Sin(pitch * Math.PI / 180));
            return new[] { c, -vk, d * c, rate, y };
        }
    }

    private static double[] Solve(List<double[]> rows, int m)
    {
        var a = new double[m, m + 1];
        foreach (var r in rows)
            for (int i = 0; i < m; i++) { for (int j = 0; j < m; j++) a[i, j] += r[i] * r[j]; a[i, m] += r[i] * r[^1]; }
        for (int i = 0; i < m; i++) a[i, i] += 1e-6;
        for (int c = 0; c < m; c++)
            for (int r = c + 1; r < m; r++) { double f = a[r, c] / a[c, c]; for (int j = c; j <= m; j++) a[r, j] -= f * a[c, j]; }
        var x = new double[m];
        for (int r = m - 1; r >= 0; r--) { double s = a[r, m]; for (int j = r + 1; j < m; j++) s -= a[r, j] * x[j]; x[r] = s / a[r, r]; }
        double rss = 0, tss = 0;
        foreach (var r in rows) { double e = r[^1]; for (int i = 0; i < m; i++) e -= x[i] * r[i]; rss += e * e; tss += r[^1] * r[^1]; }
        TestContext.Out.WriteLine($"   n {rows.Count} fit rms {Math.Sqrt(rss/rows.Count)*Drive.Deg:0.00}° of rms {Math.Sqrt(tss/rows.Count)*Drive.Deg:0.00}°");
        return x;
    }

    [Test, Explicit("a fit")]
    public void FitSlip()
    {
        foreach (var impl in new[] { ImplementSpec.DrawbarPlanter, ImplementSpec.TowBetweenSeeder, ImplementSpec.SemiMountedDrill, ImplementSpec.ThreePointTool })
        {
            var rows = new[] { new List<double[]>(), new List<double[]>(), new List<double[]>() };
            foreach (var course in new[] { Courses.SideHill(5), Courses.SideHill(8), Courses.TerraceCurve(40, 8, 4), Courses.SCurve(25, 5), Courses.Flat(), Courses.SandyStrip() })
                foreach (double mph in new[] { 5.0, 8.0, 12.0 })
                {
                    var sim = Sim.On(course, impl, Units.Mph(mph), null);
                    sim.Run(300, new FitLog(sim, rows));
                }
            TestContext.Out.WriteLine(impl.Name);
            for (int b = 0; b < 3; b++)
            {
                if (rows[b].Count == 0) continue;
                var x = Solve(rows[b], 3);
                TestContext.Out.WriteLine($"  {(b == 0 ? "rear" : "body " + (b - 1))}: gravity {x[0]:0.0000} curve {x[1]:0.0000} push {x[2]:0.0000}");
                x = Solve(rows[b], 4);
                TestContext.Out.WriteLine($"  {(b == 0 ? "rear" : "body " + (b - 1))}: gravity {x[0]:0.0000} curve {x[1]:0.0000} push {x[2]:0.0000} rate {x[3]:0.0000}");
            }
        }
    }

    /// <summary>The plan's terrace curve (40 m radius, 120°, 8° across, 4 % down) all in sand (grip 0.6): a curve long
    /// enough to read η at 12 mph.</summary>
    internal static Course SandCurve() =>
        Courses.TerraceCurve(40, 8, 4, Courses.Sand(0, 0, 0, 400)) with { Name = "terrace curve in sand" };

    /// <summary>The seeds every case is run on: the receivers' wander alone puts a single run's p95 anywhere from 1.4 to
    /// 3.4 cm, so the gate is the p95 of five runs together.</summary>
    internal static readonly int[] Seeds = { 1, 2, 3, 4, 5 };

    /// <summary>The p95 of the 1 s-ahead error over the seeds, and the p95 of η against the truth where it was read (as a
    /// share; NaN where it never read long enough).</summary>
    internal static (double P95, double EtaShare) Measure(Course course, ImplementSpec implement, double mph, double hz,
        double straightBehind = StraightBehind, ChainTuning? tuning = null, DynamicWorld? world = null)
    {
        var (p95, eta, _) = MeasureOff(course, implement, mph, hz, straightBehind, tuning, world);
        return (p95, eta);
    }

    /// <summary><see cref="Measure"/>, with the farthest the tractor's pivot got from the path in any seed (metres).</summary>
    internal static (double P95, double EtaShare, double MaxOff) MeasureOff(Course course, ImplementSpec implement, double mph,
        double hz, double straightBehind = StraightBehind, ChainTuning? tuning = null, DynamicWorld? world = null)
    {
        // the seeds side by side, each on a course of its own (nothing of a course is shared between runs)
        var results = new (List<double> Errors, List<double> Eta, double MaxOff)[Seeds.Length];
        Parallel.For(0, Seeds.Length, n =>
        {
            var c = Courses_.FirstOrDefault(x => x.Name == course.Name) ?? course;
            var sensors = new SensorSpec { TractorHz = hz, ImplementHz = hz, Seed = Seeds[n] };
            var (run, est, sim) = Estimate(c, implement, Units.Mph(mph), sensors, tuning: tuning, world: world);
            results[n] = (PredictionErrors(run, est, c.Path, Steering(sim.Rig.Tractor), straightBehind: straightBehind),
                EtaShares(run).ToList(), run.Kept.Count == 0 ? 0 : run.Kept.Max(k => Math.Abs(k.Truth.PivotOffPath)));
        });
        var errors = results.SelectMany(r => r.Errors).ToList();
        var eta = results.SelectMany(r => r.Eta).ToList();
        return (errors.P95Abs(), eta.Count == 0 ? double.NaN : eta.P95Abs(), results.Max(r => r.MaxOff));
    }

    /// <summary>"On straights": the path straight from this far behind the tractor (the whole rig on the straight and
    /// settled from the last curve) to 20 m ahead.</summary>
    internal const double StraightBehind = 30;

    /// <summary>The seconds of reading η is given to come from 1 to the ground's value.</summary>
    internal const double EtaSettleSeconds = 2;

    /// <summary>η against the truth, as a share, at every fix it was read in a curve once it had read for
    /// <see cref="EtaSettleSeconds"/>.</summary>
    internal static IEnumerable<double> EtaShares(EstimatorRun run) =>
        run.Kept.Where(k => k.Measuring && k.EtaSecondsRead >= EtaSettleSeconds
                && double.IsFinite(k.Truth.SteeringSlip) && k.Truth.Curvature != 0)
            .Select(k => Math.Abs(k.Eta - k.Truth.SteeringSlip) / k.Truth.SteeringSlip);

    [Test, Explicit("a look")]
    public void EtaLook()
    {
        foreach (int seed in Seeds)
        {
            var (run, est, sim) = Estimate(Courses.SandyStrip(), ImplementSpec.ThreePointTool, Units.Mph(10), new SensorSpec { Seed = seed, TractorHz = 20, ImplementHz = 20 });
            var arc = run.Kept.Where(k => k.Truth.Curvature != 0 && double.IsFinite(k.Truth.SteeringSlip)).ToList();
            TestContext.Out.WriteLine($"seed {seed}: " + string.Join(" ", arc.Where((k, i) => i % 8 == 0).Select(k => $"{k.T:0.0}:{k.Eta:0.000}/{k.Truth.SteeringSlip:0.000}{(k.Measuring ? "*" : "")}")));
        }
    }

    internal static Course[] Courses_ => new[]
        { Courses.Flat(), Courses.SideHill(8), Courses.SlopeChangesSides(), SandCurve(), Courses.SandyStrip() };

    [Test, Explicit("a look")]
    public void Pooled()
    {
        foreach (var c in Courses_)
            foreach (var i in Implements)
                foreach (double mph in new[] { 6.0, 10.0, 12.0 })
                    foreach (double hz in new[] { 10.0, 20.0, 50.0 })
                    {
                        var (p95, eta) = Measure(c, i, mph, hz);
                        var (p15, _) = c.Name.StartsWith("sandy") || c.Name.Contains("terrace") ? Measure(c, i, mph, hz, 15) : (double.NaN, 0);
                        TestContext.Out.WriteLine($"{c.Name,-20} {i.Name,-24} {mph,3} mph {hz,3} Hz: {p95 * 100:0.0} cm (15 m: {p15 * 100:0.0}) eta {eta * 100:0.0}%");
                    }
    }

    [Test, Explicit("a sweep")]
    public void Sweep()
    {
        foreach (double bw in new[] { 0.2, 0.5 })
            foreach (double ps in new[] { 0.012, 0.02 })
                foreach (double tw in new[] { 0.2, 0.4 })
                {
                    var tune = new ChainTuning { BodyWalkDeg = bw, PositionSigma = ps, TankBiasWalkDeg = tw };
                    var all = new List<double>();
                    foreach (var c in new[] { Courses.SideHill(8), SandCurve(), Courses.SandyStrip() })
                        foreach (double mph in new[] { 6.0, 12.0 })
                            foreach (double hz in new[] { 10.0, 20.0, 50.0 })
                                all.Add(Measure(c, ImplementSpec.TowBetweenSeeder, mph, hz, tuning: tune).P95 * 100);
                    TestContext.Out.WriteLine($"body {bw} pos {ps} tank {tw}: max {all.Max():0.0} mean {all.Average():0.00} | {string.Join(" ", all.Select(x => x.ToString("0.0")))}");
                }
    }

    [Test, Explicit("a look")]
    public void Look()
    {
        void Line(string what, Course c, ImplementSpec i, double mph, SensorSpec? sensors = null,
            Func<ChainGeometry, ChainGeometry>? typed = null, bool heading = true)
        {
            var (run, est, sim) = Estimate(c, i, Units.Mph(mph), sensors, typed: typed, heading: heading);
            var steer = Steering(sim.Rig.Tractor);
            var e15 = PredictionErrors(run, est, c.Path, steer).P95Abs() * 100;
            var e30 = PredictionErrors(run, est, c.Path, steer, straightBehind: 30).P95Abs() * 100;
            var arc = run.Kept.Where(k => k.Truth.Curvature != 0 && double.IsFinite(k.Truth.SteeringSlip)).ToList();
            string eta = "";
            if (arc.Count > 0)
            {
                double t0 = arc[0].T;
                var late = arc.Where(k => k.T > t0 + 5).ToList();
                if (late.Count > 0)
                {
                    double truth = late.Select(k => k.Truth.SteeringSlip).Average();
                    double worst = late.Select(k => Math.Abs(k.Eta - truth) / truth).Max();
                    eta = $" eta {late.Last().Eta:0.000} truth {truth:0.000} worst {worst * 100:0.0}%";
                }
            }
            TestContext.Out.WriteLine($"{what,-28} {c.Name,-20} {i.Name,-24} {mph,3} mph: 15 m {e15:0.0} 30 m {e30:0.0}{eta}");
        }
        foreach (double hz in new[] { 10.0, 50.0 })
            foreach (int seed in new[] { 1, 2, 3, 4, 5 })
                foreach (var i in new[] { ImplementSpec.DrawbarPlanter, ImplementSpec.TowBetweenSeeder })
                    Line($"{hz} Hz seed {seed}", Courses.SideHill(8), i, 10, new SensorSpec { TractorHz = hz, ImplementHz = hz, Seed = seed });
        if (Environment.GetEnvironmentVariable("LOOK_ALL") is null) return;
        foreach (var i in Implements)
            foreach (double mph in new[] { 6.0, 10.0, 12.0 })
                Line("sand", Courses.SandyStrip(), i, mph);
        foreach (var i in Implements)
        {
            Line("no WAS", Courses.SideHill(8), i, 10, new SensorSpec { WheelAngleSensor = false });
            Line("no impl roll", Courses.SideHill(8), i, 10, new SensorSpec { ImplementRoll = false });
            Line("impl height 0", Courses.SideHill(8), i, 10, typed: g => g.ImplementAntenna is { } a ? g with { ImplementAntenna = a with { Height = 0 } } : g);
            Line("tractor height +0.3", Courses.SideHill(8), i, 10, typed: g => g with { AntennaHeight = g.AntennaHeight + 0.3 });
            Line("no impl heading", Courses.SandyStrip(), i, 12, heading: false);
            Line("10 Hz outage 1 s", Courses.SideHill(8), i, 10, new SensorSpec { ImplementOutages = new[] { (60.0, 61.0) } });
        }
    }

    // ---- the gate ----

    private static IEnumerable<TestCaseData> GateCases()
    {
        foreach (var c in Courses_)
            foreach (var i in Implements)
                yield return new TestCaseData(c.Name, i.Name).SetName($"1 s ahead within 3 cm on straights: {c.Name}, {i.Name}");
    }

    private static Course CourseNamed(string name) => Courses_.Single(c => c.Name == name);
    private static ImplementSpec ImplementNamed(string name) => Implements.Single(i => i.Name == name);

    /// <summary>The plan's gate: every speed (6, 10, 12 mph) and receiver rate (10, 20, 50 Hz), five seeds pooled.</summary>
    [TestCaseSource(nameof(GateCases))]
    public void The_implement_predicted_one_second_ahead_is_within_3_cm_on_straights(string course, string implement)
    {
        var c = CourseNamed(course);
        var i = ImplementNamed(implement);
        var worst = new List<string>();
        foreach (double mph in new[] { 6.0, 10.0, 12.0 })
            foreach (double hz in new[] { 10.0, 20.0, 50.0 })
            {
                double p95 = Measure(c, i, mph, hz).P95;
                TestContext.Out.WriteLine($"{mph} mph {hz} Hz: {p95 * 100:0.0} cm");
                if (!(p95 <= 0.03)) worst.Add($"{mph} mph {hz} Hz: {p95 * 100:0.0} cm");
            }
        Assert.That(worst, Is.Empty);
    }

    /// <summary>Phase 5b: the same gate on the second world (<see cref="DynamicRig"/>, written apart from the estimator's
    /// equations: tyres that saturate, mass and yaw inertia, hitch and steering play). A run where the tractor itself
    /// lost the line (its pivot more than <see cref="HardeningGateTests.LostMachine"/> off the path in any seed: the
    /// terrace curve in sand on the 8° slope, where the second world's front tyres saturate at full lock and the rig
    /// slides 20 to 45 m wide at 6 to 12 mph) is listed, not judged: the grip is gone, which no guidance gets back (T,
    /// 8 Dec 2026).</summary>
    [TestCaseSource(nameof(GateCases))]
    [Category("Hardening")]
    public void On_the_second_world_the_implement_predicted_one_second_ahead_is_within_3_cm_on_straights(string course, string implement)
    {
        var c = CourseNamed(course);
        var i = ImplementNamed(implement);
        var worst = new List<string>();
        foreach (double mph in new[] { 6.0, 10.0, 12.0 })
            foreach (double hz in new[] { 10.0, 20.0, 50.0 })
            {
                var (p95, _, off) = MeasureOff(c, i, mph, hz, world: DynamicWorld.Default);
                if (off > HardeningGateTests.LostMachine)
                {
                    TestContext.Out.WriteLine($"{mph} mph {hz} Hz: the tractor lost the line ({off:0.0} m off), not judged ({p95 * 100:0.0} cm)");
                    continue;
                }
                TestContext.Out.WriteLine($"{mph} mph {hz} Hz: {p95 * 100:0.0} cm (the tractor at most {off:0.00} m off)");
                if (!(p95 <= 0.03)) worst.Add($"{mph} mph {hz} Hz: {p95 * 100:0.0} cm");
            }
        Assert.That(worst, Is.Empty);
    }

    /// <summary>The plan's gate for η: on the terrace curve in sand, read against the simulator's truth once it has read
    /// for 2 s, within 5 %.</summary>
    [TestCase(6.0), TestCase(10.0), TestCase(12.0)]
    public void The_steering_slip_in_sand_is_within_5_percent(double mph)
    {
        foreach (var i in Implements)
        {
            var (_, eta) = Measure(SandCurve(), i, mph, 10);
            TestContext.Out.WriteLine($"{i.Name}: {eta * 100:0.0} %");
            Assert.That(eta, Is.LessThanOrEqualTo(0.05), i.Name);
        }
    }

    [Test]
    public void The_implement_is_lost_three_tenths_of_a_second_into_an_outage_and_found_again_after_it()
    {
        var sensors = new SensorSpec { ImplementOutages = new[] { (60.0, 62.0) } };
        var (run, _, _) = Estimate(Courses.SideHill(8), ImplementSpec.DrawbarPlanter, Units.Mph(10), sensors, seconds: 80);
        Assert.That(run.Kept.Where(k => k.T > 60.4 && k.T < 61.9).All(k => k.Lost), Is.True);
        Assert.That(run.Kept.Where(k => k.T > 59 && k.T < 60.2).Any(k => k.Lost), Is.False);
        Assert.That(run.Kept.Where(k => k.T > 62.3 && k.T < 70).Any(k => k.Lost), Is.False);
    }

    [Test]
    public void One_missing_implement_fix_is_bridged_by_the_model()
    {
        var outages = Enumerable.Range(0, 20).Select(n => (40.0 + 10 * n + 0.05, 40.0 + 10 * n + 0.15)).ToArray();
        var sensors = new SensorSpec { ImplementOutages = outages };
        var (run, est, _) = Estimate(Courses.SideHill(8), ImplementSpec.DrawbarPlanter, Units.Mph(10), sensors, seconds: 260);
        Assert.That(run.Kept.Any(k => k.Lost), Is.False);
        double p95 = run.Kept.Where(k => k.T > 20).Select(k =>
        {
            var w = ChainModel.WorkingPoint(k.State, est.Geometry);
            return Math.Sqrt(Math.Pow(w.E - k.Truth.WorkE, 2) + Math.Pow(w.N - k.Truth.WorkN, 2));
        }).P95Abs();
        Assert.That(p95, Is.LessThan(0.03));
    }

    /// <summary>The careless operator: no wheel angle sensor, no roll sensor on the implement (the tractor's roll taken
    /// for it), no heading from the implement's board. The estimator still holds 3 cm on the side hill.</summary>
    [TestCase("no wheel angle sensor"), TestCase("no implement roll"), TestCase("no implement heading")]
    public void A_machine_set_up_with_less_still_predicts_within_3_cm(string what)
    {
        foreach (var i in Implements)
        {
            var errors = new List<double>();
            foreach (int seed in Seeds)
            {
                var sensors = new SensorSpec
                {
                    Seed = seed, WheelAngleSensor = what != "no wheel angle sensor", ImplementRoll = what != "no implement roll",
                };
                var (run, est, sim) = Estimate(Courses.SideHill(8), i, Units.Mph(10), sensors, heading: what != "no implement heading");
                errors.AddRange(PredictionErrors(run, est, Courses.SideHill(8).Path, Steering(sim.Rig.Tractor), straightBehind: StraightBehind));
            }
            TestContext.Out.WriteLine($"{i.Name}: {errors.P95Abs() * 100:0.0} cm");
            Assert.That(errors.P95Abs(), Is.LessThanOrEqualTo(0.03), i.Name);
        }
    }

    /// <summary>The careless operator types the implement antenna's height as 0. The estimator cannot tell: on an 8° side
    /// hill the implement is put its lean off (2 m × sin 8° ≈ 0.3 m), which a setup check must catch (a later phase).
    /// Held here so the finding is not forgotten.</summary>
    [Test]
    public void An_implement_antenna_height_typed_as_0_puts_the_implement_off_by_its_lean_on_a_side_hill()
    {
        var (run, est, _) = Estimate(Courses.SideHill(8), ImplementSpec.DrawbarPlanter, Units.Mph(10),
            typed: g => g.ImplementAntenna is { } a ? g with { ImplementAntenna = a with { Height = 0 } } : g);
        double p95 = run.Kept.Where(k => k.T > 20).Select(k =>
        {
            var w = ChainModel.WorkingPoint(k.State, est.Geometry);
            return Math.Sqrt(Math.Pow(w.E - k.Truth.WorkE, 2) + Math.Pow(w.N - k.Truth.WorkN, 2));
        }).P95Abs();
        Assert.That(p95, Is.GreaterThan(0.1));
    }
}
