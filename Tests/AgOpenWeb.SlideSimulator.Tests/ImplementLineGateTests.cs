// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using AgOpenWeb.Models.ImplementSteer;
using AgOpenWeb.SlideSimulator;

namespace AgOpenWeb.SlideSimulator.Tests;

/// <summary>
/// Phase 5's gate (the plan for steering a passive implement, "MPC on lines"): under 2 ms per solve, and the planner
/// beats tractor-only guidance on the implement's error in every scenario and at every fix rate. Both runs steer with
/// the same Pure Pursuit (the app's defaults with the simulator baseline's integral); the planner reads only the
/// simulated receivers, IMU and wheel angle sensor, the truth is used for the score alone.
/// </summary>
public class ImplementLineGateTests
{
    /// <summary>The operator's Pure Pursuit in every run: the app's look-ahead defaults, and an integral so the tractor
    /// holds its own line on a side hill (the stronger baseline).</summary>
    internal static readonly PurePursuitTuning Tuning = PurePursuitTuning.AppDefault with { IntegralDegPerMetreSecond = 0.8 };

    /// <summary>The implement's error over a run: its working centre off its path, from <paramref name="fromStation"/>
    /// metres along (the start's settling left out).</summary>
    internal readonly record struct Score(double Mean, double P95, double Max, double TractorMean, int N)
    {
        public override string ToString() =>
            $"mean {Mean * 100,5:0.0} p95 {P95 * 100,5:0.0} max {Max * 100,5:0.0} cm (tractor off its line {TractorMean * 100,5:0.0} cm)";
    }

    internal sealed class Scorer(double fromStation) : ISimObserver
    {
        public readonly List<double> Work = new(), Tractor = new();
        public void OnFrame(in SimFrame frame)
        {
            if (!frame.HasTractor || frame.Truth.Station < fromStation) return;
            Work.Add(frame.Truth.WorkOffPath);
            Tractor.Add(frame.Truth.PivotOffPath);
        }
        public Score Score()
        {
            var a = Work.Select(Math.Abs).OrderBy(x => x).ToArray();
            return new Score(a.Average(), a[(int)(0.95 * (a.Length - 1))], a[^1], Tractor.Select(Math.Abs).Average(), a.Length);
        }
    }

    internal static SensorSpec Sensors(double hz, int seed = 1) => new() { TractorHz = hz, ImplementHz = hz, Seed = seed };

    internal static Score RunTractorOnly(Course course, ImplementSpec implement, double mph, double hz, double from = 40)
    {
        var sim = Sim.On(course, implement, Units.Mph(mph), Sensors(hz),
            steerer: new TractorOnlySteerer(TractorSpec.RowCrop, course.Path, Tuning));
        var scorer = new Scorer(from);
        sim.Run(900, scorer);
        return scorer.Score();
    }

    internal static (Score Score, ImplementLineSteerer Steerer) RunPlanner(Course course, ImplementSpec implement, double mph,
        double hz, double from = 40, PlannerWeights? weights = null)
    {
        var steerer = new ImplementLineSteerer(TractorSpec.RowCrop, implement, course.Path, Tuning, weights);
        var sim = Sim.On(course, implement, Units.Mph(mph), Sensors(hz), steerer: steerer);
        var scorer = new Scorer(from);
        sim.Run(900, scorer);
        return (scorer.Score(), steerer);
    }

    internal static readonly ImplementSpec[] Implements =
        { ImplementSpec.ThreePointTool, ImplementSpec.DrawbarPlanter, ImplementSpec.TowBetweenSeeder };

    /// <summary>The courses where the implement leaves the tractor's line: slopes, curves, loose ground, terraces.</summary>
    internal static Func<Course>[] GateCourses =>
    [
        () => Courses.SideHill(8), () => Courses.TerraceCurve(), () => Courses.SCurve(), () => Courses.SlopeChangesSides(),
        () => Courses.SandyStrip(), () => Courses.IowaTerraces(),
    ];

    internal static readonly double[] Speeds = { 6, 10, 12 };

    /// <summary>On a flat straight the implement follows the tractor's line by itself, and the planner can only add
    /// what the estimator's error makes it see: at most the estimator's own gate (phase 4: the implement within 3 cm
    /// on straights) more, p95.</summary>
    internal const double FlatNoiseAllowance = 0.03;

    private readonly record struct Job(Func<Course> Course, ImplementSpec Implement, double Mph)
    {
        public override string ToString() => $"{Course().Name,-30} {Implement.Name,-24} {Mph,3} mph";
    }

    private static (Score Base, Score Plan, int Failed, int Stops)[] RunBoth(IReadOnlyList<Job> jobs, double hz)
    {
        var res = new (Score, Score, int, int)[jobs.Count];
        Parallel.For(0, jobs.Count, j =>
        {
            var (c, i, mph) = jobs[j];
            var b = RunTractorOnly(c(), i, mph, hz);
            var (p, st) = RunPlanner(c(), i, mph, hz);
            res[j] = (b, p, st.Failed, st.Stops);
        });
        return res;
    }

    [TestCase(10.0)]
    [TestCase(20.0)]
    [TestCase(50.0)]
    public void The_planner_keeps_the_implement_nearer_its_path_than_tractor_only_guidance(double hz)
    {
        var jobs = (from c in GateCourses from i in Implements from mph in Speeds select new Job(c, i, mph)).ToList();
        var res = RunBoth(jobs, hz);
        var notBetter = new List<string>();
        double logP95 = 0, logMean = 0;
        for (int j = 0; j < jobs.Count; j++)
        {
            var (b, p, failed, stops) = res[j];
            TestContext.Out.WriteLine($"{jobs[j]}: tractor-only p95 {b.P95 * 100,5:0.0} mean {b.Mean * 100,5:0.0} cm | " +
                $"planner p95 {p.P95 * 100,5:0.0} mean {p.Mean * 100,5:0.0} cm ({p.P95 / b.P95:0.00}) failed {failed} stops {stops}");
            logP95 += Math.Log(p.P95 / b.P95);
            logMean += Math.Log(p.Mean / b.Mean);
            if (!(p.P95 < b.P95 && p.Mean < b.Mean) || stops > 0) notBetter.Add(jobs[j].ToString());
        }
        TestContext.Out.WriteLine($"{hz} Hz: the planner's p95 {Math.Exp(logP95 / jobs.Count):0.00} and mean " +
            $"{Math.Exp(logMean / jobs.Count):0.00} of tractor-only's (geometric means over {jobs.Count} runs)");
        Assert.That(notBetter, Is.Empty, "not better than tractor-only, or AutoSteer would have stopped");
    }

    [TestCase(10.0)]
    [TestCase(20.0)]
    [TestCase(50.0)]
    public void On_a_flat_straight_the_planner_adds_no_more_than_the_receivers_noise(double hz)
    {
        var jobs = (from i in Implements from mph in Speeds select new Job(() => Courses.Flat(), i, mph)).ToList();
        var res = RunBoth(jobs, hz);
        Assert.Multiple(() =>
        {
            for (int j = 0; j < jobs.Count; j++)
            {
                var (b, p, _, stops) = res[j];
                TestContext.Out.WriteLine($"{jobs[j]}: tractor-only p95 {b.P95 * 100:0.0} cm, planner p95 {p.P95 * 100:0.0} cm");
                Assert.That(p.P95, Is.LessThanOrEqualTo(b.P95 + FlatNoiseAllowance), jobs[j].ToString());
                Assert.That(stops, Is.Zero, jobs[j].ToString());
            }
        });
    }

    /// <summary>The solve's time, one run after another on this thread (run side by side the machine's other work is
    /// timed with it): the slowest runs, after the first solves (the code compiled to its quickest).</summary>
    [Test]
    public void A_solve_takes_under_2_ms()
    {
        var jobs = new[]
        {
            new Job(() => Courses.SCurve(), ImplementSpec.TowBetweenSeeder, 12), new Job(() => Courses.SandyStrip(), ImplementSpec.DrawbarPlanter, 12),
            new Job(() => Courses.IowaTerraces(), ImplementSpec.TowBetweenSeeder, 6), new Job(() => Courses.SideHill(8), ImplementSpec.ThreePointTool, 6),
        };
        RunPlanner(Courses.SCurve(), ImplementSpec.TowBetweenSeeder, 12, 20); // warm-up
        var all = new List<double>();
        foreach (var job in jobs)
        {
            var (_, st) = RunPlanner(job.Course(), job.Implement, job.Mph, 20);
            var ms = st.SolveMs.Skip(20).OrderBy(x => x).ToArray();
            all.AddRange(ms);
            TestContext.Out.WriteLine($"{job}: {ms.Length} solves, p50 {ms[ms.Length / 2]:0.00} p99 {ms[(int)(0.99 * (ms.Length - 1))]:0.00} " +
                $"max {ms[^1]:0.00} ms");
        }
        all.Sort();
        double p99 = all[(int)(0.99 * (all.Count - 1))];
        TestContext.Out.WriteLine($"all: {all.Count} solves, p99 {p99:0.00} ms, max {all[^1]:0.00} ms");
        Assert.That(p99, Is.LessThan(2.0));
    }

    [Test, Explicit("a look")]
    public void Trace()
    {
        var course = (Environment.GetEnvironmentVariable("COURSE") ?? "side") switch
        {
            "s" => Courses.SCurve(), "terrace" => Courses.TerraceCurve(), "sand" => Courses.SandyStrip(),
            "slope" => Courses.SlopeChangesSides(), "flat" => Courses.Flat(), "iowa" => Courses.IowaTerraces(),
            _ => Courses.SideHill(8),
        };
        var impl = (Environment.GetEnvironmentVariable("IMPL") ?? "drawbar") switch
        {
            "3pt" => ImplementSpec.ThreePointTool, "tbt" => ImplementSpec.TowBetweenSeeder, _ => ImplementSpec.DrawbarPlanter,
        };
        double mph = double.Parse(Environment.GetEnvironmentVariable("MPH") ?? "6");
        var steerer = new ImplementLineSteerer(TractorSpec.RowCrop, impl, course.Path, Tuning);
        var rec = new Recording();
        Sim.On(course, impl, Units.Mph(mph), Sensors(10), steerer: steerer).Run(900, rec);
        var brec = new Recording();
        Sim.On(course, impl, Units.Mph(mph), Sensors(10), steerer: new TractorOnlySteerer(TractorSpec.RowCrop, course.Path, Tuning))
            .Run(900, brec);
        var bt = brec.Truths.ToList();
        int k = 0;
        foreach (var t in rec.Truths.Where((t, i) => i % 10 == 0))
        {
            while (k < bt.Count - 1 && bt[k].Station < t.Station) k++;
            TestContext.Out.WriteLine($"s {t.Station,6:0} k {t.Curvature * 100,5:0.0} work {t.WorkOffPath * 100,6:0.0} " +
                $"pivot {t.PivotOffPath * 100,6:0.0} wheel {t.WheelDeg,5:0.0} | tractor-only work {bt[k].WorkOffPath * 100,6:0.0} " +
                $"pivot {bt[k].PivotOffPath * 100,6:0.0}");
        }
    }

    [Test, Explicit("a sweep")]
    public void Sweep()
    {
        var spec = Environment.GetEnvironmentVariable("SWEEP") ?? "R=2e-4;R=5e-4;R=1e-3";
        var sets = spec.Split(';').Select(w =>
        {
            var p = PlannerWeights.Default;
            foreach (var kv in w.Split(',').Select(x => x.Split('=')))
            {
                double v = double.Parse(kv[1], System.Globalization.CultureInfo.InvariantCulture);
                p = kv[0] switch
                {
                    "I" => p with { Implement = v }, "T" => p with { Tractor = v }, "R" => p with { SteerRate = v },
                    "N" => p with { End = v }, "B" => p with { Bend = v }, "D" => p with { Offset = v },
                    "C" => p with { Change = v }, "H" => p with { EndHeading = v }, _ => throw new ArgumentException(kv[0]),
                };
            }
            return (w, p);
        }).ToList();
        double hz = double.Parse(Environment.GetEnvironmentVariable("HZ") ?? "10");
        var courses = new Func<Course>[] { () => Courses.SideHill(8), () => Courses.SCurve(), () => Courses.TerraceCurve(),
            () => Courses.SandyStrip(), () => Courses.SlopeChangesSides(), () => Courses.Flat(), () => Courses.IowaTerraces() };
        var only = Environment.GetEnvironmentVariable("ONLY");
        var jobs = (from c in courses from i in Implements from mph in new[] { 6.0, 12.0 } select (c, i, mph))
            .Where(j => only == null || only.Split('|').Any(o => $"{j.c().Name} {j.i.Name} {j.mph}".Contains(o))).ToList();
        var baseline = new System.Collections.Concurrent.ConcurrentDictionary<int, Score>();
        Parallel.For(0, jobs.Count, j => baseline[j] = RunTractorOnly(jobs[j].c(), jobs[j].i, jobs[j].mph, hz));
        foreach (var (name, w) in sets)
        {
            var res = new System.Collections.Concurrent.ConcurrentDictionary<int, (Score, double, int)>();
            Parallel.For(0, jobs.Count, j =>
            {
                var (sc, st) = RunPlanner(jobs[j].c(), jobs[j].i, jobs[j].mph, hz, weights: w);
                var ms = st.SolveMs.Skip(5).OrderBy(x => x).ToArray();
                res[j] = (sc, ms[(int)(0.95 * (ms.Length - 1))], st.Failed);
            });
            double logSum = 0; int worse = 0; double maxMs = 0;
            for (int j = 0; j < jobs.Count; j++)
            {
                var (sc, ms, f) = res[j];
                var b0 = baseline[j];
                double ratio = sc.P95 / b0.P95;
                logSum += Math.Log(ratio);
                if (sc.P95 >= b0.P95 || sc.Mean >= b0.Mean) worse++;
                maxMs = Math.Max(maxMs, ms);
                TestContext.Out.WriteLine($"  {name,-20} {jobs[j].c().Name,-20} {jobs[j].i.Name[..12],-12} {jobs[j].mph,3}: base p95 {b0.P95 * 100,6:0.0} mean {b0.Mean * 100,5:0.0} | plan p95 {sc.P95 * 100,6:0.0} mean {sc.Mean * 100,5:0.0} ({ratio,4:0.00}) solve p95 {ms:0.00} ms fail {f}");
            }
            TestContext.Out.WriteLine($"SET {name}: geometric p95 ratio {Math.Exp(logSum / jobs.Count):0.000}, not better in {worse}, solve p95 max {maxMs:0.00} ms");
        }
    }

}
