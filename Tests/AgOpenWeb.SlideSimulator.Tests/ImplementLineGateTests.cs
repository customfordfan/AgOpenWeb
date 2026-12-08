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

    internal static SensorSpec Sensors(double hz, int seed = 1)
    {
        return new SensorSpec { TractorHz = hz, ImplementHz = hz, Seed = seed };
    }

    internal static Score RunTractorOnly(Course course, ImplementSpec implement, double mph, double hz, double from = 40,
        SensorSpec? sensors = null)
    {
        var sim = Sim.On(course, implement, Units.Mph(mph), sensors ?? Sensors(hz),
            steerer: new TractorOnlySteerer(TractorSpec.RowCrop, course.Path, Tuning));
        var scorer = new Scorer(from);
        sim.Run(900, scorer);
        return scorer.Score();
    }

    internal static (Score Score, ImplementLineSteerer Steerer) RunPlanner(Course course, ImplementSpec implement, double mph,
        double hz, double from = 40, PlannerWeights? weights = null, SensorSpec? sensors = null)
    {
        var steerer = new ImplementLineSteerer(TractorSpec.RowCrop, implement, course.Path, Tuning, weights);
        var sim = Sim.On(course, implement, Units.Mph(mph), sensors ?? Sensors(hz), steerer: steerer);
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

    /// <summary>The level courses: a flat straight with no slip at all, and a flat field's straight with a small side
    /// pull that wanders along it.</summary>
    internal static Func<Course>[] LevelCourses => [() => Courses.Flat(), () => Courses.FlatField()];

    internal const int LevelSeeds = 16;

    /// <summary>
    /// On level ground the implement follows the tractor's line by itself, and the planner must still never be worse
    /// than the tractor steered alone (T, 7 Dec 2026: "unacceptable that it's worse than tractor only"). Most of either
    /// run's error is the receivers' wander, the same on both receivers and in both runs (one correction source), so one
    /// run's difference is a millimetre or two, and 8 seeds still left a case 5 % either side by chance: each case is
    /// pooled over <see cref="LevelSeeds"/> receivers' noises, its mean and p95 both under tractor-only's.
    /// </summary>
    [TestCase(10.0)]
    [TestCase(20.0)]
    [TestCase(50.0)]
    public void On_level_ground_the_planner_is_never_worse_than_tractor_only(double hz)
    {
        const int seeds = LevelSeeds;
        var jobs = (from c in LevelCourses from i in Implements from mph in new[] { 6.0, 12.0 } select new Job(c, i, mph)).ToList();
        var runs = (from j in Enumerable.Range(0, jobs.Count) from k in Enumerable.Range(1, seeds) select (j, k)).ToList();
        var b = new (double Mean, double P95)[jobs.Count, seeds];
        var p = new (double Mean, double P95)[jobs.Count, seeds];
        var stops = new int[jobs.Count];
        Parallel.ForEach(runs, r =>
        {
            var (c, i, mph) = jobs[r.j];
            var spec = Sensors(hz, r.k);
            var bs = RunTractorOnly(c(), i, mph, hz, sensors: spec);
            var (ps, st) = RunPlanner(c(), i, mph, hz, sensors: spec);
            b[r.j, r.k - 1] = (bs.Mean, bs.P95);
            p[r.j, r.k - 1] = (ps.Mean, ps.P95);
            Interlocked.Add(ref stops[r.j], st.Stops);
        });
        var notBetter = new List<string>();
        for (int j = 0; j < jobs.Count; j++)
        {
            double bm = 0, bp = 0, pm = 0, pp = 0;
            for (int k = 0; k < seeds; k++) { bm += b[j, k].Mean; bp += b[j, k].P95; pm += p[j, k].Mean; pp += p[j, k].P95; }
            TestContext.Out.WriteLine($"{jobs[j]}: tractor-only mean {bm / seeds * 100,5:0.00} p95 {bp / seeds * 100,5:0.00} cm | " +
                $"planner mean {pm / seeds * 100,5:0.00} p95 {pp / seeds * 100,5:0.00} cm ({pm / bm:0.000} {pp / bp:0.000}) stops {stops[j]}");
            if (!(pm < bm && pp < bp) || stops[j] > 0) notBetter.Add(jobs[j].ToString());
        }
        Assert.That(notBetter, Is.Empty, "worse than tractor-only on level ground, or AutoSteer would have stopped");
    }

    /// <summary>The runs a solve's cost is measured on: the bendiest and the loosest courses, the longest chain.</summary>
    private static readonly Job[] SolveJobs =
    [
        new(() => Courses.SCurve(), ImplementSpec.TowBetweenSeeder, 12), new(() => Courses.SandyStrip(), ImplementSpec.DrawbarPlanter, 12),
        new(() => Courses.IowaTerraces(), ImplementSpec.TowBetweenSeeder, 6), new(() => Courses.SideHill(8), ImplementSpec.ThreePointTool, 6),
        new(() => Courses.FlatField(), ImplementSpec.TowBetweenSeeder, 2),
    ];

    /// <summary>The chain model's steps a solve may run (<see cref="ImplementLinePlanner.ModelSteps"/>), p99: its cost
    /// counted the same on any machine, so the gate holds on a busy CI runner as on the cab's PC. p99 2560, 1.7 ms, on the
    /// development container (8 Dec 2026); <see cref="A_solve_takes_under_2_ms"/> times it on the machine at hand.</summary>
    internal const int SolveStepBudget = 3000;

    private static (int[] Steps, double[] Ms) SolveCosts(double hz)
    {
        RunPlanner(Courses.SCurve(), ImplementSpec.TowBetweenSeeder, 12, hz); // warm-up: the code compiled to its quickest
        var steps = new List<int>();
        var ms = new List<double>();
        foreach (var job in SolveJobs)
        {
            var (_, st) = RunPlanner(job.Course(), job.Implement, job.Mph, hz);
            var s = st.SolveSteps.Skip(20).OrderBy(x => x).ToArray();
            var t = st.SolveMs.Skip(20).OrderBy(x => x).ToArray();
            steps.AddRange(s);
            ms.AddRange(t);
            TestContext.Out.WriteLine($"{job}: {s.Length} solves, model steps p50 {s[s.Length / 2]} p99 {s[(int)(0.99 * (s.Length - 1))]} " +
                $"max {s[^1]}; time p50 {t[t.Length / 2]:0.00} p99 {t[(int)(0.99 * (t.Length - 1))]:0.00} max {t[^1]:0.00} ms");
        }
        steps.Sort();
        ms.Sort();
        return (steps.ToArray(), ms.ToArray());
    }

    [Test]
    public void A_solve_runs_no_more_than_its_budget_of_model_steps()
    {
        var (steps, ms) = SolveCosts(20);
        int p99 = steps[(int)(0.99 * (steps.Length - 1))];
        TestContext.Out.WriteLine($"all: {steps.Length} solves, model steps p99 {p99} (budget {SolveStepBudget}); " +
            $"time p99 {ms[(int)(0.99 * (ms.Length - 1))]:0.00} ms on this machine");
        Assert.That(p99, Is.LessThanOrEqualTo(SolveStepBudget));
    }

    /// <summary>The solve's time, one run after another on this thread (run side by side the machine's other work is
    /// timed with it): the slowest runs, after the first solves (the code compiled to its quickest). Wall-clock time is
    /// the machine's: run it on the device the app runs on (a shared CI runner is several times slower and uneven, and
    /// <see cref="A_solve_runs_no_more_than_its_budget_of_model_steps"/> holds the cost there).</summary>
    [Test, Explicit("timing: on the device the app runs on")]
    public void A_solve_takes_under_2_ms()
    {
        var (_, ms) = SolveCosts(20);
        double p99 = ms[(int)(0.99 * (ms.Length - 1))];
        TestContext.Out.WriteLine($"all: {ms.Length} solves, p99 {p99:0.00} ms, max {ms[^1]:0.00} ms");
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
        var sets = spec.Split(';').Select(w => (w, ParseWeights(w))).ToList();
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


    [Test, Explicit("a look")]
    public void Eval()
    {
        double hz = double.Parse(Environment.GetEnvironmentVariable("HZ") ?? "10", System.Globalization.CultureInfo.InvariantCulture);
        int seeds = int.Parse(Environment.GetEnvironmentVariable("SEEDS") ?? "3", System.Globalization.CultureInfo.InvariantCulture);
        var courses = new Func<Course>[] { () => Courses.Flat(), () => Courses.FlatField(), () => Courses.SideHill(8), () => Courses.SCurve(), () => Courses.TerraceCurve(),
            () => Courses.SandyStrip(), () => Courses.SlopeChangesSides(), () => Courses.IowaTerraces() };
        var only = Environment.GetEnvironmentVariable("ONLY");
        var mphs = (Environment.GetEnvironmentVariable("MPHS") ?? "6,12").Split(',').Select(x => double.Parse(x, System.Globalization.CultureInfo.InvariantCulture)).ToArray();
        var jobs = (from c in courses from i in Implements from mph in mphs select (c, i, mph))
            .Where(j => only == null || only.Split('|').Any(o => $"{j.c().Name} {j.i.Name} {j.mph}".Contains(o))).ToList();
        var w = ParseWeights(Environment.GetEnvironmentVariable("W") ?? "");
        var runs = (from j in Enumerable.Range(0, jobs.Count) from k in Enumerable.Range(1, seeds) select (j, k)).ToList();
        var bm = new double[jobs.Count, seeds + 1]; var bp = new double[jobs.Count, seeds + 1];
        var pm = new double[jobs.Count, seeds + 1]; var pp = new double[jobs.Count, seeds + 1];
        bool skipBase = Environment.GetEnvironmentVariable("NOBASE") == "1";
        Parallel.ForEach(runs, r =>
        {
            var (c, i, mph) = jobs[r.j];
            var spec = Sensors(hz, r.k);
            if (!skipBase) { var b = RunTractorOnly(c(), i, mph, hz, sensors: spec); bm[r.j, r.k] = b.Mean; bp[r.j, r.k] = b.P95; }
            var p = RunPlanner(c(), i, mph, hz, sensors: spec, weights: w).Score;
            pm[r.j, r.k] = p.Mean; pp[r.j, r.k] = p.P95;
        });
        double lm = 0, lp = 0; int worse = 0;
        for (int j = 0; j < jobs.Count; j++)
        {
            double B(double[,] a) { double s = 0; for (int k = 1; k <= seeds; k++) s += a[j, k]; return s / seeds; }
            double b1 = B(bm), b2 = B(bp), p1 = B(pm), p2 = B(pp);
            bool bad = !(p1 < b1 && p2 < b2);
            if (bad) worse++;
            lm += Math.Log(p1 / b1); lp += Math.Log(p2 / b2);
            TestContext.Out.WriteLine($"{(bad ? "WORSE" : "     ")} {jobs[j].c().Name,-22} {jobs[j].i.Name[..12],-12} {jobs[j].mph,3}: base mean {b1 * 100,5:0.00} p95 {b2 * 100,5:0.00} | plan mean {p1 * 100,5:0.00} p95 {p2 * 100,5:0.00} ({p1 / b1:0.00} {p2 / b2:0.00})");
        }
        TestContext.Out.WriteLine($"EVAL {hz} Hz: geometric mean ratio {Math.Exp(lm / jobs.Count):0.000} p95 {Math.Exp(lp / jobs.Count):0.000}, not better {worse}/{jobs.Count}");
    }

    /// <summary>The slip biases as the estimator gives them and as the planner plans with them, each course and
    /// implement at 12 mph: their mean and standard deviation, and the trailed bodies' share planned with.</summary>
    [Test, Explicit("a look")]
    public void BiasLook()
    {
        var courses = new Func<Course>[] { () => Courses.Flat(), () => Courses.FlatField(), () => Courses.SideHill(8), () => Courses.SlopeChangesSides(), () => Courses.SandyStrip(), () => Courses.TerraceCurve() };
        foreach (var c in courses)
            foreach (var impl in Implements)
            {
                var steerer = new ImplementLineSteerer(TractorSpec.RowCrop, impl, c().Path, Tuning);
                var rows = new List<double[]>();
                Sim.On(c(), impl, Units.Mph(12), Sensors(10, 3), steerer: steerer).Run(900, new Watch(f =>
                {
                    if (f.T < 20 || !steerer.Estimator.Started) return;
                    var s = steerer.Estimator.State; var q = steerer.Planner.PlannedFrom;
                    rows.Add(new[] { s.CurveBias, s.RearBias, s.TankBias, s.ImplementBias, q.CurveBias, q.RearBias, q.TankBias, q.ImplementBias,
                        steerer.Planner.Biases.TrailedShare });
                }));
                string[] names = { "curve", "rear", "tank", "impl" };
                var sb = new System.Text.StringBuilder($"{c().Name,-20} {impl.Name[..12],-12}");
                for (int k = 0; k < 4; k++)
                {
                    double mean = rows.Average(r => r[k]), sd = Math.Sqrt(rows.Average(r => (r[k] - mean) * (r[k] - mean)));
                    double pmean = rows.Average(r => r[k + 4]);
                    sb.Append(System.FormattableString.Invariant($" | {names[k]} {mean:0.00000} sd {sd:0.00000} planned {pmean:0.00000}"));
                }
                sb.Append(System.FormattableString.Invariant($" | trailed share {rows.Average(r => r[8]):0.00}"));
                TestContext.Out.WriteLine(sb.ToString());
            }
    }

    internal static PlannerWeights ParseWeights(string w)
    {
        var p = PlannerWeights.Default;
        if (string.IsNullOrEmpty(w)) return p;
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
        return p;
    }

    private sealed class Watch(Action<SimFrame> a) : ISimObserver
    {
        public void OnFrame(in SimFrame f) { if (f.HasTractor) a(f); }
    }
}
