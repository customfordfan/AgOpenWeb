// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using AgOpenWeb.Models.ImplementSteer;
using AgOpenWeb.SlideSimulator;
using static AgOpenWeb.SlideSimulator.Tests.ImplementLineGateTests;

namespace AgOpenWeb.SlideSimulator.Tests;

/// <summary>
/// Phase 5b's gates: the planner graded where it was not set up. On the second world (<see cref="DynamicRig"/>, written
/// apart from the planner's equations), with the machine's physics 30 to 50 % off what the planner assumes, with fixes
/// that arrive late and unevenly; never worse than tractor-only in any case, each case pooled over many receivers'
/// noises (paired: both runs see the same noise); and the plan's targets met at 12 mph.
/// </summary>
public class HardeningGateTests
{
    /// <summary>Every course: the level ones and the gates'.</summary>
    internal static Func<Course>[] AllCourses => [.. LevelCourses, .. GateCourses];

    /// <summary>A fix 50 ms late and up to 30 ms more: a receiver's solve and a busy link.</summary>
    internal const double LateSeconds = 0.05, JitterSeconds = 0.03;

    internal static SensorSpec LateSensors(double hz, int seed) =>
        Sensors(hz, seed) with { LatencySeconds = LateSeconds, JitterSeconds = JitterSeconds };

    /// <summary>The working centre's distance off the path in three parts of the course: on a curve, within
    /// <paramref name="band"/> metres of where a curve starts or ends (its entry and exit), and the rest; measured where
    /// the working centre is along the path.</summary>
    internal sealed class ZoneScorer(GuidePath path, double from, double[] joins, (double From, double To)[] curves,
        double band = 20) : ISimObserver
    {
        public readonly List<double> Curve = new(), Joins = new(), Straight = new();

        public void OnFrame(in SimFrame frame)
        {
            if (!frame.HasTractor || frame.Truth.Station < from) return;
            double s = path.Project(frame.Truth.WorkE, frame.Truth.WorkN).Station;
            double off = Math.Abs(frame.Truth.WorkOffPath);
            if (joins.Any(j => Math.Abs(s - j) <= band)) Joins.Add(off);
            else if (curves.Any(c => s >= c.From && s <= c.To)) Curve.Add(off);
            else Straight.Add(off);
        }

        public static double P95(List<double> a)
        {
            if (a.Count == 0) return double.NaN;
            var o = a.OrderBy(x => x).ToArray();
            return o[(int)(0.95 * (o.Length - 1))];
        }
    }

    /// <summary>The terrace curve's joins and its arc, along the path (80 m straight, 120° at 40 m, 100 m straight).</summary>
    internal static (double[] Joins, (double, double)[] Curves) TerraceZones()
    {
        double arc = 40 * 120 * Math.PI / 180;
        return ([80, 80 + arc], [(80, 80 + arc)]);
    }

    /// <summary>Seeds each case is pooled over in the gates (paired: tractor-only and the planner see the same
    /// receivers' noise).</summary>
    internal const int Seeds = 4;

    /// <summary>A case where tractor-only itself loses the machine (its p95 past this, metres: the tractor slides off its
    /// line) is outside what steering can answer for, and is listed, not judged. On the second world 30 % stiffer and
    /// lighter, the 3-point cultivator on the Iowa terraces at 12 mph: its front tyres past their grip on the terrace nose,
    /// tractor-only 12 m off at p95, the planner the same (8 Dec 2026).</summary>
    internal const double LostMachine = 3.0;

    /// <summary>Every course and implement at 12 mph in the conditions given, each case pooled over <see cref="Seeds"/>
    /// receivers' noises: the cases where the planner's mean or p95 is over tractor-only's (equal allowed: on level ground
    /// the plan is handed back to tractor-only whole).</summary>
    internal static List<string> WorseThanTractorOnly(Conditions world, Func<int, SensorSpec> sensors, double mph = 12)
    {
        var jobs = (from c in AllCourses from i in Implements select (c, i)).ToList();
        var runs = (from j in Enumerable.Range(0, jobs.Count) from k in Enumerable.Range(1, Seeds) select (j, k)).ToList();
        var b = new (double Mean, double P95)[jobs.Count, Seeds];
        var p = new (double Mean, double P95)[jobs.Count, Seeds];
        var stops = new int[jobs.Count];
        Parallel.ForEach(runs, r =>
        {
            var (c, i) = jobs[r.j];
            var bs = RunTractorOnly(c(), i, mph, 10, sensors: sensors(r.k), world: world);
            var (ps, st) = RunPlanner(c(), i, mph, 10, sensors: sensors(r.k), world: world);
            b[r.j, r.k - 1] = (bs.Mean, bs.P95);
            p[r.j, r.k - 1] = (ps.Mean, ps.P95);
            Interlocked.Add(ref stops[r.j], st.Stops);
        });
        var worse = new List<string>();
        double logMean = 0;
        int judged = 0;
        for (int j = 0; j < jobs.Count; j++)
        {
            double bm = 0, bp = 0, pm = 0, pp = 0;
            for (int k = 0; k < Seeds; k++) { bm += b[j, k].Mean; bp += b[j, k].P95; pm += p[j, k].Mean; pp += p[j, k].P95; }
            bm /= Seeds; bp /= Seeds; pm /= Seeds; pp /= Seeds;
            string name = $"{jobs[j].c().Name} {jobs[j].i.Name} {mph} mph";
            bool lost = bp > LostMachine;
            TestContext.Out.WriteLine($"{name,-60}: tractor-only mean {bm * 100,6:0.00} p95 {bp * 100,6:0.00} cm | planner mean " +
                $"{pm * 100,6:0.00} p95 {pp * 100,6:0.00} cm ({pm / bm:0.00} {pp / bp:0.00}) stops {stops[j]}{(lost ? " (tractor-only loses the machine: not judged)" : "")}");
            if (lost) continue;
            judged++;
            logMean += Math.Log(pm / bm);
            if (pm - bm > ImplementLineGateTests.SameWithin || pp - bp > ImplementLineGateTests.SameWithin || stops[j] > 0) worse.Add(name);
        }
        TestContext.Out.WriteLine($"the planner's mean {Math.Exp(logMean / Math.Max(1, judged)):0.00} of tractor-only's (geometric mean over {judged} cases)");
        return worse;
    }

    /// <summary>The second world (<see cref="DynamicRig"/>: tyres that saturate, mass and yaw inertia, load transfer,
    /// hitch and steering play), its physics as the planner assumes and 40 % softer and heavier or 30 % stiffer and
    /// lighter. The planner is given the steering's speed and lateness as the Steer Wizard measures them on the machine.</summary>
    [TestCase(0.0)]
    [TestCase(0.4)]
    [TestCase(-0.3)]
    [Category("Hardening")]
    public void On_the_second_world_the_planner_is_never_worse_than_tractor_only(double off) =>
        Assert.That(WorseThanTractorOnly(new Conditions(DynamicWorld.Default, off), k => Sensors(10, k)), Is.Empty);

    /// <summary>The first world with its physics off what the planner assumes.</summary>
    [TestCase(0.4)]
    [TestCase(-0.3)]
    [Category("Hardening")]
    public void With_the_physics_off_the_planner_is_never_worse_than_tractor_only(double off) =>
        Assert.That(WorseThanTractorOnly(new Conditions(null, off), k => Sensors(10, k)), Is.Empty);

    /// <summary>The steering's speed measured 15 % wrong (the oil cold or warm, the engine's revs): the planner given
    /// one 15 % slower or quicker than the machine's.</summary>
    [TestCase(0.4, 0.15)]
    [TestCase(-0.3, -0.15)]
    [Category("Hardening")]
    public void With_the_steering_measured_15_percent_wrong_the_planner_is_never_worse_than_tractor_only(double off, double wrong)
        => Assert.That(WorseThanTractorOnly(new Conditions(DynamicWorld.Default, off, wrong), k => Sensors(10, k)), Is.Empty);

    /// <summary>Fixes that reach the steering 50 ms late and up to 30 ms more, on the second world 40 % off.</summary>
    [Test]
    [Category("Hardening")]
    public void With_late_fixes_the_planner_is_never_worse_than_tractor_only() =>
        Assert.That(WorseThanTractorOnly(new Conditions(DynamicWorld.Default, 0.4), k => LateSensors(10, k)), Is.Empty);

    /// <summary>The implement's wheels pulled into old wheel ruts beside its path.</summary>
    [Test]
    [Category("Hardening")]
    public void In_old_ruts_the_planner_is_never_worse_than_tractor_only() =>
        Assert.That(WorseThanTractorOnly(new Conditions(DynamicWorld.Default with { Ruts = new RutField() }, 0), k => Sensors(10, k)), Is.Empty);

    /// <summary>A look: the plan's targets (p95 at 12 mph) on the side hill and the terrace curve, each implement, pooled
    /// over <c>SEEDS</c> receivers' noises, on the world chosen by <c>WORLD</c>, <c>OFF</c>, <c>LAT</c>.</summary>
    [Test, Explicit("a look")]
    public void Targets()
    {
        int seeds = int.Parse(Environment.GetEnvironmentVariable("SEEDS") ?? "8", System.Globalization.CultureInfo.InvariantCulture);
        double mph = double.Parse(Environment.GetEnvironmentVariable("MPH") ?? "12", System.Globalization.CultureInfo.InvariantCulture);
        var damp = ParseDamping(Environment.GetEnvironmentVariable("DAMP") ?? "");
        var w = ParseWeights(Environment.GetEnvironmentVariable("W") ?? "");
        var jobs = (from c in new Func<Course>[] { () => Courses.SideHill(8), () => Courses.TerraceCurve() }
                    from i in Implements select (c, i)).ToList();
        var lines = new string[jobs.Count];
        Parallel.For(0, jobs.Count, j =>
        {
            var (c, i) = jobs[j];
            var course = c();
            var (joins, curves) = course.Name.StartsWith("terrace") ? TerraceZones() : (Array.Empty<double>(), Array.Empty<(double, double)>());
            var zb = new List<double>[3].Select(_ => new List<double>()).ToArray();
            var zp = new List<double>[3].Select(_ => new List<double>()).ToArray();
            for (int k = 1; k <= seeds; k++)
            {
                var b = new ZoneScorer(c().Path, 40, joins, curves);
                var p = new ZoneScorer(c().Path, 40, joins, curves);
                RunTractorOnly(c(), i, mph, 10, sensors: Sensors(10, k), also: b);
                RunPlanner(c(), i, mph, 10, sensors: Sensors(10, k), biases: damp, weights: w, also: p);
                zb[0].AddRange(b.Straight); zb[1].AddRange(b.Curve); zb[2].AddRange(b.Joins);
                zp[0].AddRange(p.Straight); zp[1].AddRange(p.Curve); zp[2].AddRange(p.Joins);
            }
            string Z(List<double> a) => double.IsNaN(ZoneScorer.P95(a)) ? "   -  " : $"{ZoneScorer.P95(a) * 100,6:0.00}";
            lines[j] = $"{course.Name,-20} {i.Name,-24} p95 straight {Z(zb[0])}/{Z(zp[0])}  curve {Z(zb[1])}/{Z(zp[1])}  " +
                $"entry+exit {Z(zb[2])}/{Z(zp[2])} cm (tractor-only/planner)";
        });
        foreach (var l in lines) TestContext.Out.WriteLine(" TGT " + l);
    }
}
