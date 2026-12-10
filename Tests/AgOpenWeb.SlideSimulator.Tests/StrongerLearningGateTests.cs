// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using AgOpenWeb.Models.ImplementSteer;
using AgOpenWeb.SlideSimulator;
using static AgOpenWeb.SlideSimulator.Tests.ImplementLineGateTests;

namespace AgOpenWeb.SlideSimulator.Tests;

/// <summary>
/// Phase 11's gate (the plan for steering a passive implement, "Stronger learning: background sparse Gaussian process
/// candidate, used only where it out-scores the linear model"). Each case is one course driven 30 times in a row at
/// 12 mph, what was learned carried from pass to pass as phase 8 keeps it with the tractor and implement: phase 7 (the
/// linear model) against phase 11 (the same, and the stronger learning, <see cref="LearnedSlip"/>). The courses where
/// the implement leaves the tractor's line on two simulated worlds (the first, and the second with the machine's physics
/// 40 % off what the planner assumes), for the drawbar planter and the tow-between seeder.
///
/// <para>What holds: no pass worse than tractor-only; over the last 15 passes nothing worse than phase 7 by more than
/// the allowance (T's rule: a few millimetres on one case for a centimetre or two on a harder one); where the model
/// was tried and found no better, the last 5 passes are phase 7's within the allowance on average (not to the digit: the linear model
/// learned along the passes driven during the trial); and on the terrace curve of the second world, where the linear
/// model leaves a pattern the stronger learning finds, the drawbar planter gains a centimetre. There the curve on the
/// side hill comes round for a few seconds a pass, and in 30 passes its trial has not yet had its minute each way: the
/// gain is the trial's turns with the model.</para>
/// </summary>
[Category("StrongerLearning")]
public class StrongerLearningGateTests
{
    private const double Mph = 12, Hz = 10;
    private const int Passes = 30, Later = 15;

    /// <summary>The allowance against phase 7 over the last passes: p95 and mean, metres.</summary>
    private const double P95Allowance = 0.005, MeanAllowance = 0.0025;

    private sealed record Case(string World, Conditions Conditions, Func<Course> Course, ImplementSpec Implement)
    {
        public override string ToString() => $"{World,-13} {Course().Name,-20} {Implement.Name,-22}";
    }

    private sealed record Run(Score[] Scores, LearnedSlip Slip);

    private sealed record Result(Case Case, Score TractorOnly, Run Phase7, Run Phase11);

    /// <summary>One course driven <paramref name="passes"/> times, what was learned carried over.</summary>
    internal static (Score[] Scores, LearnedSlip Slip) Drive(Func<Course> course, ImplementSpec implement, Conditions world,
        bool stronger, int passes, int seed = 1)
    {
        var scores = new Score[passes];
        MemoryGainState? state = null;
        var slip = new LearnedSlip();
        for (int p = 0; p < passes; p++)
        {
            // one working session: the stronger learning's replays and trials go on from pass to pass, as they do while
            // phase 8's steering stays switched on; the linear model's state is carried as it is saved
            var ground = new GroundLearning { StartFrom = state, LearnsSlip = stronger, Slip = slip };
            var (score, steerer) = RunPlanner(course(), implement, Mph, Hz, sensors: Sensors(Hz, seed), world: world, ground: ground);
            scores[p] = score;
            if (steerer.Ground?.Learner is { } l) state = l.Save();
        }
        return (scores, slip);
    }

    private static Case[] Cases()
    {
        var worlds = new (string, Conditions)[] { ("first", new(null, 0)), ("second off40", new(DynamicWorld.Default, 0.4)) };
        var courses = new Func<Course>[] { () => Courses.SCurve(), () => Courses.TerraceCurve(), () => Courses.SandyStrip(), () => Courses.SideHill(8) };
        return (from w in worlds from c in courses from i in new[] { ImplementSpec.DrawbarPlanter, ImplementSpec.TowBetweenSeeder }
                select new Case(w.Item1, w.Item2, c, i)).ToArray();
    }

    private static Result[]? _results;

    private static Result[] Results()
    {
        if (_results is not null) return _results;
        var cases = Cases();
        var results = new Result[cases.Length];
        Parallel.For(0, cases.Length, j =>
        {
            var c = cases[j];
            var t = RunTractorOnly(c.Course(), c.Implement, Mph, Hz, sensors: Sensors(Hz, 1), world: c.Conditions);
            var a = Drive(c.Course, c.Implement, c.Conditions, false, Passes);
            var b = Drive(c.Course, c.Implement, c.Conditions, true, Passes);
            results[j] = new Result(c, t, new Run(a.Scores, a.Slip), new Run(b.Scores, b.Slip));
        });
        foreach (var r in results)
        {
            var s = r.Phase11.Slip;
            string regions = string.Join(" ", Enumerable.Range(0, SlipFeatures.Regions).Select(k =>
                $"{(s.UsedIn(k) ? "used" : s.OnTrialIn(k) ? "trial" : s.RefusedIn(k) ? "refused" : "-")}"));
            TestContext.Out.WriteLine($"{r.Case} tractor-only p95 {r.TractorOnly.P95 * 100:0.0} | last {Later} passes p95 "
                + $"phase 7 {LaterP95(r.Phase7) * 100:0.00}, phase 11 {LaterP95(r.Phase11) * 100:0.00}; mean {LaterMean(r.Phase7) * 100:0.00}, "
                + $"{LaterMean(r.Phase11) * 100:0.00} | trials won {s.TrialsWon} lost {s.TrialsLost} | {regions}");
        }
        return _results = results;
    }

    private static double LaterP95(Run r) => r.Scores.Skip(Passes - Later).Average(s => s.P95);
    private static double LaterMean(Run r) => r.Scores.Skip(Passes - Later).Average(s => s.Mean);

    [Test]
    public void No_pass_is_worse_than_tractor_only()
    {
        foreach (var r in Results())
            for (int p = 0; p < Passes; p++)
            {
                Assert.That(r.Phase11.Scores[p].Mean, Is.LessThanOrEqualTo(r.TractorOnly.Mean), $"{r.Case} pass {p}: mean");
                Assert.That(r.Phase11.Scores[p].P95, Is.LessThanOrEqualTo(r.TractorOnly.P95), $"{r.Case} pass {p}: p95");
            }
    }

    [Test]
    public void Nothing_is_worse_than_phase_7_beyond_the_allowance()
    {
        foreach (var r in Results())
        {
            Assert.That(LaterP95(r.Phase11), Is.LessThanOrEqualTo(LaterP95(r.Phase7) + P95Allowance), $"{r.Case}: p95");
            Assert.That(LaterMean(r.Phase11), Is.LessThanOrEqualTo(LaterMean(r.Phase7) + MeanAllowance), $"{r.Case}: mean");
        }
    }

    [Test]
    public void Where_the_model_was_found_no_better_the_steering_is_phase_7s_again()
    {
        foreach (var r in Results())
        {
            var s = r.Phase11.Slip;
            bool anyUsed = Enumerable.Range(0, SlipFeatures.Regions).Any(k => s.UsedIn(k) || s.OnTrialIn(k));
            if (anyUsed) continue;
            double mine = r.Phase11.Scores.Skip(Passes - 5).Average(x => x.P95), theirs = r.Phase7.Scores.Skip(Passes - 5).Average(x => x.P95);
            Assert.That(mine, Is.LessThanOrEqualTo(theirs + P95Allowance), $"{r.Case}: the last 5 passes");
        }
    }

    [Test]
    public void Where_the_linear_model_leaves_a_pattern_the_stronger_learning_gains()
    {
        var r = Results().Single(x => x.Case.World.StartsWith("second") && x.Case.Course().Name.StartsWith("terrace")
            && x.Case.Implement == ImplementSpec.DrawbarPlanter);
        Assert.That(LaterP95(r.Phase11), Is.LessThanOrEqualTo(LaterP95(r.Phase7) - 0.01), $"{r.Case}: p95");
        Assert.That(Enumerable.Range(0, SlipFeatures.Regions).Any(k => r.Phase11.Slip.UsedIn(k) || r.Phase11.Slip.OnTrialIn(k)),
            $"{r.Case}: steering nowhere");
    }
}
