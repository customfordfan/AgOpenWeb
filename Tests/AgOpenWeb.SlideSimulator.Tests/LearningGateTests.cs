// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using AgOpenWeb.Models.ImplementSteer;
using AgOpenWeb.SlideSimulator;
using static AgOpenWeb.SlideSimulator.Tests.ImplementLineGateTests;

namespace AgOpenWeb.SlideSimulator.Tests;

/// <summary>
/// Phase 7's gate (the plan for steering a passive implement, "Learning on the job"): on one simulated field, the
/// learning closes most of the gap between phase 6 and the hidden truth on the passes after the first; a badly steering
/// tractor leaves what is learned about the implement unchanged; and nothing is worse than tractor-only.
///
/// <para>The field: the south-west Iowa terraces with their sandy strip, the passes 28, 40 and 52 m from the ridge line
/// worked one after the other at 12 mph. What is learned about the implement (<see cref="MemoryGainState"/>) is carried
/// from pass to pass, as phase 8 keeps it with the tractor and implement. The hidden truth is the same ground memory
/// with the gain set by hand to what the simulator's implement really slides in the sand (2: a fit of its true slip
/// against the memory gives 2.7 for the drawbar planter and 1.2 for the tow-between; the drives with 2 are the best of
/// 0 to 3 for both).</para>
/// </summary>
[Category("Learning")]
public class LearningGateTests
{
    private const double Mph = 12, Hz = 10;
    private static readonly double[] Passes = [28, 40, 52];
    private const int Seeds = 2;
    private const double TruthGain = 2;

    private sealed record FieldRun(Score[] Scores, double Gain);

    /// <summary>The field's passes in order, the learner's state carried over; <paramref name="learns"/> false: phase 6
    /// (no ground learning); <paramref name="fixedGain"/>: the gain set by hand.</summary>
    private static FieldRun Field(ImplementSpec implement, int seed, bool learns = true, double? fixedGain = null,
        Conditions? world = null)
    {
        var scores = new Score[Passes.Length];
        MemoryGainState? state = null;
        double gain = 0;
        for (int p = 0; p < Passes.Length; p++)
        {
            var ground = new GroundLearning { StartFrom = state };
            if (fixedGain is { } g) { ground.LearnsGain = false; ground.FixedGain = g; }
            var (score, steerer) = RunPlanner(Courses.IowaTerraces(Passes[p]), implement, Mph, Hz,
                sensors: Sensors(Hz, seed), world: world ?? new Conditions(null, 0), ground: ground, learns: learns);
            scores[p] = score;
            if (steerer.Ground?.Learner is { } l) { state = l.Save(); gain = l.Gain; }
        }
        return new FieldRun(scores, gain);
    }

    private static readonly ImplementSpec[] Trailed = [ImplementSpec.DrawbarPlanter, ImplementSpec.TowBetweenSeeder];

    private static (double Mean, double P95) Later(IEnumerable<FieldRun> runs) =>
        (runs.SelectMany(r => r.Scores.Skip(1)).Average(s => s.Mean), runs.SelectMany(r => r.Scores.Skip(1)).Average(s => s.P95));

    [Test]
    public void The_learning_closes_most_of_the_gap_to_the_hidden_truth_on_the_passes_after_the_first()
    {
        var jobs = (from i in Trailed from s in Enumerable.Range(1, Seeds) from m in new[] { 0, 1, 2 } select (i, s, m)).ToArray();
        var runs = new FieldRun[jobs.Length];
        Parallel.For(0, jobs.Length, j =>
        {
            var (i, s, m) = jobs[j];
            runs[j] = m switch { 0 => Field(i, s, learns: false), 1 => Field(i, s), _ => Field(i, s, fixedGain: TruthGain) };
        });
        foreach (var i in Trailed)
        {
            FieldRun[] Of(int m) => jobs.Select((x, j) => (x, j)).Where(t => t.x.i == i && t.x.m == m).Select(t => runs[t.j]).ToArray();
            var (p6, learned, truth) = (Later(Of(0)), Later(Of(1)), Later(Of(2)));
            double gap = p6.P95 - truth.P95, closed = p6.P95 - learned.P95;
            TestContext.Out.WriteLine($"{i.Name,-24} passes 2-3 mean/p95 cm: phase 6 {p6.Mean * 100:0.0}/{p6.P95 * 100:0.0}, "
                + $"learned {learned.Mean * 100:0.0}/{learned.P95 * 100:0.0}, truth {truth.Mean * 100:0.0}/{truth.P95 * 100:0.0}; "
                + $"gain learned {string.Join(", ", Of(1).Select(r => r.Gain))}; gap closed {closed / gap:P0}");
            Assert.That(gap, Is.GreaterThan(0.01), $"{i.Name}: the truth should beat phase 6 here");
            Assert.That(closed, Is.GreaterThanOrEqualTo(0.5 * gap), $"{i.Name}: less than half the gap closed");
            Assert.That(learned.Mean, Is.LessThanOrEqualTo(p6.Mean + 0.0025), $"{i.Name}: the mean is worse than phase 6");
        }
    }

    [Test]
    public void A_badly_steering_tractor_leaves_the_implement_model_unchanged()
    {
        // the machine's steering half as quick again as the planner is told: the tractor misses its plan by a lot
        var bad = new Conditions(null, 0, SteeringWrong: 1.0);
        var jobs = (from i in Trailed from s in Enumerable.Range(1, Seeds) from b in new[] { false, true } select (i, s, b)).ToArray();
        var runs = new FieldRun[jobs.Length];
        Parallel.For(0, jobs.Length, j => { var (i, s, b) = jobs[j]; runs[j] = Field(i, s, world: b ? bad : null); });
        for (int j = 0; j < jobs.Length; j += 2)
        {
            var (i, s, _) = jobs[j];
            TestContext.Out.WriteLine($"{i.Name,-24} seed {s}: gain learned {runs[j].Gain} steering well, {runs[j + 1].Gain} steering badly");
            Assert.That(Math.Abs(runs[j + 1].Gain - runs[j].Gain), Is.LessThanOrEqualTo(0.5), $"{i.Name} seed {s}");
        }
    }

    [Test]
    public void Nothing_is_worse_than_tractor_only_on_the_field()
    {
        var jobs = (from i in Implements from s in Enumerable.Range(1, Seeds) from p in Passes select (i, s, p)).ToArray();
        var t = new Score[jobs.Length];
        Parallel.For(0, jobs.Length, j =>
        {
            var (i, s, p) = jobs[j];
            t[j] = RunTractorOnly(Courses.IowaTerraces(p), i, Mph, Hz, sensors: Sensors(Hz, s), world: new Conditions(null, 0));
        });
        var learned = (from i in Implements from s in Enumerable.Range(1, Seeds) select (i, s)).AsParallel()
            .Select(x => (x.i, x.s, Run: Field(x.i, x.s))).ToArray();
        for (int j = 0; j < jobs.Length; j++)
        {
            var (i, s, p) = jobs[j];
            var mine = learned.First(x => x.i == i && x.s == s).Run.Scores[Array.IndexOf(Passes, p)];
            TestContext.Out.WriteLine($"{i.Name,-24} seed {s} pass {p}: tractor-only {t[j].Mean * 100:0.0}/{t[j].P95 * 100:0.0}, learned {mine.Mean * 100:0.0}/{mine.P95 * 100:0.0}");
            Assert.That(mine.Mean, Is.LessThanOrEqualTo(t[j].Mean), $"{i.Name} seed {s} pass {p}: mean");
            Assert.That(mine.P95, Is.LessThanOrEqualTo(t[j].P95), $"{i.Name} seed {s} pass {p}: p95");
        }
    }
}
