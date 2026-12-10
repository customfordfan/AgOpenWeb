// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using AgOpenWeb.Models.ImplementSteer;

namespace AgOpenWeb.Models.Tests;

/// <summary>The stronger learning (phase 11 of the plan for steering a passive implement): the sparse Gaussian process
/// finds a pattern the linear model leaves and nothing in noise, and <see cref="LearnedSlip"/> uses a model only after
/// it beats the linear model on the replays and then steers better in its on-and-off trial. The gate on the slide
/// simulator is <c>StrongerLearningGateTests</c>.</summary>
public class StrongerLearningTests
{
    private const int D = SlipFeatures.Count, B = LearnedSlip.Blocks, Row = (B + 1) * D;

    /// <summary>Replays whose misses a slip of <paramref name="truth"/> (radians, at the scaled features) would take away,
    /// as phase 7's replays give them, with <paramref name="noise"/> metres of noise.</summary>
    private static (double[] Miss, double[] Sens, double[] X) Replays(int n, Func<double[], double> truth, double noise, int seed)
    {
        var rng = new Random(seed);
        var miss = new double[n]; var sens = new double[n * B]; var x = new double[n * Row];
        var p = new double[D];
        for (int i = 0; i < n; i++)
        {
            // the conditions drift through a replay: a bend coming on, a slope changing
            for (int j = 0; j < D; j++) p[j] = rng.NextDouble() * 4 - 2;
            Array.Copy(p, 0, x, i * Row, D);
            double f0 = truth(p), m = 0;
            for (int b = 0; b < B; b++)
            {
                for (int j = 0; j < D; j++) p[j] += (rng.NextDouble() - 0.5) * 0.6;
                Array.Copy(p, 0, x, i * Row + (b + 1) * D, D);
                double s = 0.5 + rng.NextDouble() * 1.5;
                sens[i * B + b] = s;
                m -= s * (truth(p) - f0);
            }
            miss[i] = m + noise * (rng.NextDouble() * 2 - 1) * Math.Sqrt(3);
        }
        return (miss, sens, x);
    }

    // 1° more slip in a curve to the right of 50 m, as much less to the left: a pattern in the curve alone
    private static double Bend(double[] x) => 0.0175 * Math.Tanh(x[3]);

    [Test]
    public void The_model_finds_a_pattern_the_linear_model_leaves_and_takes_most_of_it_off_new_replays()
    {
        var (miss, sens, x) = Replays(800, Bend, 0.002, 1);
        var g = SparseGp.Train(miss, sens, x, 800, B);
        Assert.That(g, Is.Not.Null);
        Assert.That(g!.Explained, Is.GreaterThan(0.5));
        var (m2, s2, x2) = Replays(300, Bend, 0.002, 2);
        double before = 0, after = 0;
        for (int i = 0; i < 300; i++)
        {
            before += m2[i] * m2[i];
            double r = m2[i] + g.MissChange(s2.AsSpan(i * B, B), x2.AsSpan(i * Row, Row), B);
            after += r * r;
        }
        TestContext.Out.WriteLine($"explained {g.Explained:P0} on its own held back, {1 - after / before:P0} on new replays; M {g.M}, length {g.Length}");
        Assert.That(after, Is.LessThan(0.5 * before));
    }

    [Test]
    public void Noise_alone_gives_no_model()
    {
        var (miss, sens, x) = Replays(800, _ => 0, 0.03, 3);
        Assert.That(SparseGp.Train(miss, sens, x, 800, B), Is.Null);
    }

    [Test]
    public void Too_few_replays_give_no_model()
    {
        var (miss, sens, x) = Replays(40, Bend, 0.002, 4);
        Assert.That(SparseGp.Train(miss, sens, x, 40, B), Is.Null);
    }

    [Test]
    public void Far_from_what_it_was_trained_on_the_model_is_not_sure_and_changes_nothing()
    {
        var (miss, sens, x) = Replays(800, Bend, 0.002, 5);
        var g = SparseGp.Train(miss, sens, x, 800, B)!;
        var far = new double[D]; Array.Fill(far, 40);
        g.Predict(far, out double c);
        Assert.That(c, Is.LessThan(0.01));
        Assert.That(LearnedSlip.Change(g, far, g.Predict(new double[D], out _)), Is.EqualTo(0).Within(1e-4));
    }

    [Test]
    public void A_change_is_never_more_than_the_trust_gate_allows()
    {
        var g = new SparseGp
        {
            Inducing = new double[D], Alpha = [1000], VarianceForm = [1], SignalVar = 1, NoiseVar = 0.1, Length = 1,
        };
        Assert.That(Math.Abs(LearnedSlip.Change(g, new double[D], -1000)), Is.EqualTo(ChainModel.MaxMemorySlip).Within(1e-12));
    }

    [Test]
    public void The_inverse_of_a_symmetric_matrix_is_its_inverse()
    {
        double[] a = [4, 1, 0.5, 1, 3, 0.2, 0.5, 0.2, 2];
        var inv = SparseGp.SpdInverse(a, 3)!;
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
            {
                double s = 0;
                for (int k = 0; k < 3; k++) s += a[i * 3 + k] * inv[k * 3 + j];
                Assert.That(s, Is.EqualTo(i == j ? 1 : 0).Within(1e-9));
            }
    }

    // ---- LearnedSlip: adopted only when better ----

    /// <summary>A learned slip with a model trained on the bend pattern, fed until it is in use.</summary>
    private static LearnedSlip WithModel(ISlipModelTrainer? trainer = null)
    {
        var slip = new LearnedSlip { Trainer = trainer };
        var (miss, sens, x) = Replays(LearnedSlip.MinReplays, Bend, 0.002, 6);
        for (int i = 0; i < LearnedSlip.MinReplays; i++) slip.AddWindow(miss[i], sens.AsSpan(i * B, B), x.AsSpan(i * Row, Row));
        return slip;
    }

    private const int Curve = 2; // SlipFeatures.Region: curved, level

    private static void Beat(LearnedSlip slip, double share, double seconds)
    {
        for (double t = 0; t <= seconds; t += MemoryGainLearner.Every) slip.Replayed(Curve, 1e-4, share * 1e-4, double.NaN);
    }

    /// <summary>Driving on the trial's clock: the implement <paramref name="on"/> metres from its line in the model's
    /// turns and <paramref name="off"/> in the others, in the curve.</summary>
    private static double Drive(LearnedSlip slip, double from, double seconds, double on, double off)
    {
        double t = from;
        for (; t < from + seconds; t += 0.1) slip.Steered(t, Curve, slip.TrialTurn ? on : off);
        return t;
    }

    [Test]
    public void A_first_model_is_held_but_steers_nowhere_until_it_wins_a_trial()
    {
        var slip = WithModel();
        Assert.That(slip.InUse, Is.Not.Null);
        Assert.That(slip.SteersAnywhere, Is.False);
        Assert.That(slip.UsedChange([0, 0, 0, 1, 0, 0], 0), Is.EqualTo(0));

        Beat(slip, 0.5, LearnedSlip.AdoptSeconds - 1);
        Assert.That(slip.OnTrialIn(Curve), Is.False, "not on trial before it has beaten the linear model long enough");
        Beat(slip, 0.5, 2);
        Assert.That(slip.OnTrialIn(Curve), Is.True);
        Assert.That(slip.UsedIn(Curve), Is.False, "a better forecast is a trial, never its use at once");
    }

    [Test]
    public void A_model_that_steers_better_in_its_trial_is_used_there()
    {
        var slip = WithModel();
        Beat(slip, 0.5, LearnedSlip.AdoptSeconds + 1);
        Drive(slip, 0, 4 * (LearnedSlip.TrialSeconds + LearnedSlip.TrialPeriod), on: 0.03, off: 0.05);
        Assert.That(slip.UsedIn(Curve), Is.True);
        Assert.That(slip.TrialsWon, Is.EqualTo(1));
        Assert.That(slip.UsedChange([0, 0, 0, 1, 0, 0], slip.InUse!.Predict(new double[D], out _)), Is.Not.EqualTo(0));
    }

    [Test]
    public void A_model_that_steers_no_better_is_refused_and_another_is_tried_only_if_it_forecasts_far_better()
    {
        var slip = WithModel();
        Beat(slip, 0.5, LearnedSlip.AdoptSeconds + 1);
        Drive(slip, 0, 4 * (LearnedSlip.TrialSeconds + LearnedSlip.TrialPeriod), on: 0.05, off: 0.05);
        Assert.That(slip.RefusedIn(Curve), Is.True);
        Assert.That(slip.UsedIn(Curve), Is.False);
        Assert.That(slip.SteersAnywhere, Is.False);
        // the same record again earns no new trial
        Beat(slip, 0.5, LearnedSlip.AdoptSeconds + 1);
        Assert.That(slip.OnTrialIn(Curve), Is.False);
    }

    [Test]
    public void A_trial_that_takes_the_implement_far_off_its_line_ends_at_once()
    {
        var slip = WithModel();
        Beat(slip, 0.5, LearnedSlip.AdoptSeconds + 1);
        double t = Drive(slip, 0, 2 * LearnedSlip.TrialSeconds, on: 0.03, off: 0.03);
        Assert.That(slip.OnTrialIn(Curve), Is.True, "no decision yet");
        // the next turn with the model: the implement 4 times as far off
        while (!slip.TrialTurn) t = Drive(slip, t, 0.1, 0.03, 0.03);
        t = Drive(slip, t, LearnedSlip.TrialSettle + 1, on: 0.12, off: 0.03);
        Assert.That(slip.RefusedIn(Curve), Is.True);
        Assert.That(slip.TrialsLost, Is.EqualTo(1));
    }

    [Test]
    public void A_trial_comes_in_and_goes_out_gradually()
    {
        var slip = WithModel();
        Beat(slip, 0.5, LearnedSlip.AdoptSeconds + 1);
        double[] x = [0, 0, 0, 1, 0, 0];
        double f0 = slip.InUse!.Predict(new double[D], out _), full = LearnedSlip.Change(slip.InUse, x, f0);
        slip.Steered(0, Curve, 0.03);
        slip.Steered(0.5, Curve, 0.03);
        double part = slip.UsedChange(x, f0);
        Assert.That(Math.Abs(part), Is.GreaterThan(0).And.LessThan(Math.Abs(full)));
    }

    [Test]
    public void The_saved_state_keeps_the_model_where_it_is_used_and_the_trials_lost()
    {
        var slip = WithModel();
        Beat(slip, 0.5, LearnedSlip.AdoptSeconds + 1);
        Drive(slip, 0, 4 * (LearnedSlip.TrialSeconds + LearnedSlip.TrialPeriod), on: 0.05, off: 0.05);
        var state = slip.Save();
        var back = new LearnedSlip();
        back.Restore(state);
        Assert.That(back.InUse, Is.EqualTo(slip.InUse));
        Assert.That(back.Save().Lost, Is.EqualTo(state.Lost));
        Assert.That(back.Save().Lost![Curve], Is.EqualTo(1));
    }

    [Test]
    public void A_broken_model_read_back_is_not_used()
    {
        var slip = WithModel();
        var state = slip.Save() with { InUse = slip.InUse! with { Alpha = [double.NaN] } };
        var back = new LearnedSlip();
        back.Restore(state);
        Assert.That(back.InUse, Is.Null);
    }

    private sealed class Held : ISlipModelTrainer
    {
        public (double[] Miss, double[] Sens, double[] X, int N, Action<SparseGp?> Done)? Job;
        public void Train(double[] miss, double[] sens, double[] x, int n, Action<SparseGp?> done) => Job = (miss, sens, x, n, done);
    }

    [Test]
    public void A_model_trained_away_from_the_cycle_is_taken_at_the_next_replay()
    {
        var trainer = new Held();
        var slip = WithModel(trainer);
        Assert.That(slip.InUse, Is.Null, "nothing until the trainer answers");
        var j = trainer.Job!.Value;
        j.Done(SparseGp.Train(j.Miss, j.Sens, j.X, j.N, B));
        Assert.That(slip.InUse, Is.Null, "taken by the cycle, not by the trainer's thread");
        slip.AddWindow(0, new double[B], new double[Row]);
        Assert.That(slip.InUse, Is.Not.Null);
    }

    [Test]
    public void An_answer_for_another_pair_is_not_taken()
    {
        var trainer = new Held();
        var slip = WithModel(trainer);
        var j = trainer.Job!.Value;
        slip.Clear();
        j.Done(SparseGp.Train(j.Miss, j.Sens, j.X, j.N, B));
        slip.AddWindow(0, new double[B], new double[Row]);
        Assert.That(slip.InUse, Is.Null);
    }
}
