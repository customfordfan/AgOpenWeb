// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using System.Threading;
using AgOpenWeb.Models.ImplementSteer;
using AgOpenWeb.Services.Implement;
using NUnit.Framework;

namespace AgOpenWeb.Services.Tests.Implement;

/// <summary>The stronger learning's training away from the GPS cycle (phase 11): answered on the trainer's own thread,
/// and never left without an answer, so the learning never waits for one that will not come.</summary>
[TestFixture]
public class ImplementModelTrainerTests
{
    private static (double[] Miss, double[] Sens, double[] X) Noise(int n)
    {
        const int b = LearnedSlip.Blocks, row = (b + 1) * SlipFeatures.Count;
        var rng = new Random(1);
        var miss = new double[n]; var sens = new double[n * b]; var x = new double[n * row];
        for (int i = 0; i < n; i++) miss[i] = rng.NextDouble() - 0.5;
        for (int i = 0; i < sens.Length; i++) sens[i] = 1;
        for (int i = 0; i < x.Length; i++) x[i] = rng.NextDouble();
        return (miss, sens, x);
    }

    [Test]
    public void A_training_is_answered_on_the_trainers_own_thread()
    {
        using var trainer = new ImplementModelTrainer();
        trainer.Start();
        var (m, s, x) = Noise(200);
        using var answered = new ManualResetEventSlim();
        int thread = -1;
        trainer.Train(m, s, x, 200, _ => { thread = Environment.CurrentManagedThreadId; answered.Set(); });
        Assert.That(answered.Wait(TimeSpan.FromSeconds(30)), Is.True);
        Assert.That(thread, Is.Not.EqualTo(Environment.CurrentManagedThreadId));
        Assert.That(trainer.Finished, Is.EqualTo(1));
    }

    [Test]
    public void Not_started_or_stopped_it_answers_with_no_model_at_once()
    {
        var trainer = new ImplementModelTrainer();
        var (m, s, x) = Noise(200);
        bool answered = false; SparseGp? model = new();
        trainer.Train(m, s, x, 200, g => { answered = true; model = g; });
        Assert.That(answered, Is.True);
        Assert.That(model, Is.Null);
        trainer.Start(); trainer.Stop();
        answered = false;
        trainer.Train(m, s, x, 200, _ => answered = true);
        Assert.That(answered, Is.True);
    }

    [Test]
    public void A_newer_job_answers_the_one_waiting_with_no_model()
    {
        using var trainer = new ImplementModelTrainer();
        trainer.Start();
        var (m, s, x) = Noise(3000);
        int answers = 0;
        using var all = new CountdownEvent(3);
        for (int i = 0; i < 3; i++) trainer.Train(m, s, x, 3000, _ => { Interlocked.Increment(ref answers); all.Signal(); });
        Assert.That(all.Wait(TimeSpan.FromSeconds(60)), Is.True, "every job answered");
        Assert.That(answers, Is.EqualTo(3));
    }
}
