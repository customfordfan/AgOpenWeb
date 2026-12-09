// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using AgOpenWeb.Models.ImplementSteer;
using NUnit.Framework;

namespace AgOpenWeb.Models.Tests;

/// <summary>Phase 7 of the plan for steering a passive implement (learning on the job): the ground's memory, the reading
/// of the tractor's slip and the learner of the implement's gain, each held to a simple case. The simulator's Iowa field
/// holds the gate (<c>LearningGateTests</c>).</summary>
public class GroundLearningTests
{
    private const double Deg = Math.PI / 180;

    [Test]
    public void A_push_read_going_north_is_read_the_other_way_going_south()
    {
        var m = new SlipMemory { NoiseFloor = 0 };
        // going north the ground pushed the tractor 1° to its right: east
        m.Add(10.5, 20.5, 0, 1 * Deg, 0);
        Assert.That(m.TryRead(10.5, 20.5, 0, 0, out double north), Is.True);
        Assert.That(m.TryRead(10.5, 20.5, Math.PI, 0, out double south), Is.True);
        Assert.That(north, Is.EqualTo(1 * Deg).Within(1e-6));
        Assert.That(south, Is.EqualTo(-1 * Deg).Within(1e-6), "east is the left of a tractor going south");
    }

    [Test]
    public void A_cell_with_no_reading_is_read_from_its_neighbours_within_reach_and_not_further()
    {
        var m = new SlipMemory { NoiseFloor = 0 };
        m.Add(0.5, 0.5, 0, 1 * Deg, 0);
        Assert.That(m.TryRead(3.5, 0.5, 0, 0, out double near), Is.True);
        Assert.That(near, Is.EqualTo(1 * Deg).Within(1e-6));
        Assert.That(m.TryRead(12.5, 0.5, 0, 0, out _), Is.False);
    }

    [Test]
    public void Ground_ahead_is_read_from_earlier_passes_only()
    {
        var m = new SlipMemory { NoiseFloor = 0 };
        m.Add(0.5, 0.5, 0, 1 * Deg, t: 100);
        Assert.That(m.TryRead(0.5, 0.5, 0, 101, out _, firstReadBefore: 90), Is.False, "read 1 s ago: this pass");
        Assert.That(m.TryRead(0.5, 0.5, 0, 200, out _, firstReadBefore: 185), Is.True, "read 100 s ago: an earlier pass");
    }

    [Test]
    public void A_reading_fades_within_hours_and_is_gone_the_next_day()
    {
        var m = new SlipMemory { NoiseFloor = 0 };
        m.Add(0.5, 0.5, 0, 1 * Deg, 0);
        Assert.That(m.TryRead(0.5, 0.5, 0, 6 * 3600, out double later), Is.True);
        Assert.That(later, Is.EqualTo(0.5 * Deg).Within(1e-6), "half after six hours");
        Assert.That(m.TryRead(0.5, 0.5, 0, 21 * 3600, out _), Is.False, "nothing the next day: rain may have changed it");
    }

    [Test]
    public void The_noise_floor_reads_a_small_push_as_none()
    {
        var m = new SlipMemory();
        m.Add(0.5, 0.5, 0, 0.1 * Deg, 0);
        m.TryRead(0.5, 0.5, 0, 0, out double small);
        Assert.That(small, Is.EqualTo(0));
        m.Clear();
        m.Add(0.5, 0.5, 0, 1 * Deg, 0);
        m.TryRead(0.5, 0.5, 0, 0, out double big);
        Assert.That(big, Is.EqualTo(1 * Deg - m.NoiseFloor).Within(1e-6));
    }

    [Test]
    public void The_reader_finds_a_crab_a_moment_later()
    {
        // the rear axle travels 1.5° right of its heading, north at 4 m/s
        var r = new TractorSlipReader();
        double crab = 1.5 * Deg, found = double.NaN, back = double.NaN;
        for (int i = 0; i < 40; i++)
        {
            double t = i * 0.1, along = 4 * t;
            if (r.Add(t, Math.Sin(crab) * along, Math.Cos(crab) * along, 0, 0, 0, 4, out var rd)) { found = rd.SlipRad; back = rd.BackM; }
        }
        Assert.That(found, Is.EqualTo(crab).Within(1e-6));
        Assert.That(back, Is.EqualTo(2).Within(0.25), "read half a second, 2 m, back");
    }

    [Test]
    public void The_reader_reads_nothing_at_walking_pace()
    {
        var r = new TractorSlipReader();
        bool any = false;
        for (int i = 0; i < 40; i++) any |= r.Add(i * 0.1, 0, 0.05 * i, 0, 0, 0, 0.5, out _);
        Assert.That(any, Is.False);
    }

    [Test]
    public void The_learner_keeps_physics_where_there_is_no_memory()
    {
        var g = new ChainGeometry { Kind = ChainKind.Trailed, PinBehind = 1.3, ToolToAxle = 5, ToolToWork = 4 };
        var learner = new MemoryGainLearner(g, ChainSlips.Default);
        var memory = new SlipMemory();
        var s = new ChainState { Heading = 0, Psi1 = 0, Speed = 4, WheelDeg = 0, Eta = 1 };
        for (int i = 0; i < 600; i++)
        {
            s.N = 0.4 * i;
            learner.Add(s, i * 0.1, gatesOpen: true, offPlanM: 0, memory);
        }
        Assert.That(learner.Gain, Is.EqualTo(MemoryGainLearner.PriorGain));
        Assert.That(learner.Replays, Is.EqualTo(0), "no memory: nothing to tell the gains apart");
    }

    [Test]
    public void Whats_learned_is_kept_and_given_back()
    {
        var g = new ChainGeometry { Kind = ChainKind.Trailed, PinBehind = 1.3, ToolToAxle = 5, ToolToWork = 4 };
        var a = new MemoryGainLearner(g, ChainSlips.Default);
        a.Restore(new MemoryGainState(1.5, new double[MemoryGainLearner.Candidates.Length], 40));
        var b = new MemoryGainLearner(g, ChainSlips.Default);
        b.Restore(a.Save());
        Assert.That(b.Gain, Is.EqualTo(1.5));
        Assert.That(b.Replays, Is.EqualTo(40));
    }

    [Test]
    public void The_memory_moves_a_bodys_slip_no_more_than_the_trust_gates_bound()
    {
        Assert.That(ChainModel.MemorySlip(3, 0.05), Is.EqualTo(ChainModel.MaxMemorySlip));
        Assert.That(ChainModel.MemorySlip(3, -0.05), Is.EqualTo(-ChainModel.MaxMemorySlip));
        Assert.That(ChainModel.MemorySlip(1, 0.01), Is.EqualTo(0.01));
    }
}
