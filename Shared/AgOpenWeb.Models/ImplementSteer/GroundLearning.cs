// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;

namespace AgOpenWeb.Models.ImplementSteer;

/// <summary>
/// Learning the ground on the job (phase 7): the tractor's rear slip read a moment after it drove somewhere
/// (<see cref="TractorSlipReader"/>), less what physics says, kept where it was (<see cref="SlipMemory"/>), and given back to the estimator and the planner where each body is and comes to. It learns
/// from what the tractor itself felt, never from the line or a map: a tractor steering badly still drove where it drove
/// and slid as it slid, so its misses never land in the soil.
///
/// <para>A reading counts only with the fix good enough
/// (<see cref="AddTractor"/>'s <c>fixGood</c>: RTK), the wheels off their lock, forward above 1 m/s, and not in the
/// first second of a turn (the rate term is a guess then). The slow part of the tractor's slip that is not physics (a
/// side pull, a bias of the model) is taken out first (<see cref="Baseline"/>): looseness is what comes and goes with
/// the soil.</para>
///
/// <para>Nothing allocated per fix (a tile of the soil map the first time new ground is driven). One thread: its
/// owner's.</para>
/// </summary>
public sealed class GroundLearning
{
    /// <summary>How long the baseline takes to follow the tractor's slip beyond physics (seconds): longer than a sandy
    /// spot is crossed in, so the spot is memory and not baseline.</summary>
    public const double BaselineSeconds = 30;

    /// <summary>Ground ahead of the tractor is read from cells first read at least this long ago (seconds): another
    /// pass, never the ground it has just left.</summary>
    public const double EarlierPassSeconds = 15;

    private readonly TractorSlipReader _reader = new();
    private double _lastTurnT = double.NegativeInfinity, _lastT = double.NaN;

    public SlipMemory Memory { get; } = new();

    /// <summary>The path's curvature changing faster than this (1/m per second) starts a turn, whose first second is not
    /// read (a 40 m curve come onto within 2.5 s; a line's own wander is a tenth of it).</summary>
    public double TurnStartCurvatureRate { get; set; } = 0.05;
    /// <summary>Take the slow part out (<see cref="Baseline"/>).</summary>
    public bool UsesBaseline { get; set; } = true;

    /// <summary>The slow part of the tractor's slip beyond physics, radians.</summary>
    public double Baseline { get; private set; }

    /// <summary>The readings refused by a gate, and taken.</summary>
    public int Refused { get; private set; }
    public int Taken { get; private set; }

    /// <summary>For looks only: the extra slip written from this (east, north, heading) instead of the reading (the
    /// simulator's own: what a perfect reading would give).</summary>
    public Func<double, double, double, double>? TrueExtra { get; set; }

    /// <summary>The gain on the implement's memory, learned (<see cref="MemoryGainLearner"/>); null until
    /// <see cref="Update"/> first sees the estimator started.</summary>
    public MemoryGainLearner? Learner { get; private set; }

    /// <summary>Learn the gain on the implement's memory (off: the gain stays <see cref="FixedGain"/>).</summary>
    public bool LearnsGain { get; set; } = true;
    /// <summary>What was learned for this tractor and implement before (saved with the pair): the learner starts from it.</summary>
    public MemoryGainState? StartFrom { get; set; }

    /// <summary>The gain on the tractor's own memory of earlier passes. 0: not used. It is the tractor's own reading,
    /// but nothing scores it yet (the replays score the implement), and on the slide simulator's slope that changes
    /// sides it moved the 3-point cultivator 0.5 cm further off (p95) than phase 6: untested, it stays off.</summary>
    public double TractorGain { get; set; }

    /// <summary>The stronger learning (phase 11, <see cref="LearnedSlip"/>): a model of how the implement's slip goes with
    /// the conditions beyond what phase 7 holds, learned from its replays, trained in the background and used only where
    /// it out-scores the linear model. Off: phase 7 exactly.</summary>
    public bool LearnsSlip { get; set; } = true;
    public LearnedSlip Slip { get; init; } = new();


    /// <summary>For looks only: off, the memory is written by its owner (the simulator's truth), not read.</summary>
    public bool ReadsTractor { get; set; } = true;
    /// <summary>The gain used when it is not learned.</summary>
    public double FixedGain { get; set; } = 1;

    /// <summary>Everything for one tractor fix: the soil read (<see cref="AddTractor"/>), the gain scored and the memory
    /// under each body and the gains given to the estimator and the planner.</summary>
    public void Update(ChainEstimator estimator, ImplementLinePlanner? planner, double t, double e, double n,
        double headingRad, double rollDeg, double pitchDeg, double speed, double wheelDeg, bool fixGood, bool wheelsFree,
        double offPlanM)
    {
        if (!estimator.Started) return;
        if (ReadsTractor) AddTractor(t, e, n, headingRad, rollDeg, pitchDeg, speed, wheelDeg, fixGood, wheelsFree, estimator.Slips.Tractor);
        var g = estimator.Geometry;
        double gain = FixedGain;
        if (LearnsGain && g.Bodies > 0)
        {
            if (Learner is null)
            {
                Learner = new MemoryGainLearner(g, estimator.Slips) { Slip = LearnsSlip ? Slip : null };
                if (StartFrom is not null) Learner.Restore(StartFrom);
            }
            double pt = double.NaN, pi = double.NaN;
            if (planner is not null && planner.HasPlannedFrom) { var pf = planner.PlannedFrom; pt = pf.TankBias; pi = pf.ImplementBias; }
            Learner.Add(estimator.State, t, fixGood && wheelsFree && t - _lastTurnT > 1.5, offPlanM, Memory, pt, pi);
            gain = Learner.Gain;
        }
        var k = estimator.Slips;
        if (k.Tractor.Memory != TractorGain || k.Tank.Memory != gain || k.Implement.Memory != gain)
            estimator.SetMemoryGains(TractorGain, gain, gain);
        planner?.SetMemoryGains(TractorGain, gain, gain);
        var (lt, lk, li) = Under(estimator.State, g, t);
        estimator.SetGroundMemory(lt, lk, li);
    }

    public void Clear()
    {
        Memory.Clear();
        _reader.Reset();
        Baseline = 0; Refused = 0; Taken = 0; Learner = null;
        Slip.Clear();
        _lastTurnT = double.NegativeInfinity; _lastT = double.NaN; _lastK = double.NaN;
    }

    /// <summary>A tractor fix: its rear axle's place and heading (radians), the roll and pitch read, the speed, the wheel
    /// angle (degrees, NaN not known), whether the fix is good enough (RTK) and the wheels off their lock.</summary>
    public void AddTractor(double t, double e, double n, double headingRad, double rollDeg, double pitchDeg, double speed,
        double wheelDeg, bool fixGood, bool wheelsFree, SlipCoefficients tractor)
    {
        double dt = double.IsFinite(_lastT) && t > _lastT ? t - _lastT : 0;
        _lastT = t;
        if (!_reader.Add(t, e, n, headingRad, rollDeg, pitchDeg, speed, out var rd)) return;
        // the first second of a turn: the path's curvature changing faster than a turn coming on over a few seconds
        if (double.IsFinite(_lastK) && rd.T > _lastKT && Math.Abs(rd.Curvature - _lastK) / (rd.T - _lastKT) > TurnStartCurvatureRate)
            _lastTurnT = rd.T;
        _lastK = rd.Curvature; _lastKT = rd.T;
        if (!fixGood || !wheelsFree || rd.T - _lastTurnT < 1.0 || speed < TractorSlipReader.MinSpeed)
        {
            Refused++;
            return;
        }
        double phys = tractor.Slip(rd.RollDeg, rd.PitchDeg, rd.Speed, rd.Curvature);
        double beyond = rd.SlipRad - tractor.Rate * rd.Curvature - phys;
        if (dt > 0) Baseline += (beyond - Baseline) * Math.Min(1, dt / BaselineSeconds);
        double extra = TrueExtra is not null ? TrueExtra(rd.E, rd.N, rd.HeadingRad) : beyond - (UsesBaseline ? Baseline : 0);
        Memory.Add(rd.E, rd.N, rd.HeadingRad, extra, rd.T);
        Taken++;
    }

    private double _lastK = double.NaN, _lastKT;

    /// <summary>The ground's memory under each body of <paramref name="s"/> at <paramref name="t"/>: the tractor's from
    /// earlier passes only, the tank's and the implement's from everything read (NaN: not known).</summary>
    public (double Tractor, double Tank, double Implement) Under(in ChainState s, ChainGeometry g, double t)
    {
        double tr = Memory.TryRead(s.E, s.N, s.Heading, t, out double l0, SlipMemory.ReachM, t - EarlierPassSeconds) ? l0 : double.NaN;
        double im = double.NaN, tk = double.NaN;
        if (g.Bodies > 0)
        {
            var wp = ChainModel.WorkingPoint(s, g);
            if (Memory.TryRead(wp.E, wp.N, wp.Heading, t, out double l1)) im = l1;
        }
        if (g.Bodies == 2)
        {
            var (pe, pn) = ChainModel.Pin(s, g);
            if (Memory.TryRead(pe - Math.Sin(s.Psi1) * g.TankToAxle, pn - Math.Cos(s.Psi1) * g.TankToAxle, s.Psi1, t, out double l2)) tk = l2;
        }
        return (tr, tk, im);
    }

    /// <summary>The ground's memory along <paramref name="line"/> (<see cref="LinePreview.TakeMemoryFrom"/>).</summary>
    public void Fill(LinePreview line, double tractorStation, double t) =>
        line.TakeMemoryFrom(Memory, tractorStation, t, t - EarlierPassSeconds);

    /// <summary>The stronger learning's change of the implement's live bias along <paramref name="line"/>
    /// (<see cref="LinePreview.TakeLearnedFrom"/>), where it is used; nothing where it is not.</summary>
    public void FillLearned(LinePreview line, ChainEstimator estimator, double tractorStation, double t)
    {
        if (!LearnsSlip || Slip.InUse is null || !estimator.Started || estimator.Geometry.Bodies == 0) { line.ClearLearned(); return; }
        var s = estimator.State;
        var wp = ChainModel.WorkingPoint(s, estimator.Geometry);
        int hint = line.HintAt(line.Start);
        double implStation = line.Project(wp.E, wp.N, ref hint, out double lateral);
        int region = line.LearnedRegion(implStation, tractorStation, s.ImplementRoll, s.TractorRoll, s.Pitch, s.Speed, s.Eta);
        Slip.Steered(t, region, lateral - line.TargetAt(implStation));
        if (!Slip.SteersAnywhere) { line.ClearLearned(); return; }
        line.TakeLearnedFrom(Slip, implStation, tractorStation, s.ImplementRoll, s.TractorRoll, s.Pitch, s.Speed, s.Eta);
    }
}
