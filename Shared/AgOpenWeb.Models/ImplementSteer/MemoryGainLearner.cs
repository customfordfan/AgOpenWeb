// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;

namespace AgOpenWeb.Models.ImplementSteer;

/// <summary>What a <see cref="MemoryGainLearner"/> has learned for one tractor and implement: the gain in use and each
/// candidate's score. Saved with the pair (phase 8) and given back to <see cref="MemoryGainLearner.Restore"/>.</summary>
public sealed record MemoryGainState(double Gain, double[] Scores, int Replays)
{
    /// <summary>The stronger learning's model and record (phase 11, <see cref="LearnedSlip"/>); null: none yet.</summary>
    public LearnedSlipState? Slip { get; init; }
}

/// <summary>
/// How much of the ground's memory the implement slides (phase 7, learning on the job): the gain on
/// <see cref="ChainState.ImplementMemory"/> and <see cref="ChainState.TankMemory"/>. The tractor's own memory gain is 1
/// (it is the tractor's own reading of the ground); an implement's openers and tyres hold the ground otherwise, so how
/// much more it slides where the tractor slid more is learned, per tractor and implement.
///
/// <para>Scoring, as the plan has it: every half second the estimator's state is kept, and two seconds later each
/// candidate gain is replayed from it along the tractor's actual path (its rear axle's fixes, never its plan: a tractor
/// steering badly still pulled the implement where it went, so its misses never land in the gain) and its implement's
/// working point is set against where the estimator, with the implement's own GPS, says it is. The replay starts with
/// the trailed bodies' live biases as the planner plans with them (smoothed, <see cref="PlannedSlipBiases"/>): the gain
/// is scored on what it does to the plans, which see a slip coming only from the memory. Gain 0 is physics with
/// the live bias alone. The gain in use is replaced only by a candidate that has beaten it by
/// <see cref="BeatShare"/> for <see cref="BeatSeconds"/> of replays in a row: its weight grows only while it beats
/// physics, and comes back to 0 when physics does better. Outside its experience (no memory near, the data gates shut)
/// nothing is learned and the gain in use stays.</para>
///
/// <para>Data gates: a good fix (RTK), the wheels off their lock, forward above 1 m/s, the tractor within
/// <see cref="MaxOffPlanM"/> of its plan, and not the first second of a turn, over the whole replay. A replay where the
/// memory under the implement is too small to tell the candidates apart is not counted.</para>
///
/// <para>Fixed buffers; nothing allocated per fix. One thread: its owner's.</para>
/// </summary>
public sealed class MemoryGainLearner
{
    /// <summary>The gains tried.</summary>
    public static readonly double[] Candidates = [0, 0.5, 1, 1.5, 2, 2.5, 3];
    /// <summary>The gain in use before anything is learned: physics with the live bias.</summary>
    public const double PriorGain = 0;
    /// <summary>Seconds ahead each replay is scored at.</summary>
    public const double Horizon = 2.0;
    /// <summary>A replay is started every this many seconds.</summary>
    public const double Every = 0.5;
    /// <summary>The tractor further than this off its plan shuts the gate (metres).</summary>
    public const double MaxOffPlanM = 0.3;
    /// <summary>A candidate replaces the gain in use when its score is under this share of the gain in use's ...</summary>
    public const double BeatShare = 0.9;
    /// <summary>... for this many seconds of counted replays in a row (Simulator-only value).</summary>
    public const double BeatSeconds = 30;
    /// <summary>The scores weigh the last this many counted replays most.</summary>
    public const int ScoreMemory = 200;
    /// <summary>A replay counts only where the memory under the implement reaches this (radians, 0.1°).</summary>
    public const double MinMemory = 0.0017;

    private const int Ring = 64;
    private readonly double[] _t = new double[Ring], _e = new double[Ring], _n = new double[Ring], _h = new double[Ring],
        _v = new double[Ring], _tr = new double[Ring], _pi = new double[Ring], _ir = new double[Ring],
        _eta = new double[Ring];
    private readonly bool[] _ok = new bool[Ring];
    private int _head = -1, _count;

    private const int Pending = 8;
    private readonly ChainState[] _start = new ChainState[Pending];
    private readonly double[] _startT = new double[Pending];
    private int _pending;
    private double _nextStart = double.NegativeInfinity;

    private readonly double[] _scores = new double[Candidates.Length];
    private readonly double[] _err = new double[Candidates.Length], _miss = new double[Candidates.Length];
    private int _replays;
    private double _beating;
    private int _beatingIndex = -1;

    private readonly ChainGeometry _g;
    private ChainSlips _k;

    public MemoryGainLearner(ChainGeometry geometry, ChainSlips slips)
    {
        _g = geometry;
        _k = slips;
    }

    /// <summary>The gain in use on the implement's and a tank's memory.</summary>
    public double Gain { get; private set; } = PriorGain;
    /// <summary>The replays counted.</summary>
    public int Replays => _replays;
    /// <summary>A candidate's score: the mean square of its working point's miss two seconds on (m²).</summary>
    public double Score(int i) => _scores[i];
    /// <summary>Times the gain in use changed.</summary>
    public int Changes { get; private set; }

    /// <summary>The stronger learning (phase 11), scored on the same replays; null: none.</summary>
    public LearnedSlip? Slip { get; set; }

    public MemoryGainState Save() => new(Gain, (double[])_scores.Clone(), _replays) { Slip = Slip?.Save() };

    public void Restore(MemoryGainState state)
    {
        if (state.Scores.Length != _scores.Length) return;
        Gain = double.IsFinite(state.Gain) ? Math.Clamp(state.Gain, Candidates[0], Candidates[^1]) : PriorGain;
        Array.Copy(state.Scores, _scores, _scores.Length);
        _replays = Math.Max(0, state.Replays);
        Slip?.Restore(state.Slip);
    }

    /// <summary>A fix: the estimator's state after it (its rear axle where the receiver put it), the time, whether the
    /// data gates are open for it (a good fix, the wheels off their lock, not the start of a turn), and how far the
    /// tractor is off its plan. The memory is read from <paramref name="memory"/> along the replays.</summary>
    public void Add(in ChainState s, double t, bool gatesOpen, double offPlanM, SlipMemory memory,
        double plannedTankBias = double.NaN, double plannedImplementBias = double.NaN)
    {
        if (_g.Bodies == 0 || !double.IsFinite(t)) return;
        if (_count > 0 && !(t > _t[_head])) { _count = 0; _pending = 0; }
        _head = (_head + 1) % Ring;
        if (_count < Ring) _count++;
        _t[_head] = t; _e[_head] = s.E; _n[_head] = s.N; _h[_head] = s.Heading; _v[_head] = s.Speed;
        _tr[_head] = s.TractorRoll; _pi[_head] = s.Pitch; _ir[_head] = s.ImplementRoll;
        _eta[_head] = s.Eta;
        _ok[_head] = gatesOpen && s.Speed > TractorSlipReader.MinSpeed && !(Math.Abs(offPlanM) > MaxOffPlanM);

        // the replays due
        int kept = 0;
        for (int p = 0; p < _pending; p++)
        {
            if (t - _startT[p] >= Horizon) Score(_start[p], _startT[p], s, t, memory);
            else { _start[kept] = _start[p]; _startT[kept] = _startT[p]; kept++; }
        }
        _pending = kept;
        if (t >= _nextStart && _pending < Pending && _ok[_head])
        {
            _start[_pending] = s;
            // the replay is made as the plan is: with the trailed bodies' biases as planned with (smoothed), so the
            // gain is scored by what it does to the plans
            if (double.IsFinite(plannedImplementBias)) _start[_pending].ImplementBias = plannedImplementBias;
            if (double.IsFinite(plannedTankBias)) _start[_pending].TankBias = plannedTankBias;
            _startT[_pending] = t; _pending++;
            _nextStart = t + Every;
        }
    }

    private void Score(in ChainState s0, double t0, in ChainState now, double t, SlipMemory memory)
    {
        // the fixes from the start on, all with the gates open
        int first = -1;
        for (int i = 0; i < _count; i++)
        {
            int k = (_head - i + Ring) % Ring;
            if (!_ok[k]) return;
            if (_t[k] <= t0 + 1e-9) { first = i; break; }
        }
        if (first < 2) return;
        var target = ChainModel.WorkingPoint(now, _g);
        double re = Math.Cos(target.Heading), rn = -Math.Sin(target.Heading);
        double reach = 0;
        for (int c = 0; c < Candidates.Length; c++)
        {
            var s = s0;
            double gain = Candidates[c];
            for (int i = first - 1; i >= 0; i--)
            {
                int k = (_head - i + Ring) % Ring, kp = (k - 1 + Ring) % Ring;
                double dt = _t[k] - _t[kp];
                if (!(dt > 0)) continue;
                double reachHere = Step(ref s, _e[kp], _n[kp], _h[kp], _e[k], _n[k], _h[k], dt, _v[k], _tr[k], _pi[k], _ir[k], gain, memory, t);
                if (c == 0) reach = Math.Max(reach, reachHere);
            }
            var wp = ChainModel.WorkingPoint(s, _g);
            double miss = (wp.E - target.E) * re + (wp.N - target.N) * rn;
            _err[c] = miss * miss;
            _miss[c] = miss;
        }
        // the stronger learning (phase 11): what this replay teaches it (the miss with the gain in use, and how much a
        // little more slip in each part of the replay moves it), then each model in hand scored on it
        if (Slip is { } slip)
        {
            int inUseIndex = Array.IndexOf(Candidates, Gain);
            double miss0 = _miss[inUseIndex];
            int n0 = (_head - (first - 1) + Ring) % Ring;
            Features((n0 - 1 + Ring) % Ring, n0, _fx);
            int region = SlipFeatures.Region(_fx);
            _fx.CopyTo(_window, 0);
            for (int b = 0; b < LearnedSlip.Blocks; b++)
            {
                int mid = first - 1 - (2 * b + 1) * first / (2 * LearnedSlip.Blocks);
                int km = (_head - Math.Max(0, mid) + Ring) % Ring;
                Features((km - 1 + Ring) % Ring, km, _window.AsSpan((b + 1) * SlipFeatures.Count, SlipFeatures.Count));
                _sens[b] = (ReplayMiss(s0, first, target, null, b, LearnedSlip.Probe, memory, t) - miss0) / LearnedSlip.Probe;
            }
            slip.AddWindow(miss0, _sens, _window);
            if (slip.InUse is not null || slip.Candidate is not null)
            {
                double inUseErr = slip.InUse is { } ga ? Sq(ReplayMiss(s0, first, target, ga, -1, 0, memory, t)) : double.NaN;
                double cand = slip.Candidate is { } gb ? Sq(ReplayMiss(s0, first, target, gb, -1, 0, memory, t)) : double.NaN;
                slip.Replayed(region, _err[inUseIndex], inUseErr, cand);
            }
        }
        if (reach < MinMemory) return;
        _replays++;
        double w = 1.0 / Math.Min(_replays, ScoreMemory);
        int best = 0;
        for (int c = 0; c < Candidates.Length; c++)
        {
            _scores[c] += (_err[c] - _scores[c]) * w;
            if (_scores[c] < _scores[best]) best = c;
        }
        int inUse = Array.IndexOf(Candidates, Gain);
        if (best != inUse && _scores[best] < BeatShare * _scores[inUse])
        {
            if (best != _beatingIndex) { _beatingIndex = best; _beating = 0; }
            _beating += Every;
            if (_beating >= BeatSeconds)
            {
                Gain = Candidates[best];
                Changes++;
                _beatingIndex = -1; _beating = 0;
            }
        }
        else { _beatingIndex = -1; _beating = 0; }
    }

    private readonly double[] _fx = new double[SlipFeatures.Count];
    private readonly double[] _window = new double[(LearnedSlip.Blocks + 1) * SlipFeatures.Count];
    private readonly double[] _sens = new double[LearnedSlip.Blocks];

    private static double Sq(double v) => v * v;

    // the features at fix k (the curve from the heading's change since fix kp)
    private void Features(int kp, int k, Span<double> x)
    {
        // the curve over the last half second (a fix's own heading change is mostly the receiver's noise)
        int back = Math.Min(_count - 1, 5), kb = (k - back + Ring) % Ring;
        double ds = 0;
        for (int j = 0; j < back; j++)
        {
            int a = (kb + j) % Ring, b = (a + 1) % Ring;
            ds += Math.Max(0, _v[b]) * (_t[b] - _t[a]);
        }
        double kappa = ds > 0.5 ? ChainModel.Wrap(_h[k] - _h[kb]) / ds : 0;
        SlipFeatures.Fill(x, _ir[k], _pi[k], kappa, _v[k], _eta[k]);
    }

    // a replay with the gain in use: the live bias moved by model g along it (null: not), or by probe in one block of
    // it (-1: none); the working point's signed miss
    private double ReplayMiss(in ChainState s0, int first, (double E, double N, double Heading) target, SparseGp? g,
        int block, double probe, SlipMemory memory, double t)
    {
        var s = s0;
        double startBias = s0.ImplementBias, refMean = double.NaN;
        for (int i = first - 1; i >= 0; i--)
        {
            int k = (_head - i + Ring) % Ring, kp = (k - 1 + Ring) % Ring;
            double dt = _t[k] - _t[kp];
            if (!(dt > 0)) continue;
            double bias = startBias;
            if (g is not null)
            {
                Features(kp, k, _fx);
                if (double.IsNaN(refMean)) refMean = g.Predict(_fx, out _);
                bias += LearnedSlip.Change(g, _fx, refMean);
            }
            if (block >= 0 && (first - 1 - i) * LearnedSlip.Blocks / first == block) bias += probe;
            s.ImplementBias = bias;
            Step(ref s, _e[kp], _n[kp], _h[kp], _e[k], _n[k], _h[k], dt, _v[k], _tr[k], _pi[k], _ir[k], Gain, memory, t);
        }
        var wp = ChainModel.WorkingPoint(s, _g);
        double re = Math.Cos(target.Heading), rn = -Math.Sin(target.Heading);
        return (wp.E - target.E) * re + (wp.N - target.N) * rn;
    }

    // the trailed bodies moved on from one fix to the next behind the tractor's actual rear axle; returns the memory's
    // reach under the implement
    private double Step(ref ChainState s, double e0, double n0, double h0, double e1, double n1, double h1, double dt,
        double v, double tractorRoll, double pitch, double implRoll, double gain, SlipMemory memory, double now)
    {
        double dh = ChainModel.Wrap(h1 - h0);
        s.Speed = v; s.WheelDeg = double.NaN; s.YawRateIn = dh / dt;
        s.TractorRoll = tractorRoll; s.Pitch = pitch; s.ImplementRoll = implRoll;
        var k = _k;
        var ki = k.Implement with { Memory = gain };
        var kt = k.Tank with { Memory = gain };
        int nSub = Math.Max(1, (int)Math.Ceiling(dt / ChainModel.MaxStep * 0.5));
        double h = dt / nSub, reach = 0;
        for (int j = 0; j < nSub; j++)
        {
            double a0 = (double)j / nSub, a1 = (double)(j + 1) / nSub;
            double ea = e0 + (e1 - e0) * a0, na = n0 + (n1 - n0) * a0, ha = h0 + dh * a0;
            double eb = e0 + (e1 - e0) * a1, nb = n0 + (n1 - n0) * a1, hb = h0 + dh * a1;
            s.E = ea; s.N = na; s.Heading = ha;
            var (pa, qa) = ChainModel.Pin(s, _g);
            s.E = eb; s.N = nb; s.Heading = hb;
            var (pb, qb) = ChainModel.Pin(s, _g);
            double pve = (pb - pa) / h, pvn = (qb - qa) / h;
            s.E = ea; s.N = na; s.Heading = ha;
            var wp = ChainModel.WorkingPoint(s, _g);
            s.ImplementMemory = memory.TryRead(wp.E, wp.N, wp.Heading, now, out double mi) ? mi : 0;
            reach = Math.Max(reach, Math.Abs(s.ImplementMemory));
            double betaI = ChainModel.ImplementSlip(s, _g, ki);
            if (_g.Bodies == 1)
                s.Psi1 += h * ChainModel.BodyRate(s.Psi1, pve, pvn, _g.ToolToAxle, betaI, ki.Rate);
            else
            {
                s.TankMemory = memory.TryRead(pa - Math.Sin(s.Psi1) * _g.TankToAxle, qa - Math.Cos(s.Psi1) * _g.TankToAxle, s.Psi1, now, out double mt) ? mt : 0;
                double betaT = ChainModel.TankSlip(s, _g, kt);
                double w1 = ChainModel.BodyRate(s.Psi1, pve, pvn, _g.TankToAxle, betaT, kt.Rate);
                double r1e = Math.Cos(s.Psi1), r1n = -Math.Sin(s.Psi1);
                double he = pve - r1e * _g.TankToRearHitch * w1, hn = pvn - r1n * _g.TankToRearHitch * w1;
                double w2 = ChainModel.BodyRate(s.Psi2, he, hn, _g.ToolToAxle, betaI, ki.Rate);
                s.Psi1 += h * w1;
                s.Psi2 += h * w2;
            }
        }
        s.E = e1; s.N = n1; s.Heading = h1;
        return reach;
    }
}
