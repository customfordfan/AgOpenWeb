// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using System.Diagnostics;
using AgOpenWeb.Models.GPS;

namespace AgOpenWeb.Models.ImplementSteer;

/// <summary>One tractor fix as the steering takes it: the antenna (not the pivot) on the field's plane, the time on the
/// steering's clock (seconds), speed, heading, the roll correction's roll and pitch (NaN: none), the yaw rate and the
/// wheel angle sensor (NaN: none), and whether the fix is fit to learn from (RTK fixed).</summary>
public readonly record struct SteerTractorFix(
    double T, double AntennaE, double AntennaN, double AntennaUp, double SpeedMs, double HeadingDeg,
    double RollDeg, double PitchDeg, double YawRateDegS, double WheelDeg, bool FixGood = true);

/// <summary>One implement fix: its antenna on the field's plane, its time (the same clock), its roll (NaN: no roll
/// sensor, borrowed from the tractor's track) and its heading (NaN: none).</summary>
public readonly record struct SteerImplementFix(double T, double AntennaE, double AntennaN, double RollDeg, double HeadingDeg);

/// <summary>What the last <see cref="ImplementSteerCore.Steer"/> did.</summary>
public enum SteerOutcome : byte
{
    /// <summary>Tractor-only guidance while the estimator settles.</summary>
    Settling,
    /// <summary>A plan made and followed.</summary>
    Planned,
    /// <summary>The solve failed once: the last plan followed.</summary>
    Bridged,
    /// <summary>The solve failed twice running: the app turns AutoSteer off; the line is followed meanwhile.</summary>
    Failed,
}

/// <summary>
/// Steering the tractor so a passive implement stays on its line (phases 4 to 7 of the plan), for one GPS cycle at a
/// time, the same code in the slide simulator and in the app (phase 8): at every tractor fix the estimator takes both
/// receivers, the tractor's track keeps its roll, the line read ahead (filled by the caller,
/// <see cref="Pivot"/>, around the rear axle) takes the roll the tractor read over it, the ground learnt and the map's
/// slope, the planner plans a tractor path and the operator's own Pure Pursuit follows it. A solve that fails is bridged
/// by the last plan once; a second in a row is <see cref="SteerOutcome.Failed"/> and the line is followed until a plan is
/// made again.
///
/// <para>Nothing allocated per fix once warm. One thread: its owner's.</para>
/// </summary>
public sealed class ImplementSteerCore
{
    private readonly LinePlan _plan, _straight, _followed;
    private readonly TractorTrack _track = new();
    private readonly Stopwatch _clock = new();
    private readonly double _wheelbase, _maxSteer, _antennaAhead, _antennaRight, _antennaHeight;
    private readonly PurePursuitTuning _tuning;
    private PurePursuitMemory _memory;
    private double _lastFollowT = double.NaN;
    private int _hint, _memoryHint, _missed;
    private double _lastFixT = double.NaN, _fixInterval = 0.1;
    private double _lastPlanT = double.NegativeInfinity;
    private double _sent, _lastCommand;
    private readonly double[] _sentAt = new double[32], _sentDeg = new double[32];
    private int _sentHead, _sentCount;
    private readonly double[] _ahead = new double[64];
    private readonly TerrainMapCheck _mapCheck = new();
    private readonly System.Collections.Generic.HashSet<long> _notUsed = new();
    private bool _haveTractor;

    public ChainEstimator Estimator { get; }
    /// <summary>The line's sharpest bend (1/m) from <see cref="BendBehindMetres"/> behind the working point to
    /// <see cref="BendAheadMetres"/> ahead of it, at the last fix steered: 0 on a straight.</summary>
    public double BendNear { get; private set; }
    public const double BendBehindMetres = 20, BendAheadMetres = 30;

    /// <summary>The steady miss round a bend taken back (<see cref="AimTrim"/>); null: not.</summary>
    public AimTrim? Trim { get; init; } = new();
    public ImplementLinePlanner Planner { get; }
    public PurePursuitTuning Tuning => _tuning;
    public PurePursuitMemory FollowerMemory => _memory;
    public TractorTrack Track => _track;

    /// <summary>Seconds of driving (on the steering's clock) before the planner steers: the estimator settles on
    /// tractor-only guidance first.</summary>
    public double SettleSeconds { get; set; } = 3;
    /// <summary>The steering's clock when the settling started (0: the clock's own start, as in the simulator).</summary>
    public double SettleFrom { get; set; }

    /// <summary>How much of <see cref="ImplementLinePlanner.FollowerShift"/> moves the plan Pure Pursuit follows.</summary>
    public double FollowerShiftShare { get; set; } = 1;

    /// <summary>The estimator's state moved on from the fix's time to its arrival with the angles sent meanwhile.</summary>
    public bool MovesOnByAge { get; set; } = true;

    /// <summary>Learning the ground on the job (phase 7); null: not learnt.</summary>
    public GroundLearning? Ground { get; set; } = new();

    /// <summary>The field's terrain map (phase 6); null: none.</summary>
    public TerrainSurface? Map { get; set; }
    /// <summary>Phase 3's live check run here, taking cells out of <see cref="Map"/> (the simulator). Off where the
    /// app's terrain service runs it and gives the map with them out.</summary>
    public bool ChecksMap { get; init; } = true;
    /// <summary>For looks only: the true ground's slope at a point, instead of a map.</summary>
    public Func<double, double, GroundGradient>? TrueGround { get; set; }
    /// <summary>How much the map is trusted: a fixed share (null: the live trust).</summary>
    public double? FixedMapTrust { get; set; }
    public MapPreviewTrust MapTrust { get; } = new();
    /// <summary>The trust given to the planner at the last fix.</summary>
    public double LastMapTrust { get; private set; }
    /// <summary>For looks only: called before the ground's update with the pivot (t, e, n, heading).</summary>
    public Action<double, double, double, double>? BeforeGround { get; set; }

    /// <summary>The solve times (ms) and work, kept only while <see cref="KeepTimes"/> (the simulator's gates).</summary>
    public bool KeepTimes { get; init; }
    public System.Collections.Generic.List<double> SolveMs { get; } = new();
    public System.Collections.Generic.List<int> SolveSteps { get; } = new();
    public double LastSolveMs { get; private set; }
    public int Failed { get; private set; }
    public int Stops { get; private set; }
    public LinePlan Plan => _plan;
    public LinePlan Followed => _followed;
    public SteerOutcome LastOutcome { get; private set; }
    /// <summary>The angle last asked, degrees.</summary>
    public double LastCommand => _lastCommand;

    public ImplementSteerCore(ChainGeometry geometry, SteeringResponse steering, PurePursuitTuning tuning,
        double maxSteerDeg, double maxJointDeg, PlannerWeights? weights = null, BiasDamping? biases = null,
        bool sendsWheelAngles = false, PlannerEffort? effort = null, int knots = ImplementLinePlanner.DefaultKnots,
        Func<PlannerMachine, PlannerMachine>? machine = null, ChainSlips? slips = null)
    {
        _plan = new LinePlan(knots); _straight = new LinePlan(knots); _followed = new LinePlan(knots);
        Estimator = new ChainEstimator(geometry, slips);
        var m = new PlannerMachine(geometry, Estimator.Slips, steering, tuning, maxSteerDeg, maxJointDeg)
        {
            Weights = weights ?? PlannerWeights.Default,
            Biases = biases ?? BiasDamping.Default,
            SendsWheelAngles = sendsWheelAngles,
            Effort = effort ?? PlannerEffort.Default,
        };
        Planner = new ImplementLinePlanner(machine is null ? m : machine(m), knots);
        _tuning = tuning;
        _wheelbase = geometry.Wheelbase;
        _maxSteer = maxSteerDeg;
        _antennaAhead = geometry.AntennaAhead;
        _antennaRight = geometry.AntennaRight;
        _antennaHeight = geometry.AntennaHeight;
    }

    /// <summary>The rear axle from a tractor fix: east, north, heading (radians): the antenna taken back to the ground
    /// through the roll and pitch, then to the axle.</summary>
    public (double E, double N, double Heading) Pivot(in SteerTractorFix f)
    {
        double h = f.HeadingDeg * Math.PI / 180;
        var (de, dn, _) = GroundPoint.FromAntenna(h, f.RollDeg, f.PitchDeg, _antennaHeight);
        double ge = f.AntennaE + de, gn = f.AntennaN + dn;
        double fe = Math.Sin(h), fn = Math.Cos(h), re = Math.Cos(h), rn = -Math.Sin(h);
        return (ge - fe * _antennaAhead - re * _antennaRight, gn - fn * _antennaAhead - rn * _antennaRight, h);
    }

    /// <summary>One tractor fix into the estimator, the track, the ground's learning and the map's trust.</summary>
    public void AddTractor(in SteerTractorFix f)
    {
        _haveTractor = true;
        Estimator.AddTractor(new TractorReading(f.T, f.AntennaE, f.AntennaN, f.SpeedMs, f.HeadingDeg,
            f.RollDeg, f.PitchDeg, f.YawRateDegS, f.WheelDeg));
        var (pe, pn, h) = Pivot(f);
        _track.Add(pe, pn, f.AntennaUp, h, f.RollDeg, f.PitchDeg);
        if (Ground is not null && Estimator.Started)
        {
            BeforeGround?.Invoke(f.T, pe, pn, h);
            Ground.Update(Estimator, Planner, f.T, pe, pn, h, f.RollDeg, f.PitchDeg, f.SpeedMs, f.WheelDeg, f.FixGood,
                wheelsFree: !double.IsFinite(f.WheelDeg) || Math.Abs(f.WheelDeg) < 0.9 * _maxSteer, _memory.LastOffPath);
        }
        if (Map is not null)
        {
            if (ChecksMap)
            {
                double me = pe + Math.Sin(h) * _wheelbase / 2, mn = pn + Math.Cos(h) * _wheelbase / 2;
                int before = _notUsed.Count;
                if (_mapCheck.Look(Map, f.T, me, mn, h, f.RollDeg, f.PitchDeg, f.SpeedMs, _notUsed) == TerrainCheckOutcome.TakeOut
                    && _notUsed.Count != before)
                    Map = Map.WithNotUsed(new System.Collections.Generic.HashSet<long>(_notUsed));
            }
            MapTrust.Look(Map, pe, pn, h, f.RollDeg, f.PitchDeg, f.SpeedMs, _wheelbase);
        }
    }

    /// <summary>One implement fix into the estimator; with no roll sensor the roll borrowed from the tractor's track
    /// where the tractor drove near it.</summary>
    public void AddImplement(in SteerImplementFix i)
    {
        double roll = BorrowRoll(i);
        LastImplementRollDeg = roll;
        Estimator.AddImplement(new ImplementReading(i.T, i.AntennaE, i.AntennaN, roll, i.HeadingDeg));
    }

    /// <summary>The implement's roll given to the estimator with the last implement fix: its own, else borrowed (NaN:
    /// neither). For the roll gauge.</summary>
    public double LastImplementRollDeg { get; private set; } = double.NaN;

    /// <summary>The implement's roll: its own, else borrowed (NaN: neither).</summary>
    public double BorrowRoll(in SteerImplementFix i)
    {
        double roll = i.RollDeg;
        if (!double.IsFinite(roll) && Estimator.Started)
        {
            double ih = Estimator.State.Heading + Estimator.HitchAngle;
            roll = BorrowedRoll.TryAt(_track, i.AntennaE, i.AntennaN, ih, out var b) && b.IsNear ? b.RollDeg : double.NaN;
        }
        return roll;
    }

    /// <summary>
    /// The angle to ask at the tractor fix <paramref name="fix"/> (already given to <see cref="AddTractor"/>), on
    /// <paramref name="line"/> (filled round the fix's <see cref="Pivot"/>, from behind the implement to past the
    /// horizon). <paramref name="arrivedAt"/>: when the fix reached the steering, on the same clock (NaN: at its time).
    /// <paramref name="lineMoved"/>: the line is another one than at the last fix (its stations are not the last ones).
    /// </summary>
    public double Steer(in SteerTractorFix fix, double arrivedAt, LinePreview line, bool lineMoved = false)
    {
        if (double.IsFinite(_lastFixT) && fix.T > _lastFixT) _fixInterval = fix.T - _lastFixT;
        _lastFixT = fix.T;
        if (lineMoved) { _plan.Valid = false; Trim?.Reset(); }
        line.Trim = 0;
        var (e, n, _) = Pivot(fix);
        line.TakeRollFrom(_track);
        if (Ground is not null)
        {
            double pivotStation = line.Project(e, n, ref _memoryHint, out _);
            Ground.Fill(line, pivotStation, fix.T);
            Ground.FillLearned(line, Estimator, pivotStation, fix.T);
        }
        if (Map is not null) line.TakeGroundFrom(Map);
        else if (TrueGround is not null)
            for (int i = 0; i < line.Count; i++) line.SetGround(i, TrueGround(line.E(i), line.N(i)));
        double mapTrust = Map is not null ? FixedMapTrust ?? MapTrust.Trust : TrueGround is not null ? FixedMapTrust ?? 1 : 0;
        LastMapTrust = mapTrust;
        _hint = 0;
        double arrived = double.IsFinite(arrivedAt) ? arrivedAt : fix.T;

        if (fix.T - SettleFrom < SettleSeconds || !Estimator.Started)
        {
            LastOutcome = SteerOutcome.Settling;
            _straight.Zero(line.Start, 1);
            return Sent(arrived, Follow(fix, line, _straight));
        }

        var state = Estimator.State;
        double age = arrived - fix.T;
        if (MovesOnByAge && age > 1e-3) state = MovedOn(state, fix.T, age);
        double since = fix.T - _lastPlanT;
        _lastPlanT = fix.T;
        BendNear = 0;
        if (line.Count > 1)
        {
            var bw = Estimator.WorkingPoint;
            int bh = line.AnchorHint;
            double bs = line.Project(bw.E, bw.N, ref bh, out _);
            for (double d = -BendBehindMetres; d <= BendAheadMetres; d += 2)
                BendNear = Math.Max(BendNear, Math.Abs(line.CurvatureAt(bs + d)));
        }
        // on a line only: a path planned for the tractor (a U-turn) has a target of its own, and keeps what was learned
        if (Trim is not null && !line.HasTarget)
        {
            {
                var w = Estimator.WorkingPoint;
                int h = line.AnchorHint;
                double ws = line.Project(w.E, w.N, ref h, out double lateral);
                // learned only round a steady bend: where it starts or ends the working point swings as the plan expects
                double k = line.CurvatureAt(ws), steady = AimTrim.SteadyMetres;
                bool settled = Math.Abs(line.CurvatureAt(ws - steady) - k) <= AimTrim.SteadyShare * Math.Abs(k)
                    && Math.Abs(line.CurvatureAt(ws + steady) - k) <= AimTrim.SteadyShare * Math.Abs(k);
                line.Trim = settled ? Trim.Update(lateral - line.TargetAt(ws), k, since, fix.SpeedMs) : Trim.Gain;
                line.TrimMaxM = Trim.MaxM;
            }
        }
        _clock.Restart();
        bool direct = Planner.Machine.SendsWheelAngles;
        bool solved = Planner.Solve(state, line, _memory, direct ? _sent : _lastCommand, _plan, since, _fixInterval, mapTrust);
        _clock.Stop();
        LastSolveMs = _clock.Elapsed.TotalMilliseconds;
        if (KeepTimes)
        {
            SolveMs.Add(LastSolveMs);
            SolveSteps.Add(solved ? Planner.ModelSteps : 0);
        }
        if (solved) { _missed = 0; LastOutcome = SteerOutcome.Planned; }
        else
        {
            Failed++;
            LastOutcome = SteerOutcome.Bridged;
            if (++_missed >= 2)
            {
                if (_missed == 2) Stops++;
                _plan.Valid = false;
                LastOutcome = SteerOutcome.Failed;
            }
        }
        if (!_plan.Valid)
        {
            _straight.Zero(line.Start, 1);
            return Sent(arrived, Follow(fix, line, _straight));
        }
        if (direct) return Sent(arrived, Planner.CommandNow);
        var est = Planner.PlannedFrom;
        double look = _tuning.LookAhead(fix.SpeedMs, _memory.LastOffPath);
        double share = Planner.Biases.PlanShare;
        _followed.CopyScaledShifted(_plan, share, share * FollowerShiftShare
            * ImplementLinePlanner.FollowerShift(line, est.E, est.N, est.Heading, e, n, fix.HeadingDeg * Math.PI / 180, look));
        return Sent(arrived, Follow(fix, line, _followed));
    }

    /// <summary>Tractor-only guidance on <paramref name="line"/> (no plan): the same follower.</summary>
    public double SteerOnLine(in SteerTractorFix fix, LinePreview line)
    {
        _hint = 0;
        _straight.Zero(line.Start, 1);
        return Sent(fix.T, Follow(fix, line, _straight));
    }

    /// <summary>Everything forgotten but what was learnt of the ground: the estimator, the plan, the follower.</summary>
    public void Restart()
    {
        Estimator.Reset();
        Trim?.Reset();
        _plan.Valid = false;
        _memory = default;
        _lastFollowT = double.NaN; _lastFixT = double.NaN; _lastPlanT = double.NegativeInfinity;
        _missed = 0; _sentCount = 0; _sent = 0; _lastCommand = 0;
        _track.Clear();
        MapTrust.Reset();
        _haveTractor = false;
    }

    /// <summary>A tractor fix has come since the last <see cref="Restart"/>.</summary>
    public bool HasTractor => _haveTractor;

    private double Follow(in SteerTractorFix f, LinePreview line, LinePlan plan)
    {
        var (pe, pn, h) = Pivot(f);
        if (_hint == 0) _hint = line.AnchorHint;
        double station = line.Project(pe, pn, ref _hint, out double lateral);
        double off = lateral - plan.OffsetAt(station);
        double look = _tuning.LookAhead(f.SpeedMs, _memory.LastOffPath);
        plan.Goal(line, station, look, out double ge, out double gn);
        double dt = double.IsNaN(_lastFollowT) ? 0 : f.T - _lastFollowT;
        _lastFollowT = f.T;
        _lastCommand = PurePursuitModel.Steer(pe, pn, h, ge, gn, _wheelbase, _maxSteer, f.SpeedMs, off, dt, _tuning, ref _memory);
        return _lastCommand;
    }

    private ChainState MovedOn(in ChainState state, double fixT, double age)
    {
        const double step = 0.01;
        int n = Math.Min(_ahead.Length, (int)Math.Ceiling(age / step));
        for (int i = 0; i < n; i++) _ahead[i] = SentAt(fixT + i * step);
        var m = Planner.Machine;
        return ChainPredictor.Ahead(state, m.Geometry, m.Slips, m.Steering, _ahead.AsSpan(0, n), step, Math.Min(age, n * step));
    }

    private double SentAt(double t)
    {
        double cmd = _sent;
        for (int k = _sentCount - 1; k >= 0; k--)
        {
            int i = (_sentHead + k) % _sentAt.Length;
            cmd = _sentDeg[i];
            if (_sentAt[i] <= t) return cmd;
        }
        return cmd;
    }

    private double Sent(double at, double cmd)
    {
        if (_sentCount == _sentAt.Length) { _sentHead = (_sentHead + 1) % _sentAt.Length; _sentCount--; }
        int i = (_sentHead + _sentCount) % _sentAt.Length;
        _sentAt[i] = at; _sentDeg[i] = cmd; _sentCount++;
        return _sent = cmd;
    }
}
