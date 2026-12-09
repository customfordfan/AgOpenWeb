// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System.Diagnostics;
using AgOpenWeb.Models.GPS;
using AgOpenWeb.Models.ImplementSteer;

namespace AgOpenWeb.SlideSimulator;

/// <summary>The chain the profiles would give for a simulated machine, and its steering as the Steer Wizard would have
/// measured it.</summary>
public static class MachineChain
{
    public static ChainGeometry Geometry(TractorSpec t, ImplementSpec i)
    {
        var g = new ChainGeometry
        {
            Wheelbase = t.Wheelbase, AntennaAhead = t.AntennaAhead, AntennaRight = t.AntennaRight,
            AntennaHeight = t.AntennaHeight,
        };
        AntennaPlace? a = i.Antenna is { } s ? new AntennaPlace(s.Behind, s.Right, s.Height) : null;
        return i.Linkage switch
        {
            Linkage.RearMounted => g with
            {
                Kind = ChainKind.RearMounted, MountedAlong = -(t.ThreePointBehind + i.MountedReach),
                ImplementAntenna = a is { } r ? r with { Behind = t.ThreePointBehind + r.Behind } : null,
            },
            Linkage.FrontMounted => g with
            {
                Kind = ChainKind.FrontMounted, MountedAlong = t.Wheelbase + t.FrontHitchAhead + i.MountedReach,
                ImplementAntenna = a is { } f ? f with { Behind = -(t.Wheelbase + t.FrontHitchAhead + f.Behind) } : null,
            },
            Linkage.TowBetween => g with
            {
                Kind = ChainKind.TowBetween, PinBehind = t.DrawbarBehind,
                TankToAxle = i.Tank!.ToAxle, TankToRearHitch = i.Tank.ToRearHitch,
                ToolToAxle = i.Tool.ToAxle, ToolToWork = i.ToWork, ImplementAntenna = a,
            },
            _ => g with
            {
                Kind = ChainKind.Trailed,
                PinBehind = i.Linkage == Linkage.SemiMounted ? t.ThreePointBehind : t.DrawbarBehind,
                ToolToAxle = i.Tool.ToAxle, ToolToWork = i.ToWork, ImplementAntenna = a,
            },
        };
    }

    public static SteeringResponse Steering(TractorSpec t) => new(t.Steering.RateDegS, t.Steering.LagS, t.Steering.DelayS);

    /// <summary>The largest joint angle of the implement's trailed bodies, degrees.</summary>
    public static double MaxJointDeg(ImplementSpec i) =>
        Math.Min(i.Tool.MaxAngleDeg, i.Tank?.MaxAngleDeg ?? double.PositiveInfinity);
}

/// <summary>
/// The operator's own Pure Pursuit, followed at every tractor fix from the fix (the antenna taken back to the ground
/// through the roll and pitch, then to the rear axle) along a <see cref="LinePlan"/> on the line read ahead: with no
/// offset it is tractor-only guidance, with the planner's it follows the tractor path. The same code for both, so the
/// two are compared on the follower the operator already has.
/// </summary>
public sealed class LineFollower(TractorSpec tractor, PurePursuitTuning tuning)
{
    private PurePursuitMemory _memory;
    private double _lastT = double.NaN;
    private int _hint;

    public PurePursuitTuning Tuning => tuning;
    public PurePursuitMemory Memory => _memory;
    /// <summary>The last angle asked, degrees.</summary>
    public double LastCommand { get; private set; }

    /// <summary>The rear axle from a tractor fix: east, north, heading (radians).</summary>
    public (double E, double N, double Heading) Pivot(in TractorFix f)
    {
        double h = f.HeadingDeg * Math.PI / 180;
        var (de, dn, _) = GroundPoint.FromAntenna(h, f.RollDeg, f.PitchDeg, tractor.AntennaHeight);
        double ge = f.AntennaE + de, gn = f.AntennaN + dn;
        double fe = Math.Sin(h), fn = Math.Cos(h), re = Math.Cos(h), rn = -Math.Sin(h);
        return (ge - fe * tractor.AntennaAhead - re * tractor.AntennaRight,
            gn - fn * tractor.AntennaAhead - rn * tractor.AntennaRight, h);
    }

    public double Steer(in TractorFix f, LinePreview line, LinePlan plan)
    {
        var (pe, pn, h) = Pivot(f);
        if (_hint == 0) _hint = line.HintAt(line.Start);
        double station = line.Project(pe, pn, ref _hint, out double lateral);
        double off = lateral - plan.OffsetAt(station);
        double look = tuning.LookAhead(f.SpeedMs, _memory.LastOffPath);
        plan.Goal(line, station, look, out double ge, out double gn);
        double dt = double.IsNaN(_lastT) ? 0 : f.T - _lastT;
        _lastT = f.T;
        LastCommand = PurePursuitModel.Steer(pe, pn, h, ge, gn, tractor.Wheelbase, tractor.MaxSteerDeg, f.SpeedMs, off, dt,
            tuning, ref _memory);
        return LastCommand;
    }

    /// <summary>The line read again: the projection starts from its first segment.</summary>
    public void LineMoved() => _hint = 0;
}

/// <summary>Fills a <see cref="LinePreview"/> from a <see cref="GuidePath"/> around the tractor: from
/// <see cref="Behind"/> metres behind its rear axle (past the implement) to past the planner's horizon and
/// look-ahead.</summary>
public sealed class PathReader(GuidePath path)
{
    public const double Behind = 30;
    public const double Ahead = 70;

    public void Fill(LinePreview line, double pivotE, double pivotN)
    {
        double s = path.Project(pivotE, pivotN).Station;
        double from = Math.Floor((s - Behind) / LinePreview.Spacing) * LinePreview.Spacing;
        line.Clear(from);
        int n = Math.Min(line.Capacity, (int)((Behind + Ahead) / LinePreview.Spacing));
        for (int i = 0; i < n; i++)
        {
            double st = from + i * LinePreview.Spacing;
            var p = path.At(st);
            // before the start and past the end the path runs on straight
            if (st < 0) { double b = st; line.Add(p.E + Math.Sin(p.Heading) * b, p.N + Math.Cos(p.Heading) * b, p.Heading, 0); }
            else if (st > path.Length) { double b = st - path.Length; line.Add(p.E + Math.Sin(p.Heading) * b, p.N + Math.Cos(p.Heading) * b, p.Heading, 0); }
            else line.Add(p.E, p.N, p.Heading, p.Curvature);
        }
    }
}

/// <summary>Tractor-only guidance: the operator's Pure Pursuit on the line, the implement left to go where it goes.
/// The baseline phase 5 has to beat.</summary>
public sealed class TractorOnlySteerer : ISteerer
{
    private readonly LineFollower _follower;
    private readonly PathReader _reader;
    private readonly LinePreview _line = new();
    private readonly LinePlan _plan = new();

    public TractorOnlySteerer(TractorSpec tractor, GuidePath path, PurePursuitTuning tuning)
    {
        _follower = new LineFollower(tractor, tuning);
        _reader = new PathReader(path);
    }

    public double Steer(in SimFrame frame)
    {
        if (!frame.HasTractor) return _follower.LastCommand;
        var (pe, pn, _) = _follower.Pivot(frame.Tractor);
        _reader.Fill(_line, pe, pn);
        _follower.LineMoved();
        _plan.Zero(_line.Start, 1);
        return _follower.Steer(frame.Tractor, _line, _plan);
    }
}

/// <summary>
/// Phase 5 in the simulator: at every tractor fix the estimator (phase 4) takes both receivers, the tractor's track
/// keeps its roll, the line is read ahead with the roll the tractor read over it, the planner plans the tractor path,
/// and the operator's Pure Pursuit follows it. A solve that fails is bridged by the last plan once; a second in a row is
/// counted (<see cref="Stops"/>: where the app turns AutoSteer off) and the tractor follows the line until a plan is
/// made again. Reads only the fixes in the frame, never its truth.
/// </summary>
public sealed class ImplementLineSteerer : ISteerer
{
    private readonly LineFollower _follower;
    private readonly PathReader _reader;
    private readonly LinePreview _line = new();
    private readonly LinePlan _plan, _straight, _followed;
    private readonly TractorTrack _track = new();
    private readonly Stopwatch _clock = new();
    private int _missed;
    private double _lastFixT = double.NaN, _fixInterval = 0.1;
    private double _sent;
    // the angles sent and when (the fix's arrival): the state is moved on to the arrival over the fix's age with them
    private readonly double[] _sentAt = new double[32], _sentDeg = new double[32];
    private int _sentHead, _sentCount;
    private readonly double[] _ahead = new double[64];

    public ChainEstimator Estimator { get; }
    public ImplementLinePlanner Planner { get; }

    /// <summary>Seconds of driving before the planner steers (the estimator settles on tractor-only guidance first).</summary>
    public double SettleSeconds { get; init; } = 3;

    /// <summary>How much of <see cref="ImplementLinePlanner.FollowerShift"/> moves the plan Pure Pursuit follows (1 all: the
    /// tractor steered on the estimator's pose; 0 none: on its own fix).</summary>
    public double FollowerShiftShare { get; init; } = 1;

    /// <summary>Every solve's time, milliseconds, its work (<see cref="ImplementLinePlanner.ModelSteps"/>), and how many
    /// failed.</summary>
    public List<double> SolveMs { get; } = new();
    public List<int> SolveSteps { get; } = new();
    public int Failed { get; private set; }
    /// <summary>Two solves failed running: where the app turns AutoSteer off.</summary>
    public int Stops { get; private set; }
    public LinePlan Plan => _plan;
    private double _lastPlanT = double.NegativeInfinity;

    /// <summary>The map preview (phase 6): the field's terrain map, read along the line every fix. Null: phase 5.</summary>
    public TerrainSurface? Map { get; set; }
    /// <summary>For looks only: the true ground's slope at a point, instead of a map (what a perfect map would give).</summary>
    public Func<double, double, GroundGradient>? TrueGround { get; set; }
    /// <summary>How much the map is trusted: a fixed share (null: the live trust, <see cref="MapPreviewTrust"/>).</summary>
    public double? FixedMapTrust { get; set; }
    /// <summary>The live trust in the map, and phase 3's live check, which takes the cells the IMU disagrees with out of
    /// <see cref="Map"/> as the app's terrain service does.</summary>
    public MapPreviewTrust MapTrust { get; } = new();
    private readonly TerrainMapCheck _mapCheck = new();
    private readonly HashSet<long> _notUsed = new();
    /// <summary>The trust each fix the planner was given, for looks.</summary>
    public List<double> TrustSeen { get; } = new();
    private readonly double _wheelbase;

    public ImplementLineSteerer(TractorSpec tractor, ImplementSpec implement, GuidePath path, PurePursuitTuning tuning,
        PlannerWeights? weights = null, BiasDamping? biases = null, bool sendsWheelAngles = false,
        PlannerEffort? effort = null, int knots = ImplementLinePlanner.DefaultKnots, Func<PlannerMachine, PlannerMachine>? machine = null,
        ChainSlips? slips = null)
    {
        _plan = new LinePlan(knots); _straight = new LinePlan(knots); _followed = new LinePlan(knots);
        var g = MachineChain.Geometry(tractor, implement);
        Estimator = new ChainEstimator(g, slips);
        var m = new PlannerMachine(g, Estimator.Slips, MachineChain.Steering(tractor), tuning,
            tractor.MaxSteerDeg, MachineChain.MaxJointDeg(implement))
        {
            Weights = weights ?? PlannerWeights.Default,
            Biases = biases ?? BiasDamping.Default,
            SendsWheelAngles = sendsWheelAngles,
            Effort = effort ?? PlannerEffort.Default,
        };
        Planner = new ImplementLinePlanner(machine is null ? m : machine(m), knots);
        _wheelbase = tractor.Wheelbase;
        _maxSteer = tractor.MaxSteerDeg;
        _follower = new LineFollower(tractor, tuning);
        _reader = new PathReader(path);
    }

    private double _maxSteer;
    private int _memoryHint;

    public double Steer(in SimFrame frame)
    {
        if (frame.HasTractor)
        {
            var f = frame.Tractor;
            Estimator.AddTractor(new TractorReading(f.T, f.AntennaE, f.AntennaN, f.SpeedMs, f.HeadingDeg,
                f.RollDeg, f.PitchDeg, f.YawRateDegS, f.WheelDeg));
            var (pe, pn, h) = _follower.Pivot(f);
            _track.Add(pe, pn, f.AntennaUp, h, f.RollDeg, f.PitchDeg);
            if (Ground is not null && Estimator.Started)
            {
                // learning the ground (phase 7): the tractor's own slip, and the memory under each body
                if (OracleMemory)
                {
                    var t = frame.Truth; var k = Estimator.Slips.Tractor;
                    double kap = t.Speed > 0.5 ? t.YawRate / t.Speed : 0;
                    Ground.Memory.Add(pe, pn, h, t.RearSlip - (k.Slip(t.RollDeg, t.PitchDeg, t.Speed, kap) + k.Rate * kap), f.T);
                    Ground.ReadsTractor = false;
                }
                Ground.Update(Estimator, Planner, f.T, pe, pn, h, f.RollDeg, f.PitchDeg, f.SpeedMs, f.WheelDeg, fixGood: true,
                    wheelsFree: !double.IsFinite(f.WheelDeg) || Math.Abs(f.WheelDeg) < 0.9 * _maxSteer, _follower.Memory.LastOffPath);
            }
            if (Map is not null)
            {
                double me = pe + Math.Sin(h) * _wheelbase / 2, mn = pn + Math.Cos(h) * _wheelbase / 2;
                int before = _notUsed.Count;
                if (_mapCheck.Look(Map, f.T, me, mn, h, f.RollDeg, f.PitchDeg, f.SpeedMs, _notUsed) == TerrainCheckOutcome.TakeOut
                    && _notUsed.Count != before)
                    Map = Map.WithNotUsed(new HashSet<long>(_notUsed));
                MapTrust.Look(Map, pe, pn, h, f.RollDeg, f.PitchDeg, f.SpeedMs, _wheelbase);
            }
        }
        if (frame.HasImplement)
        {
            var i = frame.Implement;
            double roll = i.RollDeg;
            if (!double.IsFinite(roll) && Estimator.Started)
            {
                double ih = Estimator.State.Heading + Estimator.HitchAngle;
                roll = BorrowedRoll.TryAt(_track, i.AntennaE, i.AntennaN, ih, out var b) && b.IsNear ? b.RollDeg : double.NaN;
            }
            Estimator.AddImplement(new ImplementReading(i.T, i.AntennaE, i.AntennaN, roll, i.HeadingDeg));
        }
        if (!frame.HasTractor) return _follower.LastCommand;

        var fix = frame.Tractor;
        if (double.IsFinite(_lastFixT) && fix.T > _lastFixT) _fixInterval = fix.T - _lastFixT;
        _lastFixT = fix.T;
        var (e, n, _) = _follower.Pivot(fix);
        _reader.Fill(_line, e, n);
        _line.TakeRollFrom(_track);
        if (Ground is not null) Ground.Fill(_line, _line.Project(e, n, ref _memoryHint, out _), fix.T);
        if (Map is not null) _line.TakeGroundFrom(Map);
        else if (TrueGround is not null)
            for (int i = 0; i < _line.Count; i++) _line.SetGround(i, TrueGround(_line.E(i), _line.N(i)));
        double mapTrust = Map is not null ? FixedMapTrust ?? MapTrust.Trust : TrueGround is not null ? FixedMapTrust ?? 1 : 0;
        TrustSeen.Add(mapTrust);
        _follower.LineMoved();

        if (fix.T < SettleSeconds || !Estimator.Started)
        {
            _straight.Zero(_line.Start, 1);
            return Sent(double.IsFinite(frame.ArrivedAt) ? frame.ArrivedAt : fix.T, _follower.Steer(fix, _line, _straight));
        }

        var state = Estimator.State;
        double arrived = double.IsFinite(frame.ArrivedAt) ? frame.ArrivedAt : fix.T;
        double age = arrived - fix.T;
        if (MovesOnByAge && age > 1e-3) state = MovedOn(state, fix.T, age);
        double since = fix.T - _lastPlanT;
        _lastPlanT = fix.T;
        _clock.Restart();
        bool direct = Planner.Machine.SendsWheelAngles;
        bool solved = Planner.Solve(state, _line, _follower.Memory, direct ? _sent : _follower.LastCommand, _plan, since,
            _fixInterval, mapTrust);
        _clock.Stop();
        SolveMs.Add(_clock.Elapsed.TotalMilliseconds);
        SolveSteps.Add(solved ? Planner.ModelSteps : 0);
        if (solved) _missed = 0;
        else
        {
            Failed++;
            if (++_missed == 2) { Stops++; _plan.Valid = false; }
        }
        if (!_plan.Valid)
        {
            _straight.Zero(_line.Start, 1);
            return Sent(arrived, _follower.Steer(fix, _line, _straight));
        }
        if (direct) return Sent(arrived, Planner.CommandNow);
        // Pure Pursuit steers from the fix, the plan was made on the estimate: moved by the fix's error (FollowerShift)
        var est = Planner.PlannedFrom;
        double look = _follower.Tuning.LookAhead(fix.SpeedMs, _follower.Memory.LastOffPath);
        double share = Planner.Biases.PlanShare;
        _followed.CopyScaledShifted(_plan, share, share * FollowerShiftShare * ImplementLinePlanner.FollowerShift(_line, est.E, est.N, est.Heading, e, n, fix.HeadingDeg * Math.PI / 180, look));
        return Sent(arrived, _follower.Steer(fix, _line, _followed));
    }

    /// <summary>The estimator's state moved on from the fix's time to its arrival (the receiver's solve and the link):
    /// the chain model run on with the angles sent meanwhile. Phase 5b: with fixes 50 to 80 ms late, planned from where
    /// the machine was, the plan swung the 3-point cultivator on the sandy strip at 12 mph twice as far off as
    /// tractor-only.</summary>
    public bool MovesOnByAge { get; init; } = true;

    /// <summary>Learning the ground on the job (phase 7, <see cref="GroundLearning"/>); null: not learnt.</summary>
    public GroundLearning? Ground { get; init; } = new();
    /// <summary>For looks only: the ground's memory written from the simulator's truth (a perfect reading).</summary>
    public bool OracleMemory { get; init; }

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
