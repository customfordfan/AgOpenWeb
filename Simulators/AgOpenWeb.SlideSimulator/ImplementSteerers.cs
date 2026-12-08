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
    private readonly LinePlan _plan = new();
    private readonly LinePlan _straight = new();
    private readonly LinePlan _followed = new();
    private readonly TractorTrack _track = new();
    private readonly Stopwatch _clock = new();
    private int _missed;
    private double _lastFixT = double.NaN, _fixInterval = 0.1;

    public ChainEstimator Estimator { get; }
    public ImplementLinePlanner Planner { get; }

    /// <summary>Seconds of driving before the planner steers (the estimator settles on tractor-only guidance first).</summary>
    public double SettleSeconds { get; init; } = 3;

    /// <summary>Every solve's time, milliseconds (for the gate), and how many failed.</summary>
    public List<double> SolveMs { get; } = new();
    public int Failed { get; private set; }
    /// <summary>Two solves failed running: where the app turns AutoSteer off.</summary>
    public int Stops { get; private set; }
    public LinePlan Plan => _plan;
    public bool DiagTruth { get; init; }
    public bool ShiftForFollower { get; init; } = Environment.GetEnvironmentVariable("SHIFT") != "0";
    public bool DiagNoBias { get; init; }
    public (double E, double N) DiagFixPivot { get; private set; }
    private double _lastPlanT = double.NegativeInfinity;

    public ImplementLineSteerer(TractorSpec tractor, ImplementSpec implement, GuidePath path, PurePursuitTuning tuning,
        PlannerWeights? weights = null, double? biasSmoothSeconds = null)
    {
        var g = MachineChain.Geometry(tractor, implement);
        var tn = ChainTuning.Default;
        if (Environment.GetEnvironmentVariable("IBW") is { } ibw) tn = tn with { ImplementBiasWalkDeg = double.Parse(ibw, System.Globalization.CultureInfo.InvariantCulture) };
        if (Environment.GetEnvironmentVariable("RBW") is { } rbw) tn = tn with { RearBiasWalkDeg = double.Parse(rbw, System.Globalization.CultureInfo.InvariantCulture) };
        if (Environment.GetEnvironmentVariable("TBW") is { } tbw) tn = tn with { TankBiasWalkDeg = double.Parse(tbw, System.Globalization.CultureInfo.InvariantCulture) };
        static double? Env(string k) => Environment.GetEnvironmentVariable(k) is { } v ? double.Parse(v, System.Globalization.CultureInfo.InvariantCulture) : null;
        if (Env("PS") is { } ps) tn = tn with { PositionSigma = ps };
        if (Env("RW") is { } rw) tn = tn with { ReceiverWander = rw };
        if (Env("PW") is { } pw) tn = tn with { PositionWalk = pw };
        if (Env("BW") is { } bw) tn = tn with { BodyWalkDeg = bw };
        if (Env("HW") is { } hw) tn = tn with { HeadingWalkDeg = hw };
        if (Env("HS") is { } hs) tn = tn with { HeadingSigmaDeg = hs };
        if (Env("YS") is { } ys) tn = tn with { YawRateSigmaDegS = ys };
        if (Env("CW") is { } cw) tn = tn with { CurveBiasWalk = cw };
        Estimator = new ChainEstimator(g, null, tn);
        Planner = new ImplementLinePlanner(new PlannerMachine(g, Estimator.Slips, MachineChain.Steering(tractor), tuning,
            tractor.MaxSteerDeg, MachineChain.MaxJointDeg(implement)) { Weights = weights ?? PlannerWeights.Default });
        if (biasSmoothSeconds is { } bs) Planner = new ImplementLinePlanner(Planner.Machine with { BiasSmoothSeconds = bs });
        if (Env("WK") is { } wk) Planner = new ImplementLinePlanner(Planner.Machine with { WheelTrust = wk });
        if (Env("ST") is { } stt) Planner = new ImplementLinePlanner(Planner.Machine with { StateTrust = stt });
        _follower = new LineFollower(tractor, tuning);
        _reader = new PathReader(path);
    }

    public double Steer(in SimFrame frame)
    {
        if (frame.HasTractor)
        {
            var f = frame.Tractor;
            Estimator.AddTractor(new TractorReading(f.T, f.AntennaE, f.AntennaN, f.SpeedMs, f.HeadingDeg,
                f.RollDeg, f.PitchDeg, f.YawRateDegS, f.WheelDeg));
            var (pe, pn, h) = _follower.Pivot(f);
            DiagFixPivot = (pe, pn);
            _track.Add(pe, pn, f.AntennaUp, h, f.RollDeg, f.PitchDeg);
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
        _follower.LineMoved();

        if (fix.T < SettleSeconds || !Estimator.Started)
        {
            _straight.Zero(_line.Start, 1);
            return _follower.Steer(fix, _line, _straight);
        }

        var state = Estimator.State;
        if (DiagTruth)
        {
            var t = frame.Truth;
            state.E = t.PivotE; state.N = t.PivotN; state.Heading = t.Heading; state.Psi1 = t.Heading + t.HitchAngle;
            state.WheelDeg = t.WheelDeg; state.Speed = t.Speed;
            if (DiagNoBias) { state.RearBias = 0; state.CurveBias = 0; state.ImplementBias = 0; state.TankBias = 0; state.Eta = 1; }
        }
        double since = fix.T - _lastPlanT;
        _lastPlanT = fix.T;
        _clock.Restart();
        bool solved = Planner.Solve(state, _line, _follower.Memory, _follower.LastCommand, _plan, since,
            _fixInterval);
        _clock.Stop();
        SolveMs.Add(_clock.Elapsed.TotalMilliseconds);
        if (solved) _missed = 0;
        else
        {
            Failed++;
            if (++_missed == 2) { Stops++; _plan.Valid = false; }
        }
        if (!_plan.Valid)
        {
            _straight.Zero(_line.Start, 1);
            return _follower.Steer(fix, _line, _straight);
        }
        if (Environment.GetEnvironmentVariable("PLANZERO") == "1") { for (int q = 0; q < _plan.Knots; q++) _plan.Set(q, _plan.Station(q), 0); }
        if (!ShiftForFollower) return _follower.Steer(fix, _line, _plan);
        var est = Planner.PlannedFrom;
        double look = _follower.Tuning.LookAhead(fix.SpeedMs, _follower.Memory.LastOffPath);
        _followed.CopyShifted(_plan, ImplementLinePlanner.FollowerShift(_line, est.E, est.N, est.Heading, e, n, fix.HeadingDeg * Math.PI / 180, look));
        return _follower.Steer(fix, _line, _followed);
    }
}
