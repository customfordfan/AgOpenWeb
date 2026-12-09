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
/// Phase 5 in the simulator: the app's own <see cref="ImplementSteerCore"/> (the same code the GPS cycle runs, phase 8)
/// given the simulator's fixes, with the line read from the <see cref="GuidePath"/>. Reads only the fixes in the frame,
/// never its truth (but for <see cref="OracleMemory"/>, a look).
/// </summary>
public sealed class ImplementLineSteerer : ISteerer
{
    private readonly ImplementSteerCore _core;
    private readonly PathReader _reader;
    private readonly LinePreview _line = new();
    private Truth _truth;

    public ImplementSteerCore Core => _core;
    public ChainEstimator Estimator => _core.Estimator;
    public ImplementLinePlanner Planner => _core.Planner;

    /// <summary>Seconds of driving before the planner steers (the estimator settles on tractor-only guidance first).</summary>
    public double SettleSeconds { get => _core.SettleSeconds; init => _core.SettleSeconds = value; }

    /// <summary>How much of <see cref="ImplementLinePlanner.FollowerShift"/> moves the plan Pure Pursuit follows.</summary>
    public double FollowerShiftShare { get => _core.FollowerShiftShare; init => _core.FollowerShiftShare = value; }

    /// <summary>The estimator's state moved on from the fix's time to its arrival (the receiver's solve and the link):
    /// phase 5b, with fixes 50 to 80 ms late.</summary>
    public bool MovesOnByAge { get => _core.MovesOnByAge; init => _core.MovesOnByAge = value; }

    public List<double> SolveMs => _core.SolveMs;
    public List<int> SolveSteps => _core.SolveSteps;
    public int Failed => _core.Failed;
    /// <summary>Two solves failed running: where the app turns AutoSteer off.</summary>
    public int Stops => _core.Stops;
    public LinePlan Plan => _core.Plan;

    public TerrainSurface? Map { get => _core.Map; set => _core.Map = value; }
    public Func<double, double, GroundGradient>? TrueGround { get => _core.TrueGround; set => _core.TrueGround = value; }
    public double? FixedMapTrust { get => _core.FixedMapTrust; set => _core.FixedMapTrust = value; }
    public MapPreviewTrust MapTrust => _core.MapTrust;
    /// <summary>The trust each fix the planner was given, for looks.</summary>
    public List<double> TrustSeen { get; } = new();

    public ImplementLineSteerer(TractorSpec tractor, ImplementSpec implement, GuidePath path, PurePursuitTuning tuning,
        PlannerWeights? weights = null, BiasDamping? biases = null, bool sendsWheelAngles = false,
        PlannerEffort? effort = null, int knots = ImplementLinePlanner.DefaultKnots, Func<PlannerMachine, PlannerMachine>? machine = null,
        ChainSlips? slips = null)
    {
        _core = new ImplementSteerCore(MachineChain.Geometry(tractor, implement), MachineChain.Steering(tractor), tuning,
            tractor.MaxSteerDeg, MachineChain.MaxJointDeg(implement), weights, biases, sendsWheelAngles, effort, knots, machine,
            slips)
        {
            KeepTimes = true,
        };
        _reader = new PathReader(path);
    }

    /// <summary>Learning the ground on the job (phase 7, <see cref="GroundLearning"/>); null: not learnt.</summary>
    public GroundLearning? Ground { get => _core.Ground; init => _core.Ground = value; }
    /// <summary>For looks only: the ground's memory written from the simulator's truth (a perfect reading).</summary>
    public bool OracleMemory
    {
        get => _core.BeforeGround is not null;
        init => _core.BeforeGround = value ? WriteTruth : null;
    }

    private void WriteTruth(double t, double pe, double pn, double h)
    {
        var tr = _truth; var k = Estimator.Slips.Tractor;
        double kap = tr.Speed > 0.5 ? tr.YawRate / tr.Speed : 0;
        Ground!.Memory.Add(pe, pn, h, tr.RearSlip - (k.Slip(tr.RollDeg, tr.PitchDeg, tr.Speed, kap) + k.Rate * kap), t);
        Ground.ReadsTractor = false;
    }

    private static SteerTractorFix Fix(in TractorFix f) => new(f.T, f.AntennaE, f.AntennaN, f.AntennaUp, f.SpeedMs,
        f.HeadingDeg, f.RollDeg, f.PitchDeg, f.YawRateDegS, f.WheelDeg);

    public double Steer(in SimFrame frame)
    {
        _truth = frame.Truth;
        if (frame.HasTractor) _core.AddTractor(Fix(frame.Tractor));
        if (frame.HasImplement)
        {
            var i = frame.Implement;
            _core.AddImplement(new SteerImplementFix(i.T, i.AntennaE, i.AntennaN, i.RollDeg, i.HeadingDeg));
        }
        if (!frame.HasTractor) return _core.LastCommand;
        var fix = Fix(frame.Tractor);
        var (e, n, _) = _core.Pivot(fix);
        _reader.Fill(_line, e, n);
        double cmd = _core.Steer(fix, frame.ArrivedAt, _line);
        TrustSeen.Add(_core.LastMapTrust);
        return cmd;
    }
}
