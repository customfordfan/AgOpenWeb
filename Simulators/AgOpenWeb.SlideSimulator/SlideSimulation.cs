// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System.Diagnostics;
using AgOpenWeb.Models.GPS;

namespace AgOpenWeb.SlideSimulator;

/// <summary>One position from the tractor's receiver, as it would come in: the antenna (not the pivot), the receiver's
/// own time, a heading (the dual antennas' or the IMU's), the roll correction's roll and pitch, the yaw rate, and the
/// wheel angle sensor's reading. Field plane metres; NaN where nothing is fitted.</summary>
public readonly record struct TractorFix(
    double T, int TimeCs, double AntennaE, double AntennaN, double AntennaUp, double SpeedMs,
    double HeadingDeg, double RollDeg, double PitchDeg, double YawRateDegS, double WheelDeg, int FixQuality);

/// <summary>One position from the implement's receiver: its antenna, its time, its IMU's roll and heading (NaN with no
/// IMU: the board's $PANDA then carries neither), and the board's WORK input.</summary>
public readonly record struct ImplementFix(
    double T, int TimeCs, double AntennaE, double AntennaN, double AntennaUp, double RollDeg, double HeadingDeg,
    int FixQuality, bool InWork);

/// <summary>What really happened at an instant: what no sensor gives, kept for scoring and for the gate.</summary>
/// <param name="PivotE">The tractor's rear axle centre.</param>
/// <param name="Heading">The tractor's heading, radians.</param>
/// <param name="RearSlip">The rear axle's travel against the tractor's heading, radians, + right.</param>
/// <param name="SteeringSlip">Yaw rate against what the wheels say (1 as they say); NaN going straight.</param>
/// <param name="WorkE">The working line's centre.</param>
/// <param name="ImplementSlip">The last trailed body's slip at its axle, radians, + right; 0 for a mounted one.</param>
/// <param name="HitchAngle">The last trailed body's heading less the tractor's, radians.</param>
/// <param name="WorkOffPath">The working centre right of the path, metres.</param>
/// <param name="PivotOffPath">The rear axle centre right of the path, metres.</param>
public readonly record struct Truth(
    double T, double PivotE, double PivotN, double Heading, double Speed, double WheelDeg, double CommandDeg,
    double RearSlip, double YawRate, double SteeringSlip, double RollDeg, double PitchDeg,
    double PinE, double PinN, double WorkE, double WorkN, double WorkHeading,
    double ImplementRollDeg, double ImplementPitchDeg, double ImplementSlip, double HitchAngle,
    double WorkOffPath, double PivotOffPath, double Station, double Curvature);

/// <summary>An epoch of the simulation: a fix from either receiver or both, and the truth then. <paramref name="ArrivedAt"/>:
/// when it reached the steering (later than <paramref name="T"/> with the link's latency; a steerer knows it as an app
/// knows the receiver's time against its own clock).</summary>
public readonly record struct SimFrame(
    double T, bool HasTractor, TractorFix Tractor, bool HasImplement, ImplementFix Implement, Truth Truth,
    double ArrivedAt = double.NaN);

/// <summary>Takes each epoch as it is made.</summary>
public interface ISimObserver
{
    void OnFrame(in SimFrame frame);
}

/// <summary>What steers the tractor: the angle asked for, given at each tractor fix. A fair steerer reads only the fixes
/// in the frame (<see cref="SimFrame.Tractor"/>, <see cref="SimFrame.Implement"/>), never its truth.</summary>
public interface ISteerer
{
    double Steer(in SimFrame frame);
}

/// <summary>Speeds in the plan's units.</summary>
public static class Units
{
    public static double Mph(double mph) => mph * 0.44704;
    public static double Kmh(double kmh) => kmh / 3.6;
}

/// <summary>
/// The standalone loop: the sliding rig on its ground, steered at every tractor fix, its two receivers sampled at their
/// own rates (any rate whose period is a whole number of physics steps; 10, 20 and 50 Hz on 2 ms), every epoch given to
/// the observer. Runs as fast as it can (an hour of driving in well under 36 s), or paced at
/// <see cref="RealTimeFactor"/> times real time (100 by default) for a host that wants the fixes as a stream.
/// One thread: the caller's.
/// </summary>
public sealed class SlideSimulation
{
    public IRig Rig { get; }
    public GuidePath Path { get; }
    public SensorSpec Sensors { get; }
    public ISteerer Steerer { get; }

    /// <summary>Times real time the loop runs at; 0 or less: as fast as it can.</summary>
    public double RealTimeFactor { get; init; }
    /// <summary>The receivers' time of day at the start, in hundredths of a second (15:00:00 by default).</summary>
    public int StartTimeCs { get; init; } = 15 * 360000;
    /// <summary>Stop this many metres before the end of the path.</summary>
    public double StopBeforeEnd { get; init; } = 5;

    /// <summary>Simulated seconds so far.</summary>
    public double Time { get; private set; }
    public double CommandDeg { get; private set; }

    private readonly Noise _noise;
    private Wander _tE, _tN, _tU, _iE, _iN, _iU, _cE, _cN, _cU;
    private double _commonAt = double.NaN;
    private double _ce, _cn, _cu;
    private readonly long _tPeriodSteps, _iPeriodSteps;
    private long _step;
    // fixes on their way to the steering (latency and jitter): in order, each with the time it arrives
    private readonly Queue<(SimFrame Frame, double Due)> _onTheWay = new(16);
    private readonly Noise _linkNoise;
    private double _lastDue;

    public SlideSimulation(IRig rig, GuidePath path, SensorSpec sensors, ISteerer? steerer = null)
    {
        Rig = rig; Path = path; Sensors = sensors;
        Steerer = steerer ?? new PurePursuitSteerer(rig.Tractor, path);
        _noise = new Noise(sensors.Seed);
        _linkNoise = new Noise(sensors.Seed * 7919 + 17);
        double own = Math.Min(Math.Max(sensors.OwnWander, 0), sensors.PositionWander);
        double common = Math.Sqrt(Math.Max(0, sensors.PositionWander * sensors.PositionWander - own * own));
        _tE = new Wander(own, 60); _tN = _tE; _tU = new Wander(2 * own, 60);
        _iE = _tE; _iN = _tE; _iU = _tU;
        _cE = new Wander(common, 60); _cN = _cE; _cU = new Wander(2 * common, 60);
        _tPeriodSteps = PeriodSteps(sensors.TractorHz, rig.StepSeconds);
        _iPeriodSteps = PeriodSteps(sensors.ImplementHz, rig.StepSeconds);
    }

    private static long PeriodSteps(double hz, double step)
    {
        double steps = 1.0 / hz / step;
        long whole = (long)Math.Round(steps);
        if (whole < 1 || Math.Abs(steps - whole) > 1e-6)
            throw new ArgumentException($"A receiver at {hz} Hz is not a whole number of {step * 1000} ms physics steps");
        return whole;
    }

    /// <summary>The rig at the start of the path, at <paramref name="speed"/> m/s, everything straight behind.</summary>
    public SlideSimulation StartOnPath(double speed, double lateral = 0)
    {
        var p = Path.At(0);
        Rig.Place(p.E + Math.Cos(p.Heading) * lateral, p.N - Math.Sin(p.Heading) * lateral, p.Heading * 180 / Math.PI, speed);
        return this;
    }

    /// <summary>Run <paramref name="seconds"/> of driving, or to the end of the path, whichever is first. Returns the
    /// seconds simulated.</summary>
    public double Run(double seconds, ISimObserver? observer = null)
    {
        var clock = Stopwatch.StartNew();
        double start = Time;
        long endStep = _step + (long)Math.Round(seconds / Rig.StepSeconds);
        while (_step < endStep)
        {
            bool tractorEpoch = _step % _tPeriodSteps == 0;
            bool implementEpoch = _step % _iPeriodSteps == 0;
            bool late = Sensors.LatencySeconds > 0 || Sensors.JitterSeconds > 0;
            if (tractorEpoch || implementEpoch)
            {
                var frame = Sample(tractorEpoch, implementEpoch);
                if (!late) Deliver(frame, observer);
                if (frame.Truth.Station >= Path.Length - StopBeforeEnd) break;
                if (late)
                {
                    double due = Time + Math.Max(0, Sensors.LatencySeconds) + Math.Max(0, Sensors.JitterSeconds) * _linkNoise.Uniform();
                    _lastDue = Math.Max(_lastDue, due);
                    _onTheWay.Enqueue((frame, _lastDue));
                }
                if (RealTimeFactor > 0)
                {
                    double due = (Time - start) / RealTimeFactor;
                    double ahead = due - clock.Elapsed.TotalSeconds;
                    if (ahead > 0.002) Thread.Sleep(TimeSpan.FromSeconds(ahead));
                }
            }
            while (_onTheWay.Count > 0 && _onTheWay.Peek().Due <= Time + 1e-9)
                Deliver(_onTheWay.Dequeue().Frame, observer);
            Rig.Step(CommandDeg);
            _step++;
            Time = _step * Rig.StepSeconds;
        }
        return Time - start;
    }

    /// <summary>A fix arrives: the steering answers a tractor fix, and the observer sees it with the truth at its instant.</summary>
    private void Deliver(in SimFrame sent, ISimObserver? observer)
    {
        var frame = sent with { ArrivedAt = Time };
        if (frame.HasTractor) CommandDeg = Steerer.Steer(frame);
        observer?.OnFrame(frame);
    }

    private static bool In((double From, double To)[] spells, double t)
    {
        foreach (var (from, to) in spells) if (t >= from && t < to) return true;
        return false;
    }

    private SimFrame Sample(bool tractor, bool implement)
    {
        var s = Sensors;
        double t = Time;
        int cs = StartTimeCs + (int)Math.Round(t * 100);
        var truth = TruthNow();
        double dtT = _tPeriodSteps * Rig.StepSeconds, dtI = _iPeriodSteps * Rig.StepSeconds;
        if (!(t == _commonAt))
        {
            // The wander both receivers share: one value at each instant, whichever receiver is sampled.
            double dtC = double.IsNaN(_commonAt) ? 1 : t - _commonAt;
            _ce = _cE.Next(_noise, dtC); _cn = _cN.Next(_noise, dtC); _cu = _cU.Next(_noise, dtC);
            _commonAt = t;
        }

        TractorFix tf = default;
        if (tractor)
        {
            var (ae, an, au) = Rig.TractorAntenna;
            ae += _noise.Gauss(s.PositionNoise) + _tE.Next(_noise, dtT) + _ce;
            an += _noise.Gauss(s.PositionNoise) + _tN.Next(_noise, dtT) + _cn;
            au += _noise.Gauss(2 * s.PositionNoise) + _tU.Next(_noise, dtT) + _cu;
            double heading = truth.Heading * 180 / Math.PI + _noise.Gauss(s.HeadingNoiseDeg);
            heading = (heading % 360 + 360) % 360;
            double was = s.WheelAngleSensor ? Rig.WheelDeg + _noise.Gauss(s.WheelAngleNoiseDeg) : double.NaN;
            tf = new TractorFix(t, cs, ae, an, au, Rig.Speed, heading,
                truth.RollDeg + s.RollBiasDeg + _noise.Gauss(s.RollNoiseDeg),
                truth.PitchDeg + _noise.Gauss(s.RollNoiseDeg),
                Rig.YawRate * 180 / Math.PI + _noise.Gauss(s.YawRateNoiseDegS), was, 4);
        }

        ImplementFix fi = default;
        bool hasImplement = false;
        if (implement && Rig.ImplementAntenna is { } a && !In(s.ImplementOutages, t))
        {
            bool imu = s.ImplementRoll && !In(s.ImplementRollOutages, t);
            double roll = imu ? a.Roll + _noise.Gauss(s.ImplementRollNoiseDeg) : double.NaN;
            double heading = imu ? ((a.Heading * 180 / Math.PI + _noise.Gauss(s.HeadingNoiseDeg)) % 360 + 360) % 360 : double.NaN;
            fi = new ImplementFix(t, cs,
                a.E + _noise.Gauss(s.PositionNoise) + _iE.Next(_noise, dtI) + _ce,
                a.N + _noise.Gauss(s.PositionNoise) + _iN.Next(_noise, dtI) + _cn,
                a.Up + _noise.Gauss(2 * s.PositionNoise) + _iU.Next(_noise, dtI) + _cu,
                roll, heading, 4, Rig.InWork);
            hasImplement = true;
        }
        return new SimFrame(t, tractor, tf, hasImplement, fi, truth);
    }

    /// <summary>The truth now.</summary>
    public Truth TruthNow()
    {
        var rig = Rig;
        var (roll, pitch) = rig.TractorAttitude;
        var (pinE, pinN) = rig.Pin;
        var work = rig.WorkingPoint;
        double iRoll = roll, iPitch = pitch, slip = 0, hitch = 0;
        if (rig.TrailedBodies > 0)
        {
            int last = rig.TrailedBodies - 1;
            (iRoll, iPitch) = rig.BodyAttitude(last);
            slip = rig.BodySlip(last);
            hitch = GuidePath.Wrap(rig.BodyHeading(last) - rig.Heading);
        }
        var wp = Path.Project(work.E, work.N);
        var pp = Path.Project(rig.E, rig.N);
        return new Truth(Time, rig.E, rig.N, rig.Heading, rig.Speed, rig.WheelDeg, CommandDeg,
            rig.RearSlip, rig.YawRate, rig.SteeringSlip, roll, pitch, pinE, pinN, work.E, work.N, work.Heading,
            iRoll, iPitch, slip, hitch, wp.Lateral, pp.Lateral, pp.Station, pp.Curvature);
    }
}

/// <summary>
/// The tractor-only baseline: Pure Pursuit on the tractor's rear axle, from its fix (the antenna taken back to the
/// ground through the roll and pitch, then to the axle) and its heading, with an integral of the distance off the line
/// (as the app's Pure Pursuit integral gain) so a crabbing tractor still holds its line on a side hill. Steers the
/// tractor on the line and lets the implement go where it goes: what the later phases have to beat.
/// </summary>
/// <param name="integralGain">Degrees of steering per metre-second off the line; 0 none.</param>
public sealed class PurePursuitSteerer(TractorSpec tractor, GuidePath path, double lookAheadSeconds = 1.4, double minLookAhead = 3.0,
    double integralGain = 0.8) : ISteerer
{
    private double _integral, _lastT = double.NaN;

    /// <summary>The rear axle's distance right of the line at the last fix, as the steerer measured it.</summary>
    public double LastOffLine { get; private set; }

    public double Steer(in SimFrame frame)
    {
        if (!frame.HasTractor) return 0;
        var f = frame.Tractor;
        double h = f.HeadingDeg * Math.PI / 180;
        var (de, dn, _) = GroundPoint.FromAntenna(h, f.RollDeg, f.PitchDeg, tractor.AntennaHeight);
        double ge = f.AntennaE + de, gn = f.AntennaN + dn;
        double fe = Math.Sin(h), fn = Math.Cos(h), re = Math.Cos(h), rn = -Math.Sin(h);
        double pe = ge - fe * tractor.AntennaAhead - re * tractor.AntennaRight;
        double pn = gn - fn * tractor.AntennaAhead - rn * tractor.AntennaRight;
        double look = Math.Max(minLookAhead, lookAheadSeconds * f.SpeedMs);
        var near = path.Project(pe, pn);
        var goal = path.At(near.Station + look);
        double angle = GuidePath.Wrap(Math.Atan2(goal.E - pe, goal.N - pn) - h);
        double dist = Math.Sqrt((goal.E - pe) * (goal.E - pe) + (goal.N - pn) * (goal.N - pn));
        double steer = Math.Atan(2 * tractor.Wheelbase * Math.Sin(angle) / Math.Max(0.5, dist)) * 180 / Math.PI;
        LastOffLine = near.Lateral;
        double dt = double.IsNaN(_lastT) ? 0 : f.T - _lastT;
        _lastT = f.T;
        if (integralGain > 0 && Math.Abs(near.Lateral) < 0.5 && f.SpeedMs > 1)
            _integral = Math.Clamp(_integral + near.Lateral * dt, -5 / integralGain, 5 / integralGain);
        steer -= integralGain * _integral;
        return Math.Clamp(steer, -tractor.MaxSteerDeg, tractor.MaxSteerDeg);
    }
}
