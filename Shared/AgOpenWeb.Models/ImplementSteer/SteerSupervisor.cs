// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;

namespace AgOpenWeb.Models.ImplementSteer;

/// <summary>Why the implement steering turned AutoSteer off (phase 8): every one a failure the plan says is never
/// covered up. <see cref="None"/>: steering on.</summary>
public enum SteerStop : byte
{
    None,
    /// <summary>No implement fix for more than <see cref="ChainEstimator.ImplementLostSeconds"/>.</summary>
    ImplementFixLost,
    /// <summary>The implement's receiver is no longer RTK fixed.</summary>
    ImplementNotRtk,
    /// <summary>The tractor's receiver is no longer RTK fixed (or its position is held over an RTK loss).</summary>
    TractorNotRtk,
    /// <summary>The tractor's roll correction (dual antenna or IMU) stopped.</summary>
    TractorRollLost,
    /// <summary>A roll sensor fitted on the implement stopped reporting (never swapped for borrowed roll).</summary>
    ImplementRollLost,
    /// <summary>The planner failed twice running.</summary>
    SolverFailed,
    /// <summary>The wheels did not reach the angle asked for 2 s: a steering fault.</summary>
    SteeringFault,
    /// <summary>The implement went well off its line and did not come back (a runaway).</summary>
    GrowingError,
    /// <summary>The setting cannot steer with these settings (Stanley chosen, a measure missing).</summary>
    NotSetUp,
}

/// <summary>The stops in the operator's words (the toast and the log).</summary>
public static class SteerStops
{
    public static string Text(SteerStop stop, string? detail = null) => stop switch
    {
        SteerStop.ImplementFixLost => "AutoSteer off: the implement's GPS fix was lost",
        SteerStop.ImplementNotRtk => "AutoSteer off: the implement's GPS is no longer RTK fixed",
        SteerStop.TractorNotRtk => "AutoSteer off: steering for the implement needs the tractor's GPS RTK fixed",
        SteerStop.TractorRollLost => "AutoSteer off: the tractor's roll correction was lost (dual antenna or IMU)",
        SteerStop.ImplementRollLost => "AutoSteer off: the implement's roll sensor stopped reporting",
        SteerStop.SolverFailed => "AutoSteer off: steering for the implement could not plan twice running",
        SteerStop.SteeringFault => "AutoSteer off: the wheels did not follow the angle asked for 2 s - check the steering",
        SteerStop.GrowingError => "AutoSteer off: the implement went well off its line and did not come back",
        SteerStop.NotSetUp => "AutoSteer off: steering for the implement can't steer: " + (detail ?? "not set up"),
        _ => "",
    };
}

/// <summary>
/// The wheels against the angle asked (phase 8, "the steering does not reach its commanded angle for 2 s"): a steering
/// fault, reported as one, never learned from. The angle asked is followed through the steering's own response as the
/// planner models it (its dead time and its wheel speed), so a steering that answers as measured is never a fault; the
/// wheels more than <see cref="ToleranceDeg"/> from that for <see cref="Seconds"/> running is. Pure; one thread.
/// </summary>
public sealed class WheelFollowWatch
{
    public const double Seconds = 2.0;
    public const double ToleranceDeg = 3.0;
    /// <summary>Below this speed the tyres hold the wheels: not judged.</summary>
    public const double MinSpeedMs = 0.5;

    private double _expected = double.NaN, _lastT = double.NaN, _since = double.NaN;
    private readonly double[] _askedAt = new double[64], _askedDeg = new double[64];
    private int _head, _count;

    public double OffSeconds { get; private set; }

    public void Reset()
    {
        _expected = double.NaN; _lastT = double.NaN; _since = double.NaN; _count = 0; OffSeconds = 0;
    }

    /// <summary>One fix: the time, the angle asked then, the wheels' reading (NaN: no sensor, never a fault), the
    /// speed and the steering's response. True: a fault.</summary>
    public bool Add(double t, double askedDeg, double wheelDeg, double speedMs, in SteeringResponse steering, double maxSteerDeg)
    {
        if (!double.IsFinite(askedDeg)) return false;
        if (_count == _askedAt.Length) { _head = (_head + 1) % _askedAt.Length; _count--; }
        int k = (_head + _count) % _askedAt.Length;
        _askedAt[k] = t; _askedDeg[k] = askedDeg; _count++;
        if (!double.IsFinite(wheelDeg) || !double.IsFinite(t))
        {
            _since = double.NaN; OffSeconds = 0; _lastT = t;
            return false;
        }
        double dt = double.IsFinite(_lastT) ? Math.Clamp(t - _lastT, 0, 0.5) : 0;
        _lastT = t;
        // the angle asked one dead time ago, followed at the wheel speed
        double target = AskedAt(t - steering.DelayS);
        if (!double.IsFinite(_expected)) _expected = wheelDeg;
        double step = steering.RateDegS * dt;
        _expected += Math.Clamp(target - _expected, -step, step);
        double clampedAsked = Math.Clamp(_expected, -maxSteerDeg, maxSteerDeg);
        bool off = Math.Abs(wheelDeg - clampedAsked) > ToleranceDeg && Math.Abs(speedMs) >= MinSpeedMs;
        if (!off) { _since = double.NaN; OffSeconds = 0; return false; }
        if (double.IsNaN(_since)) _since = t;
        OffSeconds = t - _since;
        return OffSeconds >= Seconds;
    }

    private double AskedAt(double t)
    {
        double cmd = double.NaN;
        for (int k = _count - 1; k >= 0; k--)
        {
            int i = (_head + k) % _askedAt.Length;
            cmd = _askedDeg[i];
            if (_askedAt[i] <= t) return cmd;
        }
        return cmd;
    }
}

/// <summary>
/// The implement run away from its line (phase 8): a fault the planner can't correct (the steering turning the wrong
/// way, wheels that do not answer with no sensor to tell, a broken hitch measure, the implement sliding beyond anything
/// modelled, a receiver drifting). Each fix gives two numbers: how much further off the line the implement is than the
/// plan expected, and its distance off the line itself. A second in which the implement was at least
/// <see cref="StopAtM"/> off its line, at least <see cref="PastPlanM"/> further off than planned, and no nearer than the
/// second before (by <see cref="ComeBackM"/>) counts; <see cref="Seconds"/> of them running is a stop. A bump comes back;
/// the implement dragged inside a bend or cutting a corner is where the plan said it would be, or comes back; a runaway
/// does neither. These are a runaway's numbers, not a precision limit: at 0.3 m and 4 s of 3 cm more each the realistic
/// simulator's bends took AutoSteer off (T, 11 Dec 2026, "still way way too sensitive"), and tractor-only guidance never
/// takes AutoSteer off for the implement at all. Steered the wrong way the implement is past 1 m within seconds.
/// Pure; one thread.
/// </summary>
public sealed class GrowingErrorWatch
{
    /// <summary>Near the line: coming onto it ends once the implement is this close (not a stop threshold).</summary>
    public const double MinErrorM = 0.30;
    /// <summary>The implement this far off its line, at least, before it can be a runaway, metres.</summary>
    public const double StopAtM = 1.0;
    /// <summary>And this much further off than the plan expected, metres.</summary>
    public const double PastPlanM = 0.5;
    /// <summary>A second this much nearer than the one before is the implement coming back, metres.</summary>
    public const double ComeBackM = 0.05;
    /// <summary>Seconds running far off and not coming back: a stop.</summary>
    public const int Seconds = 5;

    private double _secondStart = double.NaN, _secondMax, _secondOff, _lastMax = double.NaN;
    private int _away;

    public void Reset()
    {
        _secondStart = double.NaN; _lastMax = double.NaN; _away = 0; _secondMax = 0; _secondOff = 0;
    }

    /// <summary>One fix: the time, how much further off its line the implement is than planned, and its distance off
    /// the line (metres; NaN: the first is the distance too). True: a stop.</summary>
    public bool Add(double t, double pastPlanM, double offM = double.NaN)
    {
        if (!double.IsFinite(pastPlanM) || !double.IsFinite(t)) return false;
        double a = Math.Abs(pastPlanM);
        double off = double.IsFinite(offM) ? Math.Abs(offM) : a;
        if (double.IsNaN(_secondStart) || t < _secondStart) { _secondStart = t; _secondMax = a; _secondOff = off; return false; }
        if (t - _secondStart < 1.0) { _secondMax = Math.Max(_secondMax, a); _secondOff = Math.Max(_secondOff, off); return false; }
        bool far = _secondMax >= PastPlanM && _secondOff >= StopAtM;
        bool notBack = !double.IsFinite(_lastMax) || _secondMax > _lastMax - ComeBackM;
        _away = far && notBack ? _away + 1 : 0;
        _lastMax = _secondMax;
        _secondStart = t; _secondMax = a; _secondOff = off;
        return _away >= Seconds;
    }
}
