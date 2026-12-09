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
    /// <summary>The implement's distance off its line kept growing.</summary>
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
        SteerStop.GrowingError => "AutoSteer off: the implement kept moving further off its line",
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
/// The implement's distance off its line, kept growing (phase 8): a fault the planner can't correct (a broken hitch
/// measure, the implement sliding beyond anything modelled, a receiver drifting). Each second's largest distance is
/// compared with the last one's: <see cref="GrowingSeconds"/> seconds running each larger by at least
/// <see cref="MinGrowthM"/> and the distance now over <see cref="MinErrorM"/> is a stop. A bump comes back; this does
/// not. Pure; one thread.
/// </summary>
public sealed class GrowingErrorWatch
{
    public const double MinErrorM = 0.30;
    public const double MinGrowthM = 0.03;
    public const int GrowingSeconds = 4;

    private double _secondStart = double.NaN, _secondMax, _lastMax = double.NaN;
    private int _grown;

    public void Reset()
    {
        _secondStart = double.NaN; _lastMax = double.NaN; _grown = 0; _secondMax = 0;
    }

    /// <summary>One fix: the time and the implement's distance off its line (metres). True: a stop.</summary>
    public bool Add(double t, double offM)
    {
        if (!double.IsFinite(offM) || !double.IsFinite(t)) return false;
        double a = Math.Abs(offM);
        if (double.IsNaN(_secondStart) || t < _secondStart) { _secondStart = t; _secondMax = a; return false; }
        if (t - _secondStart < 1.0) { _secondMax = Math.Max(_secondMax, a); return false; }
        if (double.IsFinite(_lastMax) && _secondMax >= _lastMax + MinGrowthM) _grown++;
        else _grown = 0;
        _lastMax = _secondMax;
        _secondStart = t; _secondMax = a;
        return _grown >= GrowingSeconds && a >= MinErrorM;
    }
}
