// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using System.Globalization;
using System.Text;

namespace AgOpenWeb.Services.AutoSteer;

/// <summary>
/// Finds a steering runaway: AutoSteer on, the motor driving, and the wheels turning AWAY from
/// the angle the module is told to steer to. A correct loop always closes the gap, so that is
/// positive feedback: the motor wired the other way round, or the wheel angle sensor reading the
/// other way (Invert Motor / Invert WAS not set, the steer wizard skipped), and the wheels go to
/// the lock in a fraction of a second. Not in AgOpenGPS, which steers on.
/// <para>
/// Judged on the module's reported angle (PGN 253) against the set point sent (PGN 254), over
/// the last <see cref="WindowS"/>: the wheels moved at least <see cref="AwayDeg"/> further from
/// the set point, the gap grew as much, and the wheels were on the same side of the set point
/// all the while, at least <see cref="MinErrorDeg"/> from it at the end. A runaway never crosses
/// the set point; an overshoot does, so after a crossing the movement away has to last the whole
/// window (an overshoot comes back before that). A set point that moves while the wheels stand
/// still does not count.
/// </para>
/// <para>
/// Fork: it also keeps how long, in all, the wheels have followed the set point
/// (<see cref="HasSteeredWell"/>). Wired the wrong way round the loop never holds the wheels
/// there, so a runaway after that is the wheels pushed away (a bump, a hand on the wheel, a
/// loose wheel angle sensor), and the message must not send the operator to Invert Motor: on a
/// tractor in an olive grove (2026-12-04) the wheels moved away as it tipped 9° beside a tree,
/// after an hour of good steering, and the message said to check the motor and WAS direction.
/// When it fires it keeps its last <see cref="LookBackS"/> of readings (<see cref="LastTrace"/>)
/// for the log: a bug report had only the two angles of the last one.
/// </para>
/// </summary>
public sealed class SteerRunawayDetector
{
    /// <summary>The time the movement is judged over.</summary>
    public const double WindowS = 0.3;
    /// <summary>How far the wheels must have moved away from the set point within the window.</summary>
    public const double AwayDeg = 1.5;
    /// <summary>How far from the set point the wheels must be.</summary>
    public const double MinErrorDeg = 4.0;
    /// <summary>A crossing of the set point this recent makes it an overshoot until the
    /// movement away has lasted a whole <see cref="WindowS"/>.</summary>
    public const double LookBackS = 0.6;
    /// <summary>How near the set point the wheels must be for the time to count as steering well.</summary>
    public const double WellErrorDeg = 2.0;
    /// <summary>How long, in all, the wheels must have followed the set point for
    /// <see cref="HasSteeredWell"/>.</summary>
    public const double SteeredWellS = 10.0;
    /// <summary>A longer wait between two readings is not counted as steering.</summary>
    public const double MaxGapS = 0.5;

    private const int Capacity = 128;  // LookBackS at up to 200 Hz
    private readonly double[] _t = new double[Capacity];
    private readonly double[] _actual = new double[Capacity];
    private readonly double[] _setPoint = new double[Capacity];
    private readonly int[] _pwm = new int[Capacity];
    private int _head, _count;
    private double _lastS = double.NaN;
    private double _wellS;

    /// <summary>The angles when the runaway was found (for the message).</summary>
    public double LastActualDeg { get; private set; }
    public double LastSetPointDeg { get; private set; }

    /// <summary>The readings of the last <see cref="LookBackS"/> before the runaway was found,
    /// oldest first: the seconds before it, the wheels and the set point, and the PWM.</summary>
    public string LastTrace { get; private set; } = "";

    /// <summary>Whether the wheels had followed the set point for <see cref="SteeredWellS"/>
    /// when the runaway was found.</summary>
    public bool HadSteeredWell { get; private set; }

    /// <summary>The wheels have been within <see cref="WellErrorDeg"/> of the set point for
    /// <see cref="SteeredWellS"/> in all, since <see cref="ForgetSteering"/> or the last runaway.
    /// A motor or WAS the wrong way round runs away within a second of every engage, so it
    /// never gets here.</summary>
    public bool HasSteeredWell => _wellS >= SteeredWellS;

    /// <summary>Starts the judging again (AutoSteer off, paused, the motor not driving). What
    /// the wheels did before still counts for <see cref="HasSteeredWell"/>.</summary>
    public void Reset() { _count = 0; _lastS = double.NaN; }

    /// <summary>The steering is set up anew (Invert Motor or Invert WAS changed): the time
    /// steered well before it says nothing about it now.</summary>
    public void ForgetSteering() => _wellS = 0;

    /// <summary>
    /// Adds the module's reading at <paramref name="tS"/> seconds (any steady clock), with the
    /// module's PWM when known (for the trace only). Returns true when the wheels are running
    /// away; the history then starts again.
    /// </summary>
    public bool Add(double tS, double actualDeg, double setPointDeg, int pwm = -1)
    {
        if (double.IsNaN(actualDeg) || double.IsNaN(setPointDeg)) { Reset(); return false; }
        _head = (_head + 1) % Capacity;
        _t[_head] = tS; _actual[_head] = actualDeg; _setPoint[_head] = setPointDeg; _pwm[_head] = pwm;
        if (_count < Capacity) _count++;

        double err = actualDeg - setPointDeg;
        if (!double.IsNaN(_lastS) && tS > _lastS && tS - _lastS <= MaxGapS && Math.Abs(err) < WellErrorDeg)
            _wellS += tS - _lastS;
        _lastS = tS;
        if (Math.Abs(err) < MinErrorDeg) return false;
        double side = Math.Sign(err);

        // How far back the wheels have been on this side of the set point. A runaway never
        // crosses it (it drives away from it); an overshoot comes from the other side, so after
        // a crossing in the last LookBackS the movement away must last a whole window.
        int same = 0;
        bool crossed = false;
        for (int k = 1; k < _count; k++)
        {
            int i = (_head - k + Capacity) % Capacity;
            double dt = tS - _t[i];
            if (dt < 0 || dt > LookBackS) break;
            if (Math.Sign(_actual[i] - _setPoint[i]) != side) { crossed = true; break; }
            same = k;
        }

        for (int k = 1; k <= same; k++)
        {
            int i = (_head - k + Capacity) % Capacity;
            double dt = tS - _t[i];
            if (dt > WindowS && !crossed) break;
            if (crossed && dt < WindowS) continue;
            double e = _actual[i] - _setPoint[i];
            double away = (actualDeg - _actual[i]) * side;
            double grew = Math.Abs(err) - Math.Abs(e);
            if (away >= AwayDeg && grew >= AwayDeg)
            {
                LastActualDeg = actualDeg; LastSetPointDeg = setPointDeg;
                LastTrace = Trace(tS);
                HadSteeredWell = HasSteeredWell;
                // Its moments near the set point before each runaway must not add up: a motor
                // the wrong way round would be told as pushed after enough engages.
                _wellS = 0;
                Reset();
                return true;
            }
        }
        return false;
    }

    /// <summary>The readings of the last <see cref="LookBackS"/> up to <paramref name="tS"/>,
    /// oldest first: "-0.30 s -1.2/-1.0 PWM 45".</summary>
    private string Trace(double tS)
    {
        var ci = CultureInfo.InvariantCulture;
        int n = 0;
        while (n < _count - 1)
        {
            int i = (_head - (n + 1) + Capacity) % Capacity;
            double dt = tS - _t[i];
            if (dt < 0 || dt > LookBackS) break;
            n++;
        }
        var sb = new StringBuilder();
        for (int k = n; k >= 0; k--)
        {
            int i = (_head - k + Capacity) % Capacity;
            if (sb.Length > 0) sb.Append(", ");
            sb.Append((_t[i] - tS).ToString("0.00", ci)).Append(" s ")
              .Append(_actual[i].ToString("0.0", ci)).Append('/')
              .Append(_setPoint[i].ToString("0.0", ci));
            if (_pwm[i] >= 0) sb.Append(" PWM ").Append(_pwm[i].ToString(ci));
        }
        return sb.ToString();
    }
}
