// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;

namespace AgOpenWeb.Models.ImplementSteer;

/// <summary>
/// The tractor's steering slip η: does it turn as much as its wheels say? The measured yaw rate (the IMU's or the dual
/// antennas') against what the measured wheel angle (the sensor's, never the command, so a slow valve is not taken for
/// loose ground) gives on the kinematic bicycle: η = r / (v tan δ / L). 1 turns as the wheels say; 0.8 a fifth less
/// (loose ground). Measured only in a turn that can be read: the wheels asking at least
/// <see cref="MinKinematicYawDegS"/> and the tractor turning that fast, at <see cref="MinSpeed"/> or faster (on a side
/// hill the wheels hold a straight line turned a little uphill, and that is no steering slip), with the wheels held
/// within <see cref="SteadyWheelDegS"/> for <see cref="SteadySeconds"/> (the tractor's yaw answers its wheels late, so a
/// turn being steered into or out of reads short or long). Smoothed over <see cref="SmoothSeconds"/> of the receiver's
/// own time, and held on straights. One thread (its caller's); nothing allocated.
/// </summary>
public sealed class SteeringSlipEstimator
{
    /// <summary>A turn slower than this, by the wheels, is not read (the yaw rate's noise would be most of it).</summary>
    public const double MinKinematicYawDegS = 1.5;
    public const double MinSpeed = 1.0;
    /// <summary>The smoothing's time constant. Simulator-only value.</summary>
    public const double SmoothSeconds = 2.5;
    /// <summary>A reading outside these is no reading (a wheel angle sensor gone wrong is reported elsewhere).</summary>
    public const double MinEta = 0.3, MaxEta = 1.5;
    /// <summary>A gap longer than this between two readings starts the smoothing afresh from the value held.</summary>
    public const double MaxGapSeconds = 1.0;

    /// <summary>The wheels steady: turning slower than this (degrees a second) for this long. Simulator-only values.</summary>
    public const double SteadyWheelDegS = 1.5, SteadySeconds = 1.5;

    /// <summary>The wheel's rate is taken over at least this long (a sensor's noise over one 50 Hz fix is a rate of its
    /// own).</summary>
    public const double RateSeconds = 0.2;

    private double _lastT = double.NaN, _refT = double.NaN, _refWheel = double.NaN, _wheelRate, _steadyFor;
    private double _readSeconds;

    /// <summary>The steering slip: 1 until the first readable turn, then the last one's, held on straights.</summary>
    public double Eta { get; private set; } = 1.0;

    /// <summary>Whether the last fix was read (a turn), not held.</summary>
    public bool Measuring { get; private set; }

    /// <summary>Seconds of readable turns so far.</summary>
    public double SecondsRead => _readSeconds;

    public void Reset()
    {
        Eta = 1.0;
        Measuring = false;
        _lastT = _refT = _refWheel = double.NaN;
        _wheelRate = _steadyFor = 0;
        _readSeconds = 0;
    }

    /// <summary>One tractor fix: its receiver time (s), speed (m/s), the wheel angle sensor's reading (degrees, NaN with
    /// none), the measured yaw rate (degrees a second, + right) and the wheelbase.</summary>
    public void Add(double t, double speed, double wheelDeg, double yawRateDegS, double wheelbase)
    {
        double dt = t - _lastT;
        bool gap = !(dt > 0) || dt > MaxGapSeconds;
        _lastT = t;
        Measuring = false;
        // how fast the wheels are turning (over RateSeconds at least), and for how long they have been steady
        if (gap || !double.IsFinite(wheelDeg) || !double.IsFinite(_refWheel))
        {
            _wheelRate = 0;
            _steadyFor = 0;
            _refT = t;
            _refWheel = wheelDeg;
        }
        else
        {
            if (t - _refT >= RateSeconds)
            {
                _wheelRate = (wheelDeg - _refWheel) / (t - _refT);
                _refT = t;
                _refWheel = wheelDeg;
            }
            _steadyFor = Math.Abs(_wheelRate) < SteadyWheelDegS ? _steadyFor + dt : 0;
        }
        if (!double.IsFinite(wheelDeg) || !double.IsFinite(yawRateDegS) || !double.IsFinite(speed) || !(wheelbase > 0)
            || speed < MinSpeed || _steadyFor < SteadySeconds)
            return;
        double kin = speed * Math.Tan(wheelDeg * Math.PI / 180) / wheelbase * 180 / Math.PI;
        // the tractor turning too, not only its wheels: on a side hill the wheels hold a straight line turned uphill
        // (the front axle crabs), and that is no steering slip
        if (Math.Abs(kin) < MinKinematicYawDegS || Math.Abs(yawRateDegS) < MinKinematicYawDegS) return;
        double ratio = yawRateDegS / kin;
        if (!(ratio >= MinEta && ratio <= MaxEta)) return;
        Measuring = true;
        if (gap) dt = 0.1;
        _readSeconds += dt;
        // the first seconds of reading are their mean, then a time constant: the first turn is not pulled from 1
        double a = Math.Max(dt / _readSeconds, 1 - Math.Exp(-dt / SmoothSeconds));
        Eta += (ratio - Eta) * Math.Min(1, a);
    }
}
