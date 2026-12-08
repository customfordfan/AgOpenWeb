// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;

namespace AgOpenWeb.Models.ImplementSteer;

/// <summary>
/// The tractor's steering slip η: does it turn as much as its wheels say? The measured yaw rate (the IMU's or the dual
/// antennas') against what the measured wheel angle (the sensor's, never the command, so a slow valve is not taken for
/// loose ground) gives on the kinematic bicycle: η = r / (v tan δ / L). 1 turns as the wheels say; 0.8 a fifth less
/// (loose ground). The tractor's yaw answers its wheels over the tyres' relaxation length, so the wheels' yaw is taken
/// late by as much (<see cref="YawLagMetres"/> of travel, a first-order lag) and a turn being steered into or out of
/// reads as a steady one: the wheels need not be held, and a tractor steered all the time (the implement planner's)
/// is read too. Read where the lagged wheels ask at least <see cref="MinKinematicYawDegS"/> and the tractor turns that
/// fast, at <see cref="MinSpeed"/> or faster (on a side hill the wheels hold a straight line turned a little uphill,
/// and that is no steering slip), as a regression over <see cref="SmoothSeconds"/> of the receiver's own time (the
/// sum of yaw times wheels' yaw over the sum of the wheels' yaw squared: a big turn counts more than a small one, whose
/// noise is more of it). Held on straights. One thread (its caller's); nothing allocated.
/// </summary>
public sealed class SteeringSlipEstimator
{
    /// <summary>A turn slower than this, by the wheels, is not read (the yaw rate's noise would be most of it).</summary>
    public const double MinKinematicYawDegS = 1.5;
    public const double MinSpeed = 1.0;
    /// <summary>The smoothing's time constant. Simulator-only value.</summary>
    public const double SmoothSeconds = 1.5;
    /// <summary>A reading outside these is no reading (a wheel angle sensor gone wrong is reported elsewhere).</summary>
    public const double MinEta = 0.3, MaxEta = 1.5;
    /// <summary>A gap longer than this between two readings starts the smoothing afresh from the value held.</summary>
    public const double MaxGapSeconds = 1.0;

    /// <summary>How far the tractor goes before its yaw answers its wheels (the tyres' relaxation length).
    /// Simulator-only value.</summary>
    public const double YawLagMetres = 0.6;

    /// <summary>A reading counts half where the wheels ask this share more or less than the lagged yaw (a turn being
    /// steered into or out of). Simulator-only value.</summary>
    public const double TransitionShare = 0.25;

    private double _lastT = double.NaN, _kinLag = double.NaN, _sumYK, _sumKK;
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
        _lastT = _kinLag = double.NaN;
        _sumYK = _sumKK = 0;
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
        if (!double.IsFinite(wheelDeg) || !double.IsFinite(speed) || !(wheelbase > 0) || speed < MinSpeed)
        {
            _kinLag = double.NaN;
            return;
        }
        // the yaw the wheels ask for, taken late as the tractor's yaw answers them
        double kin = speed * Math.Tan(wheelDeg * Math.PI / 180) / wheelbase * 180 / Math.PI;
        if (gap || !double.IsFinite(_kinLag)) _kinLag = kin;
        else _kinLag += (kin - _kinLag) * (1 - Math.Exp(-dt * speed / YawLagMetres));
        if (!double.IsFinite(yawRateDegS)) return;
        // the tractor turning too, not only its wheels: on a side hill the wheels hold a straight line turned uphill
        // (the front axle crabs), and that is no steering slip
        if (Math.Abs(_kinLag) < MinKinematicYawDegS || Math.Abs(yawRateDegS) < MinKinematicYawDegS) return;
        double ratio = yawRateDegS / _kinLag;
        if (!(ratio >= MinEta && ratio <= MaxEta)) return;
        Measuring = true;
        if (gap) dt = 0.1;
        _readSeconds += dt;
        // the first seconds of reading are their sums, then a time constant: the first turn is not pulled from 1
        // a turn being steered into or out of counts less: the lag is the tyres' only, so the less the wheels have
        // moved within it the surer the reading
        double moving = (kin - _kinLag) / (TransitionShare * Math.Abs(_kinLag));
        double w = dt / (1 + moving * moving);
        double keep = _readSeconds <= SmoothSeconds ? 1 : Math.Exp(-dt / SmoothSeconds);
        _sumYK = _sumYK * keep + yawRateDegS * _kinLag * w;
        _sumKK = _sumKK * keep + _kinLag * _kinLag * w;
        double eta = _sumYK / _sumKK;
        if (eta >= MinEta && eta <= MaxEta) Eta = eta;
    }
}
