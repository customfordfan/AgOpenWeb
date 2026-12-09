// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

namespace AgOpenWeb.SlideSimulator;

/// <summary>What is fitted and how it reads: the two receivers' rates, the tractor's roll correction, an implement roll
/// sensor or none, a wheel angle sensor, and their noise. Every noise comes from <see cref="Seed"/>: one seed, one run.</summary>
public sealed record SensorSpec
{
    /// <summary>The tractor's receiver, fixes a second (10, 20, 50 or any other).</summary>
    public double TractorHz { get; init; } = 10;
    /// <summary>The implement's receiver, fixes a second.</summary>
    public double ImplementHz { get; init; } = 10;
    /// <summary>Dual antennas on the tractor: a heading from the receiver ($PAOGI); otherwise the IMU's.</summary>
    public bool TractorDual { get; init; } = true;
    /// <summary>A roll sensor on the implement (its IMU or a dual receiver); none: its roll is not sent.</summary>
    public bool ImplementRoll { get; init; } = true;
    /// <summary>A wheel angle sensor on the tractor.</summary>
    public bool WheelAngleSensor { get; init; } = true;

    /// <summary>RTK position noise: white, and a slow wander (Gauss-Markov, a minute long), each per axis, metres.
    /// The white part is each receiver's own (its multipath, its tracking).</summary>
    public double PositionNoise { get; init; } = 0.006;
    /// <summary>The wander's whole size, each receiver. Both receivers take their corrections from one source (the only
    /// set-up supported), so most of it is the same on both (the base's own error, the atmosphere between): the part
    /// that is each receiver's own is <see cref="OwnWander"/>, the rest common to both.</summary>
    public double PositionWander { get; init; } = 0.008;
    /// <summary>The part of the wander each receiver has of its own, metres (no more than <see cref="PositionWander"/>).
    /// Simulator-only: an estimate for two receivers a few metres apart on one base, not measured.</summary>
    public double OwnWander { get; init; } = 0.003;
    public double HeadingNoiseDeg { get; init; } = 0.1;
    public double RollNoiseDeg { get; init; } = 0.08;
    public double RollBiasDeg { get; init; }
    public double ImplementRollNoiseDeg { get; init; } = 0.12;
    public double YawRateNoiseDegS { get; init; } = 0.2;
    public double WheelAngleNoiseDeg { get; init; } = 0.1;

    /// <summary>Spells with no implement fix (seconds from the start, from and to): the board's sky lost, a cable.</summary>
    public (double From, double To)[] ImplementOutages { get; init; } = Array.Empty<(double, double)>();
    /// <summary>Spells with the implement's roll sensor silent (a fitted sensor that stops).</summary>
    public (double From, double To)[] ImplementRollOutages { get; init; } = Array.Empty<(double, double)>();

    public int Seed { get; init; } = 1;
    /// <summary>Seconds from a fix's instant to its arrival at the steering (the receiver's solve and the link); the fix
    /// keeps its own instant and time of day. 0: at once.</summary>
    public double LatencySeconds { get; init; }
    /// <summary>Up to this many seconds more, at random for each fix (a link that holds packets back); fixes still
    /// arrive in order.</summary>
    public double JitterSeconds { get; init; }
}

/// <summary>Seeded noise, nothing allocated per draw.</summary>
public sealed class Noise(int seed)
{
    private readonly Random _rng = new(seed);
    private double _spare;
    private bool _hasSpare;

    /// <summary>A uniform draw in [0, 1).</summary>
    public double Uniform() => _rng.NextDouble();

    /// <summary>A normal draw, mean 0, standard deviation <paramref name="sigma"/>.</summary>
    public double Gauss(double sigma)
    {
        if (sigma <= 0) return 0;
        if (_hasSpare) { _hasSpare = false; return _spare * sigma; }
        double u1 = 1.0 - _rng.NextDouble(), u2 = _rng.NextDouble();
        double m = Math.Sqrt(-2 * Math.Log(u1));
        _spare = m * Math.Sin(2 * Math.PI * u2);
        _hasSpare = true;
        return m * Math.Cos(2 * Math.PI * u2) * sigma;
    }
}

/// <summary>A slow wander (first-order Gauss-Markov): steady standard deviation <paramref name="sigma"/>, correlation
/// time <paramref name="tau"/> seconds.</summary>
public struct Wander(double sigma, double tau)
{
    public double Value;

    public double Next(Noise noise, double dt)
    {
        if (sigma <= 0) return 0;
        double a = Math.Exp(-dt / tau);
        Value = a * Value + noise.Gauss(sigma * Math.Sqrt(1 - a * a));
        return Value;
    }
}
