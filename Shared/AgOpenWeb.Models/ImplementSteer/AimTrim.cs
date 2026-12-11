// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;

namespace AgOpenWeb.Models.ImplementSteer;

/// <summary>
/// The steady miss the planner leaves round a bend, taken back (fork only, 11 Dec 2026). The planner aims the working
/// point at its line through a model of the tractor, the steering and the implement; round a bend the model is a little
/// off the machine (the slips change with the bend), and the working point runs that far beside its line for as long as
/// the bend lasts. The estimator measures it there; this learns it as a share of the bend: the miss over the line's
/// curvature, a gain in square metres (<see cref="Gain"/>), so the aim is shifted by gain × curvature
/// (<see cref="LinePreview.TrimAt"/>): nothing on a straight, the most on the tightest bend, ready as the next bend
/// starts, and gone as it ends (a shift of the aim held over from a bend swung the drill off the straight after it).
/// <para>Learned only on a line (not a path planned for the tractor), round a bend tighter than
/// <see cref="MinCurvature"/>, with the working point near its line and moving; a tight bend teaches it quicker than a
/// gentle one, where a miss of the receivers' noise over a small curvature is a large gain. One thread: its owner's.</para>
/// </summary>
public sealed class AimTrim
{
    /// <summary>A miss held over this many metres of travel round a tight bend is taken back whole.</summary>
    public double IntegralMetres { get; init; } = 25;
    /// <summary>The most the aim is shifted, metres.</summary>
    public double MaxM { get; init; } = 0.3;
    /// <summary>A miss bigger than this is a working point still coming onto its line: not learned from.</summary>
    public double GateM { get; init; } = 0.3;
    /// <summary>Slower than this (m/s) nothing is learned.</summary>
    public double MinSpeed { get; init; } = 0.5;
    /// <summary>Round a bend gentler than this (1/m: 300 m) nothing is learned.</summary>
    public double MinCurvature { get; init; } = 1.0 / 300;
    /// <summary>A bend this tight (1/m: 50 m) or tighter teaches at the full rate; a gentler one by its curvature's
    /// square share.</summary>
    public double FullCurvature { get; init; } = 1.0 / 50;
    /// <summary>The largest gain, square metres: <see cref="MaxM"/> on a 25 m bend.</summary>
    public double MaxGain { get; init; } = 7.5;

    /// <summary>The miss per unit of curvature taken back, square metres (the aim's shift is this times the curvature).</summary>
    public double Gain { get; private set; }

    /// <summary>A bend is steady where the line's curvature this far behind and ahead of the working point is within
    /// <see cref="SteadyShare"/> of its own: only there is a miss learned from (where a bend starts or ends the working
    /// point swings for a few metres, as the plan expects, and learned as a miss it pulled the drill inside).</summary>
    public const double SteadyMetres = 10;
    /// <summary>See <see cref="SteadyMetres"/>.</summary>
    public const double SteadyShare = 0.25;

    public void Reset() => Gain = 0;

    /// <summary>One fix: <paramref name="miss"/> is the working point's distance right of its target now (metres),
    /// <paramref name="curvature"/> the line's there (1/m, signed as the line's), <paramref name="dt"/> the seconds
    /// since the last fix, <paramref name="speedMs"/> the speed. Returns the gain.</summary>
    public double Update(double miss, double curvature, double dt, double speedMs)
    {
        if (!(dt > 0) || dt > 1 || !double.IsFinite(miss) || !double.IsFinite(curvature)) return Gain;
        double k = Math.Abs(curvature);
        if (k < MinCurvature || Math.Abs(speedMs) < MinSpeed || Math.Abs(miss) > GateM) return Gain;
        double rate = Math.Abs(speedMs) * dt / IntegralMetres * Math.Min(1, k * k / (FullCurvature * FullCurvature));
        Gain = Math.Clamp(Gain - miss / curvature * rate, -MaxGain, MaxGain);
        return Gain;
    }
}
