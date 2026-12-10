// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;

namespace AgOpenWeb.Models.ImplementSteer;

/// <summary>
/// What the stronger learning (phase 11, <see cref="SparseGp"/>) is given about one moment of the implement's work: the
/// plan's features of the learned correction, each scaled so a typical change is about 1. The implement's cross slope,
/// the grade, the pull in a curve (v² κ) and the curve itself, the speed, and the steering slip η (loose ground). The
/// cross slope's and the grade's rates of change were tried too and left out: on the slide simulator they made the
/// steering no better anywhere. The joint angle
/// the plan lists is left out on purpose: in loose ground the implement's slide is what swings it, so learned from it
/// the model would read its own slide back (the slide simulator's sandy strip: a joint angle fits the slip half again as
/// well as the curve, and has nothing to say ahead); the curve it is pulled round says how it is pulled.
///
/// <para>The curve is the tractor's while the implement is where it is: in the planner's preview it is the line's a
/// pivot-to-implement length ahead of the implement's point. Pure.</para>
/// </summary>
public static class SlipFeatures
{
    public const int Count = 6;

    /// <summary>The scale each feature is divided by: sin(cross slope) 0.05 (3°), sin(grade) 0.03, v² κ 0.4 m/s², κ
    /// 0.02 /m (a 50 m bend), the speed 1.5 m/s, η − 1 0.1.</summary>
    public static readonly double[] Scales = [0.05, 0.03, 0.4, 0.02, 1.5, 0.1];

    /// <summary>Fills <paramref name="x"/> (scaled): the implement's roll and the pitch (degrees, + right side down, + nose
    /// up), the tractor's curvature (1/m, + right), the speed (m/s) and η. A value that is no number counts as 0 (η: 1).</summary>
    public static void Fill(Span<double> x, double implementRollDeg, double pitchDeg, double curvature, double speed, double eta)
    {
        static double F(double v) => double.IsFinite(v) ? v : 0;
        double v = F(speed), k = F(curvature);
        x[0] = Math.Sin(F(implementRollDeg) * Math.PI / 180) / Scales[0];
        x[1] = Math.Sin(F(pitchDeg) * Math.PI / 180) / Scales[1];
        x[2] = v * v * k / Scales[2];
        x[3] = k / Scales[3];
        x[4] = v / Scales[4];
        x[5] = (double.IsFinite(eta) && eta > 0.2 ? eta - 1 : 0) / Scales[5];
    }

    /// <summary>The part of the field the moment is in, for "used only where it out-scores the linear model": straight or
    /// curved (a bend tighter than 100 m), level or on a side hill (over 2°). 0 to <see cref="Regions"/> − 1.</summary>
    public static int Region(ReadOnlySpan<double> x)
    {
        bool curved = Math.Abs(x[3] * Scales[3]) > 0.01;
        bool slope = Math.Abs(x[0] * Scales[0]) > 0.035;
        return (curved ? 2 : 0) + (slope ? 1 : 0);
    }

    public const int Regions = 4;

    /// <summary>The regions' names, for the log and the screen.</summary>
    public static readonly string[] RegionNames = ["straight, level", "straight, side hill", "curve, level", "curve, side hill"];
}
