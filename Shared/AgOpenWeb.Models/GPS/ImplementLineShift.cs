// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;

namespace AgOpenWeb.Models.GPS;

/// <summary>
/// How far to move the tractor's line so a trailed implement works on the pass (fork only; Network IO › Implement GPS ›
/// <i>Move the line so the implement stays on it</i>, off by default). The model of a trailed implement follows the
/// pin and never slides; on a slope a trailed drill slides downhill, and its own GPS measures by how much: the real
/// implement against the model's (<see cref="ImplementGpsPose.AcrossM"/>). This takes that slip, averaged over the
/// last <see cref="AverageM"/> metres driven, and moves the tractor's line the other way by as much: the model's
/// implement then runs that far uphill of the pass and the real one on it.
///
/// <para><b>Why it does not oscillate.</b> What it measures is the real implement against the model's, and both follow
/// the tractor alike: when the line moves, the two move together and the slip measured stays what it was. The line's
/// shift is not fed back into what it is made from, as it would be if the tractor steered the implement's own
/// distance from the pass (the trailer's lag in that loop makes it swing). Only the model's own error in a bend feeds
/// back, a few per cent of a change that is itself slow.</para>
///
/// <para><b>Limits.</b> At most <see cref="MaxShiftM"/> either way, changed by at most <see cref="RatePerM"/> for each
/// metre driven, so the wheels are never jerked and nothing changes while the tractor stands. A slip is taken only on
/// a pass (not in a U-turn, not on a way onto the line, not backing), and only from a measure the caller trusts (both
/// receivers RTK fixed, the same instant, the implement in work, moving, nearly behind the tractor). With none for
/// <see cref="HoldM"/> metres the shift goes back to 0 at the same rate. A new pass (a U-turn, a lateral move, another
/// line, the other way) starts again from 0: driven the other way, a slope's slip is on the other side.</para>
///
/// <para>Two shifts are kept: <see cref="WouldM"/>, what the line would be moved by (always worked out, for the file,
/// so a day's work with the option off shows what it would have done), and <see cref="ShiftM"/>, what it is moved by:
/// <see cref="WouldM"/> with the option on, 0 with it off, reached at the same rate either way, so switching the option
/// with AutoSteer on eases the line across. Plain numbers: no clock, no allocation; the caller steps it once per
/// tractor fix.</para>
///
/// <para>Made for a tester's no-till drill (3 m, trailed, a GPS on it since 1 Dec 2026). On his Eucaliptal sowing of
/// 3 Dec 2026 (72 minutes of straight passes, AutoSteer on, both receivers RTK fixed) the drill worked 5.1 cm left of
/// the model on average, 90 % of the time between 12.9 cm left and 3.1 cm right, 15.5 % of the time more than 10 cm
/// off; replayed with this shift (10 m average) the same day reads 0.8 cm left, between 8.0 left and 5.4 right, 3.9 %
/// over 10 cm.</para>
/// </summary>
public sealed class ImplementLineShift
{
    /// <summary>The slip is averaged over about this many metres driven (an average weighted by distance).</summary>
    public const double AverageM = 10.0;

    /// <summary>The line is never moved further than this either way.</summary>
    public const double MaxShiftM = 0.20;

    /// <summary>The line moves by at most this much for each metre driven (2 cm a metre: 4 cm a second at 7 km/h).</summary>
    public const double RatePerM = 0.02;

    /// <summary>With no measure for this far, the shift is let go (eased back to 0).</summary>
    public const double HoldM = 10.0;

    /// <summary>A slip measured further than this is a fault (a wrong measure, a receiver jumping), not a slope.</summary>
    public const double MaxSlipM = 0.50;

    /// <summary>A step longer than this between two fixes is a jump (a gap in the fixes, the field moved): the pass is
    /// taken as new.</summary>
    public const double MaxStepM = 5.0;

    private object? _passKey;
    private bool _onPass;

    /// <summary>The implement's slip averaged over the pass so far, + right of the way driven (metres); 0 with none.</summary>
    public double SlipM { get; private set; }

    /// <summary>Metres of this pass the slip was measured over (the average's weight).</summary>
    public double MeasuredM { get; private set; }

    /// <summary>Metres driven since the last measure taken.</summary>
    public double SinceMeasureM { get; private set; } = double.PositiveInfinity;

    /// <summary>What the line would be moved by now, + right of the way driven (metres), whether the option is on or
    /// not.</summary>
    public double WouldM { get; private set; }

    /// <summary>What the line is moved by now, + right of the way driven (metres): <see cref="WouldM"/> with the option
    /// on, 0 with it off, reached at <see cref="RatePerM"/>.</summary>
    public double ShiftM { get; private set; }

    /// <summary>A slip is being taken now (on a pass, measured within <see cref="HoldM"/>).</summary>
    public bool Measuring => _onPass && SinceMeasureM <= HoldM && MeasuredM > 0;

    /// <summary>Back to nothing: no pass, no slip, the line not moved.</summary>
    public void Reset()
    {
        _passKey = null;
        _onPass = false;
        SlipM = 0;
        MeasuredM = 0;
        SinceMeasureM = double.PositiveInfinity;
        WouldM = 0;
        ShiftM = 0;
    }

    /// <summary>
    /// One tractor fix.
    /// </summary>
    /// <param name="stepM">Metres the tractor drove since the last fix.</param>
    /// <param name="pass">What the tractor is on: an object that is the same (by <see cref="object.Equals(object)"/>)
    /// for the whole of one pass driven one way, and null when it is on no pass (a U-turn, a way onto the line, no
    /// line, backing).</param>
    /// <param name="slipM">The implement's slip measured with this fix, + right of the way driven (the real implement
    /// against the model's); NaN when there is no measure to trust.</param>
    /// <param name="enabled">The option is on: <see cref="ShiftM"/> goes to <see cref="WouldM"/>, else to 0.</param>
    public void Step(double stepM, object? pass, double slipM, bool enabled)
    {
        if (!double.IsFinite(stepM) || stepM < 0) stepM = 0;
        bool jump = stepM > MaxStepM;
        if (jump) stepM = 0;

        bool onPass = pass != null && !jump;
        if (!onPass || !Equals(pass, _passKey))
        {
            // a new pass, or none: what was measured belongs to the last one
            SlipM = 0;
            MeasuredM = 0;
            SinceMeasureM = double.PositiveInfinity;
        }
        _passKey = onPass ? pass : null;
        _onPass = onPass;

        if (onPass && double.IsFinite(slipM) && Math.Abs(slipM) <= MaxSlipM)
        {
            // An average weighted by distance: over its first AverageM metres the mean of all measured so far, then
            // each metre's measure weighs 1/AverageM. Standing still adds nothing (the first measure of a pass aside).
            MeasuredM += stepM;
            double w = MeasuredM <= 0 ? 1 : stepM / Math.Min(MeasuredM, AverageM);
            SlipM += (slipM - SlipM) * w;
            SinceMeasureM = 0;
        }
        else if (onPass)
        {
            SinceMeasureM += stepM;
        }

        double target = Measuring ? Math.Clamp(-SlipM, -MaxShiftM, MaxShiftM) : 0;
        double most = RatePerM * stepM;
        WouldM = Toward(WouldM, target, most);
        ShiftM = Toward(ShiftM, enabled ? WouldM : 0, most);
    }

    private static double Toward(double from, double to, double most) =>
        from + Math.Clamp(to - from, -most, most);
}
