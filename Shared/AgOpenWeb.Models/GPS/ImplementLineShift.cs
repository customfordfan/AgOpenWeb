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
/// last <see cref="AverageM"/> metres driven (a window that drops each measure once it is that far back), and moves
/// the tractor's line the other way by as much: the model's implement then runs that far uphill of the pass and the
/// real one on it.
///
/// <para><b>Why it does not oscillate.</b> What it measures is the real implement against the model's, and both follow
/// the tractor alike: when the line moves, the two move together and the slip measured stays what it was. The line's
/// shift is not fed back into what it is made from, as it would be if the tractor steered the implement's own
/// distance from the pass (the trailer's lag in that loop makes it swing). Only the model's own error in a bend feeds
/// back, a few per cent of a change that is itself slow.</para>
///
/// <para><b>Limits.</b> At most <see cref="MaxShiftM"/> either way, changed by at most <see cref="RatePerM"/> for each
/// metre driven and by no more than <see cref="RateStepM"/> metres' worth in one fix, so the wheels are never jerked
/// and nothing changes while the tractor stands. A slip is taken only on
/// a pass (not in a U-turn, not on a way onto the line, not backing), and only from a measure the caller trusts (both
/// receivers RTK fixed, the same instant, the implement in work, moving, nearly behind the tractor). With none in the
/// last <see cref="HoldM"/> metres the shift goes back to 0 at the same rate. The shift is + right of the way driven,
/// so it belongs to its pass: on another pass (a U-turn, a lateral move, another line, the same line the other way)
/// it is 0 at once and is made again from that pass's own measures. Driven the other way, a slope's slip is on the
/// other side, and the last pass's shift kept would move the line the wrong way; the line steered changes then
/// anyway (by a pass, or onto a turn), so dropping 20 cm at most with it jerks nothing. The shift is given to the
/// steering with the pass it is for (<see cref="Pass"/>), so the fix that first steers another pass, which is stepped
/// here only afterwards, is not steered by it either.</para>
///
/// <para>Two shifts are kept: <see cref="WouldM"/>, what the line would be moved by (always worked out, for the file,
/// so a day's work with the option off shows what it would have done), and <see cref="ShiftM"/>, what it is moved by:
/// <see cref="WouldM"/> with the option on, 0 with it off, reached at the same rate either way, so switching the option
/// with AutoSteer on eases the line across. Plain numbers in arrays made once: no clock, no allocation per fix; the
/// caller steps it once per tractor fix.</para>
///
/// <para>Made for a tester's no-till drill (3 m, trailed, a GPS on it since 1 Dec 2026). On his Eucaliptal sowing of
/// 3 Dec 2026 (72 minutes of straight passes, AutoSteer on, both receivers RTK fixed) the drill worked 5.1 cm left of
/// the model on average, 90 % of the time between 12.9 cm left and 3.1 cm right, 15.5 % of the time more than 10 cm
/// off; replayed with this shift (the last 10 m driven) the same day reads 0.5 cm left, between 7.6 left and 5.3 right,
/// 3.8 % over 10 cm.</para>
/// </summary>
public sealed class ImplementLineShift
{
    /// <summary>The slip is averaged over the last this many metres driven (each measure weighted by the distance it
    /// was taken over; one further back is dropped).</summary>
    public const double AverageM = 10.0;

    /// <summary>The window is kept in pieces of this length: a measure leaves it within this much of being
    /// <see cref="AverageM"/> metres back.</summary>
    public const double PieceM = 0.25;

    private const int Pieces = 40;   // AverageM / PieceM

    /// <summary>The line is never moved further than this either way.</summary>
    public const double MaxShiftM = 0.20;

    /// <summary>The line moves by at most this much for each metre driven (2 cm a metre: 4 cm a second at 7 km/h).</summary>
    public const double RatePerM = 0.02;

    /// <summary>One fix moves the line by no more than this many metres driven allow (2 cm), however far the tractor
    /// came since the fix before: after a gap in the fixes (some lost, the host held up) the way driven meanwhile is
    /// not made up for in one step. At 10 fixes a second a fix is this far apart only above 36 km/h.</summary>
    public const double RateStepM = 1.0;

    /// <summary>With no measure for this far, the shift is let go (eased back to 0).</summary>
    public const double HoldM = 10.0;

    /// <summary>A slip measured further than this is a fault (a wrong measure, a receiver jumping), not a slope.</summary>
    public const double MaxSlipM = 0.50;

    /// <summary>A step longer than this between two fixes is a jump (a gap in the fixes, the field moved): the pass is
    /// taken as new.</summary>
    public const double MaxStepM = 5.0;

    private object? _passKey;
    private object? _lastPass;
    private bool _onPass;

    // The window: for each piece of the last AverageM metres driven on this pass, the metres driven in it, the metres
    // of them measured, and the slip times those metres. _piece is the one being filled; the others are older.
    private readonly double[] _drivenM = new double[Pieces];
    private readonly double[] _measuredM = new double[Pieces];
    private readonly double[] _slipTimesM = new double[Pieces];
    private int _piece;

    /// <summary>The implement's slip averaged over the last <see cref="AverageM"/> metres driven on this pass, + right
    /// of the way driven (metres); 0 with none.</summary>
    public double SlipM { get; private set; }

    /// <summary>Metres of the last <see cref="AverageM"/> driven on this pass that the slip was measured over (the
    /// average's weight).</summary>
    public double MeasuredM { get; private set; }

    /// <summary>Metres driven since the last measure taken.</summary>
    public double SinceMeasureM { get; private set; } = double.PositiveInfinity;

    /// <summary>What the line would be moved by now, + right of the way driven (metres), whether the option is on or
    /// not.</summary>
    public double WouldM { get; private set; }

    /// <summary>What the line is moved by now, + right of the way driven (metres): <see cref="WouldM"/> with the option
    /// on, 0 with it off, reached at <see cref="RatePerM"/>.</summary>
    public double ShiftM { get; private set; }

    /// <summary>The pass <see cref="ShiftM"/> and <see cref="WouldM"/> are for: the last one the tractor was on (kept
    /// while it is on none, as the shift eases meanwhile); null before any. Whoever steers by the shift is given it
    /// with this pass and moves the line of no other: this is stepped after the fix that first steered a new pass, so
    /// its 0 for that pass comes a fix late, and the last pass's shift is + right of the way that pass was driven.</summary>
    public object? Pass => _lastPass;

    /// <summary>A slip is being taken now (on a pass, measured within the last <see cref="HoldM"/> metres).</summary>
    public bool Measuring => _onPass && SinceMeasureM <= HoldM && MeasuredM > 0;

    /// <summary>Back to nothing: no pass, no slip, the line not moved.</summary>
    public void Reset()
    {
        _passKey = null;
        _lastPass = null;
        _onPass = false;
        ForgetMeasures();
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
            ForgetMeasures();
        }
        if (onPass && !Equals(pass, _lastPass))
        {
            // Another pass than the last one driven: the shift was + right of the way that one was driven, so on this
            // one it is dropped at once rather than eased across (the other way after a U-turn it would first move the
            // line the wrong way). Not on the same pass again after a turn left out or a jump in the fixes.
            WouldM = 0;
            ShiftM = 0;
        }
        _passKey = onPass ? pass : null;
        if (onPass) _lastPass = pass;
        _onPass = onPass;

        if (onPass)
        {
            bool measured = double.IsFinite(slipM) && Math.Abs(slipM) <= MaxSlipM;
            Drive(stepM, measured ? slipM : double.NaN);
            if (measured) SinceMeasureM = 0;
            else SinceMeasureM += stepM;
            if (SinceMeasureM > HoldM) ForgetMeasures();
            Average(measured ? slipM : double.NaN);
        }

        double target = Measuring ? Math.Clamp(-SlipM, -MaxShiftM, MaxShiftM) : 0;
        double most = RatePerM * Math.Min(stepM, RateStepM);
        WouldM = Toward(WouldM, target, most);
        ShiftM = Toward(ShiftM, enabled ? WouldM : 0, most);
    }

    // The metres driven go into the window a piece at a time; a piece full, the next one, the oldest, is emptied. A
    // step is at most MaxStepM, so a few pieces at most.
    private void Drive(double stepM, double slipM)
    {
        double left = stepM;
        while (left > 0)
        {
            double room = PieceM - _drivenM[_piece];
            if (room <= 1e-9)
            {
                _piece = (_piece + 1) % Pieces;
                _drivenM[_piece] = 0;
                _measuredM[_piece] = 0;
                _slipTimesM[_piece] = 0;
                continue;
            }
            double m = Math.Min(room, left);
            _drivenM[_piece] += m;
            if (double.IsFinite(slipM))
            {
                _measuredM[_piece] += m;
                _slipTimesM[_piece] += slipM * m;
            }
            left -= m;
        }
    }

    // The window's mean. With nothing measured over any distance yet (the first measure of a pass, standing), that
    // measure; with no measure at all, nothing.
    private void Average(double slipM)
    {
        double measured = 0, sum = 0;
        for (int i = 0; i < Pieces; i++)
        {
            measured += _measuredM[i];
            sum += _slipTimesM[i];
        }
        MeasuredM = measured;
        if (measured > 0) SlipM = sum / measured;
        else if (double.IsFinite(slipM)) SlipM = slipM;
        else SlipM = 0;
    }

    private void ForgetMeasures()
    {
        Array.Clear(_drivenM);
        Array.Clear(_measuredM);
        Array.Clear(_slipTimesM);
        _piece = 0;
        SlipM = 0;
        MeasuredM = 0;
        SinceMeasureM = double.PositiveInfinity;
    }

    private static double Toward(double from, double to, double most) =>
        from + Math.Clamp(to - from, -most, most);
}
