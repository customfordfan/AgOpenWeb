// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using AgOpenWeb.Models.GPS;

namespace AgOpenWeb.Models.Tests;

/// <summary>
/// How far the tractor's line is moved so a trailed implement that slides on a slope works on the pass (fork only;
/// <see cref="ImplementLineShift"/>). Fixes every 0.1 m: 10 Hz at 3.6 km/h.
/// </summary>
[TestFixture]
public class ImplementLineShiftTests
{
    private const double Step = 0.1;
    private static readonly object PassA = "A", PassB = "B";

    private static void Drive(ImplementLineShift s, double metres, object? pass, double slipM, bool enabled)
    {
        int steps = (int)Math.Round(metres / Step);
        for (int i = 0; i < steps; i++) s.Step(Step, pass, slipM, enabled);
    }

    [Test]
    public void A_drill_sliding_left_moves_the_line_right_by_as_much()
    {
        var s = new ImplementLineShift();
        Drive(s, 40, PassA, -0.05, enabled: true);

        Assert.Multiple(() =>
        {
            Assert.That(s.SlipM, Is.EqualTo(-0.05).Within(1e-9));
            Assert.That(s.WouldM, Is.EqualTo(0.05).Within(1e-9));
            Assert.That(s.ShiftM, Is.EqualTo(0.05).Within(1e-9));
            Assert.That(s.Measuring, Is.True);
        });
    }

    [Test]
    public void With_the_option_off_only_what_it_would_do_is_worked_out()
    {
        var s = new ImplementLineShift();
        Drive(s, 40, PassA, -0.05, enabled: false);

        Assert.That(s.WouldM, Is.EqualTo(0.05).Within(1e-9), "the file's shadow column");
        Assert.That(s.ShiftM, Is.EqualTo(0), "the line is not moved");
    }

    [Test]
    public void The_line_moves_no_faster_than_two_centimetres_a_metre()
    {
        var s = new ImplementLineShift();
        Drive(s, 1, PassA, -0.15, enabled: true);
        Assert.That(s.ShiftM, Is.EqualTo(0.02).Within(1e-9), "after 1 m");

        Drive(s, 2, PassA, -0.15, enabled: true);
        Assert.That(s.ShiftM, Is.EqualTo(0.06).Within(1e-9), "after 3 m");

        Drive(s, 10, PassA, -0.15, enabled: true);
        Assert.That(s.ShiftM, Is.EqualTo(0.15).Within(1e-9), "reached, and no further");
    }

    // A gap in the fixes shorter than a jump (some lost, the host held up): the way driven meanwhile is one step, and
    // the line is not moved by all of it at once (Sourcery on fork #524).
    [Test]
    public void One_fix_moves_the_line_two_centimetres_at_most_however_far_the_tractor_came()
    {
        var s = new ImplementLineShift();
        Drive(s, 0.5, PassA, -0.15, enabled: true);
        Assume.That(s.ShiftM, Is.EqualTo(0.01).Within(1e-9));

        s.Step(4.5, PassA, -0.15, enabled: true);   // 4.5 m in one fix: under the 5 m of a jump
        Assert.Multiple(() =>
        {
            Assert.That(s.ShiftM, Is.EqualTo(0.03).Within(1e-9), "2 cm more, not the 9 cm that 4.5 m would allow");
            Assert.That(s.WouldM, Is.EqualTo(0.03).Within(1e-9));
        });

        s.Step(4.5, PassA, double.NaN, enabled: false);   // and easing back the same
        Assert.That(s.ShiftM, Is.EqualTo(0.01).Within(1e-9));
    }

    [Test]
    public void The_line_is_never_moved_more_than_twenty_centimetres()
    {
        var s = new ImplementLineShift();
        Drive(s, 40, PassA, 0.40, enabled: true);
        Assert.That(s.ShiftM, Is.EqualTo(-ImplementLineShift.MaxShiftM).Within(1e-9));
    }

    [Test]
    public void A_slip_further_than_half_a_metre_is_a_fault_and_is_not_taken()
    {
        var s = new ImplementLineShift();
        Drive(s, 20, PassA, 0.8, enabled: true);
        Assert.Multiple(() =>
        {
            Assert.That(s.ShiftM, Is.EqualTo(0));
            Assert.That(s.Measuring, Is.False);
        });
    }

    [Test]
    public void Standing_still_changes_nothing()
    {
        var s = new ImplementLineShift();
        Drive(s, 3, PassA, -0.10, enabled: true);
        double slip = s.SlipM, shift = s.ShiftM;

        for (int i = 0; i < 1000; i++) s.Step(0, PassA, 0.30, enabled: true);

        Assert.That(s.SlipM, Is.EqualTo(slip), "a measure standing still weighs nothing");
        Assert.That(s.ShiftM, Is.EqualTo(shift), "the wheels are not moved while the tractor stands");
    }

    [Test]
    public void The_average_is_over_the_last_ten_metres_driven()
    {
        var s = new ImplementLineShift();
        Drive(s, 30, PassA, -0.10, enabled: true);
        Drive(s, 5, PassA, 0.0, enabled: true);
        Assert.That(s.SlipM, Is.EqualTo(-0.05).Within(0.003), "half the window each");

        Drive(s, 5, PassA, 0.0, enabled: true);
        Assert.Multiple(() =>
        {
            Assert.That(s.SlipM, Is.EqualTo(0).Within(0.003), "the measures 10 m back are gone, not still weighing");
            Assert.That(s.MeasuredM, Is.EqualTo(ImplementLineShift.AverageM).Within(ImplementLineShift.PieceM));
        });
    }

    [Test]
    public void A_slope_that_changes_leaves_nothing_of_the_old_slip_ten_metres_on()
    {
        var s = new ImplementLineShift();
        Drive(s, 40, PassA, -0.15, enabled: true);
        Assert.That(s.ShiftM, Is.EqualTo(0.15).Within(1e-9));

        // the slope turns: the drill slides the other way
        Drive(s, 30, PassA, 0.05, enabled: true);
        Assert.Multiple(() =>
        {
            Assert.That(s.SlipM, Is.EqualTo(0.05).Within(1e-9));
            Assert.That(s.WouldM, Is.EqualTo(-0.05).Within(1e-9), "no stale part of the old correction left");
            Assert.That(s.ShiftM, Is.EqualTo(-0.05).Within(1e-9));
        });
    }

    [Test]
    public void A_new_pass_starts_again_from_its_own_measures()
    {
        var s = new ImplementLineShift();
        Drive(s, 40, PassA, -0.08, enabled: true);
        Assert.That(s.ShiftM, Is.EqualTo(0.08).Within(1e-9));

        // driven the other way after a U-turn, the slope's slip is on the other side
        s.Step(Step, PassB, 0.08, enabled: true);
        Assert.Multiple(() =>
        {
            Assert.That(s.SlipM, Is.EqualTo(0.08).Within(1e-9), "the first measure of the new pass, not mixed with the old");
            Assert.That(s.ShiftM, Is.EqualTo(-0.002).Within(1e-9),
                "the last pass's shift dropped at once, never applied the wrong way; then 2 cm a metre from 0");
            Assert.That(s.WouldM, Is.EqualTo(-0.002).Within(1e-9));
        });

        Drive(s, 20, PassB, 0.08, enabled: true);
        Assert.That(s.ShiftM, Is.EqualTo(-0.08).Within(1e-9));
    }

    [Test]
    public void A_turn_too_short_to_ease_the_shift_back_leaves_none_of_it_on_the_next_pass()
    {
        var s = new ImplementLineShift();
        Drive(s, 40, PassA, -0.20, enabled: true);
        Assert.That(s.ShiftM, Is.EqualTo(0.20).Within(1e-9));

        Drive(s, 3, null, double.NaN, enabled: true);        // a 3 m turn: 6 cm eased, 14 left
        Assert.That(s.ShiftM, Is.EqualTo(0.14).Within(1e-9));

        // the next pass, driven the other way, nothing measured on it yet: what was left, + right of the old way,
        // would move the line 14 cm the wrong way across the new one
        s.Step(Step, PassB, double.NaN, enabled: true);
        Assert.That(s.ShiftM, Is.EqualTo(0));
    }

    [Test]
    public void The_same_pass_again_after_a_moment_off_it_keeps_its_shift()
    {
        var s = new ImplementLineShift();
        Drive(s, 40, PassA, -0.10, enabled: true);

        Drive(s, 1, null, double.NaN, enabled: true);        // a way onto the line driven for a metre
        s.Step(Step, PassA, -0.10, enabled: true);
        Assert.That(s.ShiftM, Is.EqualTo(0.08 + 0.002).Within(1e-9), "eased, not dropped: the line steered is the same");
    }

    [Test]
    public void In_a_U_turn_the_line_eases_back_to_its_pass()
    {
        var s = new ImplementLineShift();
        Drive(s, 40, PassA, -0.10, enabled: true);

        Drive(s, 1, null, -0.10, enabled: true);
        Assert.Multiple(() =>
        {
            Assert.That(s.ShiftM, Is.EqualTo(0.08).Within(1e-9), "2 cm in the first metre");
            Assert.That(s.Measuring, Is.False, "nothing is measured in a turn");
        });

        Drive(s, 10, null, -0.10, enabled: true);
        Assert.That(s.ShiftM, Is.EqualTo(0));
    }

    [Test]
    public void With_no_measure_the_shift_is_held_ten_metres_then_let_go()
    {
        var s = new ImplementLineShift();
        Drive(s, 40, PassA, -0.10, enabled: true);

        Drive(s, ImplementLineShift.HoldM - 0.5, PassA, double.NaN, enabled: true);
        Assert.That(s.ShiftM, Is.EqualTo(0.10).Within(1e-9), "held");
        Assert.That(s.Measuring, Is.True);

        Drive(s, 1, PassA, double.NaN, enabled: true);
        Assert.That(s.Measuring, Is.False);
        Assert.That(s.ShiftM, Is.LessThan(0.10).And.GreaterThan(0.075), "easing back");

        Drive(s, 10, PassA, double.NaN, enabled: true);
        Assert.That(s.ShiftM, Is.EqualTo(0));
    }

    [Test]
    public void A_jump_in_the_fixes_is_taken_as_a_new_pass()
    {
        var s = new ImplementLineShift();
        Drive(s, 40, PassA, -0.10, enabled: true);

        s.Step(12, PassA, 0.05, enabled: true);
        Assert.Multiple(() =>
        {
            Assert.That(s.MeasuredM, Is.EqualTo(0), "the measures before the jump are dropped");
            Assert.That(s.ShiftM, Is.EqualTo(0.10).Within(1e-9), "and a jump is no distance driven: nothing moves");
        });

        s.Step(Step, PassA, 0.05, enabled: true);
        Assert.That(s.SlipM, Is.EqualTo(0.05).Within(1e-9), "measured again from the next fix");
    }

    [Test]
    public void Switching_the_option_on_or_off_eases_the_line_across()
    {
        var s = new ImplementLineShift();
        Drive(s, 40, PassA, -0.12, enabled: false);
        Assert.That(s.ShiftM, Is.EqualTo(0));

        Drive(s, 2, PassA, -0.12, enabled: true);
        Assert.That(s.ShiftM, Is.EqualTo(0.04).Within(1e-9), "switched on: 2 cm a metre");

        Drive(s, 10, PassA, -0.12, enabled: true);
        Assert.That(s.ShiftM, Is.EqualTo(0.12).Within(1e-9));

        Drive(s, 3, PassA, -0.12, enabled: false);
        Assert.That(s.ShiftM, Is.EqualTo(0.06).Within(1e-9), "switched off: back the same way");
        Assert.That(s.WouldM, Is.EqualTo(0.12).Within(1e-9), "still worked out");
    }

    // Whoever steers by the shift moves the line of this pass only (Sourcery on fork #524).
    [Test]
    public void The_shift_names_the_pass_it_is_for()
    {
        var s = new ImplementLineShift();
        Assert.That(s.Pass, Is.Null, "on no pass yet");

        Drive(s, 20, PassA, -0.10, enabled: true);
        Assert.That(s.Pass, Is.SameAs(PassA));

        Drive(s, 1, null, double.NaN, enabled: true);   // a U-turn: eased, and still the last pass's
        Assert.That(s.ShiftM, Is.EqualTo(0.08).Within(1e-9));
        Assert.That(s.Pass, Is.SameAs(PassA));

        s.Step(Step, PassB, double.NaN, enabled: true);
        Assert.That(s.ShiftM, Is.EqualTo(0));
        Assert.That(s.Pass, Is.SameAs(PassB));

        s.Reset();
        Assert.That(s.Pass, Is.Null);
    }

    [Test]
    public void Reset_puts_everything_back()
    {
        var s = new ImplementLineShift();
        Drive(s, 40, PassA, -0.10, enabled: true);
        s.Reset();
        Assert.Multiple(() =>
        {
            Assert.That(s.ShiftM, Is.EqualTo(0));
            Assert.That(s.WouldM, Is.EqualTo(0));
            Assert.That(s.SlipM, Is.EqualTo(0));
            Assert.That(s.Measuring, Is.False);
        });
    }

    [Test]
    public void Numbers_that_are_not_numbers_move_nothing()
    {
        var s = new ImplementLineShift();
        Drive(s, 40, PassA, -0.10, enabled: true);
        double shift = s.ShiftM;
        s.Step(double.NaN, PassA, -0.10, enabled: true);
        s.Step(-3, PassA, -0.10, enabled: true);
        s.Step(double.PositiveInfinity, PassA, -0.10, enabled: true);
        Assert.That(s.ShiftM, Is.EqualTo(shift));
    }
}
