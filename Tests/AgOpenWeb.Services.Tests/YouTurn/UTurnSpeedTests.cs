// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using System.Collections.Generic;
using AgOpenWeb.Models.Base;
using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Models.YouTurn;
using AgOpenWeb.Services.Pipeline;
using AgOpenWeb.Services.YouTurn;

namespace AgOpenWeb.Services.Tests.YouTurn;

/// <summary>
/// The model a planned U-turn is driven in at a speed (<see cref="UTurnSpeed"/>) and the warning that reads it
/// (<see cref="UTurnSpeedWarning"/>), on a turn drawn by hand: 10 m north on the pass, a half circle of 4.5 m to the
/// right, 10 m south on the next pass 12 m over. The closed-loop rig holds the whole chain
/// (<see cref="UTurnSpeedRigTests"/>). Fork only.
/// </summary>
[TestFixture]
public class UTurnSpeedTests
{
    private static List<Vec3> Turn(double radius = 4.5)
    {
        var path = new List<Vec3>();
        for (double n = 0; n < 10; n += 0.25) path.Add(new Vec3(0, n, 0));
        for (double a = 0; a <= Math.PI + 1e-9; a += 0.25 / radius)
            path.Add(new Vec3(radius - radius * Math.Cos(a), 10 + radius * Math.Sin(a), a));
        for (double n = 10; n >= 0; n -= 0.25) path.Add(new Vec3(2 * radius, n, Math.PI));
        return path;
    }

    private static readonly ConfigurationStore Store = new();

    private static double LookAhead(double kmh, double xte) => GoalLookAheadDistance.For(Store, kmh, xte);

    private static UTurnSpeed.Tractor Tractor(double wheelDegS) =>
        new(3.0, 35, wheelDegS, false, Store.Guidance.StanleyHeadingErrorGain, Store.Guidance.StanleyDistanceErrorGain,
            Store.Guidance.UTurnCompensation, Store.Guidance.UTurnStyle);

    private static UTurnSpeed.Drive Run(double kmh, double wheelDegS, List<Vec3>? path = null) =>
        UTurnSpeed.Run(path ?? Turn(), kmh, Tractor(wheelDegS), LookAhead, new YouTurnGuidanceService(), new YouTurnGuidanceInput());

    [Test]
    public void Driven_slowly_with_quick_wheels_the_turn_is_driven_well()
    {
        var d = Run(6, 25);
        Assert.That(d.Lost, Is.False);
        Assert.That(d.Wide, Is.LessThan(0.2), "no further than the turn");
        Assert.That(d.LandOff, Is.LessThan(0.2), "onto the next pass");
        Assert.That(d.Fine(UTurnSpeed.Room(2)), Is.True);
    }

    [Test]
    public void Slow_wheels_go_wide_and_the_more_so_the_faster()
    {
        double at10 = Run(10, 12).Wide, at14 = Run(14, 12).Wide;
        Assert.That(at14, Is.GreaterThan(at10 + 0.3), $"12°/s: {at10:F2} m past the turn at 10 km/h, {at14:F2} m at 14");
        Assert.That(at14, Is.GreaterThan(1.0));
        Assert.That(Run(14, 25).Wide, Is.LessThan(at14 - 0.5), "quicker wheels go less wide");
    }

    [Test]
    public void The_safe_speed_is_the_fastest_whole_km_h_driven_well()
    {
        Assert.That(UTurnSpeed.SafeKmh(v => v <= 9, 12.4), Is.EqualTo(9));
        Assert.That(UTurnSpeed.SafeKmh(_ => false, 12.4), Is.EqualTo(0), "none from 2 km/h");
        Assert.That(UTurnSpeed.SafeKmh(_ => true, 12.4), Is.EqualTo(12), "below the speed asked");
    }

    [Test]
    public void The_room_past_the_turn_and_a_wheel_speed_never_measured()
    {
        Assert.That(UTurnSpeed.Room(2), Is.EqualTo(1.9).Within(1e-9), "the U-turn distance from boundary less the reserve");
        Assert.That(UTurnSpeed.Room(0), Is.EqualTo(UTurnSpeed.MinRoom));
        Assert.That((Tractor(0).WheelSpeed, Tractor(0).WheelSpeedKnown), Is.EqualTo((UTurnSpeed.UnmeasuredWheelSpeedDegS, false)));
        Assert.That((Tractor(24).WheelSpeed, Tractor(24).WheelSpeedKnown), Is.EqualTo((24.0, true)));
    }

    [Test]
    public void The_warning_is_given_once_within_the_lead_and_again_on_another_pass()
    {
        var w = new UTurnSpeedWarning();
        var path = Turn();
        var track = new object();
        UTurnSpeedWarning.Warning? At(double n, int pass = 0) =>
            w.Check(track, pass, true, path, 0, n, 0, 14, Tractor(12), 2, LookAhead);

        // 14 km/h: the lead is 8 s (31 m).
        Assert.That(At(-40), Is.Null, "40 m before the turn: not yet");
        var told = At(-25);
        Assert.That(told, Is.Not.Null, "within the lead");
        Assert.That(told!.Value.SafeKmh, Is.InRange(2, 13));
        Assert.That(told.Value.Notice, Is.EqualTo($"Slow down to {told.Value.SafeKmh} km/h for the U-turn"));
        Assert.That(told.Value.LogLine, Does.Contain("wheels 12°/s").And.Contain("past the turn"));
        Assert.That(At(-10), Is.Null, "told once at this end");
        Assert.That(At(-25, pass: 1), Is.Not.Null, "the next pass's end is told again");
    }

    [Test]
    public void Slow_enough_nothing_is_said()
    {
        var w = new UTurnSpeedWarning();
        Assert.That(w.Check(new object(), 0, true, Turn(), 0, -20, 0, 6, Tractor(12), 2, LookAhead), Is.Null);
    }

    [Test]
    public void Not_measured_the_log_says_so()
    {
        var w = new UTurnSpeedWarning();
        var told = w.Check(new object(), 0, true, Turn(), 0, -20, 0, 14, Tractor(0), 0.3, LookAhead); // 15°/s goes 0.25 m past it
        Assert.That(told, Is.Not.Null);
        Assert.That(told!.Value.LogLine, Does.Contain("wheels 15°/s (not measured"));
    }
}
