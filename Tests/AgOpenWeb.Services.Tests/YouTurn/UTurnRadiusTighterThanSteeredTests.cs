// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System.Collections.Generic;
using System.Linq;
using AgOpenWeb.Models;
using AgOpenWeb.Models.Base;
using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Models.Pipeline;
using AgOpenWeb.Services.Geometry;
using AgOpenWeb.Services.YouTurn;
using Microsoft.Extensions.Logging.Abstractions;
using NUnit.Framework;

namespace AgOpenWeb.Services.Tests.YouTurn;

/// <summary>
/// No U-turn is planned tighter than AutoSteer steers the tractor (fork only, a safety check). AutoSteer never
/// steers past Max Steer Angle, so the tightest turn it follows is the wheelbase over tan(Max Steer Angle). A
/// tester's Maxxum with the seed drill (Couto da Ribeira, 5 Dec 2026) had the U-turn radius at 4.3 m with Max Steer
/// Angle 23° on a 2.7 m wheelbase, 6.4 m at the tightest: the wheels stayed at 23°, the tractor ran 2.8 m wide of
/// the turn and came to 3.0 m from a hard fence before the operator stopped it.
/// </summary>
[TestFixture]
[NonParallelizable] // ConfigurationStore is a singleton.
public class UTurnRadiusTighterThanSteeredTests
{
    private const double ToolWidth = 3.0;

    // Pass k is x = 3k + 1.5.
    private static double PassX(int k) => 3 * k + 1.5;

    private YouTurnStateMachine _sm = null!;
    private YouTurnCreationService _creation = null!;
    private Boundary _boundary = null!;
    private Models.Track.Track _track = null!;
    private List<Vec3> _turnLine = null!;

    private void SetUp(double maxSteerAngle, double uTurnRadius)
    {
        ConfigurationStore.SetInstance(new ConfigurationStore());
        var c = ConfigurationStore.Instance;
        c.Vehicle.Wheelbase = 2.7;
        c.Vehicle.MaxSteerAngle = maxSteerAngle;
        c.Tool.Overlap = 0;
        c.NumSections = 1;
        c.Tool.SetSectionWidth(0, (int)(ToolWidth * 100));
        c.Guidance.UTurnRadius = uTurnRadius;
        c.Guidance.UTurnExtension = 2 * uTurnRadius;
        c.Guidance.UTurnDistanceFromBoundary = 2.0;
        c.Guidance.UTurnStyle = 0;

        var offset = new PolygonOffsetService();
        _creation = new YouTurnCreationService(NullLogger<YouTurnCreationService>.Instance, offset, c);
        _sm = new YouTurnStateMachine(
            _creation,
            new YouTurnPathingService(NullLogger<YouTurnPathingService>.Instance, c),
            NullLogger<YouTurnStateMachine>.Instance, c);

        // A 200 x 200 m field with a hard fence, the turn line 2 m in.
        var outer = new List<Vec2> { new(-100, -100), new(100, -100), new(100, 100), new(-100, 100) };
        _boundary = new Boundary
        {
            OuterBoundary = new BoundaryPolygon
            {
                Points = outer.Select(p => new BoundaryPoint(p.Easting, p.Northing, 0)).ToList(),
                IsHard = true,
            },
        };
        _track = Models.Track.Track.FromABLine("AB", new Vec3(0, -150, 0), new Vec3(0, 150, 0));
        _turnLine = offset.CalculatePointHeadings(new List<Vec2> { new(-98, -98), new(98, -98), new(98, 98), new(-98, 98) });
    }

    // Five rows skipped: the next pass 18 m over, a plain semicircle at 7.7 m (the radius the
    // settings page gives the Maxxum and the drill at 23°).
    private YouTurnStateMachine.TickContext Ctx(double n) => new(
        new Position { Easting = PassX(0), Northing = n, Heading = 180, Speed = 2.78 },
        _track, _boundary, _turnLine,
        UTurnSkipRows: 5, IsSkipWorkedMode: false,
        HeadlandCalculatedWidth: 21.0, HeadlandDistance: 21.0);

    // On pass 0 heading south, 40 m from the turn line.
    private static (GuidanceWorkingState Guidance, YouTurnWorkingState Turn) OnPass0() =>
        (new GuidanceWorkingState { HowManyPathsAway = 0, IsHeadingSameWay = false },
            new YouTurnWorkingState { IsEnabled = true });

    [Test]
    public void A_U_turn_radius_tighter_than_AutoSteer_steers_plans_no_turn_and_says_why_once()
    {
        SetUp(maxSteerAngle: 23, uTurnRadius: 4.3);
        var (guidance, turn) = OnPass0();

        var first = _sm.Tick(Ctx(-58), guidance, turn);
        Assert.Multiple(() =>
        {
            Assert.That(turn.TurnPath, Is.Null, "no turn the tractor can't follow");
            Assert.That(_creation.TurnPathBuilds, Is.EqualTo(0), "none built either");
            Assert.That(first.TellOperator, Is.True, "the operator is told");
            Assert.That(first.TurnCreationFailedSound, Is.True, "with the sound of a turn not made");
            Assert.That(first.StatusMessage, Does.StartWith("No U-turn: the U-turn radius of 4.3 m is tighter than AutoSteer steers this tractor"));
            Assert.That(first.StatusMessage, Does.Contain("Max Steer Angle 23° on a 2.7 m wheelbase turns no tighter than 6.4 m"));
            Assert.That(first.StatusMessage, Does.Contain("Set the U-turn radius to 6.4 m or more"));
        });

        // Driving on towards the end: told once, nothing built.
        for (int i = 1; i <= 50; i++)
        {
            var effects = _sm.Tick(Ctx(-58 - 0.3 * i), guidance, turn);
            Assert.That(effects.TellOperator, Is.False, $"told once (cycle {i})");
        }
        Assert.Multiple(() =>
        {
            Assert.That(turn.TurnPath, Is.Null);
            Assert.That(_creation.TurnPathBuilds, Is.EqualTo(0));
        });
    }

    [TestCase(42.0, 4.3, TestName = "The same turn with Max Steer Angle 42° (2.7 ÷ tan 42° = 3.0 m) is planned")]
    [TestCase(23.0, 7.7, TestName = "At 23° with the U-turn radius at 7.7 m the turn is planned")]
    [TestCase(23.0, 6.4, TestName = "At 23° with the U-turn radius at the 6.4 m the message asks for the turn is planned")]
    public void A_radius_AutoSteer_steers_is_planned(double maxSteerAngle, double uTurnRadius)
    {
        SetUp(maxSteerAngle, uTurnRadius);
        var (guidance, turn) = OnPass0();

        var effects = _sm.Tick(Ctx(-58), guidance, turn);
        Assert.That(turn.TurnPath, Is.Not.Null, $"the scenario: a turn fits here (\"{effects.StatusMessage}\")");
    }

    [Test]
    public void A_manual_U_turn_tighter_than_AutoSteer_steers_is_refused_and_says_why()
    {
        SetUp(maxSteerAngle: 23, uTurnRadius: 4.3);
        var (guidance, turn) = OnPass0();

        var effects = _sm.TriggerManual(turnLeft: true, isAutoSteerEngaged: true, Ctx(-20), guidance, turn);
        Assert.Multiple(() =>
        {
            Assert.That(turn.TurnPath, Is.Null, "no manual turn the tractor can't follow");
            Assert.That(turn.IsTriggered || turn.IsExecuting, Is.False);
            Assert.That(effects.TellOperator, Is.True);
            Assert.That(effects.StatusMessage, Does.StartWith("No U-turn: the U-turn radius of 4.3 m is tighter than AutoSteer steers this tractor"));
        });

        SetUp(maxSteerAngle: 42, uTurnRadius: 4.3);
        (guidance, turn) = OnPass0();
        _sm.TriggerManual(turnLeft: true, isAutoSteerEngaged: true, Ctx(-20), guidance, turn);
        Assert.That(turn.TurnPath, Is.Not.Null, "the scenario: at 42° the manual turn is made");
    }

    [TestCase(0.0, TestName = "No Max Steer Angle gives no tightest turn: nothing is refused")]
    [TestCase(90.0, TestName = "A Max Steer Angle of 90° gives no tightest turn: nothing is refused")]
    public void A_steer_angle_that_gives_no_radius_refuses_nothing(double maxSteerAngle)
    {
        var vehicle = new VehicleConfig { Wheelbase = 2.7, MaxSteerAngle = maxSteerAngle };
        Assert.That(YouTurnStateMachine.RadiusTighterThanSteered(vehicle, 4.3), Is.Null);
    }

    [Test]
    public void A_radius_that_is_no_number_refuses_nothing()
    {
        var vehicle = new VehicleConfig { Wheelbase = 2.7, MaxSteerAngle = 23 };
        Assert.That(YouTurnStateMachine.RadiusTighterThanSteered(vehicle, double.NaN), Is.Null);
    }
}
