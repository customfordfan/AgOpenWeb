// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using AgOpenWeb.Models.ImplementSteer;

namespace AgOpenWeb.Models.Tests;

/// <summary>The planner on lines (phase 5 of the plan for steering a passive implement) and its pieces: the line read
/// ahead, the tractor path's knots, the model of the operator's Pure Pursuit. The gate itself, against tractor-only
/// guidance on the sliding simulator, is <c>ImplementLineGateTests</c>.</summary>
public class ImplementLinePlannerTests
{
    private static readonly ChainSlips NoSlip = new(SlipCoefficients.None, SlipCoefficients.None, SlipCoefficients.None);

    private static ChainGeometry Trailed => new()
    {
        Wheelbase = 3, AntennaAhead = 1.5, AntennaHeight = 3, Kind = ChainKind.Trailed,
        PinBehind = 1.3, ToolToAxle = 5, ToolToWork = 4,
        ImplementAntenna = new AntennaPlace(4.5, 0, 2),
    };

    private static ImplementLinePlanner Planner() =>
        new(new PlannerMachine(Trailed, NoSlip, new SteeringResponse(30, 0.2, 0.1), PurePursuitTuning.AppDefault, 35));

    /// <summary>A line due north from (0, 0) from <paramref name="from"/> metres before it, 100 m long.</summary>
    private static LinePreview North(double from = -30)
    {
        var line = new LinePreview();
        line.Clear(from);
        for (int i = 0; i < 200; i++) line.Add(0, from + i * LinePreview.Spacing, 0, 0);
        return line;
    }

    /// <summary>A circle of <paramref name="radius"/> turning right, the rig settled on it.</summary>
    private static LinePreview RightCircle(double radius)
    {
        var line = new LinePreview();
        line.Clear(-30);
        for (int i = 0; i < 200; i++)
        {
            double s = -30 + i * LinePreview.Spacing, a = s / radius;
            // centre at (radius, 0): starts at the origin heading north, turning right (clockwise)
            line.Add(radius - radius * Math.Cos(a), radius * Math.Sin(a), a, 1 / radius);
        }
        return line;
    }

    [Test]
    public void The_line_read_ahead_gives_a_points_station_and_how_far_right_of_the_line_it_is()
    {
        var line = North();
        int hint = 0;
        double s = line.Project(0.4, 12.3, ref hint, out double lateral);
        Assert.That(s, Is.EqualTo(12.3).Within(1e-9));
        Assert.That(lateral, Is.EqualTo(0.4).Within(1e-9), "+ right of the way the line runs");
        line.Project(-0.7, 40, ref hint, out lateral);
        Assert.That(lateral, Is.EqualTo(-0.7).Within(1e-9));
        line.PointAt(line.End + 10, out double e, out double n, out double h);
        Assert.That((e, n, h), Is.EqualTo((0.0, line.End + 10, 0.0)), "past its end the line runs on straight");
    }

    [Test]
    public void The_tractor_path_runs_straight_between_its_knots_and_its_goal_is_moved_to_the_lines_right()
    {
        var plan = new LinePlan(3);
        plan.Set(0, 10, 0.0);
        plan.Set(1, 20, 0.5);
        plan.Set(2, 30, -0.5);
        Assert.That(plan.OffsetAt(15), Is.EqualTo(0.25).Within(1e-12));
        Assert.That(plan.OffsetAt(25), Is.EqualTo(0.0).Within(1e-12));
        Assert.That(plan.OffsetAt(5), Is.EqualTo(0.0), "held before the first knot");
        Assert.That(plan.OffsetAt(50), Is.EqualTo(-0.5), "held past the last");
        plan.Goal(North(), 13, 7, out double e, out double n);
        Assert.That(e, Is.EqualTo(0.5).Within(1e-12), "the goal 7 m on, half a metre right of a line going north");
        Assert.That(n, Is.EqualTo(20).Within(1e-12));
    }

    [Test]
    public void The_model_of_pure_pursuit_steers_the_way_the_goal_is_by_the_apps_look_ahead()
    {
        var t = PurePursuitTuning.AppDefault;
        // on the line at 8 km/h: the hold look-ahead
        Assert.That(t.LookAheadKmh(8, 0), Is.EqualTo(Math.Max(t.Min, 8 * 0.05 * t.Mult * t.Hold + t.Hold)).Within(1e-12));
        Assert.That(t.LookAheadKmh(8, 1), Is.LessThan(t.LookAheadKmh(8, 0)), "joining a line it looks less far ahead");
        var memory = new PurePursuitMemory();
        double right = PurePursuitModel.Steer(0, 0, 0, 1, 5, 3, 35, 2, 0, 0.1, t, ref memory);
        double left = PurePursuitModel.Steer(0, 0, 0, -1, 5, 3, 35, 2, 0, 0.1, t, ref memory);
        Assert.That(right, Is.GreaterThan(0));
        Assert.That(left, Is.EqualTo(-right).Within(1e-12));
        Assert.That(PurePursuitModel.Steer(0, 0, 0, 2, 0.1, 3, 35, 2, 0, 0.1, t, ref memory), Is.EqualTo(35),
            "never past the lock");
    }

    [Test]
    public void On_a_straight_with_the_rig_on_it_the_planner_plans_the_line_itself()
    {
        var planner = Planner();
        var plan = new LinePlan();
        var now = new ChainState { N = 0, Speed = 3, Eta = 1 };
        Assert.That(planner.Solve(now, North(), new PurePursuitMemory(), 0, plan), Is.True);
        for (int i = 0; i < plan.Knots; i++)
            Assert.That(Math.Abs(plan.Offset(i)), Is.LessThan(0.005), $"knot {i}");
    }

    [Test]
    public void On_a_curve_the_tractor_is_planned_outside_it_as_the_trailed_implement_cuts_inside()
    {
        var planner = Planner();
        var plan = new LinePlan();
        var line = RightCircle(30);
        // settled on the circle: the implement's centre line at its steady angle inside the curve
        double toolHinge = Math.Sqrt(30 * 30 + 1.3 * 1.3);
        double toolRadius = Math.Sqrt(toolHinge * toolHinge - 5 * 5);
        double psi = Math.Atan2(1.3, 30) + Math.Atan2(5, toolRadius);
        var now = new ChainState { Speed = 3, Eta = 1, WheelDeg = Math.Atan(3.0 / 30) * 180 / Math.PI, Psi1 = -psi };
        Assert.That(planner.Solve(now, line, new PurePursuitMemory(), now.WheelDeg, plan), Is.True);
        double mean = 0;
        for (int i = 0; i < plan.Knots; i++) mean += plan.Offset(i) / plan.Knots;
        Assert.That(mean, Is.LessThan(-0.1), "left of a right-hand curve: outside it");
        Assert.That(planner.PredictedOff(planner.PredictedCount - 1), Is.LessThan(0.05).And.GreaterThan(-0.05),
            "the implement planned onto its path");
    }

    [Test]
    public void A_plan_is_made_at_any_speed_forward_and_standing()
    {
        foreach (double speed in new[] { 0.0, 0.05, 0.2, 0.5 })
        {
            var planner = Planner();
            var plan = new LinePlan();
            Assert.That(planner.Solve(new ChainState { Speed = speed, Eta = 1 }, North(), new PurePursuitMemory(), 0, plan),
                Is.True, $"{speed} m/s");
            for (int i = 0; i < plan.Knots; i++)
                Assert.That(Math.Abs(plan.Offset(i)), Is.LessThan(0.005), $"{speed} m/s, knot {i}");
        }
    }

    [Test]
    public void Reversing_or_with_no_line_ahead_there_is_no_plan()
    {
        var planner = Planner();
        var plan = new LinePlan();
        Assert.That(planner.Solve(new ChainState { Speed = -1, Eta = 1 }, North(), new PurePursuitMemory(), 0, plan), Is.False);
        var stub = new LinePreview();
        stub.Clear(0);
        stub.Add(0, 0, 0, 0);
        stub.Add(0, 0.5, 0, 0);
        Assert.That(planner.Solve(new ChainState { Speed = 3, Eta = 1 }, stub, new PurePursuitMemory(), 0, plan), Is.False);
    }

    [Test]
    public void A_solve_allocates_nothing()
    {
        var planner = Planner();
        var plan = new LinePlan();
        var line = RightCircle(40);
        var now = new ChainState { Speed = 3, Eta = 1, WheelDeg = 4 };
        planner.Solve(now, line, new PurePursuitMemory(), 4, plan);
        long before = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 20; i++)
        {
            now.E = 0.01 * i;
            planner.Solve(now, line, new PurePursuitMemory(), 4, plan);
        }
        Assert.That(GC.GetAllocatedBytesForCurrentThread() - before, Is.Zero);
    }
}
