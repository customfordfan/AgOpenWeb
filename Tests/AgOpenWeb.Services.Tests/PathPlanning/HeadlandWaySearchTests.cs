// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using AgOpenWeb.Models.Base;
using AgOpenWeb.Models.Tool;
using AgOpenWeb.Services.PathPlanning;

namespace AgOpenWeb.Services.Tests.PathPlanning;

/// <summary>
/// The pieces of the way through the headland at a dead end (fork only): the Dubins lengths and
/// poses, the free-ground grid, and the hybrid A* search on a rectangle of a field.
/// </summary>
[TestFixture]
public class HeadlandWaySearchTests
{
    private static Vec2 P(double e, double n) => new(e, n);

    private static List<Vec2> Rect(double e0, double n0, double e1, double n1) =>
        new() { P(e0, n0), P(e1, n0), P(e1, n1), P(e0, n1) };

    [Test]
    public void Every_Dubins_word_ends_on_the_goal()
    {
        var rng = new Random(7);
        Span<DubinsWord> words = stackalloc DubinsWord[DubinsCurve.WordCount];
        for (int trial = 0; trial < 200; trial++)
        {
            var a = new Vec3(rng.NextDouble() * 40, rng.NextDouble() * 40, rng.NextDouble() * 2 * Math.PI);
            var b = new Vec3(rng.NextDouble() * 40, rng.NextDouble() * 40, rng.NextDouble() * 2 * Math.PI);
            double r = 3 + rng.NextDouble() * 8;
            int n = DubinsCurve.Words(a, b, r, words);
            Assert.That(n, Is.GreaterThan(0));
            for (int i = 0; i < n; i++)
            {
                var end = DubinsCurve.PoseAt(in words[i], a, words[i].Length);
                Assert.That(end.Easting, Is.EqualTo(b.Easting).Within(1e-6), $"{words[i].Type} trial {trial}");
                Assert.That(end.Northing, Is.EqualTo(b.Northing).Within(1e-6), $"{words[i].Type} trial {trial}");
                double dh = Math.IEEERemainder(end.Heading - b.Heading, 2 * Math.PI);
                Assert.That(Math.Abs(dh), Is.LessThan(1e-6), $"{words[i].Type} trial {trial}");
            }
        }
    }

    [Test]
    public void The_shortest_Dubins_path_is_as_the_turn_planner_finds_it()
    {
        var a = new Vec3(0, 0, 0);
        var b = new Vec3(10, 0, Math.PI); // a U-turn onto the pass 10 m right, radius 5: a half circle
        Assert.That(DubinsCurve.ShortestLength(a, b, 5), Is.EqualTo(Math.PI * 5).Within(1e-6));
        var c = new Vec3(0, 30, 0); // straight ahead
        Assert.That(DubinsCurve.ShortestLength(a, c, 5), Is.EqualTo(30).Within(1e-6));
    }

    [Test]
    public void A_pose_along_a_right_turn_is_on_its_circle()
    {
        var a = new Vec3(0, 0, 0);
        var b = new Vec3(10, 0, Math.PI);
        var words = new DubinsWord[DubinsCurve.WordCount];
        int n = DubinsCurve.Words(a, b, 5, words);
        var shortest = words.Take(n).OrderBy(w => w.Length).First();
        var mid = DubinsCurve.PoseAt(in shortest, a, shortest.Length / 2);
        Assert.That(mid.Easting, Is.EqualTo(5).Within(1e-6));
        Assert.That(mid.Northing, Is.EqualTo(5).Within(1e-6));
        Assert.That(mid.Heading, Is.EqualTo(Math.PI / 2).Within(1e-6)); // facing east at the top
    }

    [Test]
    public void The_grid_knows_the_fence_the_crop_and_a_hard_obstacle()
    {
        var fence = Rect(0, 0, 100, 100);
        var crop = Rect(10, 10, 90, 90);
        var tree = Rect(40, 94, 42, 96);
        var grid = FreeSpaceGrid.Build(-5, -5, 105, 105, 0.5, fence, crop,
            new[] { new GridObstacle(tree, 1.5, true) }, 5);

        Assert.That(grid.PivotFree(5, 50), Is.True, "the headland");
        Assert.That(grid.PivotFree(50, 50), Is.False, "the crop");
        Assert.That(grid.PivotFree(-2, 50), Is.False, "outside the fence");
        Assert.That(grid.FenceClear(5, 50), Is.EqualTo(5).Within(0.5));
        Assert.That(grid.FenceClear(1, 50), Is.EqualTo(1).Within(0.5));
        Assert.That(grid.FenceClear(-2, 50), Is.EqualTo(0));
        Assert.That(grid.HardClear(41, 90), Is.EqualTo(4).Within(0.5));
        Assert.That(grid.HardClear(41, 95), Is.EqualTo(0));
        Assert.That(grid.HardClear(41, 80), Is.EqualTo(double.PositiveInfinity), "further than asked for");
        Assert.That(grid.PivotFree(41, 92.8), Is.False, "within the tree's room");
        Assert.That(grid.PivotFree(41, 92), Is.True, "past its room");
        Assert.That(grid.InCrop(50, 50), Is.True);
    }

    [Test]
    public void A_soft_obstacle_keeps_the_pivot_out_and_not_the_implement()
    {
        var fence = Rect(0, 0, 50, 50);
        var stone = Rect(24, 24, 26, 26);
        var grid = FreeSpaceGrid.Build(0, 0, 50, 50, 0.5, fence, null, new[] { new GridObstacle(stone, 2, false) }, 5);
        Assert.That(grid.PivotFree(25, 25), Is.False);
        Assert.That(grid.PivotFree(25, 27.6), Is.False);
        Assert.That(grid.PivotFree(25, 29), Is.True);
        Assert.That(grid.HardClear(25, 25), Is.EqualTo(double.PositiveInfinity));
    }

    // ── The search ──────────────────────────────────────────────────────────

    private static readonly ToolGeometry RearDrill = new(ToolMount.RearFixed, 3, 0, -1.5, 0, 0, 0, 0.5);

    private static HybridAStar.Goal GoalInto(double e, double n, double heading, double runOn = 6)
    {
        var tail = new List<Vec3>();
        for (double d = 0.5; d <= runOn; d += 0.5)
            tail.Add(new Vec3(e + Math.Sin(heading) * d, n + Math.Cos(heading) * d, heading));
        return new HybridAStar.Goal(new Vec3(e, n, heading), 0, tail);
    }

    private static HybridAStar.Request Request(Vec3 start, IReadOnlyList<HybridAStar.Goal> goals, FreeSpaceGrid grid,
        ToolGeometry tool, double radius = 6, double fenceMargin = 1.0) =>
        new(start, goals, radius, grid, new RigFootprint(tool, 2.0, 2.6), fenceMargin, true, 1.0, 1.0, 600);

    /// <summary>The field: 100 by 200 m, a narrow headland at the north end (12 m: the rear implement out of the crop, a 6 m turn, half the implement and its 1 m from the fence), wide ones at the
    /// east (30 m) and south (30 m) sides.</summary>
    private static FreeSpaceGrid DeadEndField(out List<Vec2> fence, out List<Vec2> crop)
    {
        fence = Rect(0, 0, 100, 200);
        crop = Rect(10, 30, 70, 188);
        return FreeSpaceGrid.Build(-2, -2, 102, 202, 0.5, fence, crop, Array.Empty<GridObstacle>(), 0);
    }

    [Test]
    public void The_next_pass_beside_in_a_wide_headland_is_reached_by_a_turn()
    {
        var fence = Rect(0, 0, 100, 200);
        var crop = Rect(10, 10, 90, 170);
        var grid = FreeSpaceGrid.Build(-2, -2, 102, 202, 0.5, fence, crop, Array.Empty<GridObstacle>(), 0);
        var start = new Vec3(50, 172.5, 0); // the rear implement just out of the crop
        var goal = GoalInto(56, 172, Math.PI);
        var result = HybridAStar.Search(Request(start, new[] { goal }, grid, RearDrill), CancellationToken.None, out string why);

        Assert.That(result, Is.Not.Null, why);
        AssertDrivable(result!, grid, 6);
        Assert.That(result!.Length, Is.LessThan(60), why);
    }

    [Test]
    public void At_a_dead_end_the_way_goes_round_by_the_wide_headlands()
    {
        var grid = DeadEndField(out _, out _);
        var start = new Vec3(63, 190.5, 0); // the pass at E 63 has just left the crop at its north end
        // The next pass, 3 m over, entered from the south end going north.
        var goal = GoalInto(66, 24, 0);
        var result = HybridAStar.Search(Request(start, new[] { goal }, grid, RearDrill), CancellationToken.None, out string why);

        Assert.That(result, Is.Not.Null, why);
        AssertDrivable(result!, grid, 6);
        // It went east into the wide headland and back along the south one.
        Assert.That(result!.Path.Max(p => p.Easting), Is.GreaterThan(70));
        Assert.That(result.Path.Min(p => p.Northing), Is.LessThan(30));
        TestContext.Out.WriteLine($"{why}, {result.Length:F0} m, {result.Milliseconds} ms");
        Assert.That(result.Milliseconds, Is.LessThan(3000));
    }

    [Test]
    public void The_cheaper_goal_is_taken()
    {
        var grid = DeadEndField(out _, out _);
        var start = new Vec3(63, 190.5, 0);
        var far = GoalInto(66, 24, 0);
        var near = GoalInto(20, 24, 0) with { Bias = 0 };
        var biased = far with { Bias = 200 };
        var result = HybridAStar.Search(Request(start, new[] { biased, near }, grid, RearDrill), CancellationToken.None, out string why);
        Assert.That(result, Is.Not.Null, why);
        TestContext.Out.WriteLine($"{why}, {result!.Length:F0} m, {result.Milliseconds} ms");
        Assert.That(result.GoalIndex, Is.EqualTo(1), "the far pass with 200 m added costs more than the near one: " + why);
    }

    [Test]
    public void With_no_room_anywhere_there_is_no_way()
    {
        var fence = Rect(0, 0, 100, 200);
        var crop = Rect(3, 3, 97, 197); // 3 m all round: the tractor turns no tighter than 6 m
        var grid = FreeSpaceGrid.Build(-2, -2, 102, 202, 0.5, fence, crop, Array.Empty<GridObstacle>(), 0);
        var start = new Vec3(50, 198, 0);
        var goal = GoalInto(53, 4, 0);
        var result = HybridAStar.Search(Request(start, new[] { goal }, grid, RearDrill), CancellationToken.None, out string why);
        Assert.That(result, Is.Null);
        TestContext.Out.WriteLine(why);
    }

    [Test]
    public void A_wide_front_boom_keeps_its_distance_from_the_fence()
    {
        var grid = DeadEndField(out _, out _);
        var boom = new ToolGeometry(ToolMount.FrontFixed, 8, 0, 4.5, 0, 0, 0, 0.5);
        var start = new Vec3(63, 190.5, 0);
        var goal = GoalInto(66, 24, 0);
        var result = HybridAStar.Search(Request(start, new[] { goal }, grid, boom, radius: 8), CancellationToken.None, out string why);

        // The boom 4.5 m ahead and 4 m each side can't turn east in a 12 m headland: no way.
        Assert.That(result, Is.Null, why);
    }

    [Test]
    public void A_trailed_drill_is_followed_round_the_way()
    {
        // A 20 m headland at the north end: the drill is 7 m behind the pivot, out of the crop first.
        var fence = Rect(0, 0, 100, 200);
        var grid = FreeSpaceGrid.Build(-2, -2, 102, 202, 0.5, fence, Rect(10, 30, 70, 180), Array.Empty<GridObstacle>(), 0);
        var drill = new ToolGeometry(ToolMount.Trailing, 3, 0, -1.5, 4.15, 1.6, 0, 1.0);
        var start = new Vec3(63, 187.5, 0);
        var goal = GoalInto(66, 24, 0);
        var result = HybridAStar.Search(Request(start, new[] { goal }, grid, drill), CancellationToken.None, out string why);
        Assert.That(result, Is.Not.Null, why);
        AssertDrivable(result!, grid, 6);

        // The drill swept along the way stays inside the fence.
        var swept = ImplementSweptPath.Compute(result!.Path, drill);
        foreach (var c in swept.RearLeft.Concat(swept.RearRight).Concat(swept.FrontLeft).Concat(swept.FrontRight))
            Assert.That(grid.FenceClear(c.Easting, c.Northing), Is.GreaterThan(0.4));
    }

    [Test]
    public void A_pass_with_no_room_for_the_rig_is_not_searched_for()
    {
        // The pass still to do runs 2 m from the west fence: the 3 m implement on it is 0.5 m from the
        // fence, where it keeps 1 m. No way can end on it, and the search said so at once instead of
        // looking until its time ran out (3 s a try on Tapada da Casa, the farm job harness, 1 Dec 2026).
        var grid = DeadEndField(out _, out _);
        var clock = System.Diagnostics.Stopwatch.StartNew();
        var result = HybridAStar.Search(Request(new Vec3(63, 190.5, 0), new[] { GoalInto(2, 24, 0) }, grid, RearDrill),
            CancellationToken.None, out string why);
        clock.Stop();
        TestContext.Out.WriteLine($"{why}, {clock.ElapsedMilliseconds} ms");
        Assert.That(result, Is.Null);
        Assert.That(why, Is.EqualTo("no room for the rig on any pass still to do near"));
        Assert.That(clock.ElapsedMilliseconds, Is.LessThan(500));
    }

    [Test]
    public void A_way_that_cannot_leave_its_start_says_what_stops_it()
    {
        // The tractor 4.5 m from the north fence, facing it: a step on in any direction takes its front
        // wheels nearer the fence than they keep. The log said only "no way through (1 poses)" (every
        // dead end of the farm job harness on Tapada da Casa, 1 Dec 2026).
        var grid = DeadEndField(out _, out _);
        var result = HybridAStar.Search(Request(new Vec3(63, 195.5, 0), new[] { GoalInto(66, 24, 0) }, grid, RearDrill),
            CancellationToken.None, out string why);
        TestContext.Out.WriteLine(why);
        Assert.That(result, Is.Null);
        Assert.That(why, Does.StartWith("no way on from where it starts: "));
        Assert.That(why, Does.Contain("straight on, the front wheels"));
    }

    [Test]
    public void A_cancelled_search_stops()
    {
        var grid = DeadEndField(out _, out _);
        using var cts = new CancellationTokenSource();
        cts.Cancel();
        var result = HybridAStar.Search(Request(new Vec3(63, 190.5, 0), new[] { GoalInto(66, 24, 0) }, grid, RearDrill),
            cts.Token, out string why);
        Assert.That(result, Is.Null);
        Assert.That(why, Is.EqualTo("cancelled"));
    }

    /// <summary>Points about 0.25 m apart, never bent tighter than the radius (a little slack for the
    /// joins), the pivot on free ground up to the goal.</summary>
    private static void AssertDrivable(HybridAStar.Result result, FreeSpaceGrid grid, double radius)
    {
        var path = result.Path;
        for (int i = 1; i < path.Count; i++)
        {
            double step = Math.Sqrt(Math.Pow(path[i].Easting - path[i - 1].Easting, 2) + Math.Pow(path[i].Northing - path[i - 1].Northing, 2));
            Assert.That(step, Is.LessThan(0.6), $"gap at {i}");
        }
        for (int i = 2; i < path.Count; i++)
        {
            double h1 = Math.Atan2(path[i - 1].Easting - path[i - 2].Easting, path[i - 1].Northing - path[i - 2].Northing);
            double h2 = Math.Atan2(path[i].Easting - path[i - 1].Easting, path[i].Northing - path[i - 1].Northing);
            double dh = Math.Abs(Math.IEEERemainder(h2 - h1, 2 * Math.PI));
            double ds1 = Math.Sqrt(Math.Pow(path[i - 1].Easting - path[i - 2].Easting, 2) + Math.Pow(path[i - 1].Northing - path[i - 2].Northing, 2));
            double ds2 = Math.Sqrt(Math.Pow(path[i].Easting - path[i - 1].Easting, 2) + Math.Pow(path[i].Northing - path[i - 1].Northing, 2));
            if (ds1 < 0.05 || ds2 < 0.05) continue;
            Assert.That(dh / ((ds1 + ds2) / 2), Is.LessThan(1.05 / radius), $"too tight at {i}");
        }
        for (int i = 0; i <= result.OnGoalAt; i++)
            Assert.That(grid.PivotFree(path[i].Easting, path[i].Northing), Is.True, $"pivot in the crop at {i}");
    }
}

[TestFixture, Explicit("prints how the search does")]
public class HeadlandWaySearchBench
{
    [Test]
    public void Bench()
    {
        var fence = new List<Vec2> { new(0, 0), new(100, 0), new(100, 200), new(0, 200) };
        var crop = new List<Vec2> { new(10, 30), new(70, 30), new(70, 189), new(10, 189) };
        var grid = FreeSpaceGrid.Build(-2, -2, 102, 202, 0.5, fence, crop, Array.Empty<GridObstacle>(), 0);
        var tool = new ToolGeometry(ToolMount.RearFixed, 3, 0, -1.5, 0, 0, 0, 0.5);
        foreach (var (e, n, h) in new[] { (20.0, 24.0, 0.0), (66.0, 24.0, 0.0), (40.0, 24.0, 0.0), (13.0, 188.0, Math.PI) })
        {
            var tail = new List<Vec3>();
            var goal = new HybridAStar.Goal(new Vec3(e, n, h), 0, tail);
            var q = new HybridAStar.Request(new Vec3(63, 190.5, 0), new[] { goal }, 6, grid, new RigFootprint(tool, 2, 2.6), 1, true, 1, 1, 600);
            var res = HybridAStar.Search(q, CancellationToken.None, out string why);
            TestContext.Out.WriteLine($"goal {e},{n}: {why}; {res?.Length:F0} m in {res?.Milliseconds} ms");
        }
    }
}
