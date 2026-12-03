// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using System.Collections.Generic;
using System.Linq;
using AgOpenWeb.Models;
using AgOpenWeb.Models.Base;
using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Models.Guidance;
using AgOpenWeb.Services.Geometry;
using AgOpenWeb.Services.Track;
using AgOpenWeb.Services.YouTurn;
using NUnit.Framework;

namespace AgOpenWeb.Services.Tests.Track;

/// <summary>
/// A corner of a hard fence a pass runs past with no room for the rig, in the middle of the field
/// (<see cref="FenceCorners"/>), and the pass bent round it as round a Go around obstacle
/// (<see cref="GoAroundPasses"/>). Fork only. Made after a tester's report (Eucaliptal, 3 Dec 2026,
/// a 3 m trailed drill): pass 39L crosses a spike of the fence that comes 0.9 m over its line for
/// 14 m, with 150 m of the pass past it, and the U-turn was made at the spike. The field here is a
/// rectangle with a spike of the same size: x 0 to 100, y 0 to 300, the east fence coming in to
/// x 95.1 between y 145 and 155, and the pass at x 96.
/// </summary>
[TestFixture]
[NonParallelizable] // ConfigurationStore is a singleton.
public class FenceCornersTests
{
    private const double PassEasting = 96;
    private const double SpikeTip = 95.1; // 0.9 m over the pass's line
    private const double Reach = 1.0;     // a 3 m implement less the hard fence guard's 0.5 m

    private static BoundaryPolygon Fence(bool hard = true, double westEasting = 0, IEnumerable<Vec2>? east = null)
    {
        var points = new List<Vec2> { new(westEasting, 0), new(100, 0) };
        points.AddRange(east ?? Spike(145, 155));
        points.Add(new Vec2(100, 300));
        points.Add(new Vec2(westEasting, 300));
        return new BoundaryPolygon
        {
            Points = points.Select(p => new BoundaryPoint(p.Easting, p.Northing, 0)).ToList(),
            IsHard = hard,
        };
    }

    // The east fence coming in to the tip from y `from` - 5 to `to` + 5.
    private static IEnumerable<Vec2> Spike(double from, double to, double tip = SpikeTip) => new[]
    {
        new Vec2(100, from - 5), new Vec2(tip, from), new Vec2(tip, to), new Vec2(100, to + 5),
    };

    private static List<Vec3> TwoPoints(double easting = PassEasting) => new() { new(easting, 0, 0), new(easting, 300, 0) };

    // The pass as the U-turn planner walks it: a point every 2 m, 10 m past the field each way.
    private static List<Vec3> EveryTwoMetres(double easting = PassEasting) =>
        Enumerable.Range(0, 161).Select(i => new Vec3(easting, -10 + 2 * i, 0)).ToList();

    [Test]
    public void A_spike_of_the_fence_across_the_pass_is_a_corner()
    {
        var fence = Fence();
        var corners = FenceCorners.Find(TwoPoints(), fence, Reach);

        Assert.That(corners, Has.Count.EqualTo(1));
        var corner = corners[0];
        Assert.That(corner.Min(p => p.Northing), Is.GreaterThan(140).And.LessThan(145), "from where the spike gets within the rig's reach");
        Assert.That(corner.Max(p => p.Northing), Is.GreaterThan(155).And.LessThan(160));
        Assert.That(corner.Min(p => p.Easting), Is.EqualTo(SpikeTip).Within(0.01), "to the tip");
        Assert.That(corner.Max(p => p.Easting), Is.EqualTo(PassEasting + Reach + 0.05).Within(0.01), "within the rig's reach");
        double e = corner.Average(p => p.Easting), n = corner.Average(p => p.Northing);
        Assert.That(fence.IsPointInside(e, n), Is.False, "ground outside the fence");
    }

    [Test]
    public void The_ends_of_the_pass_are_not_corners()
    {
        // No spike: the pass leaves the field at y 0 and y 300, and the ground outside it there reaches
        // the ends of the line.
        var fence = Fence(east: Array.Empty<Vec2>());
        Assert.That(FenceCorners.Find(TwoPoints(), fence, Reach), Is.Empty);
        Assert.That(FenceCorners.Find(EveryTwoMetres(), fence, Reach), Is.Empty);
    }

    [Test]
    public void A_spike_nearer_the_end_of_the_pass_than_a_landing_is_part_of_the_end()
    {
        // 12 m from where the pass leaves the field: the pass ends there, as before.
        var near = Fence(east: Spike(275, 283));
        Assert.That(FenceCorners.Find(TwoPoints(), near, Reach), Is.Empty);
        // 30 m from it: a corner.
        var further = Fence(east: Spike(255, 265));
        Assert.That(FenceCorners.Find(TwoPoints(), further, Reach), Has.Count.EqualTo(1));
    }

    [Test]
    public void A_fence_along_the_pass_is_not_a_corner()
    {
        // The east fence 0.5 m from the pass for 100 m: the pass runs along the fence, not past a corner.
        var fence = Fence(east: Spike(100, 200, tip: PassEasting + 0.5));
        Assert.That(FenceCorners.Find(TwoPoints(), fence, Reach), Is.Empty);
    }

    [Test]
    public void A_soft_fence_has_no_corners()
    {
        Assert.That(FenceCorners.Find(TwoPoints(), Fence(hard: false), Reach), Is.Empty);
    }

    [Test]
    public void A_spike_the_rig_clears_is_not_a_corner()
    {
        // The tip 1.2 m from the pass, the rig reaching 1.0 m.
        var fence = Fence(east: Spike(145, 155, tip: PassEasting + 1.2));
        Assert.That(FenceCorners.Find(TwoPoints(), fence, Reach), Is.Empty);
    }

    [Test]
    public void A_straight_pass_gets_the_same_corner_whatever_points_it_is_given_by()
    {
        // The pipeline steers an AB pass by its two points, the planner walks it a point every 2 m.
        var fence = Fence();
        var two = FenceCorners.Find(TwoPoints(), fence, Reach);
        var many = FenceCorners.Find(EveryTwoMetres(), fence, Reach);

        Assert.That(many, Has.Count.EqualTo(two.Count));
        for (int i = 0; i < two.Count; i++)
            Assert.That(many[i].Select(p => (p.Easting, p.Northing)), Is.EqualTo(two[i].Select(p => (p.Easting, p.Northing))));
    }

    // ── The pass bent round it ───────────────────────────────────────────

    private static (GoAroundPasses Passes, Models.Track.Track Track) Setup()
    {
        ConfigurationStore.SetInstance(new ConfigurationStore());
        var c = ConfigurationStore.Instance;
        c.Tool.Width = 3;
        c.Tool.Offset = 0;
        c.Tool.Overlap = 0;
        c.NumSections = 1;
        c.Tool.SetSectionWidth(0, 300);
        c.Tool.IsToolTrailing = false;
        c.Tool.IsToolRearFixed = true;
        c.Vehicle.TrackWidth = 1.9;
        c.Guidance.GoAroundRadius = 6;
        c.Guidance.GoAroundMargin = 1;
        var track = Models.Track.Track.FromABLine("AB", new Vec3(PassEasting, 0, 0), new Vec3(PassEasting, 300, 0));
        return (new GoAroundPasses(c, new PolygonOffsetService()), track);
    }

    private static Boundary Field(BoundaryPolygon fence, params BoundaryPolygon[] obstacles) =>
        new() { OuterBoundary = fence, InnerBoundaries = obstacles.ToList() };

    [Test]
    public void The_pass_is_bent_round_a_corner_of_a_hard_fence_with_the_rig_inside_the_fence()
    {
        var (passes, track) = Setup();
        var fence = Fence();
        var boundary = Field(fence);
        var bend = passes.For(track, 0, track.Points, boundary);

        Assert.That(bend, Is.Not.Null);
        Assert.That(bend!.GoneRound, Is.Not.Empty, "the corner is gone round");
        Assert.That(bend.Blocked, Is.Empty);
        Assert.That(bend.Rounds, Is.Empty, "nothing pins the side a corner is gone round");
        Assert.That(passes.FenceCornerReach, Is.EqualTo(Reach).Within(1e-9));

        // Bent into the field (west), as far as the Go around keep-out from the spike's ground, and back.
        var beside = bend.Points.Where(p => p.Northing > 147 && p.Northing < 153).ToList();
        Assert.That(beside, Is.Not.Empty);
        Assert.That(beside.Max(p => p.Easting), Is.LessThanOrEqualTo(SpikeTip - passes.KeepOut + 0.05));
        Assert.That(bend.Points.Where(p => p.Northing < 120 || p.Northing > 180).All(p => Math.Abs(p.Easting - PassEasting) < 1e-6),
            "on the pass away from the spike");

        // The rig fits beside the fence all along the bent pass inside the field (the test the end of a pass is found with).
        var fits = PassEnds.RigFits(fence, PassEnds.RigSides(ConfigurationStore.Instance, onToolLine: false))!;
        var inField = bend.Points.Where(p => p.Northing > 20 && p.Northing < 280).ToList();
        for (int i = 1; i < inField.Count; i++)
            Assert.That(fits(inField[i - 1], inField[i]), Is.True, $"the rig fits at y {inField[i].Northing:F1}");
        // And not along the straight pass: before, the pass ended at the spike.
        Assert.That(fits(new Vec3(PassEasting, 148, 0), new Vec3(PassEasting, 152, 0)), Is.False);
    }

    [Test]
    public void The_U_turn_state_machine_walks_the_bent_pass_and_a_pass_with_no_corner_as_it_is()
    {
        var (passes, track) = Setup();
        var straight = EveryTwoMetres();

        var bent = passes.BentAtFenceCorners(track, 0, straight, Field(Fence()));
        Assert.That(bent, Is.Not.SameAs(straight));
        Assert.That(bent.Min(p => p.Easting), Is.LessThan(SpikeTip - passes.KeepOut + 0.05));

        Assert.That(passes.BentAtFenceCorners(track, 0, straight, Field(Fence(east: Array.Empty<Vec2>()))), Is.SameAs(straight));
        Assert.That(passes.BentAtFenceCorners(track, 0, straight, Field(Fence(hard: false))), Is.SameAs(straight));
    }

    [Test]
    public void A_soft_fence_or_Go_around_switched_off_leaves_the_pass_as_it_is()
    {
        var (passes, track) = Setup();
        Assert.That(passes.For(track, 0, track.Points, Field(Fence(hard: false))), Is.Null, "a soft fence");

        ConfigurationStore.Instance.ForkExtras.Off = ForkExtra.Obstacles;
        Assert.That(passes.For(track, 0, track.Points, Field(Fence())), Is.Null, "Fork Extras: Go around switched off");
    }

    [Test]
    public void A_corner_with_no_room_to_go_round_is_not_told_and_leaves_the_pass_as_it_is()
    {
        // The west fence 4 m from the pass: bent 3.4 m west, the implement's end would be 0.9 m over it.
        var (passes, track) = Setup();
        var boundary = Field(Fence(westEasting: PassEasting - 4));
        var bend = passes.For(track, 0, track.Points, boundary);

        Assert.That(bend?.GoneRound ?? Array.Empty<int>(), Is.Empty, "not gone round");
        Assert.That(bend?.Blocked ?? Array.Empty<int>(), Is.Empty, "no notice and no U-turn before a corner of the fence: the pass ends there, as before");
        var pass = EveryTwoMetres();
        Assert.That(passes.Bent(track, 0, pass, boundary), Is.SameAs(pass));
    }

    [Test]
    public void A_Go_around_obstacle_of_the_field_keeps_its_place_beside_a_corner()
    {
        // A tree on the pass at y 60, chosen as Go around: gone round and pinned as before, the corner
        // gone round too, after it in the list.
        var (passes, track) = Setup();
        var tree = new BoundaryPolygon
        {
            Points = Enumerable.Range(0, 12).Select(k => new BoundaryPoint(
                PassEasting - 1 + Math.Cos(k * Math.PI / 6), 60 + Math.Sin(k * Math.PI / 6), 0)).ToList(),
            IsHard = true,
            AtObstacle = ObstacleAction.GoRound,
        };
        var boundary = Field(Fence(), tree);
        var bend = passes.For(track, 0, track.Points, boundary)!;

        Assert.That(bend.GoneRound, Has.Count.EqualTo(2), "the tree and the corner");
        Assert.That(bend.GoneRound, Does.Contain(0));
        Assert.That(bend.Rounds.Select(r => r.InnerIndex), Is.EquivalentTo(new[] { 0 }), "only the field's own obstacle is pinned");
        Assert.That(boundary.InnerBoundaries, Has.Count.EqualTo(1), "the field's list is left as it is");
        Assert.That(passes.For(track, 0, track.Points, boundary), Is.SameAs(bend), "the same bend while nothing changed");
    }
}
