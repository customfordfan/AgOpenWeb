// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using System.Collections.Generic;
using System.Linq;
using AgOpenWeb.Models;
using AgOpenWeb.Models.Base;
using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Models.Pipeline;
using AgOpenWeb.Services.Geometry;
using AgOpenWeb.Services.YouTurn;
using Microsoft.Extensions.Logging;
using Microsoft.Extensions.Logging.Abstractions;
using NUnit.Framework;

namespace AgOpenWeb.Services.Tests.YouTurn;

/// <summary>
/// The teardrop U-turn where an obstacle stops the pass (<see cref="GuidanceConfig.UTurnTeardrop"/>,
/// <c>YouTurnCreationService.Teardrop.cs</c>): a pass runs into an obstacle whose face slants away
/// on the side away from the next pass, as Inner 1 on a tester's field does beside pass 28R (Couto
/// da Ribeira, 27 Nov 2026). The usual turn onto the pass beside is stopped by the face on the next
/// pass's side; the teardrop loops the other way, where the face is further off, and leaves the pass
/// later. With no such room, at the field's edge, onto a pass twice the radius away, or with the
/// setting off, the turn is the usual one. Fork only.
/// </summary>
[TestFixture, NonParallelizable] // ConfigurationStore is a singleton.
public class TeardropTurnPlanTests
{
    private const double Distance = 1.0, Radius = 6.0, Width = 6.0;
    private const double FaceSouth = 40;

    private static YouTurnCreationService NewCreation(bool teardrop, ILogger<YouTurnCreationService>? logger = null,
        double frontReach = 0)
    {
        ConfigurationStore.SetInstance(new ConfigurationStore());
        var c = ConfigurationStore.Instance;
        if (frontReach > 0)
        {
            c.Vehicle.Wheelbase = 2.9;
            c.Vehicle.FrontHitchLength = frontReach - 0.2;
            c.Tool.SetToolType("front");
            c.Tool.WorkingPointFromHitch = 0.2;
            c.Tool.Width = Width;
            c.Tool.Offset = 0;
            c.Guidance.UTurnForFrontTool = true;
        }
        c.Tool.Overlap = 0;
        c.NumSections = 1;
        c.Tool.SetSectionWidth(0, (int)(Width * 100));
        c.Guidance.UTurnDistanceFromBoundary = Distance;
        c.Guidance.UTurnRadius = Radius;
        c.Guidance.UTurnStyle = 0;
        c.Guidance.UTurnTeardrop = teardrop;
        return new YouTurnCreationService(logger ?? NullLogger<YouTurnCreationService>.Instance, new PolygonOffsetService(), c);
    }

    [TearDown]
    public void TearDown() => ConfigurationStore.SetInstance(new ConfigurationStore());

    private static BoundaryPolygon Ring(params (double E, double N)[] points)
    {
        var p = new BoundaryPolygon();
        foreach (var (e, n) in points) p.Points.Add(new BoundaryPoint(e, n, 0));
        p.UpdateBounds();
        return p;
    }

    /// <summary>
    /// A 200 x 300 m field and an obstacle (a U-turn one) across pass 0 (x = 3) and the pass beside it
    /// to the west: its face square to the passes at y = 40 west of x = 0 and, with
    /// <paramref name="slanted"/>, going away at 45° east of it (y = 40 + x); else square all along.
    /// </summary>
    /// <remarks>With <paramref name="wall"/>, a second obstacle along the pass on its east side, 9 m off
    /// it, from the face south: no room for a loop on the free side.</remarks>
    private static Boundary Field(bool slanted, bool obstacle = true, bool hard = false, bool wall = false)
    {
        var b = new Boundary { OuterBoundary = Ring((-100, -150), (100, -150), (100, 150), (-100, 150)) };
        if (!obstacle) return b;
        var inner = slanted
            ? Ring((-40, FaceSouth), (0, FaceSouth), (40, FaceSouth + 40), (40, 120), (-40, 120))
            : Ring((-40, FaceSouth), (40, FaceSouth), (40, 120), (-40, 120));
        inner.AtObstacle = ObstacleAction.Turn;
        inner.IsHard = hard;
        b.InnerBoundaries.Add(inner);
        if (wall)
        {
            var w = Ring((12, -100), (40, -100), (40, FaceSouth), (12, FaceSouth));
            w.AtObstacle = ObstacleAction.Turn;
            b.InnerBoundaries.Add(w);
        }
        return b;
    }

    /// <summary>Where the path comes onto the pass beside for good, m north: its first point from
    /// which every point on is within 0.3 m of it.</summary>
    private static double JoinsPassBeside(List<Vec3> path)
    {
        double x = PassX - Width;
        int j = path.Count - 1;
        while (j > 0 && Math.Abs(path[j - 1].Easting - x) <= 0.3) j--;
        return path[j].Northing;
    }

    private static List<Vec3> Headland() => new()
    {
        new(-80, -130, 0), new(80, -130, 0), new(80, 130, 0), new(-80, 130, 0),
    };

    private static readonly Models.Track.Track Line =
        Models.Track.Track.FromABLine("AB", new Vec3(0, -200, 0), new Vec3(0, 200, 0));

    private static double PassX => Models.Track.PassGeometry.EdgeOffset(Line, Width);

    /// <summary>On pass 0 going north from y = 0, the turn to the left (west) onto the pass beside, or
    /// <paramref name="skip"/> rows further.</summary>
    private static YouTurnCreationService.TurnPathResult Turn(YouTurnCreationService creation, Boundary field, int skip = 0)
    {
        var pos = new Position { Easting = PassX, Northing = 0, Heading = 0 };
        var guidance = new GuidanceWorkingState { IsHeadingSameWay = true, HowManyPathsAway = 0 };
        var turn = new YouTurnWorkingState { IsTurnLeft = true };
        return creation.CreateTurnPath(pos, Line, headingRadians: 0, abHeading: 0, field, Headland(), guidance, turn,
            uTurnSkipRows: skip, headlandCalculatedWidth: 20, headlandDistance: 20);
    }

    private static double DistanceTo(BoundaryPolygon ring, Vec3 p)
    {
        double best = double.MaxValue;
        var pts = ring.Points;
        for (int i = 0, j = pts.Count - 1; i < pts.Count; j = i++)
            best = Math.Min(best, GeometryMath.PointToSegmentDistance(p.Easting, p.Northing,
                pts[j].Easting, pts[j].Northing, pts[i].Easting, pts[i].Northing));
        return best;
    }

    [Test]
    public void Where_an_obstacle_stops_the_pass_with_room_beside_it_the_teardrop_leaves_the_pass_later()
    {
        var field = Field(slanted: true);
        var usual = Turn(NewCreation(teardrop: false), field);
        var log = new ListLogger();
        var tear = Turn(NewCreation(teardrop: true, log), field);

        TestContext.Out.WriteLine($"usual: leaves {usual.ArcStart?.Northing:F1}, {usual.UnworkedAtEnds:F1} m to do, {usual.Path?.Count} points; "
            + $"teardrop: leaves {tear.ArcStart?.Northing:F1}, {tear.UnworkedAtEnds:F1} m to do, {tear.Path?.Count} points, "
            + $"east to {tear.Path?.Max(p => p.Easting):F1}, ends ({tear.Path?[^1].Easting:F1}, {tear.Path?[^1].Northing:F1})");
        Assert.That(usual.Path, Is.Not.Null);
        Assert.That(usual.AtObstacle && !usual.Teardrop, Is.True, "the usual turn before the obstacle");
        Assert.That(tear.Path, Is.Not.Null);
        Assert.That(tear.Teardrop, Is.True, "the teardrop where it leaves less to do");
        Assert.That(tear.AtObstacle, Is.True);
        Assert.That(tear.UsedFallback, Is.False);
        Assert.That(tear.ArcStart!.Value.Northing, Is.GreaterThan(usual.ArcStart!.Value.Northing + 5),
            $"leaves the pass later: {tear.ArcStart.Value.Northing:F1} m against {usual.ArcStart.Value.Northing:F1} m");
        Assert.That(tear.UnworkedAtEnds, Is.Not.NaN);
        Assert.That(log.Lines.Any(l => l.StartsWith("[YouTurn] The teardrop instead:")), Is.True,
            "the turn planned was made and measured, and the teardrop left less to do: " + string.Join(" | ", log.Lines.Where(l => l.Contains("teardrop"))));

        var path = tear.Path!;
        var end = path[^1];
        Assert.That(end.Easting, Is.EqualTo(PassX - Width).Within(0.3), "ends on the pass beside");
        Assert.That(end.Northing, Is.LessThan(tear.ArcStart.Value.Northing), "and runs on along it back south");
        Assert.That(path.Max(p => p.Easting), Is.GreaterThan(PassX + 2 * Radius - 1), "the loop is on the free side, to the east");
        double nearest = path.Min(p => DistanceTo(field.InnerBoundaries[0], p));
        Assert.That(nearest, Is.GreaterThan(Distance - 0.25), "the U-turn distance from the obstacle");
        Assert.That(path.All(p => Math.Abs(p.Easting) < 100 && Math.Abs(p.Northing) < 150), Is.True, "inside the field");
    }

    [Test]
    public void A_hard_obstacle_too_keeps_the_implement_off_it()
    {
        var field = Field(slanted: true, hard: true);
        var tear = Turn(NewCreation(teardrop: true), field);
        Assert.That(tear.Path, Is.Not.Null);
        Assert.That(tear.Teardrop, Is.True);
        var swept = Models.Tool.ImplementSweptPath.Compute(tear.Path!, YouTurnCreationService.BuildToolGeometry(ConfigurationStore.Instance));
        var fence = field.InnerBoundaries[0].Points.Select(p => new Vec2(p.Easting, p.Northing)).ToList();
        var clearance = Models.Guidance.TurnClearance.Evaluate(swept, fence, Models.Guidance.TurnClearance.KeepSide.Outside, Distance);
        Assert.That(clearance.IsClear, Is.True, $"the implement {clearance.MaxIntrusion:F2} m inside the margin");
    }

    [Test]
    public void Planned_for_a_front_implement_its_centre_keeps_off_the_obstacle()
    {
        // A front implement 4.7 m ahead, the turn planned for its centre (radius 7.6 m with R 6).
        const double reach = 4.7;
        var field = Field(slanted: true);
        var usual = Turn(NewCreation(teardrop: false, frontReach: reach), field);
        var tear = Turn(NewCreation(teardrop: true, frontReach: reach), field);
        TestContext.Out.WriteLine($"front: usual leaves {usual.ToolLeavesPassAt?.Northing:F1}, teardrop {tear.ToolLeavesPassAt?.Northing:F1}, {tear.UnworkedAtEnds:F1} m to do");

        Assert.That(tear.Path, Is.Not.Null);
        Assert.That(tear.Teardrop, Is.True);
        Assert.That(tear.ToolLeavesPassAt, Is.Not.Null, "planned for the implement");
        Assert.That(tear.ToolLeavesPassAt!.Value.Northing, Is.GreaterThan(usual.ToolLeavesPassAt!.Value.Northing + 5));
        var toolPath = Models.Tool.RigGeometry.PathOfPointAhead(tear.Path!, reach);
        double nearest = toolPath.Min(p => DistanceTo(field.InnerBoundaries[0], p));
        Assert.That(nearest, Is.GreaterThan(Distance - 0.25), "the implement's centre the U-turn distance from the obstacle");
        Assert.That(toolPath[^1].Easting, Is.EqualTo(PassX - Width).Within(0.3), "and on the pass beside at the end");
    }

    [Test]
    public void The_teardrop_comes_onto_the_pass_beside_about_a_radius_below_the_obstacle()
    {
        // The plain teardrop crosses its own pass a radius below where it leaves it and lands 10 m
        // further back; the shape kept veers east first, loops under the slanting face and comes back
        // across the pass near its end. The face is at y = 40 over the pass beside, its turn line 1 m
        // before it (the tester asked for both ends as near the obstacle as can be, 1 Dec 2026).
        var field = Field(slanted: true);
        var log = new ListLogger();
        var tear = Turn(NewCreation(teardrop: true, log), field);
        TestContext.Out.WriteLine(string.Join(Environment.NewLine, log.Lines.Where(l => l.Contains("eardrop"))));
        Assert.That(tear.Teardrop, Is.True);
        double joins = JoinsPassBeside(tear.Path!);
        double top = FaceSouth - Distance;
        TestContext.Out.WriteLine($"leaves the pass at {tear.ArcStart?.Northing:F1}, joins the pass beside at {joins:F1}, {tear.UnworkedAtEnds:F1} m to do");
        Assert.That(top - joins, Is.LessThan(Radius + 2), "joins the pass beside about a radius below the turn line");
        Assert.That(top - tear.ArcStart!.Value.Northing, Is.LessThan(Radius), "and leaves its own pass near it");
        Assert.That(tear.UnworkedAtEnds, Is.LessThan(8));
        Assert.That(log.Lines.Any(l => l.StartsWith("[YouTurn] Teardrop: veer ") && !l.StartsWith("[YouTurn] Teardrop: veer 0°")), Is.True,
            "a shape that veers into the free side first");
    }

    [Test]
    public void Under_a_face_square_to_the_passes_the_teardrop_runs_along_it_on_the_free_side()
    {
        // Square all along, the face leaves room under it on the free side too: the loop is made
        // along it, and the turn comes back across the pass near its end. The plain teardrop left
        // 20.5 m of the two passes there, the usual turn 20.0 m.
        var field = Field(slanted: false);
        var log = new ListLogger();
        var on = Turn(NewCreation(teardrop: true, log), field);
        TestContext.Out.WriteLine(string.Join(Environment.NewLine, log.Lines.Where(l => l.Contains("eardrop"))));
        Assert.That(on.Teardrop, Is.True);
        Assert.That(on.UnworkedAtEnds, Is.LessThan(14));
        double nearest = on.Path!.Min(p => DistanceTo(field.InnerBoundaries[0], p));
        Assert.That(nearest, Is.GreaterThan(Distance - 0.25), "the U-turn distance from the obstacle");
    }

    [Test]
    public void With_no_room_beside_the_obstacle_the_usual_turn()
    {
        var field = Field(slanted: false, wall: true);
        var usual = Turn(NewCreation(teardrop: false), field);
        var log = new ListLogger();
        var on = Turn(NewCreation(teardrop: true, log), field);
        TestContext.Out.WriteLine(string.Join(Environment.NewLine, log.Lines.Where(l => l.Contains("teardrop"))));
        Assert.That(on.Path, Is.Not.Null);
        Assert.That(on.UnworkedAtEnds, Is.Not.NaN, "measured with the setting on");
        Assert.That(on.Teardrop, Is.False, "the teardrop leaves no less to do there");
        Assert.That(on.ArcStart!.Value.Northing, Is.EqualTo(usual.ArcStart!.Value.Northing).Within(1e-6));
        Assert.That(on.Path!.Count, Is.EqualTo(usual.Path!.Count));
    }

    [Test]
    public void At_the_field_s_edge_the_usual_turn()
    {
        var on = Turn(NewCreation(teardrop: true), Field(slanted: true, obstacle: false));
        Assert.That(on.Path, Is.Not.Null);
        Assert.That(on.AtObstacle || on.Teardrop, Is.False);
    }

    [Test]
    public void Switched_off_on_the_Fork_Extras_page_the_usual_turn_as_official()
    {
        // Fork Extras › The U-turn tab's extras off: the setting is kept but no teardrop is made.
        var field = Field(slanted: true);
        var usual = Turn(NewCreation(teardrop: false), field);
        var creation = NewCreation(teardrop: true);
        ConfigurationStore.Instance.ForkExtras.Off = ForkExtra.UTurnExtras;
        var off = Turn(creation, field);

        Assert.That(ConfigurationStore.Instance.Guidance.UTurnTeardrop, Is.True, "the operator's setting is kept");
        Assert.That(YouTurnCreationService.TeardropReach(ConfigurationStore.Instance), Is.EqualTo(0), "no pass is a teardrop's");
        Assert.That(off.Teardrop, Is.False);
        Assert.That(off.UnworkedAtEnds, Is.NaN, "nothing measured for it");
        Assert.That(off.Path, Has.Count.EqualTo(usual.Path!.Count));
        for (int i = 0; i < usual.Path.Count; i++)
            Assert.That(GeometryMath.Distance(off.Path![i], usual.Path[i]), Is.LessThan(1e-9), $"point {i}");
    }

    [Test]
    public void Not_onto_a_pass_twice_the_radius_away()
    {
        var on = Turn(NewCreation(teardrop: true), Field(slanted: true), skip: 1);
        Assert.That(on.Teardrop, Is.False);
    }

    private sealed class ListLogger : ILogger<YouTurnCreationService>
    {
        public readonly List<string> Lines = new();
        public IDisposable? BeginScope<TState>(TState state) where TState : notnull => null;
        public bool IsEnabled(LogLevel logLevel) => true;
        public void Log<TState>(LogLevel logLevel, EventId eventId, TState state, Exception? exception, Func<TState, Exception?, string> formatter)
            => Lines.Add(formatter(state, exception));
    }
}
