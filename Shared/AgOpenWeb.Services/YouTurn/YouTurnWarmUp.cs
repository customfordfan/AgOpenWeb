// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using AgOpenWeb.Models;
using AgOpenWeb.Models.Base;
using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Models.Pipeline;
using AgOpenWeb.Services.Geometry;
using Microsoft.Extensions.Logging.Abstractions;

namespace AgOpenWeb.Services.YouTurn;

/// <summary>
/// The U-turn planner run once when the app starts, on a field of its own, so that the first turn looked
/// for in a real field is as quick as the ones after it (fork only). The first time the program runs a
/// piece of code, .NET compiles it, and compiles it again, faster, once it is used a lot: on a tester's
/// field (Couto da Ribeira, 28R before Inner 1, the Puma's 8 m front boom planned for, the snake;
/// 1 Dec 2026, in the cloud) the first turn onto pass 30 took 1.88 s to build and the same turn again,
/// in the same app, 0.36 s. One try in it, the omega turn looked for along the pass, took 0.48 s the
/// first time and 0.14 s the next. A build stops between its tries when a GPS cycle's time is up
/// (<see cref="YouTurnCreationService.TurnBuild"/>), but not inside a try: on a slower tablet the first
/// slow try alone could reach the 1 s guard (#169).
/// </summary>
/// <remarks>
/// Thread: a background thread of its own, below normal priority, started once per process
/// (<see cref="Start"/>; the backend starts it, and on Android and iOS the process outlives the
/// backend). It builds its own configuration store, services, track and field: nothing it touches is
/// the app's, but the trailed open turn's shapes (<c>YouTurnCreationService.OpenShapes</c>, locked).
/// Its log goes nowhere, and a failure in it is dropped: it changes nothing the app does.
/// </remarks>
public static class YouTurnWarmUp
{
    private static int _started;

    /// <summary>Run it, on a thread of its own, once per process; later calls do nothing.</summary>
    public static void Start()
    {
        if (Interlocked.Exchange(ref _started, 1) != 0) return;
        new Thread(() => Run(rounds: 2))
        {
            IsBackground = true,
            Priority = ThreadPriority.BelowNormal,
            Name = "U-turn warm-up",
        }.Start();
    }

    /// <summary>The turns it plans, <paramref name="rounds"/> times; how many turns were made (tests).</summary>
    internal static int Run(int rounds)
    {
        int made = 0;
        try
        {
            for (int round = 0; round < rounds; round++)
            {
                foreach (bool forTheBoom in new[] { true, false })
                {
                    var config = Rig(forTheBoom);
                    var offset = new PolygonOffsetService();
                    var creation = new YouTurnCreationService(NullLogger<YouTurnCreationService>.Instance, offset, config);
                    var pathing = new YouTurnPathingService(NullLogger<YouTurnPathingService>.Instance, config);
                    var track = Models.Track.Track.FromABLine("AB", new Vec3(0, -200, 0), new Vec3(0, 200, 0));

                    // The snake and the normal mode beside a side fence, before an obstacle by the next pass.
                    var fenceField = FenceField();
                    foreach (bool snake in new[] { true, false })
                    {
                        var machine = new YouTurnStateMachine(creation, pathing, NullLogger<YouTurnStateMachine>.Instance, config);
                        var turn = new YouTurnWorkingState { IsEnabled = true };
                        machine.Tick(new YouTurnStateMachine.TickContext(
                                new Position { Easting = 4, Northing = -120, Heading = 0, Speed = 2.78 },
                                track, fenceField, TurnLine(offset, fenceField), UTurnSkipRows: 2, IsSkipWorkedMode: snake,
                                HeadlandCalculatedWidth: 12, HeadlandDistance: 12),
                            new GuidanceWorkingState { HowManyPathsAway = 0, IsHeadingSameWay = true }, turn);
                        if (turn.TurnPath != null) made++;
                    }

                    // An obstacle across the pass, a tree on the next pass gone round, an obstacle beside it.
                    var obstacleField = ObstacleField();
                    var built = creation.CreateTurnPath(new Position { Easting = 4, Northing = -120, Heading = 0 }, track,
                        headingRadians: 0, abHeading: 0, obstacleField, TurnLine(offset, obstacleField),
                        new GuidanceWorkingState { IsHeadingSameWay = true, HowManyPathsAway = 0 },
                        new YouTurnWorkingState { IsTurnLeft = true, DistanceToHeadland = 218 },
                        uTurnSkipRows: 2, headlandCalculatedWidth: 12, headlandDistance: 218);
                    if (built.Path != null) made++;
                }
            }
        }
        catch (Exception)
        {
            // Only a warm-up: the real planner runs as it would have without it.
        }
        return made;
    }

    // A tractor with an 8 m front boom 4.5 m ahead, an 8 m radius, the teardrop on: most of the planner's ways.
    private static ConfigurationStore Rig(bool forTheBoom)
    {
        var c = new ConfigurationStore();
        const double width = 8;
        c.Vehicle.Wheelbase = 2.9;
        c.Vehicle.TrackWidth = 2.0;
        c.Vehicle.ThreePointHitchLength = c.Vehicle.FrontHitchLength = 4.5;
        c.Tool.Width = width;
        c.Tool.Overlap = 0;
        c.Tool.Offset = 0;
        c.Tool.WorkingPointFromHitch = 0;
        c.Tool.IsToolFrontFixed = true;
        c.Tool.IsToolRearFixed = false;
        c.Tool.IsToolTrailing = false;
        c.Tool.IsToolTBT = false;
        c.NumSections = 1;
        c.Tool.SetSectionWidth(0, (int)(width * 100));
        c.Guidance.UTurnDistanceFromBoundary = 2.0;
        c.Guidance.UTurnRadius = 8.0;
        c.Guidance.UTurnExtension = 20.0;
        c.Guidance.UTurnStyle = 0;
        c.Guidance.UTurnForFrontTool = forTheBoom;
        c.Guidance.UTurnTeardrop = true;
        return c;
    }

    private static BoundaryPolygon Ring(IEnumerable<(double E, double N)> points, ObstacleAction at = ObstacleAction.Turn, bool hard = true)
    {
        var p = new BoundaryPolygon
        {
            Points = points.Select(q => new BoundaryPoint(q.E, q.N, 0)).ToList(),
            AtObstacle = at,
            IsHard = hard,
        };
        p.UpdateBounds();
        return p;
    }

    private static IEnumerable<(double, double)> Circle(double e, double n, double r) =>
        Enumerable.Range(0, 24).Select(i => 2 * Math.PI * i / 24).Select(a => (e + r * Math.Cos(a), n + r * Math.Sin(a)));

    // A hard fence 7 m east of the pass driven, and a hard obstacle beside the pass the turn lands on.
    private static Boundary FenceField()
    {
        var field = new Boundary { OuterBoundary = Ring(new[] { (-100.0, -150.0), (11.0, -150.0), (11.0, 100.0), (-100.0, 100.0) }) };
        field.InnerBoundaries.Add(Ring(Circle(-24, 70, 3)));
        return field;
    }

    private static Boundary ObstacleField()
    {
        var field = new Boundary { OuterBoundary = Ring(new[] { (-100.0, -150.0), (100.0, -150.0), (100.0, 100.0), (-100.0, 100.0) }) };
        field.InnerBoundaries.Add(Ring(new[] { (-12.0, 38.0), (12.0, 38.0), (12.0, 42.0), (-12.0, 42.0) }));
        field.InnerBoundaries.Add(Ring(Circle(-17, 8, 1.5), ObstacleAction.GoRound, hard: false));
        field.InnerBoundaries.Add(Ring(Circle(-33, -5, 2)));
        return field;
    }

    private static List<Vec3> TurnLine(PolygonOffsetService offset, Boundary field) =>
        offset.CreateInwardOffset(field.OuterBoundary!.Points.Select(p => new Vec2(p.Easting, p.Northing)).ToList(), 2.0)!
            .Select(p => new Vec3(p.Easting, p.Northing, 0)).ToList();
}
