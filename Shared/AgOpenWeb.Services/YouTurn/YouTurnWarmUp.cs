// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Threading;
using AgOpenWeb.Models;
using AgOpenWeb.Models.Base;
using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Models.Pipeline;
using AgOpenWeb.Models.YouTurn;
using AgOpenWeb.Services.Geometry;
using Microsoft.Extensions.Logging;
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
/// The planner's own log goes nowhere; the app's log gets one line when it ends (how many turns, how
/// long) and one for each turn that threw. A turn that throws is left out and the next one is planned,
/// and a thread that cannot be made is a line in the log: it changes nothing the app does
/// (Sourcery on fork #415).
/// </remarks>
public static class YouTurnWarmUp
{
    private static int _started;

    /// <summary>Run it, on a thread of its own, once per process; later calls do nothing. Never throws:
    /// the backend's start goes on whatever happens to it.</summary>
    public static void Start(ILogger? log = null)
    {
        if (Interlocked.Exchange(ref _started, 1) != 0) return;
        try
        {
            new Thread(() => Run(rounds: 2, log, out _))
            {
                IsBackground = true,
                Priority = ThreadPriority.BelowNormal,
                Name = "U-turn warm-up",
            }.Start();
        }
        catch (Exception ex)
        {
            log?.LogWarning("[YouTurn] Warm-up not started: {Error}", ex.Message);
        }
    }

    // The styles and plans it plans turns with: the Sagitta turn (the default) for the front boom's centre and
    // for the pivot, the K-turn (planned for the pivot) and the keyhole (for the boom), so the turn of the style
    // chosen is not the first of its kind (Sourcery on fork #415).
    private static readonly (YouTurnType Style, bool ForTheBoom)[] Rigs =
    {
        (YouTurnType.SagittaStyle, true),
        (YouTurnType.SagittaStyle, false),
        (YouTurnType.KStyle, false),
        (YouTurnType.KeyholeStyle, true),
    };

    /// <summary>The turns it plans, <paramref name="rounds"/> times; how many turns were made (tests). A turn
    /// that throws is counted in <paramref name="failed"/> and the others are still planned.</summary>
    internal static int Run(int rounds, ILogger? log, out int failed, Func<string, bool>? throwIn = null)
    {
        var watch = Stopwatch.StartNew();
        int made = 0, threw = 0;
        void Plan(string what, Func<bool> turn)
        {
            try
            {
                if (throwIn?.Invoke(what) == true) throw new InvalidOperationException("a test's failure");
                if (turn()) made++;
            }
            catch (Exception ex)
            {
                // Only a warm-up: the real planner runs as it would have without it. Said, as a turn that throws
                // here is a fault the real planner can meet too.
                threw++;
                log?.LogWarning("[YouTurn] Warm-up: the turn {What} threw: {Error}", what, ex.Message);
            }
        }

        for (int round = 0; round < rounds; round++)
        {
            foreach (var (style, forTheBoom) in Rigs)
            {
                string rig = $"{style}{(forTheBoom ? " for the boom" : "")}";
                var config = Rig(forTheBoom, style);
                var offset = new PolygonOffsetService();
                var creation = new YouTurnCreationService(NullLogger<YouTurnCreationService>.Instance, offset, config);
                var pathing = new YouTurnPathingService(NullLogger<YouTurnPathingService>.Instance, config);
                var track = Models.Track.Track.FromABLine("AB", new Vec3(0, -200, 0), new Vec3(0, 200, 0));

                // The snake and the normal mode beside a side fence, before an obstacle by the next pass.
                var fenceField = FenceField();
                foreach (bool snake in new[] { true, false })
                    Plan($"{rig}, {(snake ? "the snake" : "the normal mode")} by a side fence", () =>
                    {
                        var machine = new YouTurnStateMachine(creation, pathing, NullLogger<YouTurnStateMachine>.Instance, config);
                        var turn = new YouTurnWorkingState { IsEnabled = true };
                        machine.Tick(new YouTurnStateMachine.TickContext(
                                new Position { Easting = 4, Northing = -120, Heading = 0, Speed = 2.78 },
                                track, fenceField, TurnLine(offset, fenceField), UTurnSkipRows: 2, IsSkipWorkedMode: snake,
                                HeadlandCalculatedWidth: 12, HeadlandDistance: 12),
                            new GuidanceWorkingState { HowManyPathsAway = 0, IsHeadingSameWay = true }, turn);
                        return turn.TurnPath != null;
                    });

                // An obstacle across the pass, a tree on the next pass gone round, an obstacle beside it.
                Plan($"{rig}, before an obstacle", () =>
                {
                    var obstacleField = ObstacleField();
                    var built = creation.CreateTurnPath(new Position { Easting = 4, Northing = -120, Heading = 0 }, track,
                        headingRadians: 0, abHeading: 0, obstacleField, TurnLine(offset, obstacleField),
                        new GuidanceWorkingState { IsHeadingSameWay = true, HowManyPathsAway = 0 },
                        new YouTurnWorkingState { IsTurnLeft = true, DistanceToHeadland = 218 },
                        uTurnSkipRows: 2, headlandCalculatedWidth: 12, headlandDistance: 218);
                    return built.Path != null;
                });
            }
        }
        failed = threw;
        log?.LogInformation("[YouTurn] Warm-up: {Made} turns planned{Threw} in {Seconds:F1} s", made,
            threw > 0 ? $", {threw} threw" : "", watch.Elapsed.TotalSeconds);
        return made;
    }

    // A tractor with an 8 m front boom 4.5 m ahead, an 8 m radius, the teardrop on: most of the planner's ways.
    private static ConfigurationStore Rig(bool forTheBoom, YouTurnType style)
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
        c.Guidance.UTurnStyle = (int)style;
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
