// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using System.Collections.Generic;
using System.Diagnostics;
using AgOpenWeb.Models;
using AgOpenWeb.Models.Base;
using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Models.Pipeline;
using AgOpenWeb.Models.YouTurn;
using Microsoft.Extensions.Logging;

namespace AgOpenWeb.Services.YouTurn;

/// <summary>
/// The teardrop U-turn where an obstacle stops the pass (U-turn tab › <i>Teardrop at obstacles</i>,
/// <see cref="GuidanceConfig.UTurnTeardrop"/>, off by default; fork only). A turn before an
/// obstacle, or one an obstacle seated back, leaves the end of its pass to do: a sagitta turn onto
/// the pass beside reaches 12.7 m past where it leaves the pass (8 m passes, a 5.4 m radius), and
/// the obstacle's turn line is where its top stops. The teardrop (<see cref="TeardropTurnGeometry"/>)
/// loops the other way, into the room on the free side, and reaches one radius past: on a tester's
/// field (Couto da Ribeira, 27 Nov 2026, an 8 m front boom 4.7 m ahead, pass 28R before Inner 1) the
/// boom would stop 5 m before the obstacle's turn line where the sagitta turn stops it 15 m before.
/// It lands behind where it leaves the pass and drives over the crop on the free side, so it is
/// made only where an obstacle stops the pass or seated the turn back, and only when it leaves
/// less of the two passes to do than the turn planned (<see cref="TurnPathResult.UnworkedAtEnds"/>),
/// by <see cref="TeardropMinGain"/> at least. It is held to every check a turn is held to, planned
/// for a front implement's centre when the operator chose that. Never no turn where there was one:
/// with no teardrop the turn planned stays.
/// Thread: as the rest of the planner, called inside the GPS cycle on the pipeline's worker thread
/// (the U-turn step's state machine); <c>_teardropTotalTurn</c> is written and read within one build
/// on that thread, and the setting is read from the configuration store as each build starts.
/// </summary>
public partial class YouTurnCreationService
{
    /// <summary>How much less the teardrop must leave to do than the turn planned, m: it is longer
    /// and drives over the crop on the free side.</summary>
    public const double TeardropMinGain = 2.0;

    /// <summary>How far along each pass <see cref="TurnPathResult.UnworkedAtEnds"/> looks, m.</summary>
    public const double TeardropUnworkedReach = 100.0;

    /// <summary>A point of the path this near the next pass is on it, m.</summary>
    private const double JoinTolerance = 0.3;

    // The whole turning of the last teardrop built (TeardropTurnGeometry.TotalTurn): the planner's
    // loop guard reads it.
    private double _teardropTotalTurn;

    /// <summary>
    /// The passes a teardrop can be made onto, m to the side: twice the radius it is planned at
    /// (a front implement's when the operator chose that), 0 with the setting off or a K-turn. The
    /// snake's search looks at the pass beside within it (YouTurnStateMachine).
    /// </summary>
    public static double TeardropReach(ConfigurationStore config)
    {
        if (!config.Guidance.UTurnTeardrop || MapTurnStyle(config.Guidance.UTurnStyle) == YouTurnType.KStyle) return 0;
        var plan = FrontToolPlanFor(config);
        return 2 * Math.Max(config.Guidance.UTurnRadius, plan.On ? plan.Radius : 0);
    }

    /// <summary>
    /// The teardrop in place of <paramref name="made"/> where an obstacle stops the pass or seated the
    /// turn back, the next pass nearer than twice the radius, and the teardrop leaves less to do; else
    /// <paramref name="made"/>. Its tries one step each (null), then the result.
    /// </summary>
    private IEnumerable<TurnPathResult?> TeardropInstead(
        TurnPathResult made,
        Position currentPosition,
        Models.Track.Track selectedTrack,
        double headingRadians,
        double abHeading,
        Boundary? boundary,
        IReadOnlyList<Vec3>? headlandLine,
        GuidanceWorkingState guidance,
        YouTurnWorkingState turn,
        int uTurnSkipRows,
        double headlandCalculatedWidth,
        double headlandDistance)
    {
        var config = _configStore;
        if (!config.Guidance.UTurnTeardrop || headlandLine == null
            || (!made.AtObstacle && made.ObstacleSetback <= 0)
            || (made.Path != null && made.UsedFallback)
            || MapTurnStyle(config.Guidance.UTurnStyle) == YouTurnType.KStyle)
        {
            yield return made;
            yield break;
        }

        double lateral = PlannedTurnOffset(config, turn.NextTrackTurnOffset, uTurnSkipRows);
        var plan = FrontToolPlanFor(config);
        long started = BuildClock();
        TurnPathResult? tear = null;
        if (plan.On && lateral < 2 * plan.Radius)
        {
            yield return null;
            foreach (var step in CreateTurnPathFor(plan, currentPosition, selectedTrack, headingRadians, abHeading, boundary,
                headlandLine, guidance, turn, uTurnSkipRows, headlandCalculatedWidth, headlandDistance, teardrop: true))
            {
                if (step is { } result) tear = result;
                else yield return null;
            }
        }
        if ((tear?.Path == null || tear.Value.UsedFallback) && lateral < 2 * config.Guidance.UTurnRadius)
        {
            yield return null;
            foreach (var step in CreateTurnPathFor(default, currentPosition, selectedTrack, headingRadians, abHeading, boundary,
                headlandLine, guidance, turn, uTurnSkipRows, headlandCalculatedWidth, headlandDistance, teardrop: true))
            {
                if (step is { } result) tear = result;
                else yield return null;
            }
        }
        yield return Weighed(made, tear, BuildMsSince(started));
    }

    /// <summary>The teardrop <paramref name="tear"/> when it leaves less to do than <paramref name="made"/>,
    /// or when no turn was made; else <paramref name="made"/> (<see cref="TeardropInstead"/>).</summary>
    private TurnPathResult Weighed(TurnPathResult made, TurnPathResult? tear, double ms)
    {
        if (tear == null) return made;
        var t = tear.Value;
        if (t.Path == null || t.UsedFallback)
        {
            _logger.LogDebug("[YouTurn] No teardrop fits here ({Ms:F0} ms); the turn as planned", ms);
            return made;
        }
        if (made.Path != null && !(t.UnworkedAtEnds < made.UnworkedAtEnds - TeardropMinGain))
        {
            _logger.LogDebug("[YouTurn] The teardrop would leave {T:F1} m of the two passes to do, the turn planned {M:F1} m ({Ms:F0} ms); the turn as planned",
                t.UnworkedAtEnds, made.UnworkedAtEnds, ms);
            return made;
        }
        if (made.Path == null)
            _logger.LogInformation("[YouTurn] No turn fits before the obstacle; the teardrop instead, {T:F1} m of the two passes left to do ({Ms:F0} ms)",
                t.UnworkedAtEnds, ms);
        else
            _logger.LogInformation("[YouTurn] The teardrop instead: {T:F1} m of the two passes left to do, where the turn planned left {M:F1} m ({Ms:F0} ms)",
                t.UnworkedAtEnds, made.UnworkedAtEnds, ms);
        return t;
    }

    /// <summary>
    /// <see cref="TurnPathResult.UnworkedAtEnds"/> of a turn whose work follows <paramref name="workPath"/>
    /// and leaves the pass at <paramref name="leavesAt"/>: along <paramref name="currentPass"/> from there
    /// the way it is driven, and along <paramref name="nextPass"/> from where the path joins it back
    /// towards this end, each until the pass leaves the turn area (<paramref name="turnArea"/> not 0).
    /// NaN when it can't be told.
    /// </summary>
    internal static double UnworkedAtEnds(IReadOnlyList<Vec3> workPath, Vec3? leavesAt, IReadOnlyList<Vec3>? currentPass,
        IReadOnlyList<Vec3>? nextPass, Func<Vec3, int>? turnArea)
    {
        if (leavesAt is not { } leaves || turnArea == null || workPath.Count < 3
            || nextPass == null || nextPass.Count < 2) return double.NaN;
        bool Inside(Vec3 p) => turnArea(p) == 0;

        // This pass, the way the path sets off along it.
        if (StretchHeading(workPath, 0, 1) is not double inHeading) return double.NaN;
        double thisPass = AlongPassInside(leaves, inHeading, currentPass, Inside);

        // The next pass, from the first point of the path's last stretch on it.
        int join = workPath.Count - 1;
        if (DistanceToLine(workPath[join], nextPass) > JoinTolerance) return double.NaN;
        while (join > 0 && DistanceToLine(workPath[join - 1], nextPass) <= JoinTolerance) join--;
        if (join >= workPath.Count - 1 || StretchHeading(workPath, join + 1, -1) is not double back) return double.NaN;
        double nextPassLeft = AlongPassInside(workPath[join], back, nextPass, Inside);
        return thisPass + nextPassLeft;
    }

    // The heading of the path from point `from` to the next point `step` away that is not on it.
    private static double? StretchHeading(IReadOnlyList<Vec3> path, int from, int step)
    {
        for (int i = from + step; i >= 0 && i < path.Count; i += step)
        {
            if (GeometryMath.DistanceSquared(path[i], path[from]) < 1e-6) continue;
            return Math.Atan2(path[i].Easting - path[from].Easting, path[i].Northing - path[from].Northing);
        }
        return null;
    }

    // How far along the pass from `from` (heading `heading`) the pass stays inside, m, up to TeardropUnworkedReach.
    private static double AlongPassInside(Vec3 from, double heading, IReadOnlyList<Vec3>? pass, Func<Vec3, bool> inside)
    {
        var ahead = new List<Vec3> { new(from.Easting, from.Northing, heading) };
        RunOnAlongPass(ahead, pass, TeardropUnworkedReach);
        for (int i = 1; i < ahead.Count; i++)
            if (!inside(ahead[i])) return (i - 1) * RunOnStep;
        return TeardropUnworkedReach;
    }

    private static double DistanceToLine(Vec3 p, IReadOnlyList<Vec3> line)
    {
        double best = double.MaxValue;
        for (int i = 1; i < line.Count; i++)
            best = Math.Min(best, GeometryMath.PointToSegmentDistance(p.Easting, p.Northing,
                line[i - 1].Easting, line[i - 1].Northing, line[i].Easting, line[i].Northing));
        return best;
    }
}
