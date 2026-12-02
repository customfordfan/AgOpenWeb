// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using System.Collections.Generic;
using AgOpenWeb.Models;
using AgOpenWeb.Models.Base;
using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Models.Pipeline;
using AgOpenWeb.Models.YouTurn;
using Microsoft.Extensions.Logging;

namespace AgOpenWeb.Services.YouTurn;

/// <summary>
/// U-turns near the crop (U-turn tab › <i>U-turns near the crop</i>, <see cref="GuidanceConfig.UTurnNearCrop"/>,
/// off by default; fork only). A turn at the field's edge is made at the turn line, the fence moved in by the
/// U-turn distance from boundary. With the sections off in the headland (<see cref="Models.Configuration.ToolConfig.IsHeadlandSectionControl"/>)
/// the headland is not worked on the passes, so the drive from the headland line to the turn line and back is
/// time spent for nothing; Renato asked for the turn as near the crop as can be, "as long as it goes into the
/// area to paint straight" (Couto da Ribeira, 1 Dec 2026). The turn planned (<see cref="CreatePlannedTurnPath"/>)
/// is moved back along the pass towards the crop (<see cref="PassSeatWall"/>: the turn area cut square to the
/// pass, every turn line where it is), as far as the implement stays off the crop wherever it is not straight
/// on a pass and is straight on the next pass the line entry's straight (<see cref="GuidanceConfig.LineEntryStraight"/>)
/// before it comes onto the crop again (<see cref="CropEdgeRoom"/>), with <see cref="NearCropMargin"/> to spare.
/// The turn moved is held to every check a turn is held to, built the way the turn planned was (for a front
/// implement's centre, sized for a trailed implement, or for the pivot), and taken only when it leaves its pass
/// <see cref="NearCropMinGain"/> or more earlier. Never no turn where there was one: with none moved, the turn
/// planned stays. Not at an obstacle, nor for a turn an obstacle seated back, the teardrop, a K-turn or the
/// simple fallback.
/// Thread: as the rest of the planner, called inside the GPS cycle on the pipeline's worker thread (the U-turn
/// step's state machine); <c>_madeEnd</c> is written by a build and read by the same build on that thread, put
/// aside with the build when it stops (<see cref="Scratch"/>), and the setting is read from the configuration
/// store as each build starts.
/// </summary>
public partial class YouTurnCreationService
{
    /// <summary>The room kept between the implement and the crop, m, beyond what <see cref="CropEdgeRoom"/> asks.</summary>
    public const double NearCropMargin = 0.5;

    /// <summary>How much earlier a turn moved towards the crop must leave its pass to be taken, m.</summary>
    public const double NearCropMinGain = 1.0;

    /// <summary>The most turns built to find how far the turn can be moved.</summary>
    private const int NearCropMaxTries = 5;

    /// <summary>
    /// Where the turn just built found the end of its pass, and how it was built: the turn moved towards the
    /// crop is built the same way from the same end. Set by the build that made a turn, null otherwise.
    /// </summary>
    private readonly record struct MadeEnd(
        FrontToolPlan Plan, TrailedOpenPlan Open, List<Vec3> FirstPass, int TurnLineEnd, int FirstLocation,
        Func<Vec3, int> TurnAreaAsItIs, bool OmegaOnly);

    private MadeEnd? _madeEnd;

    /// <summary>
    /// The operator's setting in force: only with the sections off in the headland, and with Fork Extras ›
    /// The U-turn tab's extras off there is none, as official.
    /// </summary>
    internal static bool NearCropOn(ConfigurationStore config) =>
        config.Guidance.UTurnNearCrop && config.Tool.IsHeadlandSectionControl
        && config.ForkExtras.IsOn(ForkExtra.UTurnExtras);

    /// <summary>
    /// <paramref name="made"/> moved back along its pass towards the crop (<paramref name="crop"/>, the
    /// headland line), as far as the implement allows (<see cref="CropEdgeRoom"/>); else <paramref name="made"/>.
    /// Its tries one step each (null), then the result.
    /// </summary>
    private IEnumerable<TurnPathResult?> NearCropInstead(
        TurnPathResult made,
        IReadOnlyList<Vec3>? crop,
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
        var end = _madeEnd;
        if (!NearCropOn(config) || crop is not { Count: >= 3 } || headlandLine == null || end is not { } e
            || made.Path is not { Count: >= 3 } madePath || made.UsedFallback || made.AtObstacle || made.ObstacleSetback > 0
            || made.Teardrop || MapTurnStyle(config.Guidance.UTurnStyle) == YouTurnType.KStyle)
        {
            yield return made;
            yield break;
        }

        long started = BuildClock();
        var ring = new List<Vec2>(crop.Count);
        foreach (var p in crop) ring.Add(new Vec2(p.Easting, p.Northing));
        var geometry = BuildToolGeometry(config);
        double lateral = PlannedTurnOffset(config, turn.NextTrackTurnOffset, uTurnSkipRows);
        double straight = Math.Max(0.0, config.Guidance.LineEntryStraight);
        double Spare(List<Vec3> path) => CropEdgeRoom.Measure(path, geometry, ring, lateral, straight).Room - NearCropMargin;

        double spare = Spare(madePath);
        if (!(spare >= NearCropMinGain))
        {
            _logger.LogDebug("[YouTurn] Near the crop: the turn planned has {R:F1} m to spare; the turn as planned", spare);
            yield return made;
            yield break;
        }

        // How far back from the end of the pass (where it leaves the turn line) the turn planned turns:
        // the turn moved is seated that much and the room further back (PassSeatWall), then by what
        // the turn built there has to spare, either way, until it is within half a metre.
        double h = PassHeading(madePath);
        double ue = Math.Sin(h), un = Math.Cos(h);
        var origin = madePath[0];
        double Along(Vec3 p) => (p.Easting - origin.Easting) * ue + (p.Northing - origin.Northing) * un;
        double madeTop = Top(madePath, 0.0, ue, un, origin);
        double seatedBack = Along(e.FirstPass[e.TurnLineEnd]) - Top(madePath, e.Plan.On ? e.Plan.Reach : 0.0, ue, un, origin);
        double lo = seatedBack, hi = double.PositiveInfinity;
        double s = seatedBack + spare;
        TurnPathResult? best = null;
        double bestSpare = spare;
        for (int k = 0; k < NearCropMaxTries && s > lo + 0.25 && s < hi - 0.25; k++)
        {
            yield return null;
            TurnPathResult moved = default;
            var at = new SlidTry(s, ObstacleSetback: false, SetbackObstacle: -1, e.TurnLineEnd, e.OmegaOnly,
                e.FirstPass, e.FirstLocation, ObstacleAtEnd: -1, WallIntrusion: double.PositiveInfinity,
                FirstArcBack: double.NaN, e.TurnAreaAsItIs, AlongPass: true);
            foreach (var step in CreateTurnPathFor(e.Plan, currentPosition, selectedTrack, headingRadians, abHeading, boundary,
                headlandLine, guidance, turn, uTurnSkipRows, headlandCalculatedWidth, headlandDistance, e.Open, resume: at))
            {
                if (step is { } result) moved = result;
                else yield return null;
            }
            if (moved.Path is not { Count: >= 3 } movedPath || moved.UsedFallback || moved.AtObstacle || moved.ObstacleSetback > 0)
            {
                _logger.LogDebug("[YouTurn] Near the crop: no turn {S:F1} m back from the end of the pass", s);
                hi = s;
                s = (lo + hi) / 2;
                continue;
            }
            double r = Spare(movedPath);
            _logger.LogDebug("[YouTurn] Near the crop: the turn {S:F1} m back from the end of the pass has {R:F1} m to spare", s, r);
            if (r >= 0)
            {
                best = moved;
                bestSpare = r;
                lo = s;
                s += r;
            }
            else
            {
                hi = s;
                s = Math.Max(lo + 0.5, s + r - 0.25);
            }
        }

        double gain = best is { Path: { } bestPath } ? madeTop - Top(bestPath, 0.0, ue, un, origin) : 0.0;
        if (best == null || !(gain >= NearCropMinGain))
        {
            _logger.LogDebug("[YouTurn] Near the crop: no turn leaves the pass {G:F1} m earlier or more ({Ms:F0} ms); the turn as planned",
                NearCropMinGain, BuildMsSince(started));
            yield return made;
            yield break;
        }
        _logger.LogInformation("[YouTurn] Near the crop: the turn leaves the pass {G:F1} m earlier, the implement {R:F1} m off the crop to spare ({Ms:F0} ms)",
            gain, bestSpare + NearCropMargin, BuildMsSince(started));
        yield return best.Value with { NearCropGain = gain };
    }

    /// <summary>The heading of the path's first leg (its first 2 m).</summary>
    private static double PassHeading(IReadOnlyList<Vec3> path)
    {
        var a = path[0];
        for (int i = 1; i < path.Count; i++)
        {
            double de = path[i].Easting - a.Easting, dn = path[i].Northing - a.Northing;
            if (de * de + dn * dn >= 4.0 || i == path.Count - 1) return Math.Atan2(de, dn);
        }
        return a.Heading;
    }

    /// <summary>How far along the pass (<paramref name="ue"/>, <paramref name="un"/>) from <paramref name="origin"/>
    /// the path reaches, or the point <paramref name="ahead"/> m ahead of it on its heading (a front implement's
    /// centre, which the turn planned for it is seated by).</summary>
    private static double Top(IReadOnlyList<Vec3> path, double ahead, double ue, double un, Vec3 origin)
    {
        double top = double.NegativeInfinity;
        for (int i = 0; i < path.Count; i++)
        {
            int a = i, b = i + 1;
            if (b >= path.Count) { a = i - 1; b = i; }
            double de = path[b].Easting - path[a].Easting, dn = path[b].Northing - path[a].Northing;
            double len = Math.Sqrt(de * de + dn * dn);
            double pe = path[i].Easting, pn = path[i].Northing;
            if (ahead > 0 && len > 1e-9) { pe += de / len * ahead; pn += dn / len * ahead; }
            top = Math.Max(top, (pe - origin.Easting) * ue + (pn - origin.Northing) * un);
        }
        return top;
    }
}
