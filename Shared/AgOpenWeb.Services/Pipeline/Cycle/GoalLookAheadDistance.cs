// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using AgOpenWeb.Models.Configuration;

namespace AgOpenWeb.Services.Pipeline;

/// <summary>
/// Pure Pursuit look-ahead distance (m), AgOpenGPS CVehicle.UpdateGoalPointDistance: the track
/// guidance and the contour each keep their own last cross-track error and ask here. A function
/// of the configuration, no state.
/// </summary>
internal static class GoalLookAheadDistance
{
    /// <param name="holdOverride">A line tuning run's look-ahead hold in place of the operator's (fork only).</param>
    public static double For(ConfigurationStore configStore, double speedKmh, double lastXte, double? holdOverride = null)
    {
        var g = configStore.Guidance;
        return Of(holdOverride ?? g.GoalPointLookAheadHold, g.GoalPointAcquireFactor, g.GoalPointLookAheadMult,
            g.MinLookAheadDistance, speedKmh, lastXte);
    }

    /// <summary>The same from the four settings themselves: the look-ahead hold, the acquire factor, the
    /// multiplier and the least look-ahead (the U-turn speed model's, <c>UTurnSpeed.LookAheadSettings</c>).</summary>
    public static double Of(double hold, double acquireFactor, double mult, double min, double speedKmh, double lastXte)
    {
        double acquire = hold * acquireFactor;
        double xte = Math.Abs(lastXte);
        double h = xte <= 0.1 ? hold
                 : xte >= 0.4 ? acquire
                 : acquire + (1 - (xte - 0.1) / 0.3) * (hold - acquire);
        double d = Math.Abs(speedKmh) * 0.05 * mult * h + h;
        return Math.Max(min, d);
    }

}
