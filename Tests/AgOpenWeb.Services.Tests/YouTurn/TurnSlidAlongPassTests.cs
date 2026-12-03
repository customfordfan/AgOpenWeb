// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System.Collections.Generic;
using AgOpenWeb.Models.Base;
using AgOpenWeb.Services.YouTurn;
using NUnit.Framework;

namespace AgOpenWeb.Services.Tests.YouTurn;

/// <summary>
/// The two helpers of a turn walked far back along the pass (fork #393, Sourcery's review of
/// 2 Dec 2026; fork only): how far back the turn leaves the pass is measured on the pass's
/// stretches, not at its nearest point, and the simple fallback found along the pass is kept when
/// the turn with the turn lines moved in has no path.
/// </summary>
[TestFixture]
public class TurnSlidAlongPassTests
{
    private static readonly List<Vec3> SparsePass = new()
    {
        new Vec3(0, 0, 0), new Vec3(0, 20, 0), new Vec3(0, 40, 0), new Vec3(0, 60, 0),
    };

    [Test]
    public void How_far_back_a_turn_leaves_a_pass_with_far_apart_points_is_measured_on_its_stretch()
    {
        // 9 m up a pass with a point every 20 m: its nearest point is the first one, 51 m back from the end.
        double? along = YouTurnCreationService.AlongPassTo(SparsePass, 0.3, 9.0, 3);

        Assert.That(along, Is.EqualTo(51.0).Within(1e-9));
    }

    [Test]
    public void Measured_on_the_stretch_either_way_along_the_pass()
    {
        Assert.Multiple(() =>
        {
            Assert.That(YouTurnCreationService.AlongPassTo(SparsePass, -0.4, 31.0, 0), Is.EqualTo(31.0).Within(1e-9));
            Assert.That(YouTurnCreationService.AlongPassTo(SparsePass, 0.0, 40.0, 2), Is.EqualTo(0.0).Within(1e-9));
            Assert.That(YouTurnCreationService.AlongPassTo(SparsePass, 0.0, 75.0, 3), Is.EqualTo(0.0).Within(1e-9),
                "past the last point: at the last point");
            Assert.That(YouTurnCreationService.AlongPassTo(SparsePass, 0.0, 10.0, 4), Is.Null, "an end that is no point of the pass");
        });
    }

    [Test]
    public void The_fallback_found_along_the_pass_is_kept_when_the_turn_with_the_lines_moved_in_has_no_path()
    {
        var fallback = new YouTurnCreationService.TurnPathResult(new List<Vec3> { new(0, 0, 0), new(1, 1, 0) }, UsedFallback: true);
        var none = new YouTurnCreationService.TurnPathResult(null, UsedFallback: false) { AtObstacle = true };
        var turn = new YouTurnCreationService.TurnPathResult(new List<Vec3> { new(2, 2, 0), new(3, 3, 0) }, UsedFallback: false);

        Assert.Multiple(() =>
        {
            Assert.That(YouTurnCreationService.AfterResume(fallback, none), Is.EqualTo(fallback));
            Assert.That(YouTurnCreationService.AfterResume(fallback, turn), Is.EqualTo(turn));
            Assert.That(YouTurnCreationService.AfterResume(none, none), Is.EqualTo(none));
        });
    }
}
