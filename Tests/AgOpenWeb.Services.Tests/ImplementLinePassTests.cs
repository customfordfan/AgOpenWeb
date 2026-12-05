// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using AgOpenWeb.Models.Base;
using AgOpenWeb.Models.Pipeline;
using AgOpenWeb.Models.State;
using AgOpenWeb.Services.Implement;

namespace AgOpenWeb.Services.Tests;

/// <summary>
/// What the line moved for a trailed implement's slip counts as one pass (fork only; <see cref="ImplementGpsService"/>):
/// a new one starts the measure again from nothing, and none (a turn, a way driven onto the line) lets the shift go.
/// </summary>
[TestFixture]
public class ImplementLinePassTests
{
    private static readonly Models.Track.Track Line = new()
    {
        Name = "AB", Type = Models.Track.TrackType.ABLine,
        Points = [new Vec3(0, -500, 0), new Vec3(0, 500, 0)],
    };

    [Test]
    public void A_pass_is_the_track_the_pass_and_the_way_and_nothing_in_a_turn_or_a_way_onto_the_line()
    {
        var on = new GpsCycleResult
        {
            Guidance = new GuidanceSnapshot { HasGuidance = true, ActiveTrack = Line, HowManyPathsAway = 3, IsHeadingSameWay = true },
        };
        Assert.Multiple(() =>
        {
            Assert.That(ImplementGpsService.PassOf(on), Is.EqualTo(ImplementGpsService.PassOf(on with { })), "the same pass");
            Assert.That(ImplementGpsService.PassOf(on), Is.Not.EqualTo(ImplementGpsService.PassOf(on with
            {
                Guidance = on.Guidance! with { HowManyPathsAway = 4 },
            })), "another pass");
            Assert.That(ImplementGpsService.PassOf(on), Is.Not.EqualTo(ImplementGpsService.PassOf(on with
            {
                Guidance = on.Guidance! with { IsHeadingSameWay = false },
            })), "the same pass the other way");
            Assert.That(ImplementGpsService.PassOf(on with { YouTurn = new YouTurnSnapshot { IsTriggered = true } }), Is.Null);
            Assert.That(ImplementGpsService.PassOf(on with { LineEntryPath = [new Vec3(0, 0, 0)] }), Is.Null, "a way driven");
            Assert.That(ImplementGpsService.PassOf(on with { LineEntryPath = [new Vec3(0, 0, 0)], LineEntryOfferPass = "4R" }),
                Is.EqualTo(ImplementGpsService.PassOf(on)),
                "a way only offered (Ask, the dead end's from 80 m before the end): the tractor is still on its pass");
            Assert.That(ImplementGpsService.PassOf(on with { IsReverse = true }), Is.Null);
            Assert.That(ImplementGpsService.PassOf(on with { Guidance = on.Guidance! with { IsContourMode = true } }), Is.Null);
            Assert.That(ImplementGpsService.PassOf(new GpsCycleResult()), Is.Null);
        });
    }
}
