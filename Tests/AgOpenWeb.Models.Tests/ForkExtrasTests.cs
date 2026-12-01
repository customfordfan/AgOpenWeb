// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using System.Linq;
using AgOpenWeb.Models;
using AgOpenWeb.Models.Configuration;

namespace AgOpenWeb.Models.Tests;

/// <summary>The fork's extras that the Fork Extras page switches off, and how the choice is saved (fork only).</summary>
[TestFixture]
public class ForkExtrasTests
{
    [Test]
    public void Every_extra_is_on_the_page_once_with_a_key_of_its_own()
    {
        var bits = Enum.GetValues<ForkExtra>().Where(x => x != ForkExtra.None).ToList();
        Assert.Multiple(() =>
        {
            Assert.That(ForkExtras.All.Select(x => x.Extra), Is.EquivalentTo(bits), "one row per extra");
            Assert.That(ForkExtras.All.Select(x => x.Key), Is.Unique);
            Assert.That(bits.All(b => ((uint)b & ((uint)b - 1)) == 0), Is.True, "one bit each");
        });
    }

    [Test]
    public void Every_extra_is_on_by_default()
    {
        var c = new ForkExtrasConfig();
        Assert.Multiple(() =>
        {
            Assert.That(c.Off, Is.EqualTo(ForkExtra.None));
            foreach (var x in ForkExtras.All) Assert.That(c.IsOn(x.Extra), Is.True, x.Key);
            Assert.That(new AppSettings().ForkExtrasOff, Is.Empty);
        });
    }

    [Test]
    public void Only_the_extras_switched_off_are_saved_by_key_and_read_back()
    {
        var off = ForkExtra.KmPerHour | ForkExtra.WebCards;
        var keys = ForkExtras.ToKeys(off);
        Assert.That(keys, Is.EqualTo(new[] { "kmh", "webCards" }));
        Assert.That(ForkExtras.FromKeys(keys), Is.EqualTo(off));
    }

    [Test]
    public void A_saved_key_no_extra_has_is_left_out()
    {
        // An extra taken out later (official took it): its key in an old settings file switches nothing off.
        Assert.That(ForkExtras.FromKeys(new[] { "rate", "gone", "" }), Is.EqualTo(ForkExtra.RateBySectionsOn));
        Assert.That(ForkExtras.FromKeys(null), Is.EqualTo(ForkExtra.None));
    }

    [Test]
    public void The_official_switched_features_are_the_same_bits()
    {
        Assert.Multiple(() =>
        {
            Assert.That(ForkExtras.FeaturesOff(ForkExtra.VirtualTerminal), Is.EqualTo(SwitchedFeature.VirtualTerminal));
            Assert.That(ForkExtras.FeaturesOff(ForkExtra.WebCards), Is.EqualTo(SwitchedFeature.WebCards));
            Assert.That(ForkExtras.FeaturesOff(ForkExtra.AgShare), Is.EqualTo(SwitchedFeature.AgShare));
            Assert.That(ForkExtras.FeaturesOff(ForkExtra.KmPerHour | ForkExtra.RateBySectionsOn), Is.EqualTo(SwitchedFeature.None));
        });
    }

    [Test]
    public void The_log_and_the_bug_report_name_the_extras_switched_off()
    {
        Assert.That(ForkExtras.Describe(ForkExtra.None), Is.EqualTo("all on"));
        Assert.That(ForkExtras.Describe(ForkExtra.GoAroundSlowDownWarning | ForkExtra.FieldCardBesideButtons),
            Is.EqualTo("off: Field card beside the buttons, Slow down before a Go around bend"));
    }

    [Test]
    public void Only_the_virtual_terminal_waits_for_the_next_start()
    {
        Assert.That(ForkExtras.All.Where(x => x.AtNextStart).Select(x => x.Extra), Is.EqualTo(new[] { ForkExtra.VirtualTerminal }));
    }

    [Test]
    public void The_extras_that_change_the_steering_are_switched_only_with_AutoSteer_off()
    {
        Assert.That(ForkExtras.All.Where(x => x.OnlyWithAutoSteerOff).Select(x => x.Extra),
            Is.EqualTo(new[] { ForkExtra.FrontImplementBends, ForkExtra.SideStepBesideHardFence }));
    }

    [Test]
    public void Only_the_simulators_time_lapse_is_switched_only_with_the_10x_off()
    {
        Assert.That(ForkExtras.All.Where(x => x.OnlyWithSimulator10xOff).Select(x => x.Extra),
            Is.EqualTo(new[] { ForkExtra.SimulatorTimeLapse }));
    }
}
