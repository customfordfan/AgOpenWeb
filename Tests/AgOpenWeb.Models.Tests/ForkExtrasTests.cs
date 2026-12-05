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
    public void Every_extra_is_on_by_default_but_the_diagnostics_line()
    {
        var c = new ForkExtrasConfig();
        Assert.Multiple(() =>
        {
            Assert.That(ForkExtras.OffByDefault, Is.EqualTo(ForkExtra.DiagnosticsLine), "the official app shows it only with its marker file");
            Assert.That(c.Off, Is.EqualTo(ForkExtras.OffByDefault));
            foreach (var x in ForkExtras.All) Assert.That(c.IsOn(x.Extra), Is.EqualTo(!x.OffByDefault), x.Key);
            Assert.That(new AppSettings().ForkExtrasOff, Is.Empty);
            Assert.That(new AppSettings().ForkExtrasOn, Is.Empty);
            Assert.That(ForkExtras.FromSaved(new AppSettings().ForkExtrasOff, new AppSettings().ForkExtrasOn), Is.EqualTo(ForkExtras.OffByDefault),
                "a new settings file");
        });
    }

    [Test]
    public void A_settings_file_names_only_what_was_switched_away_from_its_default()
    {
        // Speeds in kph (on by default, switched off) and the diagnostics line shown (off by default, switched on).
        var off = ForkExtra.KmPerHour;
        Assert.Multiple(() =>
        {
            Assert.That(ForkExtras.ToSavedOff(off), Is.EqualTo(new[] { "kmh" }));
            Assert.That(ForkExtras.ToSavedOn(off), Is.EqualTo(new[] { "diagLine" }));
            Assert.That(ForkExtras.FromSaved(new[] { "kmh" }, new[] { "diagLine" }), Is.EqualTo(off));
            // As by default: nothing named either way.
            Assert.That(ForkExtras.ToSavedOff(ForkExtras.OffByDefault), Is.Empty);
            Assert.That(ForkExtras.ToSavedOn(ForkExtras.OffByDefault), Is.Empty);
            // A settings file from before the diagnostics line had a switch: it is off, as it was.
            Assert.That(ForkExtras.FromSaved(new[] { "rate" }, null), Is.EqualTo(ForkExtra.RateBySectionsOn | ForkExtra.DiagnosticsLine));
            // An extra off by default named off, or one on by default named on, is as by default.
            Assert.That(ForkExtras.FromSaved(new[] { "diagLine" }, new[] { "kmh" }), Is.EqualTo(ForkExtras.OffByDefault));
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
    public void The_log_and_the_bug_report_name_the_extras_switched_away_from_their_default()
    {
        Assert.That(ForkExtras.Describe(ForkExtras.OffByDefault), Is.EqualTo("as by default"));
        Assert.That(ForkExtras.Describe(ForkExtra.GoAroundSlowDownWarning | ForkExtra.FieldCardBesideButtons | ForkExtras.OffByDefault),
            Is.EqualTo("off: Field card beside the buttons, Slow down before a Go around bend"));
        Assert.That(ForkExtras.Describe(ForkExtra.KmPerHour),
            Is.EqualTo("off: Speeds in km/h; on: Diagnostics line (FPS, LINK, CTRL)"));
        Assert.That(ForkExtras.Describe(ForkExtra.None), Is.EqualTo("on: Diagnostics line (FPS, LINK, CTRL)"));
    }

    [Test]
    public void The_field_tools_commands_are_not_taken_with_their_extra_off()
    {
        foreach (var cmd in new[] { "field.move", "headland.alongPasses", "area.select" })
        {
            Assert.That(ForkExtras.OwnerOf(cmd), Is.EqualTo(ForkExtra.FieldTools), cmd);
            Assert.That(ForkExtras.Takes(cmd, ForkExtra.None), Is.True, cmd + ", on");
            Assert.That(ForkExtras.Takes(cmd, ForkExtra.FieldTools), Is.False, cmd + ", off");
            Assert.That(ForkExtras.Takes(cmd, ForkExtra.Obstacles), Is.True, cmd + ", another extra off");
        }
        // Clearing an area, the field's own headland widths and the offset itself are still taken.
        foreach (var cmd in new[] { "area.clear", "headland.setOffset", "headland.setSides", "offset.set", "track.select" })
            Assert.That(ForkExtras.Takes(cmd, ForkExtra.FieldTools | ForkExtra.Obstacles | ForkExtra.UTurnExtras), Is.True, cmd);
    }

    [Test]
    public void The_obstacle_tools_and_the_forks_choices_are_not_taken_with_their_extra_off_and_the_official_ones_are()
    {
        // The obstacle list's commands carry the official choices too (Sourcery on #424): with the extra off a stale
        // page could still make an obstacle Go around or Low, or round, move or draw one with the hidden tools.
        var forks = new (string Cmd, string Arg)[]
        {
            ("boundary.atObstacle", "3:goRound"), ("boundary.atObstacleAll", "goRound"), ("boundary.level", "2:low"),
            ("boundary.circle.add", "1,2,3"), ("boundary.circle.diameter", "1:4"), ("boundary.circle.diameterAll", "4"),
            ("boundary.circle.move", "1:5,6"), ("boundary.circle.round", "1"), ("boundary.circle.roundAll", ""),
            ("boundary.obstacle.fromMapPoints", "0,0;10,0;10,10"),
        };
        foreach (var (cmd, arg) in forks)
        {
            Assert.That(ForkExtras.OwnerOf(cmd, arg), Is.EqualTo(ForkExtra.Obstacles), cmd + "|" + arg);
            Assert.That(ForkExtras.Takes(cmd, ForkExtra.None, arg), Is.True, cmd + "|" + arg + ", on");
            Assert.That(ForkExtras.Takes(cmd, ForkExtra.Obstacles, arg), Is.False, cmd + "|" + arg + ", off");
            Assert.That(ForkExtras.Takes(cmd, ForkExtra.FieldTools, arg), Is.True, cmd + "|" + arg + ", another extra off");
        }
        // U-turn, drive through, hard, soft, deleting and driving round an obstacle are the official app's.
        var officials = new (string Cmd, string Arg)[]
        {
            ("boundary.atObstacle", "3:turn"), ("boundary.atObstacle", "3:driveThrough"), ("boundary.atObstacleAll", "turn"),
            ("boundary.atObstacleAll", "driveThrough"), ("boundary.level", "2:hard"), ("boundary.level", "2:soft"),
            ("boundary.deleteObstacles", "4:1,2"), ("boundary.driveAroundInner", ""), ("boundary.select", "1"),
        };
        foreach (var (cmd, arg) in officials)
            Assert.That(ForkExtras.Takes(cmd, ForkExtra.Obstacles, arg), Is.True, cmd + "|" + arg);
    }

    [Test]
    public void The_steering_tests_are_not_started_with_their_extra_off_and_can_still_be_stopped()
    {
        foreach (var cmd in new[] { "linetune.start", "linetune.accept", "sim.driveSteering" })
        {
            Assert.That(ForkExtras.OwnerOf(cmd), Is.EqualTo(ForkExtra.SteerTests), cmd);
            Assert.That(ForkExtras.Takes(cmd, ForkExtra.SteerTests), Is.False, cmd);
            Assert.That(ForkExtras.Takes(cmd, ForkExtra.FieldTools), Is.True, cmd + ", another extra off");
        }
        foreach (var cmd in new[] { "linetune.stop", "linetune.discard", "sim.toggle10x", "wizard.next" })
            Assert.That(ForkExtras.Takes(cmd, ForkExtra.SteerTests), Is.True, cmd);
    }

    [Test]
    public void A_report_goes_to_Renatos_service_only_with_the_bug_report_extra_on()
    {
        Assert.That(ForkExtras.OwnerOf("app.bugReport.sendFork"), Is.EqualTo(ForkExtra.BugReport));
        Assert.That(ForkExtras.Takes("app.bugReport.sendFork", ForkExtra.BugReport), Is.False);
        Assert.That(ForkExtras.Takes("app.bugReport.sendFork", ForkExtra.SteerTests), Is.True, "another extra off");
        foreach (var cmd in new[] { "app.bugReport", "app.bugReport.send" })
            Assert.That(ForkExtras.Takes(cmd, ForkExtra.BugReport), Is.True, cmd + ": the official app's");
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
            Is.EqualTo(new[] { ForkExtra.FrontImplementBends, ForkExtra.SideStepBesideHardFence, ForkExtra.Obstacles, ForkExtra.UTurnExtras,
                ForkExtra.SteerTests }));
    }

    [Test]
    public void Only_the_simulators_time_lapse_is_switched_only_with_the_10x_off()
    {
        Assert.That(ForkExtras.All.Where(x => x.OnlyWithSimulator10xOff).Select(x => x.Extra),
            Is.EqualTo(new[] { ForkExtra.SimulatorTimeLapse }));
    }
}
