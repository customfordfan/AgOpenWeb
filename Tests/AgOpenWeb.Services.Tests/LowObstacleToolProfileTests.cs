// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using System.Collections.Generic;
using System.IO;
using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Services.Profile;
using Microsoft.Extensions.Logging.Abstractions;

namespace AgOpenWeb.Services.Tests;

/// <summary>
/// Whether the implement passes over low obstacles (a ditch, <see cref="AgOpenWeb.Models.ObstacleLevel.Low"/>) is the
/// tool profile's: the sprayer's profile passes over them, the drill's keeps out, and a change of job is a change of
/// profile, nothing switched in the field (a tester, 28 Nov 2026). Off in a new profile, in one saved before the
/// setting and in an AgOpenGPS profile read in. Fork only.
/// </summary>
[TestFixture]
public class LowObstacleToolProfileTests
{
    private string _dir = null!;

    [SetUp]
    public void SetUp()
    {
        _dir = Path.Combine(Path.GetTempPath(), "aow-toollow-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(_dir);
    }

    [TearDown]
    public void TearDown() { try { Directory.Delete(_dir, true); } catch { } }

    [Test]
    public void The_choice_is_saved_with_the_tool_profile_and_another_profile_brings_its_own()
    {
        var sprayer = new ConfigurationStore();
        sprayer.Tool.PassesOverLowObstacles = true;
        ToolProfileJsonService.Save(_dir, "Sprayer", sprayer);
        ToolProfileJsonService.Save(_dir, "Drill", new ConfigurationStore());

        var d = new ConfigurationStore();
        Assert.That(ToolProfileJsonService.Load(_dir, "Sprayer", d), Is.True);
        Assert.That(d.Tool.PassesOverLowObstacles, Is.True, "saved with the profile");
        Assert.That(ToolProfileJsonService.Load(_dir, "Drill", d), Is.True);
        Assert.That(d.Tool.PassesOverLowObstacles, Is.False, "the drill's profile keeps out");
    }

    [Test]
    public void A_profile_saved_before_the_setting_keeps_out()
    {
        var sprayer = new ConfigurationStore();
        sprayer.Tool.PassesOverLowObstacles = true;
        ToolProfileJsonService.Save(_dir, "Old", sprayer);
        var path = Path.Combine(_dir, "Old.json");
        var node = System.Text.Json.Nodes.JsonNode.Parse(File.ReadAllText(path))!.AsObject();
        var tool = node["tool"]!.AsObject();
        Assert.That(tool["passesOverLowObstacles"]?.GetValue<bool>(), Is.True, "the setting is written");
        tool.Remove("passesOverLowObstacles");
        File.WriteAllText(path, node.ToJsonString());

        var d = new ConfigurationStore();
        d.Tool.PassesOverLowObstacles = true; // the implement open before
        Assert.That(ToolProfileJsonService.Load(_dir, "Old", d), Is.True);
        Assert.That(d.Tool.PassesOverLowObstacles, Is.False);
    }

    [Test]
    public void A_new_tool_profile_keeps_out()
    {
        var store = new ConfigurationStore();
        store.Tool.PassesOverLowObstacles = true;
        new TestToolProfileService(_dir).CreateDefaultProfile("New", store);
        Assert.That(store.Tool.PassesOverLowObstacles, Is.False);
    }

    [Test]
    public void An_AgOpenGPS_profile_keeps_out()
    {
        var store = new ConfigurationStore();
        store.Tool.PassesOverLowObstacles = true;
        AgOpenGpsSettings.ApplyToStore(new Dictionary<string, string>(), "Imported", "Imported.xml", store);
        Assert.That(store.Tool.PassesOverLowObstacles, Is.False, "AgOpenGPS has no low obstacles");
    }

    private sealed class TestToolProfileService : ToolProfileService
    {
        public TestToolProfileService(string dir)
            : base(NullLogger<ToolProfileService>.Instance, dir) { }
    }
}
