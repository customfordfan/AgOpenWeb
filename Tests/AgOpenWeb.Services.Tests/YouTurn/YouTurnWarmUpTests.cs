// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Services.YouTurn;
using NUnit.Framework;

namespace AgOpenWeb.Services.Tests.YouTurn;

/// <summary>
/// The U-turn planner run once at start on a field of its own (<see cref="YouTurnWarmUp"/>), so the first
/// turn in a real field is planned as quickly as the next ones: at Couto da Ribeira's 28R the first build
/// took 1.88 s and the same one again 0.36 s (1 Dec 2026). It plans its turns and leaves the app's
/// configuration alone. Fork only.
/// </summary>
[TestFixture, NonParallelizable] // ConfigurationStore is a singleton.
public class YouTurnWarmUpTests
{
    [Test]
    public void It_plans_turns_on_its_own_field_and_leaves_the_app_s_settings_alone()
    {
        var app = new ConfigurationStore();
        app.Guidance.UTurnRadius = 11.5;
        app.Guidance.UTurnForFrontTool = false;
        ConfigurationStore.SetInstance(app);

        var watch = System.Diagnostics.Stopwatch.StartNew();
        int made = YouTurnWarmUp.Run(rounds: 1);
        TestContext.Out.WriteLine($"{made} turns made in {watch.ElapsedMilliseconds} ms");

        Assert.Multiple(() =>
        {
            Assert.That(made, Is.GreaterThanOrEqualTo(4), "its turns are made: the planner's ways were run");
            Assert.That(ConfigurationStore.Instance, Is.SameAs(app));
            Assert.That(app.Guidance.UTurnRadius, Is.EqualTo(11.5));
            Assert.That(app.Guidance.UTurnForFrontTool, Is.False);
        });
    }
}
