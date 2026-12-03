// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using System.Collections.Generic;
using System.Linq;
using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Services.YouTurn;
using Microsoft.Extensions.Logging;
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
        app.Guidance.UTurnStyle = 1;
        ConfigurationStore.SetInstance(app);
        var log = new ListLogger();

        var watch = System.Diagnostics.Stopwatch.StartNew();
        int made = YouTurnWarmUp.Run(rounds: 1, log, out int failed);
        TestContext.Out.WriteLine($"{made} turns made in {watch.ElapsedMilliseconds} ms; {string.Join(" | ", log.Lines)}");

        Assert.Multiple(() =>
        {
            Assert.That(failed, Is.Zero, "no turn threw");
            // Four rigs (the Sagitta turn for the boom and for the pivot, the K-turn, the keyhole), three turns each.
            Assert.That(made, Is.GreaterThanOrEqualTo(8), "its turns are made: the planner's ways were run");
            Assert.That(log.Lines, Has.Some.Matches<string>(l => l.StartsWith($"[YouTurn] Warm-up: {made} turns planned in ")),
                "one line in the app's log when it ends");
            Assert.That(ConfigurationStore.Instance, Is.SameAs(app));
            Assert.That(app.Guidance.UTurnRadius, Is.EqualTo(11.5));
            Assert.That(app.Guidance.UTurnForFrontTool, Is.False);
            Assert.That(app.Guidance.UTurnStyle, Is.EqualTo(1));
        });
    }

    // Sourcery on fork #415: a turn that threw ended the warm-up there, and the turns after it stayed cold.
    [Test]
    public void A_turn_that_throws_is_said_and_the_others_are_still_planned()
    {
        ConfigurationStore.SetInstance(new ConfigurationStore());
        int all = YouTurnWarmUp.Run(rounds: 1, log: null, out int noneFailed);
        Assert.That(noneFailed, Is.Zero, "the scenario: none throws");

        var log = new ListLogger();
        var asked = new List<string>();
        int made = YouTurnWarmUp.Run(rounds: 1, log, out int failed, throwIn: what =>
        {
            asked.Add(what);
            return what.Contains("before an obstacle");
        });
        TestContext.Out.WriteLine($"{all} turns, {made} with the obstacle's throwing; {string.Join(" | ", log.Lines)}");

        Assert.Multiple(() =>
        {
            Assert.That(failed, Is.EqualTo(4), "the turn before the obstacle, of each of the four rigs");
            Assert.That(asked, Has.Count.EqualTo(12), "every turn of every rig was planned after the first that threw");
            Assert.That(made, Is.GreaterThan(0).And.LessThan(all), "the others were made");
            Assert.That(log.Lines.Count(l => l.StartsWith("[YouTurn] Warm-up: the turn ") && l.Contains("before an obstacle threw")),
                Is.EqualTo(4), "each said in the app's log");
            Assert.That(log.Lines.Last(), Does.Contain(", 4 threw in "), "and in its last line");
        });
    }

    private sealed class ListLogger : ILogger
    {
        public readonly List<string> Lines = new();
        public IDisposable? BeginScope<TState>(TState state) where TState : notnull => null;
        public bool IsEnabled(LogLevel logLevel) => true;
        public void Log<TState>(LogLevel logLevel, EventId eventId, TState state, Exception? exception,
            Func<TState, Exception?, string> formatter)
        {
            lock (Lines) Lines.Add(formatter(state, exception));
        }
    }
}
