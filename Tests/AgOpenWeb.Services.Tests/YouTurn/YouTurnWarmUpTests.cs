// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using AgOpenWeb.Models.Base;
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
            // Four rigs (the Sagitta turn for the boom and for the pivot, the K-turn, the keyhole), four turns each.
            Assert.That(made, Is.GreaterThanOrEqualTo(12), "its turns are made: the planner's ways were run");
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
            Assert.That(asked.Count(a => !a.EndsWith(": setting up")), Is.EqualTo(16),
                "every turn of every rig was planned after the first that threw");
            Assert.That(made, Is.GreaterThan(0).And.LessThan(all), "the others were made");
            Assert.That(log.Lines.Count(l => l.StartsWith("[YouTurn] Warm-up: the turn ") && l.Contains("before an obstacle threw")),
                Is.EqualTo(4), "each said in the app's log");
            Assert.That(log.Lines.Last(), Does.Contain(", 4 threw in "), "and in its last line");
        });
    }


    // Sourcery on fork #470: the test counted turns only, so twelve Sagitta turns would have passed it. Each style is
    // planned as itself: the K-turn's arc of 2.2 rad, and onto the pass beside (rows nearer than twice the radius;
    // two rows skipped is a wide turn whatever the style) the keyhole's own shape and the boom's own plan.
    [Test]
    public void Each_style_is_planned_as_itself()
    {
        ConfigurationStore.SetInstance(new ConfigurationStore());
        var turns = new Dictionary<string, IReadOnlyList<Vec3>>();
        YouTurnWarmUp.Run(rounds: 1, log: null, out int failed, madeTurn: (what, path) => turns[what] = path);
        foreach (var (what, path) in turns)
            TestContext.Out.WriteLine($"{what}: {path.Count} points, turned {Turned(path):F2} rad");

        const string beside = ", onto the pass beside";
        Assert.Multiple(() =>
        {
            Assert.That(failed, Is.Zero);
            foreach (var rig in new[] { "SagittaStyle for the boom", "SagittaStyle", "KStyle", "KeyholeStyle for the boom" })
                Assert.That(turns.ContainsKey(rig + beside), $"{rig}: its turn onto the pass beside is made");
            Assert.That(turns.Where(t => t.Key.StartsWith("KStyle")).Select(t => Math.Abs(Turned(t.Value))),
                Has.All.InRange(2.1, 2.3), "the K-turn's own arc: 2.2 rad, then it backs up");
            Assert.That(turns.Where(t => !t.Key.StartsWith("KStyle")).Select(t => Math.Abs(Turned(t.Value))),
                Has.All.GreaterThan(2.8), "the others turn round onto the next pass");
            if (turns.TryGetValue("KeyholeStyle for the boom" + beside, out var keyhole)
                && turns.TryGetValue("SagittaStyle for the boom" + beside, out var sagittaBoom)
                && turns.TryGetValue("SagittaStyle" + beside, out var sagitta))
            {
                Assert.That(Same(keyhole, sagittaBoom), Is.False, "the keyhole is not the Sagitta turn");
                Assert.That(Same(sagittaBoom, sagitta), Is.False, "planned for the boom, not for the pivot");
            }
        });
    }

    // Sourcery on fork #470: a rig's setting up and the app's log were outside the guard, and an exception left on
    // the warm-up's own thread ends the process.
    [Test]
    public void A_rig_that_cannot_be_set_up_or_a_log_that_throws_never_leaves_the_warm_up()
    {
        ConfigurationStore.SetInstance(new ConfigurationStore());
        var log = new ThrowingLogger();
        int made = 0, failed = 0;
        Assert.DoesNotThrow(() => made = YouTurnWarmUp.Run(rounds: 1, log, out failed,
            throwIn: what => what == "KStyle: setting up" || what.EndsWith("before an obstacle")));
        Assert.Multiple(() =>
        {
            Assert.That(failed, Is.EqualTo(1 + 3), "the K-turn's rig, and the turn before the obstacle of the three others");
            Assert.That(made, Is.GreaterThan(0), "the other rigs' turns are made");
            Assert.That(log.Asked, Is.GreaterThan(0), "the log was asked, and threw");
        });
        Assert.DoesNotThrow(() => YouTurnWarmUp.RunGuarded(log, rounds: 1, throwIn: _ => true), "the thread's whole body");
    }

    // Sourcery on fork #470: a thread that could not be started left the warm-up marked started, and a backend started
    // again in the same process (Android, iOS) had its first turn cold.
    [Test]
    public void A_warm_up_that_could_not_be_started_is_tried_again_at_the_next_start()
    {
        var log = new ListLogger();
        int asked = 0;
        Thread Refused(ThreadStart _)
        {
            asked++;
            throw new InvalidOperationException("no thread");
        }

        YouTurnWarmUp.Start(log, Refused);
        YouTurnWarmUp.Start(log, Refused);

        Assert.Multiple(() =>
        {
            Assert.That(asked, Is.EqualTo(2), "tried again");
            Assert.That(log.Lines.Count(l => l == "[YouTurn] Warm-up not started: no thread"), Is.EqualTo(2));
        });
    }

    private static double Turned(IReadOnlyList<Vec3> path)
    {
        double turned = 0;
        for (int i = 1; i < path.Count; i++)
            turned += Math.IEEERemainder(path[i].Heading - path[i - 1].Heading, 2 * Math.PI);
        return turned;
    }

    private static bool Same(IReadOnlyList<Vec3> a, IReadOnlyList<Vec3> b) =>
        a.Count == b.Count && a.Zip(b).All(p => Math.Abs(p.First.Easting - p.Second.Easting) < 0.01
                                                && Math.Abs(p.First.Northing - p.Second.Northing) < 0.01);

    private sealed class ThrowingLogger : ILogger
    {
        public int Asked;
        public IDisposable? BeginScope<TState>(TState state) where TState : notnull => null;
        public bool IsEnabled(LogLevel logLevel) => true;
        public void Log<TState>(LogLevel logLevel, EventId eventId, TState state, Exception? exception,
            Func<TState, Exception?, string> formatter)
        {
            Interlocked.Increment(ref Asked);
            throw new InvalidOperationException("the log is gone");
        }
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
