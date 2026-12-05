// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using AgOpenWeb.Models.Pipeline;
using AgOpenWeb.ViewModels.LineTune;
using NUnit.Framework;

namespace AgOpenWeb.ViewModels.Tests.LineTune;

/// <summary>
/// Tuning on the line with both ways of steering (<see cref="LineTuneBothModes"/>) on the simulated tractor: the
/// operator's way first, then the other at the same speed, the better one proposed with its way; and the choice
/// between two values (<see cref="LineTuneBothModes.Choose"/>).
/// </summary>
[TestFixture]
public class LineTuneBothModesTests
{
    private static LineTuneBothModes NewBoth(LineTuneSim sim, List<LineTuneRun>? ended = null, List<string>? log = null)
    {
        var gains = new GuidanceGainsOverride(sim.Hold, sim.StanleyDist, sim.StanleyHead);
        LineTuneRun Make(bool stanley, bool own, double atKmh)
        {
            var run = new LineTuneRun(sim, gains, stanley, sim.Mult, sim.Acquire, sim.MinLookAhead, own)
            {
                MeasureAtKmh = atKmh,
                Log = log == null ? null : log.Add,
            };
            run.Ended = () => ended?.Add(run);
            return run;
        }
        return new LineTuneBothModes(Make(sim.Stanley, true, 0), (stanley, atKmh) => Make(stanley, false, atKmh),
            log == null ? null : log.Add);
    }

    private static void Drive(LineTuneSim sim, ILineTuneSession run, double maxS, Action<LineTuneSample>? after = null)
    {
        double end = sim.Time + maxS;
        while (sim.Time < end)
        {
            var s = sim.Cycle();
            run.OnSample(s);
            after?.Invoke(s);
            if (!run.Active) return;
        }
    }

    private static void Settle(LineTuneSim sim, double seconds)
    {
        for (double t = 0; t < seconds; t += LineTuneSim.CycleS) sim.Cycle();
    }

    private static void Report(LineTuneBothModes both)
    {
        TestContext.Out.WriteLine($"--- {both.Stage}: {both.ResultText}");
        TestContext.Out.WriteLine(both.Measurements);
    }

    [Test]
    public void Pure_Pursuit_first_then_Stanley_at_the_same_speed_and_the_better_one_proposed_with_its_way()
    {
        var sim = new LineTuneSim();   // the operator steers by Pure Pursuit
        Settle(sim, 10);
        var ended = new List<LineTuneRun>();
        var log = new List<string>();
        var both = NewBoth(sim, ended, log);
        both.Start();
        Assert.That(both.Stanley, Is.False, "his own way first");
        bool stanleyBeforePpDone = false;
        Drive(sim, both, 1800, _ =>
        {
            if (sim.SteeredStanley && both.Second == null) stanleyBeforePpDone = true;
        });
        Report(both);

        Assert.That(both.Stage, Is.EqualTo(LineTuneStage.Result), both.ResultText);
        Assert.That(stanleyBeforePpDone, Is.False, "nothing steers by Stanley while Pure Pursuit is measured");
        Assert.That(both.First.Stanley, Is.False);
        Assert.That(both.First.Stage, Is.EqualTo(LineTuneStage.Result));
        Assert.That(both.Second, Is.Not.Null);
        Assert.That(both.Second!.Stanley, Is.True);
        Assert.That(both.Second.OwnMode, Is.False);
        Assert.That(both.Second.Stage, Is.EqualTo(LineTuneStage.Result), "the line back from Pure Pursuit is not taken for a hand");
        Assert.That(both.Second.RunSpeedKmh, Is.EqualTo(both.First.RunSpeedKmh), "both at the same speed");
        // Every value Stanley tried steered by Stanley, every Pure Pursuit one by Pure Pursuit.
        Assert.That(both.First.Levels.All(l => l.Gains.Stanley == false), Is.True);
        Assert.That(both.Second.Levels.All(l => l.Gains.Stanley == true), Is.True);
        // The value proposed is one of the two bests, with its way.
        Assert.That(both.Found, Is.Not.Null);
        Assert.That(both.Found, Is.EqualTo(both.Found!.Stanley == true ? both.Second.Found : both.First.Found));
        Assert.That(both.Stanley, Is.EqualTo(both.Found.Stanley));
        Assert.That(both.ResultText, Does.Contain(" is better here: ").Or.Contain("came back about the same"));
        Assert.That(both.ResultText, Does.Contain("Pure Pursuit").And.Contain("Stanley"));
        Assert.That(both.Measurements, Does.StartWith("Pure Pursuit:\n").And.Contain("\nStanley:\n"));
        // Left as found: the operator's way and values steer (from the next cycle), the line where it was.
        Assert.That(sim.Override, Is.Null);
        sim.Cycle();
        Assert.That(sim.SteeredStanley, Is.False);
        Assert.That(sim.NudgeOffset, Is.EqualTo(0).Within(1e-9));
        // Each way's run is kept (its values tried), and the log says what happened.
        Assert.That(ended, Has.Count.EqualTo(2));
        Assert.That(log.Any(l => l.StartsWith("Started, the way you do not steer by, to compare: Stanley")), Is.True);
        Assert.That(log.Any(l => l.StartsWith("Both ways ended (Result):")), Is.True);
    }

    [Test]
    public void The_other_way_starts_only_with_the_tractor_on_the_line()
    {
        var sim = new LineTuneSim { Stanley = true };   // the operator steers by Stanley: Pure Pursuit second
        Settle(sim, 10);
        var both = NewBoth(sim);
        both.Start();
        double? xteAtSwitch = null;
        GuidanceGainsOverride? last = null;
        Drive(sim, both, 1800, s =>
        {
            if (xteAtSwitch == null && sim.Override is { Stanley: false } && last is not { Stanley: false })
                xteAtSwitch = s.Xte;
            last = sim.Override;
        });
        Report(both);
        Assert.That(both.Second, Is.Not.Null, both.ResultText);
        Assert.That(both.Second!.Stanley, Is.False);
        Assert.That(xteAtSwitch, Is.Not.Null, "Pure Pursuit steered at some point");
        Assert.That(Math.Abs(xteAtSwitch!.Value), Is.LessThanOrEqualTo(LineTuneRun.SteadyMaxM),
            "the way changes only once the operator's own way holds the line");
    }

    [Test]
    public void Stopped_while_the_other_way_is_measured_offers_the_first_ways_value_only_said_as_such()
    {
        var sim = new LineTuneSim();
        Settle(sim, 10);
        var both = NewBoth(sim);
        both.Start();
        Drive(sim, both, 1800, _ =>
        {
            if (both.Second is { Levels.Count: >= 1 } && both.Active) both.Stop("Stopped.");
        });
        Report(both);
        Assert.That(both.Second!.Stage, Is.EqualTo(LineTuneStage.Stopped));
        Assert.That(both.Stage, Is.EqualTo(LineTuneStage.Result));
        Assert.That(both.Found, Is.EqualTo(both.First.Found));
        Assert.That(both.Found!.Stanley, Is.False);
        Assert.That(both.ResultText, Does.StartWith("Stopped. Stanley was not measured to the end, so this is Pure Pursuit's value only"));
        Assert.That(sim.Override, Is.Null);
        Assert.That(sim.NudgeOffset, Is.EqualTo(0).Within(1e-9));
    }

    [Test]
    public void Stopped_while_its_own_way_is_measured_stops_the_whole_run()
    {
        var sim = new LineTuneSim();
        Settle(sim, 10);
        var both = NewBoth(sim);
        both.Start();
        Drive(sim, both, 1800, _ =>
        {
            if (both.First.Levels.Count >= 1 && both.Active) both.Stop("Stopped.");
        });
        Assert.That(both.Stage, Is.EqualTo(LineTuneStage.Stopped));
        Assert.That(both.Second, Is.Null);
        Assert.That(both.Found, Is.Null);
        Assert.That(both.ResultText, Does.StartWith("Stopped. Nothing was changed"));
        Assert.That(sim.Override, Is.Null);
    }

    [Test]
    public void A_result_dropped_by_a_setting_change_cannot_be_taken()
    {
        var sim = new LineTuneSim();
        Settle(sim, 10);
        var both = NewBoth(sim);
        both.Start();
        Drive(sim, both, 1800);
        Assert.That(both.Stage, Is.EqualTo(LineTuneStage.Result), both.ResultText);
        both.DropResult("A steering setting was changed.");
        Assert.That(both.Stage, Is.EqualTo(LineTuneStage.Stopped));
        Assert.That(both.Found, Is.Null);
    }

    // ------------------------------------------------------------ the choice

    private static LineTuneLevel Level(double settleS, double pastM, int swings = 0, bool settled = true, string? failure = null)
    {
        var step = new LineTuneStep(LineTuneRun.StepM, settleS / 2, pastM, settleS, swings, 0, settled, false);
        return new LineTuneLevel
        {
            Gains = new GuidanceGainsOverride(3, 1, 1),
            Value = 1,
            Out = step,
            Back = step,
            Failure = failure,
        };
    }

    [Test]
    public void A_value_that_came_back_well_beats_one_that_went_too_far_past_the_line()
    {
        var good = Level(6.0, 0.03);          // 3 cm past: good
        var tooFar = Level(3.0, 0.12);        // quicker, but 12 cm past
        var c = LineTuneBothModes.Choose(own: tooFar, other: good, "Pure Pursuit", "Stanley");
        Assert.That(c!.Value.PickOther, Is.True);
        Assert.That(c.Value.Why, Does.Contain("Pure Pursuit went 12 cm past"));
        c = LineTuneBothModes.Choose(own: null, other: good, "Pure Pursuit", "Stanley");
        Assert.That(c!.Value.PickOther, Is.True);
        Assert.That(c.Value.Why, Is.EqualTo("Stanley held the line and Pure Pursuit did not"));
        Assert.That(LineTuneBothModes.Choose(null, null, "Pure Pursuit", "Stanley"), Is.Null);
    }

    [Test]
    public void Between_two_good_values_the_clearly_quicker_wins_then_the_one_less_past_the_line()
    {
        // Clearly quicker: 3.0 s against 4.5 s (3.0 x 1.15 + 0.3 = 3.75 < 4.5).
        var c = LineTuneBothModes.Choose(own: Level(4.5, 0.01), other: Level(3.0, 0.05), "Pure Pursuit", "Stanley");
        Assert.That(c!.Value.PickOther, Is.True);
        Assert.That(c.Value.Why, Is.EqualTo("back on the line quicker, 3.0 s against 4.5 s"));
        // About as quick (3.4 x 1.15 + 0.3 = 4.21 > 3.8): the one less past the line by more than 2 cm.
        c = LineTuneBothModes.Choose(own: Level(3.8, 0.05), other: Level(3.4, 0.01), "Pure Pursuit", "Stanley");
        Assert.That(c!.Value.PickOther, Is.True);
        Assert.That(c.Value.Why, Is.EqualTo("about as quick, and less past the line, 1 cm against 5 cm"));
        c = LineTuneBothModes.Choose(own: Level(3.4, 0.01), other: Level(3.8, 0.05), "Pure Pursuit", "Stanley");
        Assert.That(c!.Value.PickOther, Is.False);
    }

    [Test]
    public void About_the_same_keeps_the_operators_own_way()
    {
        var c = LineTuneBothModes.Choose(own: Level(4.0, 0.03), other: Level(3.7, 0.02), "Pure Pursuit", "Stanley");
        Assert.That(c!.Value.PickOther, Is.False);
        Assert.That(c.Value.Why, Is.EqualTo(LineTuneBothModes.Tie));
    }

    [Test]
    public void Between_two_that_only_came_back_the_one_less_past_the_line_wins_before_the_quicker()
    {
        // Neither good (both more than 6 cm past): less past first, even when slower.
        var c = LineTuneBothModes.Choose(own: Level(3.0, 0.15), other: Level(5.0, 0.08), "Pure Pursuit", "Stanley");
        Assert.That(c!.Value.PickOther, Is.True);
        Assert.That(c.Value.Why, Is.EqualTo("less past the line, 8 cm against 15 cm"));
    }
}
