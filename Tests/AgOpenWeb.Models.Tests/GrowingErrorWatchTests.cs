// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using AgOpenWeb.Models.ImplementSteer;

namespace AgOpenWeb.Models.Tests;

/// <summary>
/// The runaway stop of steering for the implement (<see cref="GrowingErrorWatch"/>): T, 11 Dec 2026, "the implement
/// keeps going away from the line is still way way too sensitive". Only an implement well off its line, further off
/// than the plan expected and not coming back takes AutoSteer off; drifting a few tenths off round a bend never does.
/// </summary>
public class GrowingErrorWatchTests
{
    private const double Dt = 0.1;

    // feeds the watch over seconds: off(t) is the distance off the line, past(t) how much further than planned (null:
    // the distance itself); returns the time of the stop, or NaN
    private static double Feed(GrowingErrorWatch w, double seconds, Func<double, double> off,
        Func<double, double>? past = null, double from = 0)
    {
        for (double t = from; t < from + seconds; t += Dt)
        {
            double o = off(t - from);
            if (w.Add(t, past is null ? o : past(t - from), o)) return t;
        }
        return double.NaN;
    }

    [Test]
    // the old rule: 0.3 m and 4 s each 3 cm further. An implement dragged inside a bend, 0 to 0.45 m over 8 s, then held
    public void An_implement_drifting_a_few_tenths_off_round_a_bend_is_no_runaway()
    {
        var w = new GrowingErrorWatch();
        Assert.That(Feed(w, 30, t => Math.Min(0.45, 0.056 * t)), Is.NaN);
    }

    [Test]
    public void Well_off_but_where_the_plan_said_is_no_runaway()
    {
        var w = new GrowingErrorWatch();
        // a tight corner cut by 1.3 m, the plan expecting 1.1 m of it
        Assert.That(Feed(w, 30, t => Math.Min(1.3, 0.2 * t), t => Math.Min(0.2, 0.03 * t)), Is.NaN);
    }

    [Test]
    public void Well_off_and_coming_back_is_no_runaway()
    {
        var w = new GrowingErrorWatch();
        // out to 1.4 m in 4 s, back at 0.15 m/s
        Assert.That(Feed(w, 15, t => t < 4 ? 0.35 * t : Math.Max(0, 1.4 - 0.15 * (t - 4))), Is.NaN);
    }

    [Test]
    public void Going_away_and_staying_away_is_a_runaway()
    {
        var w = new GrowingErrorWatch();
        double stop = Feed(w, 30, t => 0.4 * t);
        Assert.That(stop, Is.GreaterThan(GrowingErrorWatch.Seconds).And.LessThan(10), "stopped within seconds of 1 m off");
    }

    [Test]
    public void Far_off_and_held_there_is_a_runaway()
    {
        var w = new GrowingErrorWatch();
        Assert.That(Feed(w, 30, t => Math.Min(1.7, 0.6 * t)), Is.Not.NaN);
    }

    [Test]
    public void A_reset_starts_the_count_again()
    {
        var w = new GrowingErrorWatch();
        Assert.That(Feed(w, 4, t => 0.4 * t), Is.NaN);
        w.Reset();
        Assert.That(Feed(w, 4, t => 1.6, from: 4), Is.NaN);
    }
}
