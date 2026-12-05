// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using AgOpenWeb.Services.Implement;
using NUnit.Framework;

namespace AgOpenWeb.Services.Tests;

/// <summary>A bug report's rows of the implement GPS (<see cref="ImplementGpsRecentRows"/>): five minutes at the most
/// fixes the receiver takes, aged by the monotonic clock and not by the time of day on the rows (Sourcery on fork #476).</summary>
[TestFixture]
public class ImplementGpsRecentRowsTests
{
    private const string Header = "tablet_utc,x";
    private static readonly long SpanMs = (long)ImplementGpsRecentRows.Span.TotalMilliseconds;

    private static int Rows(string? csv) => csv == null ? 0 : csv.TrimEnd('\n').Split('\n').Length - 1;

    [Test]
    public void Five_minutes_at_the_receivers_most_fixes_a_second_are_all_kept()
    {
        var recent = new ImplementGpsRecentRows();
        int perSecond = ImplementGpsReceiver.MaxPerSecond;
        long ms = 1_000_000;
        int made = (int)(SpanMs / 1000) * perSecond;
        for (int i = 0; i < made; i++)
        {
            recent.Add(ms, "2026-12-03T18:00:00.000Z," + i);
            ms += 1000 / perSecond;
        }
        string? csv = recent.Csv(Header, ms - 1000 / perSecond);
        Assert.Multiple(() =>
        {
            Assert.That(made, Is.EqualTo(15_000), "50 a second for five minutes");
            Assert.That(Rows(csv), Is.EqualTo(made), "kept to 6000 rows, a board sending 50 a second lost the first three minutes");
            Assert.That(csv!.Split('\n')[0], Is.EqualTo(Header));
            Assert.That(csv.Split('\n')[1], Does.EndWith(",0"), "the oldest row is the first one made");
        });
    }

    [Test]
    public void The_rows_age_by_the_monotonic_clock_whatever_time_of_day_they_carry()
    {
        var recent = new ImplementGpsRecentRows();
        // the tablet's clock set an hour forward between two rows, and back again for the third: the time of day is
        // the rows' text only
        recent.Add(10_000, "2026-12-03T18:00:00.000Z,a");
        recent.Add(10_100, "2026-12-03T19:00:00.100Z,b");
        recent.Add(10_200, "2026-12-03T18:00:00.200Z,c");
        Assert.That(Rows(recent.Csv(Header, 10_300)), Is.EqualTo(3), "all three made within the last five minutes");

        Assert.That(Rows(recent.Csv(Header, 10_000 + SpanMs + 50)), Is.EqualTo(2), "the first one out of the window by the clock");
        recent.Add(10_200 + SpanMs + 1, "2026-12-03T18:05:00.201Z,d");
        Assert.Multiple(() =>
        {
            Assert.That(recent.Count, Is.EqualTo(1), "the older ones let go as a row is added");
            Assert.That(recent.Csv(Header, 10_200 + SpanMs + 1), Does.EndWith(",d\n"));
        });
    }

    [Test]
    public void No_rows_in_the_last_five_minutes_is_no_file()
    {
        var recent = new ImplementGpsRecentRows();
        Assert.That(recent.Csv(Header, 0), Is.Null, "nothing heard");
        recent.Add(0, "x,1");
        Assert.That(recent.Csv(Header, SpanMs + 1), Is.Null, "heard more than five minutes ago");
    }
}
