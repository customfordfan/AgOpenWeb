// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System.Text.RegularExpressions;
using AgOpenWeb.Models;
using NUnit.Framework;

namespace AgOpenWeb.RemoteServer.Tests;

/// <summary>
/// The Fork Extras page (js/fork-extras.js, fork only) lists the host's extras with the same keys and bits
/// (<see cref="ForkExtras.All"/>), and reads the extras switched off where the host writes them: the Config frame's
/// last bytes. A row with another bit would switch the wrong extra; one missing could never be switched back on.
/// </summary>
[TestFixture]
public class ForkExtrasPageTests
{
    [Test]
    public void The_page_lists_every_extra_with_the_hosts_key_and_bit()
    {
        var js = File.ReadAllText(Path.Combine(WwwRoot(), "js", "fork-extras.js"));
        var fx = Regex.Matches(js[..js.IndexOf("};", StringComparison.Ordinal)], @"(\w+): (\d+)")
            .ToDictionary(m => m.Groups[1].Value, m => uint.Parse(m.Groups[2].Value));
        var rows = Regex.Matches(js, @"\{ key: '(\w+)', bit: FX\.(\w+),")
            .Select(m => (Key: m.Groups[1].Value, Bit: fx[m.Groups[2].Value])).ToList();
        Assert.That(rows.Select(r => r.Key), Is.EqualTo(ForkExtras.All.Select(x => x.Key)), "the same keys, in the same order");
        Assert.Multiple(() =>
        {
            foreach (var (key, bit) in rows)
                Assert.That(bit, Is.EqualTo((uint)ForkExtras.Find(key)!.Extra), key);
        });
    }

    [Test]
    public void A_row_that_changes_the_steering_says_it_is_switched_only_with_AutoSteer_off()
    {
        var js = File.ReadAllText(Path.Combine(WwwRoot(), "js", "fork-extras.js"));
        var starts = Regex.Matches(js, @"\{ key: '(\w+)'").ToList();
        var said = starts.Where((m, i) =>
        {
            int end = i + 1 < starts.Count ? starts[i + 1].Index : js.IndexOf("];", m.Index, StringComparison.Ordinal);
            return js[m.Index..end].Contains("autoSteerOff: true");
        }).Select(m => m.Groups[1].Value);
        Assert.That(said, Is.EqualTo(ForkExtras.All.Where(x => x.OnlyWithAutoSteerOff).Select(x => x.Key)));
    }

    [Test]
    public void A_row_that_changes_the_simulators_10x_says_it_is_switched_only_with_the_10x_off()
    {
        var js = File.ReadAllText(Path.Combine(WwwRoot(), "js", "fork-extras.js"));
        var starts = Regex.Matches(js, @"\{ key: '(\w+)'").ToList();
        var said = starts.Where((m, i) =>
        {
            int end = i + 1 < starts.Count ? starts[i + 1].Index : js.IndexOf("];", m.Index, StringComparison.Ordinal);
            return js[m.Index..end].Contains("sim10xOff: true");
        }).Select(m => m.Groups[1].Value);
        Assert.That(said, Is.EqualTo(ForkExtras.All.Where(x => x.OnlyWithSimulator10xOff).Select(x => x.Key)));
    }

    [Test]
    public void The_sim_bars_speed_is_ten_times_the_speed_set_only_with_the_time_lapse_off()
    {
        var js = File.ReadAllText(Path.Combine(WwwRoot(), "js", "overlays.js"));
        Assert.That(js, Does.Contain("SIM.speedVal.textContent = fmtUnit((s.simSpeedKph || 0) * (s.sim10x && !extraOn(FX.TIME_LAPSE) ? 10 : 1), 'kmh', 1);"),
            "as SimulatorSpeedDisplay: the official app's ten times with the extra off");
    }

    [Test]
    public void The_extras_switched_off_end_the_Config_frame_on_both_sides()
    {
        var codec = File.ReadAllText(Path.Combine(WwwRoot(), "..", "WireCodec.cs"));
        var encode = codec[codec.IndexOf("public static byte[] EncodeConfig(", StringComparison.Ordinal)..];
        encode = encode[..encode.IndexOf("return ms.ToArray();", StringComparison.Ordinal)].TrimEnd();
        Assert.That(encode, Does.EndWith("w.Write((int)c.ForkExtrasOff);"), "the host writes it last");

        var transport = File.ReadAllText(Path.Combine(WwwRoot(), "transport.js"));
        var decode = transport[..transport.IndexOf("handlers.onConfig && handlers.onConfig(", StringComparison.Ordinal)].TrimEnd();
        Assert.That(decode, Does.EndWith("const forkExtrasOff = i32() >>> 0;"), "the page reads it last");
    }

    private static string WwwRoot()
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir != null && !File.Exists(Path.Combine(dir.FullName, "AgOpenWeb.sln"))) dir = dir.Parent;
        Assert.That(dir, Is.Not.Null, "Could not locate repo root (AgOpenWeb.sln) from test base dir.");
        return Path.Combine(dir!.FullName, "Shared", "AgOpenWeb.RemoteServer", "wwwroot");
    }
}
