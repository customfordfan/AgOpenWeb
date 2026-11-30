// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System.Text;
using NUnit.Framework;

namespace AgOpenWeb.RemoteServer.Tests;

/// <summary>
/// The guided hand tests on the page (fork only, Docs/HAND_TESTS.md): the HandTests frame carries the service's JSON
/// as written, the page decodes it with the same type number, and the one window (list, then the test being done) is
/// in the page with every element its script reaches. The pack's words are the tester's: the script puts them in with
/// textContent only.
/// </summary>
[TestFixture]
public class HandTestsPageTests
{
    [Test]
    public void The_frame_is_its_type_and_the_json_as_utf8_after_its_length()
    {
        const string json = "{\"pack\":{\"name\":\"Viragem + vala\"}}";
        var frame = WireCodec.EncodeHandTests(json);
        var bytes = Encoding.UTF8.GetBytes(json);
        Assert.Multiple(() =>
        {
            Assert.That(frame[0], Is.EqualTo(WireCodec.HandTests));
            Assert.That(BitConverter.ToInt32(frame, 1), Is.EqualTo(bytes.Length));
            Assert.That(Encoding.UTF8.GetString(frame, 5, frame.Length - 5), Is.EqualTo(json));
        });
    }

    [Test]
    public void The_page_decodes_the_frame_with_the_same_type_number()
    {
        var transport = File.ReadAllText(Path.Combine(WwwRoot(), "transport.js"));
        Assert.That(transport, Does.Contain("HAND_TESTS: " + WireCodec.HandTests + " "));
        Assert.That(transport, Does.Contain("case TYPE.HAND_TESTS:"));
        Assert.That(transport, Does.Contain("handlers.onHandTests(ht)"));
        Assert.That(File.ReadAllText(Path.Combine(WwwRoot(), "js", "core.js")), Does.Contain("onHandTests(s) { HandTests.set(s); }"));
    }

    [Test]
    public void Every_element_the_window_s_script_reaches_is_in_the_page()
    {
        var html = File.ReadAllText(Path.Combine(WwwRoot(), "index.html"));
        var js = File.ReadAllText(Path.Combine(WwwRoot(), "js", "hand-tests.js"));
        var ids = System.Text.RegularExpressions.Regex.Matches(js, @"\$\('([a-z0-9-]+)'\)").Select(m => m.Groups[1].Value).Distinct().ToList();
        Assert.That(ids, Does.Contain("ht-win").And.Contain("fm-handtests").And.Contain("ht-ok"));
        foreach (var id in ids)
            Assert.That(html, Does.Contain("id=\"" + id + "\""), id);
        Assert.That(html, Does.Contain("<script src=\"/js/hand-tests.js\"></script>"));
    }

    [Test]
    public void The_testers_words_are_put_in_as_text_never_as_html()
    {
        var js = File.ReadAllText(Path.Combine(WwwRoot(), "js", "hand-tests.js"));
        Assert.That(js, Does.Not.Contain("innerHTML").And.Not.Contain("insertAdjacentHTML").And.Not.Contain("outerHTML"));
    }

    [Test]
    public void The_window_sends_only_hand_test_commands()
    {
        // It guides and records; it changes nothing else in the app (no AutoSteer, sections, Bench, settings).
        var js = File.ReadAllText(Path.Combine(WwwRoot(), "js", "hand-tests.js"));
        var sent = System.Text.RegularExpressions.Regex.Matches(js, @"transport\.send\('([^'|]+)").Select(m => m.Groups[1].Value).Distinct().ToList();
        Assert.That(sent, Is.Not.Empty);
        Assert.That(sent, Has.All.StartsWith("handtest."));
    }

    [Test]
    public void Every_command_the_window_sends_is_one_the_host_takes()
    {
        var js = File.ReadAllText(Path.Combine(WwwRoot(), "js", "hand-tests.js"));
        var wiring = File.ReadAllText(Path.Combine(Shared(), "AgOpenWeb.RemoteWiring", "RemoteServerWiring.HandTests.cs"));
        var sent = System.Text.RegularExpressions.Regex.Matches(js, @"transport\.send\('([^'|]+)").Select(m => m.Groups[1].Value).Distinct().ToList();
        Assert.That(sent, Does.Contain("handtest.prepare").And.Contain("handtest.byHand"));
        foreach (var cmd in sent)
            Assert.That(wiring, Does.Contain("case \"" + cmd + "\":"), cmd);
    }

    [Test]
    public void The_setup_reads_AutoSteer_and_the_simulator_but_never_switches_them()
    {
        // It prepares by the paths a screen uses (profiles, field, track) and stops while AutoSteer steers; the
        // simulator, AutoSteer, the sections, Bench and Free Drive are the operator's.
        var runner = string.Join("\n", File.ReadAllLines(Path.Combine(Shared(), "AgOpenWeb.RemoteWiring", "HandTestSetupRunner.cs"))
            .Where(l => !l.TrimStart().StartsWith("//", StringComparison.Ordinal)));   // the code, not what its comments say
        Assert.That(runner, Does.Contain("_vm.IsAutoSteerEngaged").And.Contain("_vm.IsSimulatorEnabled"));
        Assert.That(System.Text.RegularExpressions.Regex.IsMatch(runner, @"\.(IsAutoSteerEngaged|IsSimulatorEnabled|IsSimulatorDrivingSteering)\s*=[^=]"), Is.False);
        foreach (var never in new[] { "ToggleAutoSteer", "EngageAutoSteer", "SetSimulatorEnabled", "FreeDrive", "Bench", "Section", "Delete(", "transport" })
            Assert.That(runner, Does.Not.Contain(never), never);
    }

    private static string Shared() => Path.GetDirectoryName(Path.GetDirectoryName(WwwRoot()))!;

    private static string WwwRoot()
    {
        var dir = new DirectoryInfo(TestContext.CurrentContext.TestDirectory);
        while (dir != null && !Directory.Exists(Path.Combine(dir.FullName, "Shared", "AgOpenWeb.RemoteServer", "wwwroot")))
            dir = dir.Parent;
        Assert.That(dir, Is.Not.Null, "the repository's wwwroot");
        return Path.Combine(dir!.FullName, "Shared", "AgOpenWeb.RemoteServer", "wwwroot");
    }
}
