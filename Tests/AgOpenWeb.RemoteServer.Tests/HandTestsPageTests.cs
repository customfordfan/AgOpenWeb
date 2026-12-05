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
        var sent = Sent(File.ReadAllText(Path.Combine(WwwRoot(), "js", "hand-tests.js")));
        Assert.That(sent, Is.Not.Empty);
        Assert.That(sent, Has.All.StartsWith("handtest."));
    }

    [Test]
    public void A_send_in_any_quotes_is_read_and_one_by_a_name_alone_is_refused()
    {
        // Sourcery on fork #403: single quotes alone let a command in double quotes or a template through the test above.
        var quoted = Sends("transport.send('handtest.a|' + x); transport.send(\"autosteer.on\"); transport.send( `sim.x|${y}`);");
        Assert.That(quoted.Read, Is.EqualTo(new[] { "handtest.a", "autosteer.on", "sim.x" }));
        Assert.That(quoted.All, Is.EqualTo(3));
        var byName = Sends("const c = 'autosteer.on'; transport.send(c);");
        Assert.That((byName.All, byName.Read.Count), Is.EqualTo((1, 0)), "a send not read is counted, and Sent fails on it");
    }

    [Test]
    public void The_note_typed_is_sent_before_its_box_closes_and_the_bug_report_names_the_step_said_not_as_expected()
    {
        // Sourcery on fork #403: closing the note box put the saved note back over the one typed, and a failed test's
        // bug report named the step on the screen, not the one said NOT as expected.
        var js = File.ReadAllText(Path.Combine(WwwRoot(), "js", "hand-tests.js"));
        Assert.That(js, Does.Contain("on('ht-notebtn', () => { if (noteOpen) saveNote();"));
        Assert.That(js, Does.Contain("on('ht-ok', () => { if (run()) { saveNote();"));
        Assert.That(js, Does.Contain("on('ht-not', () => { if (run()) { saveNote();"));
        Assert.That(js, Does.Contain("const firstNot = run.marks.indexOf('not');"));
        // Results the disk refused are said in the window until they are written.
        Assert.That(js, Does.Contain("$('ht-unsaved').hidden = !unsaved;"));
    }

    [Test]
    public void Every_command_the_window_sends_is_one_the_host_takes()
    {
        var js = File.ReadAllText(Path.Combine(WwwRoot(), "js", "hand-tests.js"));
        var wiring = File.ReadAllText(Path.Combine(Shared(), "AgOpenWeb.RemoteWiring", "RemoteServerWiring.HandTests.cs"));
        var sent = Sent(js);
        Assert.That(sent, Does.Contain("handtest.prepare").And.Contain("handtest.byHand"));
        foreach (var cmd in sent)
            Assert.That(wiring, Does.Contain("case \"" + cmd + "\":"), cmd);
    }

    [Test]
    public void The_setup_reads_AutoSteer_and_the_simulator_but_never_switches_them()
    {
        // It prepares by the paths a screen uses (profiles, field, track) and stops while AutoSteer steers or the app
        // drives the steering otherwise; the simulator, AutoSteer, the sections, Bench and Free Drive are the operator's.
        var runner = Code("HandTestSetupRunner.cs");
        Assert.That(System.Text.RegularExpressions.Regex.IsMatch(runner,
            @"\.(IsAutoSteerEngaged|IsSimulatorEnabled|IsSimulatorDrivingSteering|IsFreeDriveMode|IsInFreeDriveMode)\s*=[^=]"), Is.False);
        foreach (var never in new[] { "ToggleAutoSteer", "EngageAutoSteer", "SetSimulatorEnabled", "EnableFreeDrive",
                     "DisableFreeDrive", "StopFreeDrive", "ToggleFreeDrive", "SetFreeDriveAngle", "RequestSimulatorDrivesSteering",
                     "Section", "Delete(", "transport" })
            Assert.That(runner, Does.Not.Contain(never), never);
    }

    [Test]
    public void The_setup_holds_off_by_the_rule_tested_in_Models_and_asks_it_before_every_change()
    {
        // Sourcery on fork #406: the test only looked for the property's name, so a guard turned round would pass. The rule
        // is HandTestSetupRules.HoldFor (every case tested in Models: AutoSteer on, the steering driven, a real tractor
        // moving); here the runner hands it the app's own state as it is, nothing turned round, and asks it at Prepare
        // (WhyNotNow), once the field is open (Opened), at the end (PutBack) and before profiles left by a stopped app.
        var runner = Code("HandTestSetupRunner.cs");
        Assert.That(runner, Does.Contain(
            "HandTestSetupRules.HoldFor(_vm.IsAutoSteerEngaged, SteeringDriven(), _vm.IsSimulatorEnabled, _vm.SpeedKmh)"));
        Assert.That(runner, Does.Contain("_autoSteer.IsInFreeDriveMode || _vm.AutoSteerConfigViewModel?.IsFreeDriveMode == true"));
        Assert.That(runner, Does.Contain("|| _vm.IsSteerWizardOpen || _vm.IsSimulatorDrivingSteering;"));
        Assert.That(System.Text.RegularExpressions.Regex.Matches(runner, @"HandTestSetupRules\.HoldFor\(").Count, Is.EqualTo(1),
            "one place reads the app's state for the rule");
        foreach (var method in new[] { "string? WhyNotNow(", "void Opened(", "void PutBack(", "void PutSkipBack(", "void PutBackStranded(" })
        {
            int at = runner.IndexOf(method, StringComparison.Ordinal);
            Assert.That(at, Is.GreaterThan(0), method);
            int next = runner.IndexOf("\n    private ", at + method.Length, StringComparison.Ordinal);
            int nextPublic = runner.IndexOf("\n    public ", at + method.Length, StringComparison.Ordinal);
            if (next < 0 || (nextPublic > 0 && nextPublic < next)) next = nextPublic;
            var body = next < 0 ? runner[at..] : runner[at..next];
            Assert.That(body, Does.Contain("Hold()"), method + " asks the hold");
            Assert.That(body, Does.Not.Contain("!Hold()").And.Not.Contain("== HandTestHold.None)\n        {\n            _toast"), method);
        }
        // A hold is never taken for none: each place goes on only when the rule says None.
        Assert.That(runner, Does.Contain("if (changes && HoldText(Hold()) is { } hold) return hold;"));
        Assert.That(System.Text.RegularExpressions.Regex.Matches(runner, @"Hold\(\) is var hold && hold != HandTestHold\.None").Count, Is.EqualTo(3));
    }

    private static string Code(string file) => string.Join("\n",
        File.ReadAllLines(Path.Combine(Shared(), "AgOpenWeb.RemoteWiring", file))
            .Where(l => !l.TrimStart().StartsWith("//", StringComparison.Ordinal)));   // the code, not what its comments say

    [Test]
    public void The_setup_waits_for_the_field_to_finish_opening_and_asks_again_before_each_change()
    {
        // Sourcery on fork #433. The field's own open steps load its U-turn skip and its tracks and move the simulator
        // after it counts as open: the setup sets them once the open is announced and the busy overlay gone, the new
        // job only when it is the one asked for, and nothing while AutoSteer is on or a real tractor moves, at Prepare,
        // once the field is open and when the test ends (HandTestSetupRules, tested in Models).
        var runner = string.Join("\n", File.ReadAllLines(Path.Combine(Shared(), "AgOpenWeb.RemoteWiring", "HandTestSetupRunner.cs"))
            .Where(l => !l.TrimStart().StartsWith("//", StringComparison.Ordinal)));
        Assert.That(runner, Does.Contain("FieldFullyLoaded += OnFieldLoaded").And.Contain("_state.UI.IsBusy"));
        Assert.That(runner, Does.Contain("HandTestSetupRules.IsTheJobAsked(").And.Contain("setup.NeedsACopyFor"));
        string Method(string name)
        {
            var body = runner[runner.IndexOf("private void " + name + "(", StringComparison.Ordinal)..];
            return body[..body.IndexOf("\n    }", StringComparison.Ordinal)];
        }
        Assert.That(Method("Opened"), Does.Contain("Hold()"));
        Assert.That(Method("PutBack"), Does.Contain("Hold()"));
        // Put back by what was true when the test set the skip; kept per field since (the Fork Extra switched on during
        // the test), not put back at all, as a tap would write the open field's own file (Sourcery on fork #488).
        // The behaviour: HandTestSetupWaitTests (ViewModels).
        var skipBack = Method("PutSkipBack");
        Assert.That(skipBack, Does.Contain("was.PerField").And.Contain("Hold()"));
        int perFieldNow = skipBack.IndexOf("_store.ForkExtras.IsOn(ForkExtra.UTurnSkipPerField)", StringComparison.Ordinal);
        Assert.That(perFieldNow, Is.GreaterThan(0).And.LessThan(skipBack.IndexOf("ToggleUTurnSkipRowsCommand", StringComparison.Ordinal)));
    }

    // The command of every transport.send in the script: each must start with the command written in quotes (' " or `),
    // so a send these tests cannot read (a command in a variable) fails them rather than passing unseen.
    private static List<string> Sent(string js)
    {
        var (all, read) = Sends(js);
        Assert.That(read, Has.Count.EqualTo(all), "every transport.send starts with its command in quotes");
        return read.Distinct().ToList();
    }

    private static (int All, List<string> Read) Sends(string js) =>
        (System.Text.RegularExpressions.Regex.Matches(js, @"transport\.send\s*\(").Count,
         System.Text.RegularExpressions.Regex.Matches(js, @"transport\.send\s*\(\s*(['""`])([^'""`|$]+)").Select(m => m.Groups[2].Value).ToList());

    [Test]
    public void Profiles_a_refused_load_changed_are_put_back_and_Auto_Track_turned_off_is_said()
    {
        // Sourcery on fork #405: a load that changed the vehicle and then refused the tool left the profiles to put back
        // unrecorded. They are kept before the load (PutBack does nothing where they already are).
        var runner = string.Join("\n", File.ReadAllLines(Path.Combine(Shared(), "AgOpenWeb.RemoteWiring", "HandTestSetupRunner.cs"))
            .Where(l => !l.TrimStart().StartsWith("//", StringComparison.Ordinal)));
        int kept = runner.IndexOf("_restoreVehicle = _store.ActiveVehicleProfileName;", StringComparison.Ordinal);
        int load = runner.IndexOf("ProfilePicker.Apply(", StringComparison.Ordinal);
        Assert.That(kept, Is.GreaterThan(0).And.LessThan(load));
        Assert.That(runner, Does.Contain("_restoreTool = _store.ActiveToolProfileName;"));
        Assert.That(runner, Does.Contain("if (_autoTrackWas && !_vm.IsAutoTrackEnabled)"));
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
