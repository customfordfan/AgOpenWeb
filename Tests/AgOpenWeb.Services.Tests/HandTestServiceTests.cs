// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System.Text.Json;
using AgOpenWeb.Services.HandTests;
using AgOpenWeb.Services.Threading;

namespace AgOpenWeb.Services.Tests;

/// <summary>
/// The guided hand tests' service (<see cref="HandTestService"/>, Docs/HAND_TESTS.md): the pack kept in the data
/// folder, a test done step by step, its result written to <c>results.jsonl</c> and read back, the state the page
/// is sent, and the bug report's <c>hand_tests.txt</c>. It changes nothing else in the app. Fork only.
/// </summary>
public class HandTestServiceTests
{
    private string _folder = "";
    private DateTimeOffset _now;

    private const string Pack = """
        { "format": "agopenweb-hand-tests", "version": 1, "name": "Pack", "made": "2026-11-30",
          "tests": [
            { "id": 73, "title": "Viragem antes da vala", "group": "Simulador", "minutes": 10,
              "steps": [ { "do": "Toca em Low", "should": "Tracejado castanho" }, { "do": "Conduz" }, { "do": "Mede" } ] },
            { "id": 60, "title": "Sprayer + Wi-Fi", "steps": [ { "do": "Desliga o Wi-Fi" } ] } ] }
        """;

    [SetUp]
    public void SetUp()
    {
        _folder = Path.Combine(Path.GetTempPath(), "aow-handtests-" + Guid.NewGuid().ToString("N"));
        _now = new DateTimeOffset(2026, 11, 30, 15, 0, 0, TimeSpan.Zero);
    }

    [TearDown]
    public void TearDown()
    {
        if (Directory.Exists(_folder)) Directory.Delete(_folder, recursive: true);
    }

    private HandTestService New()
    {
        var s = new HandTestService(new InlineUiDispatcher(), null, _folder, () => _now);
        s.ReadFolder();
        return s;
    }

    [Test]
    public void With_no_pack_in_the_folder_nothing_is_loaded()
    {
        var s = New();
        Assert.That((s.Pack, s.PackRefusal, s.Running), Is.EqualTo(((object?)null, (string?)null, (object?)null)));
        Assert.That(s.Begin(73), Does.Contain("no test 73"));
    }

    [Test]
    public void A_pack_loaded_is_kept_in_the_folder_and_read_again_at_the_next_start()
    {
        var s = New();
        Assert.That(s.Load(Pack), Is.Null);
        Assert.That(File.ReadAllText(Path.Combine(_folder, HandTestService.PackFile)), Is.EqualTo(Pack));
        Assert.That(File.Exists(Path.Combine(_folder, HandTestService.PackFile + ".tmp")), Is.False);

        var again = New();
        Assert.That(again.Pack!.Tests.Select(t => t.Id), Is.EqualTo(new[] { 73, 60 }));
    }

    [Test]
    public void A_pack_refused_leaves_the_one_in_use()
    {
        var s = New();
        s.Load(Pack);
        Assert.That(s.Load("{ \"format\": \"agopenweb-hand-tests\", \"version\": 1, \"tests\": [] }"), Does.Contain("no tests"));
        Assert.That(s.Pack!.Tests, Has.Count.EqualTo(2));
        Assert.That(File.ReadAllText(Path.Combine(_folder, HandTestService.PackFile)), Is.EqualTo(Pack));
    }

    [Test]
    public void A_damaged_pack_file_in_the_folder_is_said_and_nothing_is_loaded()
    {
        Directory.CreateDirectory(_folder);
        File.WriteAllText(Path.Combine(_folder, HandTestService.PackFile), "{ \"format\": \"agopenweb-hand-tests\", \"vers");
        var s = New();
        Assert.That(s.Pack, Is.Null);
        Assert.That(s.PackRefusal, Does.Contain("not a hand test pack"));
        Assert.That(Page(s).GetProperty("refusal").GetString(), Does.Contain("not a hand test pack"));
    }

    [Test]
    public void A_test_is_done_step_by_step_and_its_result_written_with_what_was_said_of_each_step()
    {
        var s = New();
        s.Load(Pack);
        Assert.That(s.Begin(73), Is.Null);
        Assert.That(s.Running!.Step, Is.EqualTo(0));

        s.Mark(0, HandTestMark.AsExpected);                    // as expected moves on
        Assert.That(s.Running.Step, Is.EqualTo(1));
        s.Mark(1, HandTestMark.NotAsExpected);                 // not as expected stays, for a note
        Assert.That(s.Running.Step, Is.EqualTo(1));
        s.SetNote("A viragem ficou a 6 m da vala\r\n+ \"longe\"");
        s.GoTo(2);
        s.Mark(2, HandTestMark.AsExpected);                    // the last step stays on the screen
        Assert.That(s.Running.Step, Is.EqualTo(2));
        s.GoTo(0);
        Assert.That(s.Running.Step, Is.EqualTo(0));
        s.GoTo(5);                                             // no such step
        Assert.That(s.Running.Step, Is.EqualTo(0));

        _now = _now.AddMinutes(12);
        var r = s.Finish(passed: false)!;
        Assert.That(s.Running, Is.Null);
        Assert.That((r.Id, r.Outcome, r.Note), Is.EqualTo((73, HandTestOutcome.Failed, "A viragem ficou a 6 m da vala + \"longe\"")));
        Assert.That(r.Marks, Is.EqualTo(new[] { HandTestMark.AsExpected, HandTestMark.NotAsExpected, HandTestMark.AsExpected }));

        var lines = File.ReadAllLines(Path.Combine(_folder, HandTestService.ResultsFile));
        Assert.That(lines, Has.Length.EqualTo(1));
        // As the tester wrote it: accents, "+" and quotes readable in the file.
        Assert.That(lines[0], Does.Contain("\"note\":\"A viragem ficou a 6 m da vala + \\\"longe\\\"\""));
        using var line = JsonDocument.Parse(lines[0]);
        var o = line.RootElement;
        Assert.That(o.GetProperty("test").GetInt32(), Is.EqualTo(73));
        Assert.That(o.GetProperty("outcome").GetString(), Is.EqualTo("failed"));
        Assert.That(o.GetProperty("steps").EnumerateArray().Select(e => e.GetString()), Is.EqualTo(new[] { "ok", "not", "ok" }));
        Assert.That(o.GetProperty("started").GetString(), Is.EqualTo("2026-11-30T15:00:00.0000000+00:00"));
        Assert.That(o.GetProperty("finished").GetString(), Is.EqualTo("2026-11-30T15:12:00.0000000+00:00"));
        Assert.That(o.GetProperty("build").GetString(), Is.Not.Empty);
    }

    [Test]
    public void Results_are_read_back_at_the_next_start_a_damaged_line_left_out()
    {
        var s = New();
        s.Load(Pack);
        s.Begin(73);
        s.Finish(passed: true);
        s.Begin(60);
        s.Stop();
        File.AppendAllText(Path.Combine(_folder, HandTestService.ResultsFile), "{\"test\":60,\"outc\n");

        var again = New();
        Assert.That(again.Results.Select(r => (r.Id, r.Outcome)),
            Is.EqualTo(new[] { (73, HandTestOutcome.Passed), (60, HandTestOutcome.Stopped) }));
        Assert.That(again.Results[0].Marks, Has.Count.EqualTo(3));
    }

    [Test]
    public void Starting_another_test_stops_the_one_being_done()
    {
        var s = New();
        s.Load(Pack);
        s.Begin(73);
        s.Begin(60);
        Assert.That(s.Running!.Id, Is.EqualTo(60));
        Assert.That(s.Results.Single().Outcome, Is.EqualTo(HandTestOutcome.Stopped));
    }

    [Test]
    public void A_new_pack_keeps_the_test_being_done_if_it_has_it_and_stops_it_if_not()
    {
        var s = New();
        s.Load(Pack);
        s.Begin(73);
        s.Mark(0, HandTestMark.AsExpected);
        s.Mark(1, HandTestMark.AsExpected);

        // Test 73 now has two steps: the marks are cut to two, the step shown is the last.
        s.Load(Pack.Replace("{ \"do\": \"Conduz\" }, { \"do\": \"Mede\" }", "{ \"do\": \"Conduz\" }"));
        Assert.That(s.Running!.Marks, Has.Count.EqualTo(2));
        Assert.That(s.Running.Step, Is.EqualTo(1));

        s.Load(Pack.Replace("\"id\": 73", "\"id\": 74"));
        Assert.That(s.Running, Is.Null);
        Assert.That(s.Results.Single().Outcome, Is.EqualTo(HandTestOutcome.Stopped));
    }

    [Test]
    public void The_page_is_sent_the_pack_the_test_being_done_and_the_results_with_a_new_version_at_each_change()
    {
        var s = New();
        long v0 = s.Snapshot.Version;
        s.Load(Pack);
        Assert.That(s.Snapshot.Version, Is.GreaterThan(v0));
        Assert.That(s.Snapshot.Json, Does.Contain("Sprayer + Wi-Fi"));   // "+" as written

        var page = Page(s);
        var t = page.GetProperty("pack").GetProperty("tests")[0];
        Assert.That(t.GetProperty("title").GetString(), Is.EqualTo("Viragem antes da vala"));
        Assert.That(t.GetProperty("steps")[0].GetProperty("do").GetString(), Is.EqualTo("Toca em Low"));
        Assert.That(page.GetProperty("run").ValueKind, Is.EqualTo(JsonValueKind.Null));

        s.Begin(73);
        s.Mark(0, HandTestMark.NotAsExpected);
        page = Page(s);
        var run = page.GetProperty("run");
        Assert.That(run.GetProperty("id").GetInt32(), Is.EqualTo(73));
        Assert.That(run.GetProperty("marks").EnumerateArray().Select(e => e.GetString()), Is.EqualTo(new[] { "not", "", "" }));

        long v1 = s.Snapshot.Version;
        s.SetNote("");                                     // the same note: nothing changes
        s.GoTo(0);                                         // the step already shown
        Assert.That(s.Snapshot.Version, Is.EqualTo(v1));

        s.Stop();
        page = Page(s);
        Assert.That(page.GetProperty("results")[0].GetProperty("outcome").GetString(), Is.EqualTo("stopped"));
    }

    [Test]
    public void The_bug_report_says_the_pack_the_test_being_done_and_the_last_results()
    {
        var s = New();
        Assert.That(s.Report(), Does.Contain("Pack: none"));
        s.Load(Pack);
        s.Begin(60);
        s.Finish(passed: true);
        s.Begin(73);
        s.Mark(0, HandTestMark.AsExpected);
        s.Mark(1, HandTestMark.NotAsExpected);
        s.Finish(passed: false);
        s.Begin(73);
        s.Mark(0, HandTestMark.NotAsExpected);
        s.SetNote("vala longe");

        var report = s.Report();
        Assert.That(report, Does.Contain("Pack: \"Pack\" (2026-11-30), 2 tests"));
        Assert.That(report, Does.Contain("Being done: test 73 \"Viragem antes da vala\", step 1 of 3"));
        Assert.That(report, Does.Contain("step 1: NOT as expected"));
        Assert.That(report, Does.Contain("note: vala longe"));
        Assert.That(report, Does.Contain("test 60 passed [-]"), "a step not said");
        Assert.That(report, Does.Contain("test 73 failed [ok not -]"));
    }

    [Test]
    public void A_write_off_the_host_loop_throws_in_a_debug_build()
    {
        var s = new HandTestService(new OtherThread(), null, _folder, () => _now);
#if DEBUG
        Assert.Throws<InvalidOperationException>(() => s.Load(Pack));
#else
        Assert.Pass("The check is compiled in debug builds only");
#endif
    }

    private const string SetupPack = """
        { "format": "agopenweb-hand-tests", "version": 2, "name": "Pack",
          "tests": [
            { "id": 9, "title": "Ditch", "steps": [ { "do": "Drive" }, { "do": "Look" } ],
              "setup": { "needs": ["simulator"], "vehicle": "Puma", "field": "Farm", "copy": "Farm - test 9", "track": "Curve",
                         "obstacles": [ { "name": "Ditch", "circle": [0, 0, 5], "level": "low" } ],
                         "tracks": [ { "name": "Curve", "points": [[0,0],[5,5],[10,5]] } ],
                         "job": "new", "skip": { "mode": "ignoreWorked", "rows": 2 } } },
            { "id": 2, "title": "No setup", "steps": [ { "do": "Look" } ] } ] }
        """;

    [Test]
    public void A_test_with_a_setup_shows_it_first_and_its_steps_only_once_it_is_prepared()
    {
        var s = New();
        Assert.That(s.Load(SetupPack), Is.Null);
        s.Begin(9);
        Assert.That(s.Running!.Setup, Is.EqualTo(HandTestSetupStage.Planned));
        Assert.That(Page(s).GetProperty("run").GetProperty("setup").GetString(), Is.EqualTo("planned"));

        s.Mark(0, HandTestMark.AsExpected);
        s.GoTo(1);
        Assert.That((s.Running.Step, s.Running.Marks[0]), Is.EqualTo((0, HandTestMark.None)), "no step is said before the setup is done");
        Assert.That(s.Finish(passed: true), Is.Null, "nor the test passed");

        s.SetupBegun();
        s.SetupDoing("Opening the field Farm - test 9");
        Assert.That((s.Running.Setup, s.Running.SetupNote), Is.EqualTo((HandTestSetupStage.Preparing, "Opening the field Farm - test 9")));
        s.SetupDone("Field Farm - test 9 open; track Curve chosen", "Old tractor", "Old boom");
        Assert.That(s.Running.Setup, Is.EqualTo(HandTestSetupStage.Ready));
        var run = Page(s).GetProperty("run");
        Assert.That((run.GetProperty("setup").GetString(), run.GetProperty("setupNote").GetString(), run.GetProperty("restore").GetBoolean()),
            Is.EqualTo(("ready", "Field Farm - test 9 open; track Curve chosen", true)));

        s.Mark(0, HandTestMark.AsExpected);
        Assert.That(s.Running.Step, Is.EqualTo(1));
        HandTestRun? ended = null;
        s.Ended += r => ended = r;
        var result = s.Finish(passed: true)!;
        Assert.That(result.Setup, Is.EqualTo("app"));
        Assert.That((ended!.RestoreVehicle, ended.RestoreTool), Is.EqualTo(("Old tractor", "Old boom")), "the profiles to put back go with the end");

        using var line = JsonDocument.Parse(File.ReadAllLines(Path.Combine(_folder, HandTestService.ResultsFile))[0]);
        Assert.That(line.RootElement.GetProperty("setup").GetString(), Is.EqualTo("app"));
        Assert.That(New().Report(), Does.Contain("test 9 passed [ok -] setup: app"), "read back with how it was set up");
    }

    [Test]
    public void A_setup_that_fails_says_why_can_be_tried_again_or_left_to_the_operator()
    {
        var s = New();
        s.Load(SetupPack);
        s.Begin(9);
        s.SetupBegun();
        s.SetupFailed("This test is done with the simulator: turn it on", "Old tractor", "");
        Assert.That((s.Running!.Setup, s.Running.SetupNote), Is.EqualTo((HandTestSetupStage.Failed, "This test is done with the simulator: turn it on")));
        Assert.That(Page(s).GetProperty("run").GetProperty("setup").GetString(), Is.EqualTo("failed"));

        s.SetupBegun();
        Assert.That((s.Running.Setup, s.Running.SetupNote), Is.EqualTo((HandTestSetupStage.Preparing, "")), "Prepare again");
        s.SetupFailed("Still off");
        Assert.That(s.Running.RestoreVehicle, Is.EqualTo("Old tractor"), "a profile loaded by a try before is still put back");

        s.SetupByHand();
        Assert.That(s.Running.Setup, Is.EqualTo(HandTestSetupStage.ByHand));
        s.SetupDone("late", "", "");
        Assert.That(s.Running.Setup, Is.EqualTo(HandTestSetupStage.ByHand), "a setup finishing after the operator took it over changes nothing");
        s.Mark(0, HandTestMark.NotAsExpected);
        Assert.That(s.Finish(passed: false)!.Setup, Is.EqualTo("by hand"));
    }

    [Test]
    public void A_test_stopped_before_its_setup_is_done_says_so_and_one_with_none_has_no_setup()
    {
        var s = New();
        s.Load(SetupPack);
        s.Begin(9);
        Assert.That(s.Stop()!.Setup, Is.EqualTo("not prepared"));
        s.Begin(2);
        Assert.That(s.Running!.Setup, Is.EqualTo(HandTestSetupStage.None));
        s.SetupBegun();
        Assert.That(s.Running.Setup, Is.EqualTo(HandTestSetupStage.None), "nothing to prepare");
        Assert.That(s.Finish(passed: true)!.Setup, Is.Empty);
        Assert.That(Page(s).GetProperty("pack").GetProperty("tests")[1].GetProperty("setup").ValueKind, Is.EqualTo(JsonValueKind.Null));
    }

    [Test]
    public void The_page_is_sent_what_the_app_will_do_for_a_test()
    {
        var s = New();
        s.Load(SetupPack);
        var su = Page(s).GetProperty("pack").GetProperty("tests")[0].GetProperty("setup");
        Assert.That(su.GetProperty("needs")[0].GetString(), Is.EqualTo("simulator"));
        Assert.That((su.GetProperty("vehicle").GetString(), su.GetProperty("tool").GetString(), su.GetProperty("field").GetString(),
                su.GetProperty("copy").GetString(), su.GetProperty("track").GetString()),
            Is.EqualTo(("Puma", "", "Farm", "Farm - test 9", "Curve")));
        var ditch = su.GetProperty("obstacles")[0];
        Assert.That((ditch.GetProperty("name").GetString(), ditch.GetProperty("level").GetString(), ditch.GetProperty("at").GetString(), ditch.GetProperty("tree").GetBoolean()),
            Is.EqualTo(("Ditch", "low", "turn", true)));
        Assert.That(su.GetProperty("tracks")[0].GetString(), Is.EqualTo("Curve"));
        Assert.That(su.TryGetProperty("points", out _), Is.False, "the page is not sent the points: they are drawn in the copy, not on the screen");
        Assert.That((su.GetProperty("job").GetString(), su.GetProperty("skip").GetProperty("mode").GetString(), su.GetProperty("skip").GetProperty("rows").GetInt32()),
            Is.EqualTo(("new", "ignoreWorked", 2)), "the new job and the U-turn skip, so the page lists them before Prepare");
    }

    [Test]
    public void What_the_app_tells_the_operator_is_noted_with_the_test_only_while_its_steps_are_shown()
    {
        var s = New();
        s.Load(SetupPack);
        s.Seen("Toast: before any test");
        s.Begin(9);
        s.Seen("Toast: field opened");                        // the setup's own: not the test's
        s.SetupBegun();
        s.SetupDone("done", "", "");
        _now = _now.AddSeconds(65);
        s.Seen("Toast: AutoSteer off: end of the pass and no U-turn here.\nTurn by hand.");
        s.Mark(0, HandTestMark.AsExpected);
        _now = _now.AddSeconds(10);
        s.Seen("AutoSteer off at 7.2 km/h");
        s.Seen("   ");

        var run = s.Running!;
        Assert.That(run.Seen.Select(x => x.ToString()), Is.EqualTo(new[]
        {
            "1:05 step 1: Toast: AutoSteer off: end of the pass and no U-turn here. Turn by hand.",
            "1:15 step 2: AutoSteer off at 7.2 km/h",
        }), "since the steps were shown, the step on the screen, one line");
        var page = Page(s).GetProperty("run");
        Assert.That(page.GetProperty("seenCount").GetInt32(), Is.EqualTo(2));
        Assert.That(page.GetProperty("seen")[1].GetProperty("what").GetString(), Is.EqualTo("AutoSteer off at 7.2 km/h"));
        Assert.That(page.GetProperty("seen")[1].GetProperty("t").GetInt32(), Is.EqualTo(75));
        Assert.That(s.Report(), Does.Contain("  seen: 1:15 step 2: AutoSteer off at 7.2 km/h"));

        var result = s.Finish(passed: false)!;
        Assert.That(result.Seen, Has.Count.EqualTo(2));
        using var line = JsonDocument.Parse(File.ReadAllLines(Path.Combine(_folder, HandTestService.ResultsFile))[0]);
        Assert.That(line.RootElement.GetProperty("seen")[1].GetString(), Is.EqualTo("1:15 step 2: AutoSteer off at 7.2 km/h"));
        var again = New();
        Assert.That(again.Report(), Does.Contain("Seen by the app during test 9:\n  1:05 step 1: Toast: AutoSteer off"),
            "read back, and in the bug report made just after a failed test");
        s.Seen("Toast: after the test");
        Assert.That(s.Running, Is.Null);
    }

    [Test]
    public void A_test_keeps_the_last_of_what_it_was_told_and_counts_them_all()
    {
        var s = New();
        s.Load(Pack);
        s.Begin(60);
        for (int i = 1; i <= HandTestService.MaxSeen + 5; i++) s.Seen("Toast: " + i + " " + new string('x', HandTestService.MaxSeenText));
        var run = s.Running!;
        Assert.That((run.Seen.Count, run.SeenCount), Is.EqualTo((HandTestService.MaxSeen, HandTestService.MaxSeen + 5)));
        Assert.That(run.Seen[0].What, Does.StartWith("Toast: 6 "));
        Assert.That(run.Seen[^1].What, Has.Length.EqualTo(HandTestService.MaxSeenText));
        Assert.That(s.Report(), Does.Contain("seen by the app: the last 100 of 105"));
    }

    [Test]
    public void The_page_is_sent_where_the_simulator_is_put()
    {
        var s = New();
        s.Load(SetupPack.Replace("\"track\": \"Curve\",", "\"track\": \"Curve\", \"start\": [-400, 120.5, 90],"));
        var start = Page(s).GetProperty("pack").GetProperty("tests")[0].GetProperty("setup").GetProperty("start");
        Assert.That(start.EnumerateArray().Select(x => x.GetDouble()), Is.EqualTo(new[] { -400, 120.5, 90 }));
        Assert.That(Page(s).GetProperty("pack").GetProperty("tests")[1].ValueKind, Is.EqualTo(JsonValueKind.Object));
    }

    private static JsonElement Page(HandTestService s) => JsonDocument.Parse(s.Snapshot.Json).RootElement;

    /// <summary>A host loop the caller is not on.</summary>
    private sealed class OtherThread : AgOpenWeb.Services.Interfaces.IUiDispatcher
    {
        public bool CheckAccess() => false;
        public void Post(Action action, AgOpenWeb.Services.Interfaces.UiDispatcherPriority priority = default) => action();
        public System.Threading.Tasks.Task InvokeAsync(Action action, AgOpenWeb.Services.Interfaces.UiDispatcherPriority priority = default) { action(); return System.Threading.Tasks.Task.CompletedTask; }
    }
}
