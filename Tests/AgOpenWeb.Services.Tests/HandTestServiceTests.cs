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

    private static JsonElement Page(HandTestService s) => JsonDocument.Parse(s.Snapshot.Json).RootElement;

    /// <summary>A host loop the caller is not on.</summary>
    private sealed class OtherThread : AgOpenWeb.Services.Interfaces.IUiDispatcher
    {
        public bool CheckAccess() => false;
        public void Post(Action action, AgOpenWeb.Services.Interfaces.UiDispatcherPriority priority = default) => action();
        public System.Threading.Tasks.Task InvokeAsync(Action action, AgOpenWeb.Services.Interfaces.UiDispatcherPriority priority = default) { action(); return System.Threading.Tasks.Task.CompletedTask; }
    }
}
