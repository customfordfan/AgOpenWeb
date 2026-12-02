// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Text;
using System.Text.Json;
using AgOpenWeb.Models;
using AgOpenWeb.Models.HandTests;
using AgOpenWeb.Services.Interfaces;
using AgOpenWeb.Services.Threading;
using Microsoft.Extensions.Logging;

namespace AgOpenWeb.Services.HandTests;

/// <summary>How a hand test ended.</summary>
public enum HandTestOutcome { Passed, Failed, Stopped }

/// <summary>What the operator said of one step: not said yet, as expected, or not as expected.</summary>
public enum HandTestMark { None, AsExpected, NotAsExpected }

/// <summary>Where a test's setup is (pack version 2): none, shown and waiting for the operator, being done, done, failed,
/// or left to the operator.</summary>
public enum HandTestSetupStage { None, Planned, Preparing, Ready, Failed, ByHand }

/// <summary>The test being done: its number and title, the step on the screen, what was said of each step, a note, and
/// its setup: the stage, what was done or why not, and the profiles to put back when it ends ("" for none).</summary>
public sealed record HandTestRun(int Id, string Title, int Step, IReadOnlyList<HandTestMark> Marks, string Note, DateTimeOffset Started)
{
    public HandTestSetupStage Setup { get; init; }
    public string SetupNote { get; init; } = "";
    public string RestoreVehicle { get; init; } = "";
    public string RestoreTool { get; init; } = "";

    /// <summary>When its steps were first shown (its setup done or left to the operator); null before.</summary>
    public DateTimeOffset? StepsFrom { get; init; }

    /// <summary>What the app told the operator while the steps were shown (the last <see cref="HandTestService.MaxSeen"/>).</summary>
    public IReadOnlyList<HandTestSeen> Seen { get; init; } = Array.Empty<HandTestSeen>();

    /// <summary>How many were told in all, those left out of <see cref="Seen"/> too.</summary>
    public int SeenCount { get; init; }
}

/// <summary>Something the app told the operator during a test (a toast, an alarm, a dialog, AutoSteer on or off): the
/// seconds since the steps were shown, the step on the screen (from 0) and the words.</summary>
public sealed record HandTestSeen(int Seconds, int Step, string What)
{
    /// <summary>As written in the result and the bug report: <c>1:05 step 2: Toast: ...</c>.</summary>
    public override string ToString() => string.Create(CultureInfo.InvariantCulture, $"{Seconds / 60}:{Seconds % 60:00} step {Step + 1}: {What}");
}

/// <summary>A hand test done: one line of <c>results.jsonl</c>; <see cref="Setup"/> says how it was set up
/// (<c>app</c>, <c>by hand</c>, or "" for a test with no setup).</summary>
public sealed record HandTestResult(int Id, string Title, HandTestOutcome Outcome, string Note,
    DateTimeOffset Started, DateTimeOffset Finished, IReadOnlyList<HandTestMark> Marks, string Build)
{
    public string Setup { get; init; } = "";

    /// <summary>What the app told the operator during the test, each as <see cref="HandTestSeen.ToString"/>.</summary>
    public IReadOnlyList<string> Seen { get; init; } = Array.Empty<string>();
}

/// <summary>What the page is sent: a number that changes with every change, and the state as JSON.</summary>
public sealed record HandTestSnapshot(long Version, string Json);

/// <summary>
/// Guided hand tests (fork only, Docs/HAND_TESTS.md): the tester's pack of tests still to do
/// (<see cref="HandTestPack"/>), the test being done and what was said of each step, and the results, kept in the data
/// folder (<c>HandTests/pack.json</c>, <c>HandTests/results.jsonl</c>), told in the log as <c>[HandTest]</c> lines and
/// put in every bug report (<see cref="Report"/>). It guides and records; it changes nothing else in the app.
///
/// State: the pack, the run and the results, owned by the host loop: written there only (checked in debug builds:
/// the web commands that change them are run there), and read there (the bug report). The page reads
/// <see cref="Snapshot"/>, a whole new record made on the host loop after each change and swapped in, so the
/// broadcaster's thread reads it without a lock. The files are written on the host loop, one small write per tap.
/// Lives as long as the backend; <see cref="Start"/> reads the files once.
/// </summary>
public sealed class HandTestService
{
    public const string PackFile = "pack.json";
    public const string ResultsFile = "results.jsonl";

    /// <summary>The results kept in memory and told to the page (the file keeps every one).</summary>
    public const int ResultsKept = 500;

    /// <summary>The most a note may be.</summary>
    public const int MaxNote = 2000;

    /// <summary>The most a test keeps of what the app told the operator (the last ones), and the longest each is kept.</summary>
    public const int MaxSeen = 100;
    public const int MaxSeenText = 300;

    // The tester's words as he wrote them (accents, "+", quotes) in the results file and the frame: both are read as
    // JSON, never put into a page as HTML (the page uses textContent).
    private static readonly JsonSerializerOptions Json = new()
    {
        WriteIndented = false, Encoder = System.Text.Encodings.Web.JavaScriptEncoder.UnsafeRelaxedJsonEscaping,
    };

    private readonly IUiDispatcher _host;
    private readonly ILogger? _log;
    private readonly Func<DateTimeOffset> _now;
    private readonly List<HandTestResult> _results = new();
    private long _version;
    private volatile HandTestSnapshot _snapshot;

    public HandTestService(IUiDispatcher host, ILoggerFactory? logs = null, string? folder = null, Func<DateTimeOffset>? now = null)
    {
        _host = host;
        _log = logs?.CreateLogger("HandTest");
        Folder = folder ?? Path.Combine(AppDataRoot.Documents, "HandTests");
        _now = now ?? (() => DateTimeOffset.UtcNow);
        _snapshot = new HandTestSnapshot(0, BuildJson());
    }

    /// <summary>The folder the pack and the results are in.</summary>
    public string Folder { get; }

    public HandTestPack? Pack { get; private set; }

    /// <summary>Why the pack in the folder was not read at start, or null.</summary>
    public string? PackRefusal { get; private set; }

    public HandTestRun? Running { get; private set; }

    /// <summary>A test ended (passed, failed or stopped), on the host loop, after its result is written: the setup
    /// puts back the profiles it loaded (<see cref="HandTestRun.RestoreVehicle"/>).</summary>
    public event Action<HandTestRun>? Ended;

    /// <summary>The last <see cref="ResultsKept"/> results, oldest first.</summary>
    public IReadOnlyList<HandTestResult> Results => _results;

    /// <summary>The state for the page, made new after every change (any thread may read it).</summary>
    public HandTestSnapshot Snapshot => _snapshot;

    /// <summary>Read the pack and the results from the folder, on the host loop (the backend's start).</summary>
    public void Start() => _host.Post(ReadFolder);

    /// <summary>Read the pack and the results from the folder. A file that cannot be read leaves nothing loaded.</summary>
    public void ReadFolder()
    {
        OwnerThread.Assert(_host, "Hand tests");
        Pack = null;
        PackRefusal = null;
        _results.Clear();
        var packPath = Path.Combine(Folder, PackFile);
        try
        {
            if (File.Exists(packPath))
            {
                var (pack, refusal) = HandTestPack.Parse(File.ReadAllText(packPath, Encoding.UTF8));
                Pack = pack;
                PackRefusal = refusal;
                if (refusal is not null) _log?.LogWarning("The pack in {Folder} was not read: {Refusal}", Folder, refusal);
            }
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException)
        {
            PackRefusal = "The pack could not be read: " + ex.Message;
            _log?.LogWarning("The pack in {Folder} could not be read: {Error}", Folder, ex.Message);
        }
        try
        {
            var resultsPath = Path.Combine(Folder, ResultsFile);
            if (File.Exists(resultsPath))
                foreach (var line in File.ReadLines(resultsPath, Encoding.UTF8))
                    if (ReadResult(line) is { } r) Keep(r);
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException)
        {
            _log?.LogWarning("The hand test results in {Folder} could not be read: {Error}", Folder, ex.Message);
        }
        if (Pack is not null)
            _log?.LogInformation("Pack \"{Name}\" ({Made}): {Count} tests", Pack.Name, Pack.Made, Pack.Tests.Count);
        Changed();
    }

    /// <summary>
    /// Take a pack (the file the operator picked), keep it in the folder and use it. Returns why it is refused,
    /// or null. A test being done when the pack changes goes on if the new pack has it, else it is stopped.
    /// </summary>
    public string? Load(string json)
    {
        OwnerThread.Assert(_host, "Hand tests");
        var (pack, refusal) = HandTestPack.Parse(json);
        if (pack is null) return refusal;
        try
        {
            Directory.CreateDirectory(Folder);
            var path = Path.Combine(Folder, PackFile);
            var tmp = path + ".tmp";
            File.WriteAllText(tmp, json, new UTF8Encoding(false));
            File.Move(tmp, path, overwrite: true);
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException)
        {
            return "The pack could not be saved: " + ex.Message;
        }
        Pack = pack;
        PackRefusal = null;
        _log?.LogInformation("Pack \"{Name}\" ({Made}) loaded: {Count} tests", pack.Name, pack.Made, pack.Tests.Count);
        if (Running is { } run)
        {
            if (pack.Find(run.Id) is { } t)
                Running = run with { Title = t.Title, Step = Math.Min(run.Step, t.Steps.Count - 1), Marks = Resize(run.Marks, t.Steps.Count) };
            else
                Stop();
        }
        Changed();
        return null;
    }

    /// <summary>Start a test of the pack (a test being done is stopped first). Returns why not, or null.</summary>
    public string? Begin(int id)
    {
        OwnerThread.Assert(_host, "Hand tests");
        if (Pack?.Find(id) is not { } test) return string.Create(CultureInfo.InvariantCulture, $"There is no test {id} in the pack");
        if (Running is not null) Stop();
        Running = new HandTestRun(test.Id, test.Title, 0, new HandTestMark[test.Steps.Count], "", _now())
        {
            Setup = test.Setup is null ? HandTestSetupStage.None : HandTestSetupStage.Planned,
            StepsFrom = test.Setup is null ? _now() : null,
        };
        _log?.LogInformation("Test {Id} started: {Title}", test.Id, test.Title);
        if (test.Setup is null) LogStep();
        else _log?.LogInformation("Test {Id}: its setup is shown", test.Id);
        Changed();
        return null;
    }

    /// <summary>Show another step of the test being done (Back, or the next one).</summary>
    public void GoTo(int step)
    {
        OwnerThread.Assert(_host, "Hand tests");
        if (Running is not { } run || !StepsShown(run) || step < 0 || step >= run.Marks.Count || step == run.Step) return;
        Running = run with { Step = step };
        LogStep();
        Changed();
    }

    /// <summary>What the operator said of a step; as expected moves on to the next step.</summary>
    public void Mark(int step, HandTestMark mark)
    {
        OwnerThread.Assert(_host, "Hand tests");
        if (Running is not { } run || !StepsShown(run) || step < 0 || step >= run.Marks.Count) return;
        var marks = run.Marks.ToArray();
        marks[step] = mark;
        int next = mark == HandTestMark.AsExpected && step + 1 < marks.Length ? step + 1 : step;
        Running = run with { Marks = marks, Step = next };
        _log?.LogInformation("Test {Id} step {Step} of {Steps}: {Mark}", run.Id, step + 1, marks.Length, Words(mark));
        if (next != step) LogStep();
        Changed();
    }

    /// <summary>The setup of the test being done has started (the operator said Prepare).</summary>
    public void SetupBegun()
    {
        OwnerThread.Assert(_host, "Hand tests");
        if (Running is not { Setup: HandTestSetupStage.Planned or HandTestSetupStage.Failed } run) return;
        Running = run with { Setup = HandTestSetupStage.Preparing, SetupNote = "" };
        _log?.LogInformation("Test {Id}: preparing", run.Id);
        Changed();
    }

    /// <summary>The setup a step further: what is being done now, for the screen.</summary>
    public void SetupDoing(string what)
    {
        OwnerThread.Assert(_host, "Hand tests");
        if (Running is not { Setup: HandTestSetupStage.Preparing } run || run.SetupNote == what) return;
        Running = run with { SetupNote = what };
        _log?.LogInformation("Test {Id}: {What}", run.Id, what);
        Changed();
    }

    /// <summary>The setup is done: what was done, and the profiles to put back when the test ends ("" for none).</summary>
    public void SetupDone(string done, string restoreVehicle, string restoreTool)
    {
        OwnerThread.Assert(_host, "Hand tests");
        if (Running is not { Setup: HandTestSetupStage.Preparing } run) return;
        Running = run with
        {
            Setup = HandTestSetupStage.Ready, SetupNote = done, StepsFrom = _now(),
            RestoreVehicle = run.RestoreVehicle.Length > 0 ? run.RestoreVehicle : restoreVehicle,
            RestoreTool = run.RestoreTool.Length > 0 ? run.RestoreTool : restoreTool,
        };
        _log?.LogInformation("Test {Id} prepared: {Done}", run.Id, done);
        LogStep();
        Changed();
    }

    /// <summary>The setup stopped: why (the operator can put it right and Prepare again, or set the test up himself).
    /// Profiles it loaded before it stopped are still put back at the end.</summary>
    public void SetupFailed(string why, string restoreVehicle = "", string restoreTool = "")
    {
        OwnerThread.Assert(_host, "Hand tests");
        if (Running is not { Setup: HandTestSetupStage.Preparing } run) return;
        Running = run with
        {
            Setup = HandTestSetupStage.Failed, SetupNote = why,
            RestoreVehicle = run.RestoreVehicle.Length > 0 ? run.RestoreVehicle : restoreVehicle,
            RestoreTool = run.RestoreTool.Length > 0 ? run.RestoreTool : restoreTool,
        };
        _log?.LogWarning("Test {Id} not prepared: {Why}", run.Id, why);
        Changed();
    }

    /// <summary>The operator sets the test up himself (also while the app was preparing it): the steps are shown.</summary>
    public void SetupByHand()
    {
        OwnerThread.Assert(_host, "Hand tests");
        if (Running is not { Setup: HandTestSetupStage.Planned or HandTestSetupStage.Failed or HandTestSetupStage.Preparing } run) return;
        Running = run with { Setup = HandTestSetupStage.ByHand, StepsFrom = _now() };
        _log?.LogInformation("Test {Id}: set up by hand", run.Id);
        LogStep();
        Changed();
    }

    /// <summary>
    /// Something the app told the operator (a toast, an alarm, a dialog, AutoSteer on or off), noted with the test being
    /// done while its steps are shown, so the result says what the app did as well as what the operator saw. Not
    /// logged again: the log has it already.
    /// </summary>
    public void Seen(string what)
    {
        OwnerThread.Assert(_host, "Hand tests");
        if (Running is not { StepsFrom: { } from } run || !StepsShown(run)) return;
        what = OneLine(what);
        if (what.Length == 0) return;
        if (what.Length > MaxSeenText) what = what[..MaxSeenText];
        int seconds = (int)Math.Clamp((_now() - from).TotalSeconds, 0, int.MaxValue);
        var seen = run.Seen.Count < MaxSeen ? new List<HandTestSeen>(run.Seen) : run.Seen.Skip(run.Seen.Count - MaxSeen + 1).ToList();
        seen.Add(new HandTestSeen(seconds, run.Step, what));
        Running = run with { Seen = seen, SeenCount = run.SeenCount + 1 };
        Changed();
    }

    /// <summary>The operator's note on the test being done (replaces the one before).</summary>
    public void SetNote(string note)
    {
        OwnerThread.Assert(_host, "Hand tests");
        if (Running is not { } run) return;
        note = OneLine(note);
        if (note.Length > MaxNote) note = note[..MaxNote];
        if (note == run.Note) return;
        Running = run with { Note = note };
        _log?.LogInformation("Test {Id} note: {Note}", run.Id, note);
        Changed();
    }

    /// <summary>End the test being done, passed or failed: its result is written. Null when none was being done, or
    /// its steps are not shown yet (its setup not done).</summary>
    public HandTestResult? Finish(bool passed) =>
        Running is { } run && StepsShown(run) ? End(passed ? HandTestOutcome.Passed : HandTestOutcome.Failed) : null;

    /// <summary>Stop the test being done without a verdict; written as stopped. Null when none was being done.</summary>
    public HandTestResult? Stop() => End(HandTestOutcome.Stopped);

    private HandTestResult? End(HandTestOutcome outcome)
    {
        OwnerThread.Assert(_host, "Hand tests");
        if (Running is not { } run) return null;
        var result = new HandTestResult(run.Id, run.Title, outcome, run.Note, run.Started, _now(), run.Marks, Build)
        {
            Seen = run.Seen.Select(x => x.ToString()).ToArray(),
            Setup = run.Setup switch
            {
                HandTestSetupStage.Ready => "app",
                HandTestSetupStage.ByHand => "by hand",
                HandTestSetupStage.None => "",
                _ => "not prepared",
            },
        };
        Running = null;
        Keep(result);
        try
        {
            Directory.CreateDirectory(Folder);
            File.AppendAllText(Path.Combine(Folder, ResultsFile), WriteResult(result) + "\n", new UTF8Encoding(false));
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException)
        {
            _log?.LogWarning("Test {Id}: the result could not be written to {Folder}: {Error}", run.Id, Folder, ex.Message);
        }
        _log?.LogInformation("Test {Id} {Outcome}{Note}", run.Id, outcome.ToString().ToLowerInvariant(),
            run.Note.Length == 0 ? "" : " (note: " + run.Note + ")");
        Changed();
        Ended?.Invoke(run);
        return result;
    }

    /// <summary>The bug report's <c>hand_tests.txt</c>: the pack, the test being done and the last results.</summary>
    public string Report()
    {
        var inv = CultureInfo.InvariantCulture;
        var sb = new StringBuilder();
        sb.Append(inv, $"Folder: {Folder}\n");
        if (Pack is { } p) sb.Append(inv, $"Pack: \"{p.Name}\" ({p.Made}), {p.Tests.Count} tests\n");
        else sb.Append(PackRefusal is null ? "Pack: none\n" : "Pack: not read: " + PackRefusal + "\n");
        if (Running is { } run)
        {
            sb.Append(inv, $"Being done: test {run.Id} \"{run.Title}\", step {run.Step + 1} of {run.Marks.Count}, since {run.Started:yyyy-MM-dd HH:mm:ss} UTC\n");
            if (run.Setup != HandTestSetupStage.None)
                sb.Append(inv, $"  setup: {run.Setup}{(run.SetupNote.Length > 0 ? ": " + run.SetupNote : "")}\n");
            for (int i = 0; i < run.Marks.Count; i++) sb.Append(inv, $"  step {i + 1}: {Words(run.Marks[i])}\n");
            if (run.Note.Length > 0) sb.Append("  note: ").Append(run.Note).Append('\n');
            if (run.SeenCount > run.Seen.Count) sb.Append(inv, $"  seen by the app: the last {run.Seen.Count} of {run.SeenCount}\n");
            foreach (var x in run.Seen) sb.Append("  seen: ").Append(x.ToString()).Append('\n');
        }
        sb.Append(inv, $"Results (last {Math.Min(30, _results.Count)} of {_results.Count} kept):\n");
        foreach (var r in _results.Skip(Math.Max(0, _results.Count - 30)))
        {
            sb.Append(inv, $"  {r.Finished:yyyy-MM-dd HH:mm} test {r.Id} {r.Outcome.ToString().ToLowerInvariant()}");
            sb.Append(" [").Append(string.Join(' ', r.Marks.Select(m => m == HandTestMark.None ? "-" : Short(m)))).Append(']');
            if (r.Setup.Length > 0) sb.Append(" setup: ").Append(r.Setup);
            if (r.Note.Length > 0) sb.Append(" note: ").Append(r.Note);
            sb.Append(inv, $" ({r.Build})\n");
        }
        // What the app told the operator during the last test (a failed test's bug report is made just after it).
        if (_results.Count > 0 && _results[^1] is { Seen.Count: > 0 } lastResult)
        {
            sb.Append(inv, $"Seen by the app during test {lastResult.Id}:\n");
            foreach (var x in lastResult.Seen) sb.Append("  ").Append(x).Append('\n');
        }
        return sb.ToString();
    }

    // The steps are shown once the setup is done or left to the operator (or the test has none).
    private static bool StepsShown(HandTestRun run) =>
        run.Setup is HandTestSetupStage.None or HandTestSetupStage.Ready or HandTestSetupStage.ByHand;

    private void Keep(HandTestResult r)
    {
        _results.Add(r);
        if (_results.Count > ResultsKept) _results.RemoveRange(0, _results.Count - ResultsKept);
    }

    private void LogStep()
    {
        if (Running is not { } run || Pack?.Find(run.Id) is not { } t) return;
        _log?.LogInformation("Test {Id} step {Step} of {Steps} shown: {Do}", run.Id, run.Step + 1, t.Steps.Count, OneLine(t.Steps[run.Step].Do));
    }

    private void Changed()
    {
        _version++;
        _snapshot = new HandTestSnapshot(_version, BuildJson());
    }

    // The page's view: the pack whole (the steps' words), the run, and the results newest last.
    private string BuildJson()
    {
        var o = new Dictionary<string, object?>
        {
            ["refusal"] = PackRefusal,
            ["pack"] = Pack is null ? null : new
            {
                name = Pack.Name,
                made = Pack.Made,
                tests = Pack.Tests.Select(t => new
                {
                    id = t.Id, title = t.Title, group = t.Group, minutes = t.Minutes, where = t.Where,
                    steps = t.Steps.Select(s => new { @do = s.Do, should = s.Should }),
                    setup = t.Setup is not { } su ? null : new
                    {
                        needs = su.Needs.Select(n => n switch
                        {
                            HandTestNeed.Simulator => "simulator", HandTestNeed.RealGps => "realGps", _ => "rtk",
                        }),
                        vehicle = su.Vehicle, tool = su.Tool, field = su.Field, copy = su.Copy, track = su.Track,
                        obstacles = su.Obstacles.Select(o => new { name = o.Name, level = o.Level.ToName(), at = o.At.ToName(), tree = o.Circle is not null }),
                        tracks = su.Tracks.Select(x => x.Name),
                        start = su.Start is { } st ? new[] { st.E, st.N, st.Heading } : null,
                        job = su.NewJob ? "new" : null,
                        skip = su.Skip is { } sk ? new { mode = sk.ModeName, rows = sk.Rows } : null,
                    },
                }),
            },
            ["run"] = Running is null ? null : new
            {
                id = Running.Id, title = Running.Title, step = Running.Step,
                marks = Running.Marks.Select(Short), note = Running.Note,
                seen = Running.Seen.Skip(Math.Max(0, Running.Seen.Count - 5)).Select(x => new { t = x.Seconds, step = x.Step, what = x.What }),
                seenCount = Running.SeenCount,
                started = Running.Started.ToString("o", CultureInfo.InvariantCulture),
                setup = Running.Setup switch
                {
                    HandTestSetupStage.Planned => "planned", HandTestSetupStage.Preparing => "preparing",
                    HandTestSetupStage.Ready => "ready", HandTestSetupStage.Failed => "failed",
                    HandTestSetupStage.ByHand => "byHand", _ => "none",
                },
                setupNote = Running.SetupNote,
                restore = Running.RestoreVehicle.Length + Running.RestoreTool.Length > 0,
            },
            ["results"] = _results.Select(r => new
            {
                id = r.Id, title = r.Title, outcome = r.Outcome.ToString().ToLowerInvariant(), note = r.Note,
                finished = r.Finished.ToString("o", CultureInfo.InvariantCulture), marks = r.Marks.Select(Short),
            }),
        };
        return JsonSerializer.Serialize(o, Json);
    }

    private static string WriteResult(HandTestResult r) => JsonSerializer.Serialize(new
    {
        test = r.Id,
        title = r.Title,
        outcome = r.Outcome.ToString().ToLowerInvariant(),
        note = r.Note,
        started = r.Started.ToString("o", CultureInfo.InvariantCulture),
        finished = r.Finished.ToString("o", CultureInfo.InvariantCulture),
        steps = r.Marks.Select(Short),
        seen = r.Seen,
        setup = r.Setup,
        build = r.Build,
    }, Json);

    // One line of results.jsonl, or null for a line that is not one (a line cut by a power cut, a hand edit).
    private static HandTestResult? ReadResult(string line)
    {
        if (string.IsNullOrWhiteSpace(line)) return null;
        try
        {
            using var doc = JsonDocument.Parse(line);
            var o = doc.RootElement;
            if (o.ValueKind != JsonValueKind.Object || !o.TryGetProperty("test", out var id) || !id.TryGetInt32(out var n)) return null;
            string S(string k) => o.TryGetProperty(k, out var v) && v.ValueKind == JsonValueKind.String ? v.GetString() ?? "" : "";
            DateTimeOffset T(string k) => DateTimeOffset.TryParse(S(k), CultureInfo.InvariantCulture, DateTimeStyles.RoundtripKind, out var d) ? d : default;
            var outcome = S("outcome") switch { "passed" => HandTestOutcome.Passed, "failed" => HandTestOutcome.Failed, _ => HandTestOutcome.Stopped };
            var marks = new List<HandTestMark>();
            if (o.TryGetProperty("steps", out var st) && st.ValueKind == JsonValueKind.Array)
                foreach (var m in st.EnumerateArray())
                    marks.Add(m.ValueKind == JsonValueKind.String ? FromShort(m.GetString()) : HandTestMark.None);
            var seenList = new List<string>();
            if (o.TryGetProperty("seen", out var sn) && sn.ValueKind == JsonValueKind.Array)
                foreach (var x in sn.EnumerateArray())
                    if (x.ValueKind == JsonValueKind.String) seenList.Add(x.GetString() ?? "");
            return new HandTestResult(n, S("title"), outcome, S("note"), T("started"), T("finished"), marks, S("build"))
            {
                Setup = S("setup"),
                Seen = seenList,
            };
        }
        catch (JsonException) { return null; }
    }

    private static IReadOnlyList<HandTestMark> Resize(IReadOnlyList<HandTestMark> marks, int count)
    {
        var a = new HandTestMark[count];
        for (int i = 0; i < Math.Min(count, marks.Count); i++) a[i] = marks[i];
        return a;
    }

    private static string Short(HandTestMark m) => m switch
    {
        HandTestMark.AsExpected => "ok",
        HandTestMark.NotAsExpected => "not",
        _ => "",
    };

    private static HandTestMark FromShort(string? s) => s switch
    {
        "ok" => HandTestMark.AsExpected,
        "not" => HandTestMark.NotAsExpected,
        _ => HandTestMark.None,
    };

    private static string Words(HandTestMark m) => m switch
    {
        HandTestMark.AsExpected => "as expected",
        HandTestMark.NotAsExpected => "NOT as expected",
        _ => "not said",
    };

    // A note or a step's words on one log line (InMemoryLogger writes a line break as \n anyway; this keeps them short).
    private static string OneLine(string s) => s.Replace("\r\n", " ").Replace('\n', ' ').Replace('\r', ' ').Trim();

    private static readonly string Build =
        typeof(HandTestService).Assembly.GetCustomAttribute<AssemblyInformationalVersionAttribute>()?.InformationalVersion ?? "unknown";
}
