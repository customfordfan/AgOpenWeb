// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System.Diagnostics;
using System.Globalization;
using AgOpenWeb.Models.ImplementSteer;
using AgOpenWeb.SlideSimulator;

// dotnet run --project Simulators/AgOpenWeb.SlideSimulator -- [options]
//   --course flat|sidehill|terrace|scurve|sides|sand|iowa   (sidehill)
//   --implement 3pt|planter|tbt|semi|front                  (planter)
//   --mph 10  --hz 10  --impl-hz 10  --no-impl-roll  --seconds 600  --seed 1
//   --pace 100        run at 100 times real time (0, the default: as fast as it can)
//   --csv file.csv    write the implement GPS file, as the app writes one
//   --compare a.csv [b.csv ...]   read recorded implement GPS files and compare their slip with the run's
//   --trial day.csv [more.csv ...]  a field trial's implement GPS files: each stretch measured, driven again in the
//                     simulator with --implement on the ground the tractor's roll gives, and judged (exit 1 if a check fails)
var inv = CultureInfo.InvariantCulture;
string course = "sidehill", implement = "planter", csv = "";
double mph = 10, hz = 10, implHz = 10, seconds = 600, pace = 0;
int seed = 1;
bool implRoll = true;
var compare = new List<string>();
var trialFiles = new List<string>();
for (int i = 0; i < args.Length; i++)
{
    string a = args[i];
    string Next() => i + 1 < args.Length ? args[++i] : throw new ArgumentException($"{a} needs a value");
    switch (a)
    {
        case "--course": course = Next(); break;
        case "--implement": implement = Next(); break;
        case "--mph": mph = double.Parse(Next(), inv); break;
        case "--hz": hz = double.Parse(Next(), inv); break;
        case "--impl-hz": implHz = double.Parse(Next(), inv); break;
        case "--no-impl-roll": implRoll = false; break;
        case "--seconds": seconds = double.Parse(Next(), inv); break;
        case "--pace": pace = double.Parse(Next(), inv); break;
        case "--seed": seed = int.Parse(Next(), inv); break;
        case "--csv": csv = Next(); break;
        case "--trial": while (i + 1 < args.Length && !args[i + 1].StartsWith("--", StringComparison.Ordinal)) trialFiles.Add(args[++i]); break;
        case "--compare": while (i + 1 < args.Length && !args[i + 1].StartsWith("--", StringComparison.Ordinal)) compare.Add(args[++i]); break;
        default: Console.Error.WriteLine($"Unknown option {a}"); return 2;
    }
}

var c = course switch
{
    "flat" => Courses.Flat(),
    "sidehill" => Courses.SideHill(),
    "terrace" => Courses.TerraceCurve(),
    "scurve" => Courses.SCurve(),
    "sides" => Courses.SlopeChangesSides(),
    "sand" => Courses.SandyStrip(),
    "iowa" => Courses.IowaTerraces(),
    _ => throw new ArgumentException($"Unknown course {course}"),
};
var impl = implement switch
{
    "3pt" => ImplementSpec.ThreePointTool,
    "planter" => ImplementSpec.DrawbarPlanter,
    "tbt" => ImplementSpec.TowBetweenSeeder,
    "semi" => ImplementSpec.SemiMountedDrill,
    "front" => ImplementSpec.FrontBoom,
    _ => throw new ArgumentException($"Unknown implement {implement}"),
};
if (trialFiles.Count > 0)
{
    var rows = trialFiles.SelectMany(f => TrialReader.Read(f)).OrderBy(r => r.T).ToList();
    var trial = FieldTrial.From(rows);
    var machine = new TrialMachine(TractorSpec.RowCrop, impl, PurePursuitTuning.AppDefault);
    var driven = trial.Runs.ToDictionary(r => r, r => TrialReplay.Drive(r, machine, r.Mode));
    Console.Write(TrialJudge.Report(trial, (run, _) => driven[run]));
    var judged = trial.Runs.SelectMany(r => TrialJudge.Against(r, driven[r]))
        .Concat(TrialJudge.NeverWorse(trial)).Concat(TrialJudge.Stops(trial));
    return judged.Any(k => !k.Pass) ? 1 : 0;
}
var sensors = new SensorSpec { TractorHz = hz, ImplementHz = implHz, ImplementRoll = implRoll, Seed = seed };
var sim = Sim.On(c, impl, Units.Mph(mph), sensors, realTimeFactor: pace);
var stats = new Stats();
var log = new StringWriter(inv);
using var writer = new ImplementLogWriter(log, sim.Rig, sim.Path);
var both = new Both(stats, writer);
var clock = Stopwatch.StartNew();
double ran = sim.Run(seconds, both);
writer.Dispose();
double wall = clock.Elapsed.TotalSeconds;

Console.WriteLine(string.Create(inv, $"{c.Name}, {impl.Name}, {mph:0.#} mph, tractor {hz:0.#} Hz, implement {implHz:0.#} Hz{(implRoll ? "" : ", no implement roll")}"));
Console.WriteLine(string.Create(inv, $"{ran:0} s driven in {wall:0.00} s: {ran / Math.Max(wall, 1e-9):0}x real time"));
Console.WriteLine(stats.Describe());
if (csv.Length > 0) { File.WriteAllText(csv, log.ToString()); Console.WriteLine($"Wrote {csv}"); }

if (compare.Count > 0)
{
    var simSig = SlipSignature.From(ImplementLogReader.Read(new StringReader(log.ToString())));
    var rows = compare.SelectMany(ImplementLogReader.Read).OrderBy(r => r.T).ToList();
    var logSig = SlipSignature.From(rows);
    Console.WriteLine("Simulator: " + simSig.Describe());
    Console.WriteLine("Logs:      " + logSig.Describe());
    var checks = SlipSignature.Compare(simSig, logSig);
    foreach (var k in checks) Console.WriteLine("  " + k);
    return checks.Any(k => k.Pass == false) ? 1 : 0;
}
return 0;

sealed class Both(ISimObserver a, ISimObserver b) : ISimObserver
{
    public void OnFrame(in SimFrame f) { a.OnFrame(f); b.OnFrame(f); }
}

/// <summary>The working point's and the tractor's distance off the path, over the run.</summary>
sealed class Stats : ISimObserver
{
    private readonly List<double> _work = new(), _pivot = new();

    public void OnFrame(in SimFrame f)
    {
        if (!f.HasTractor) return;
        _work.Add(f.Truth.WorkOffPath);
        _pivot.Add(f.Truth.PivotOffPath);
    }

    public string Describe()
    {
        static double P95(List<double> v) { var a = v.Select(Math.Abs).OrderBy(x => x).ToArray(); return a.Length == 0 ? double.NaN : a[(int)(0.95 * (a.Length - 1))]; }
        var inv = CultureInfo.InvariantCulture;
        return string.Create(inv, $"working point off the path: mean {_work.DefaultIfEmpty().Average() * 100:0.0} cm, 95th percentile {P95(_work) * 100:0.0} cm, worst {_work.Select(Math.Abs).DefaultIfEmpty().Max() * 100:0.0} cm\n")
            + string.Create(inv, $"tractor off the path:       mean {_pivot.DefaultIfEmpty().Average() * 100:0.0} cm, 95th percentile {P95(_pivot) * 100:0.0} cm");
    }
}
