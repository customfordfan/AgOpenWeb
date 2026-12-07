// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using AgOpenWeb.Services.Implement;
using AgOpenWeb.SlideSimulator;

namespace AgOpenWeb.SlideSimulator.Tests;

/// <summary>The phase 2 gate: "simulated slip resembles recorded implement GPS logs". The simulator writes the app's own
/// implement GPS file, so the same reader and the same signature judge a simulated day and a recorded one.</summary>
public class SlipSignatureTests
{
    private static string SimulatedLog(Course course, SensorSpec sensors, double seconds = 600, ImplementSpec? implement = null)
    {
        var sim = Sim.On(course, implement ?? ImplementSpec.DrawbarPlanter, Units.Mph(8), sensors);
        var w = new StringWriter();
        using (var log = new ImplementLogWriter(w, sim.Rig, sim.Path)) sim.Run(seconds, log);
        return w.ToString();
    }

    [Test]
    public void The_simulated_file_uses_the_apps_own_column_names()
    {
        var app = ImplementGpsLog.Header.Split(',');
        Assert.That(ImplementLogWriter.AppColumns, Is.SubsetOf(app));
        Assert.That(ImplementLogWriter.TruthColumns.All(c => c.StartsWith("truth_", StringComparison.Ordinal)), Is.True);
        Assert.That(ImplementLogWriter.TruthColumns, Has.None.AnyOf(app));
    }

    [Test]
    public void Read_from_the_file_the_slide_is_the_one_the_simulator_made()
    {
        // with a roll sensor on the implement, the app's solve of across_cm finds the simulator's own slide
        var rows = ImplementLogReader.Read(new StringReader(SimulatedLog(Courses.SlopeChangesSides(), new SensorSpec())));
        var solved = SlipSignature.From(rows);
        var truth = SlipSignature.From(rows, useTruth: true);
        TestContext.Out.WriteLine("solved: " + solved.Describe() + "truth:  " + truth.Describe());
        Assert.That(solved.HasSideHill, Is.True);
        Assert.That(solved.CmPerDegRoll, Is.GreaterThan(0.5), "downhill, more with more roll");
        Assert.That(solved.R2, Is.GreaterThan(0.9));
        Assert.That(solved.CmPerDegRoll, Is.EqualTo(truth.CmPerDegRoll).Within(0.15 * truth.CmPerDegRoll));
        Assert.That(solved.LagM, Is.InRange(2.0, 20.0), "the slide builds up after the roll changes, not before");
    }

    [Test]
    public void A_tow_between_seeder_is_solved_by_the_app_and_its_slide_read_from_the_file()
    {
        // the app now solves a tow-between's pose from the cart's length and the antenna's place behind its hitch
        string csv = SimulatedLog(Courses.SlopeChangesSides(), new SensorSpec(), implement: ImplementSpec.TowBetweenSeeder);
        string[] lines = csv.Split('\n', StringSplitOptions.RemoveEmptyEntries);
        string[] cols = lines[0].Trim().Split(',');
        int noPose = Array.IndexOf(cols, "no_pose"), tbt = Array.IndexOf(cols, "tow_between");
        int posed = lines.Skip(1).Count(l => l.Split(',')[noPose].Length == 0);
        Assert.That(posed, Is.GreaterThan((lines.Length - 1) * 0.99), "a pose on nearly every row");
        Assert.That(lines.Skip(1).All(l => l.Split(',')[tbt] == "1"), Is.True);

        var rows = ImplementLogReader.Read(new StringReader(csv));
        var solved = SlipSignature.From(rows);
        var truth = SlipSignature.From(rows, useTruth: true);
        TestContext.Out.WriteLine("solved: " + solved.Describe() + "truth:  " + truth.Describe());
        Assert.That(solved.HasSideHill, Is.True);
        Assert.That(solved.CmPerDegRoll, Is.GreaterThan(0.5), "the seeder slides downhill too");
        Assert.That(solved.CmPerDegRoll, Is.EqualTo(truth.CmPerDegRoll).Within(0.15 * truth.CmPerDegRoll));
    }

    [Test]
    public void Without_an_implement_roll_sensor_the_antennas_lean_shows_in_the_file_as_more_slide()
    {
        // the app's solve takes roll 0 with none: the antenna's lean on the slope is read as the implement sliding
        var with = SlipSignature.From(ImplementLogReader.Read(new StringReader(SimulatedLog(Courses.SlopeChangesSides(), new SensorSpec())))) ;
        var without = SlipSignature.From(ImplementLogReader.Read(new StringReader(
            SimulatedLog(Courses.SlopeChangesSides(), new SensorSpec { ImplementRoll = false }))));
        Assert.That(without.CmPerDegRoll, Is.GreaterThan(with.CmPerDegRoll + 1.0));
    }

    [Test]
    public void Two_simulated_days_of_the_same_machine_resemble_each_other_and_a_flat_day_says_it_cannot_judge()
    {
        var a = SlipSignature.From(ImplementLogReader.Read(new StringReader(SimulatedLog(Courses.SlopeChangesSides(), new SensorSpec { Seed = 1 }))));
        var b = SlipSignature.From(ImplementLogReader.Read(new StringReader(SimulatedLog(Courses.SlopeChangesSides(), new SensorSpec { Seed = 2 }))));
        var checks = SlipSignature.Compare(a, b);
        Assert.That(checks.Any(c => c.Pass == false), Is.False, string.Join("\n", checks));
        Assert.That(checks.Single(c => c.What == "cm per degree of roll").Pass, Is.True);

        var flat = SlipSignature.From(ImplementLogReader.Read(new StringReader(SimulatedLog(Courses.Flat(), new SensorSpec())))) ;
        Assert.That(SlipSignature.Compare(a, flat).Single(c => c.What == "side hill").Pass, Is.Null);
    }

    [Test]
    public void A_much_stiffer_implement_does_not_resemble()
    {
        // the comparison can say no: an implement that hardly slides is told apart from one that slides
        var stiff = ImplementSpec.DrawbarPlanter with { Tool = ImplementSpec.DrawbarPlanter.Tool with { Cornering = 20, OpenerStiffness = 400_000 } };
        var normal = SlipSignature.From(ImplementLogReader.Read(new StringReader(SimulatedLog(Courses.SlopeChangesSides(), new SensorSpec())))) ;
        var hard = SlipSignature.From(ImplementLogReader.Read(new StringReader(SimulatedLog(Courses.SlopeChangesSides(), new SensorSpec(), implement: stiff))));
        var checks = SlipSignature.Compare(hard, normal);
        Assert.That(checks.Any(c => c.Pass == false), Is.True, hard.Describe() + normal.Describe() + string.Join("\n", checks));
    }

    /// <summary>
    /// The gate itself, against recorded days: set AGOPENWEB_IMPLEMENT_LOGS to a folder of the app's
    /// <c>ImplementGps_*.csv</c> files (a trailed implement with its GPS, on some side hill). The simulator drives the
    /// logged machine's measures (its hitch length, antenna height and side offset, read from the file) at the logged
    /// speed over ground that rolls as much as the log does, with an implement roll sensor if the log had one, and the
    /// two signatures must resemble. With no folder set the test says so and is not run.
    /// </summary>
    [Test]
    public void Simulated_slip_resembles_recorded_implement_GPS_logs()
    {
        string? folder = Environment.GetEnvironmentVariable("AGOPENWEB_IMPLEMENT_LOGS");
        if (string.IsNullOrEmpty(folder) || !Directory.Exists(folder))
            Assert.Ignore("No recorded implement GPS logs: set AGOPENWEB_IMPLEMENT_LOGS to a folder of ImplementGps_*.csv files");

        var files = Directory.GetFiles(folder!, "ImplementGps_*.csv");
        var rows = files.SelectMany(ImplementLogReader.Read).OrderBy(r => r.T).ToList();
        var log = SlipSignature.From(rows);
        TestContext.Out.WriteLine("log: " + log.Describe());
        if (!log.HasSideHill) Assert.Inconclusive("The logs have too little side hill to judge: " + log.Describe());

        var measures = LoggedMachine.From(files);
        var used = rows.Where(r => r.Usable && r.SpeedMs > 1).ToList();
        double speed = used.Select(r => r.SpeedMs).OrderBy(v => v).ElementAt(used.Count / 2);
        double roll = Math.Max(Math.Abs(log.RollP5), Math.Abs(log.RollP95));
        var path = GuidePath.From(0, 0, 0).Straight(900);
        var course = new Course("logged roll", new PathAlignedSlope(path,
            new[] { (100.0, roll), (300.0, roll), (500.0, -roll), (700.0, -roll), (800.0, 0.0) }), path);
        var implement = ImplementSpec.DrawbarPlanter with
        {
            ToWork = measures.BehindPin,
            Tool = ImplementSpec.DrawbarPlanter.Tool with { ToOpeners = measures.BehindPin, ToAxle = measures.BehindPin + 0.5 },
            Antenna = new AntennaSpec(measures.BehindPin + 0.2, measures.AntennaRight, measures.AntennaHeight),
        };
        var sim = Sim.On(course, implement, speed, new SensorSpec { ImplementRoll = measures.HasRoll });
        var w = new StringWriter();
        using (var writer = new ImplementLogWriter(w, sim.Rig, sim.Path)) sim.Run(900 / speed, writer);
        var simulated = SlipSignature.From(ImplementLogReader.Read(new StringReader(w.ToString())));
        TestContext.Out.WriteLine("simulator: " + simulated.Describe());
        var checks = SlipSignature.Compare(simulated, log);
        foreach (var c in checks) TestContext.Out.WriteLine(c);
        Assert.That(checks.Where(c => c.Pass != null).All(c => c.Pass == true), Is.True, string.Join("\n", checks));
    }
}

/// <summary>The logged machine's measures, as the files have them.</summary>
public sealed record LoggedMachine(double BehindPin, double AntennaHeight, double AntennaRight, bool HasRoll)
{
    public static LoggedMachine From(IEnumerable<string> files)
    {
        var inv = System.Globalization.CultureInfo.InvariantCulture;
        var behind = new List<double>(); var height = new List<double>(); var right = new List<double>();
        int withRoll = 0, rows = 0;
        foreach (var file in files)
        {
            using var r = new StreamReader(file);
            var names = (r.ReadLine() ?? "").Split(',');
            int cB = Array.IndexOf(names, "behind_pin"), cH = Array.IndexOf(names, "antenna_height"),
                cR = Array.IndexOf(names, "antenna_right"), cRoll = Array.IndexOf(names, "impl_roll_raw");
            string? line;
            while ((line = r.ReadLine()) != null)
            {
                var f = line.Split(',');
                if (cB < 0 || f.Length <= Math.Max(cB, Math.Max(cH, cR))) continue;
                if (double.TryParse(f[cB], System.Globalization.NumberStyles.Float, inv, out double b)) behind.Add(b);
                if (double.TryParse(f[cH], System.Globalization.NumberStyles.Float, inv, out double h)) height.Add(h);
                if (double.TryParse(f[cR], System.Globalization.NumberStyles.Float, inv, out double x)) right.Add(x);
                rows++;
                if (cRoll >= 0 && cRoll < f.Length && f[cRoll].Length > 0) withRoll++;
            }
        }
        static double Median(List<double> v, double none) => v.Count == 0 ? none : v.OrderBy(x => x).ElementAt(v.Count / 2);
        return new LoggedMachine(Median(behind, 5), Median(height, 2), Median(right, 0), withRoll > rows / 2);
    }
}
