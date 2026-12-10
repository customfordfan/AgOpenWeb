// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System.Globalization;
using AgOpenWeb.Models.ImplementSteer;
using AgOpenWeb.SlideSimulator;

namespace AgOpenWeb.SlideSimulator.Tests;

/// <summary>
/// Phase 10, the field trials: a day's implement GPS file read into the stretches driven, each way of steering, with the
/// implement's error as its receiver measured it (<see cref="FieldTrial"/>); each stretch driven again in the simulator on
/// its own ground (<see cref="TrialReplay"/>); the gate, "matches the simulator; no stop without a clear reason"
/// (<see cref="TrialJudge"/>). Without a tractor the day is the simulator's own, written in the app's columns.
/// </summary>
[TestFixture]
public class FieldTrialTests
{
    private static readonly TrialMachine Machine = new(TractorSpec.RowCrop, ImplementSpec.DrawbarPlanter, PurePursuitTuning.AppDefault);

    /// <summary>One stretch as a day's file has it: the course driven by the simulator's second world, steered
    /// <paramref name="mode"/>, written in the app's columns with its pass label, from <paramref name="startCs"/>.</summary>
    private static string Day(Course course, TrialMode mode, string pass, int startCs, double mph = 5, int seed = 21)
    {
        var rig = new DynamicRig(Machine.Tractor, Machine.Implement, course.Terrain, DynamicWorld.Default with { Seed = seed });
        ISteerer steerer = mode == TrialMode.ForImplement
            ? new ImplementLineSteerer(Machine.Tractor, Machine.Implement, course.Path, Machine.Tuning) { Ground = new GroundLearning() }
            : new TractorOnlySteerer(Machine.Tractor, course.Path, Machine.Tuning);
        var sim = new SlideSimulation(rig, course.Path, new SensorSpec { Seed = seed }, steerer) { StartTimeCs = startCs }
            .StartOnPath(Units.Mph(mph));
        var csv = new StringWriter(CultureInfo.InvariantCulture);
        using (var w = new ImplementLogWriter(csv, rig, course.Path) { SteerMode = mode == TrialMode.ForImplement ? "steering" : "off", Pass = pass })
            sim.Run(600, w);
        return csv.ToString();
    }

    private static List<TrialRow> Read(params string[] parts)
    {
        var all = new System.Text.StringBuilder(parts[0]);
        foreach (var p in parts.Skip(1)) all.Append(p[(p.IndexOf('\n') + 1)..]);
        return TrialReader.Read(new StringReader(all.ToString()));
    }

    private static readonly Lazy<List<TrialRow>> SideHillDay = new(() =>
    {
        var course = Courses.SideHill(5);
        return Read(Day(course, TrialMode.TractorOnly, "3R", 10 * 360000), Day(course, TrialMode.ForImplement, "3R", 11 * 360000));
    });

    [Test]
    public void A_days_file_is_cut_into_its_stretches_with_the_implements_error_as_its_receiver_measured_it()
    {
        var trial = FieldTrial.From(SideHillDay.Value);
        Assert.That(trial.Runs, Has.Count.EqualTo(2), string.Join("\n", trial.Runs.Select(r => r.Name)));
        var tractorOnly = trial.Runs[0];
        var forImplement = trial.Runs[1];
        TestContext.Out.WriteLine(TrialJudge.Report(trial));
        Assert.Multiple(() =>
        {
            Assert.That(tractorOnly.Mode, Is.EqualTo(TrialMode.TractorOnly));
            Assert.That(forImplement.Mode, Is.EqualTo(TrialMode.ForImplement));
            Assert.That(tractorOnly.Pass, Is.EqualTo("3R"));
            Assert.That(tractorOnly.LengthM, Is.GreaterThan(350));
            Assert.That(tractorOnly.Mph, Is.EqualTo(5).Within(0.2));
            Assert.That(tractorOnly.RollMeanDeg, Is.EqualTo(5).Within(1.5), "the tractor's roll on the 5° side hill");
            Assert.That(tractorOnly.Curved, Is.False);
            // tractor-only on a side hill: the planter hangs downhill (right) of its pass
            Assert.That(tractorOnly.Stats.BiasCm, Is.GreaterThan(4));
            Assert.That(forImplement.Stats.P95AbsCm, Is.LessThan(tractorOnly.Stats.P95AbsCm), "steering for it holds it closer");
            Assert.That(trial.Pairs().Count(), Is.EqualTo(1), "both ways on pass 3R");
        });
        Assert.That(TrialJudge.NeverWorse(trial).All(c => c.Pass), Is.True);
    }

    [Test]
    public void The_measure_in_the_file_is_the_implements_place_against_its_pass()
    {
        // the file's impl_xte_cm (the solved working point against the pass) against the simulator's truth
        var rows = TrialReader.Read(new StringReader(Day(Courses.SideHill(5), TrialMode.TractorOnly, "1", 10 * 360000)));
        var truth = ImplementLogReader.Read(new StringReader(Day(Courses.SideHill(5), TrialMode.TractorOnly, "1", 10 * 360000)));
        Assert.That(rows, Has.Count.EqualTo(truth.Count));
        // the truth's working point off the path: the truth_work_off_path_cm column, read here by name
        var csv = Day(Courses.SideHill(5), TrialMode.TractorOnly, "1", 10 * 360000).Split('\n');
        int col = Array.IndexOf(csv[0].Trim().Split(','), "truth_work_off_path_cm");
        var diffs = new List<double>();
        for (int i = 1; i < csv.Length; i++)
        {
            var f = csv[i].Trim().Split(',');
            if (f.Length <= col || !rows[i - 1].Usable) continue;
            diffs.Add(rows[i - 1].ImplXteCm - double.Parse(f[col], CultureInfo.InvariantCulture));
        }
        Assert.That(diffs.Count, Is.GreaterThan(1000));
        TestContext.Out.WriteLine($"measured less truth: mean {diffs.Average():F2} cm, 95% within {diffs.Select(Math.Abs).OrderBy(x => x).ElementAt((int)(0.95 * (diffs.Count - 1))):F2} cm");
        Assert.That(Math.Abs(diffs.Average()), Is.LessThan(1.0), "no lean of its own");
        Assert.That(diffs.Select(Math.Abs).OrderBy(x => x).ElementAt((int)(0.95 * (diffs.Count - 1))), Is.LessThan(3.0),
            "within the receivers' noise");
    }

    [Test]
    public void A_stretch_driven_again_in_the_simulator_on_its_own_ground_matches_it()
    {
        var trial = FieldTrial.From(SideHillDay.Value);
        var checks = new List<TrialCheck>();
        string report = TrialJudge.Report(trial, (run, mode) => TrialReplay.Drive(run, Machine, mode));
        TestContext.Out.WriteLine(report);
        foreach (var run in trial.Runs) checks.AddRange(TrialJudge.Against(run, TrialReplay.Drive(run, Machine, run.Mode)));
        Assert.That(checks.Where(c => !c.Pass).Select(c => c.ToString()), Is.Empty);
        Assert.That(report, Does.Contain("Verdict: matches the simulator; no stop without a clear reason."));
    }

    [Test]
    public void A_field_far_worse_than_the_simulator_does_not_match()
    {
        // the same day with the implement 30 cm further right of its pass while steered for it: what a measure typed
        // wrong, or a steering that does not do in the field what it does in the simulator, would show
        var worse = SideHillDay.Value.Select(r => r.Steer == "steering" ? r with { ImplXteCm = r.ImplXteCm + 30 } : r).ToList();
        var trial = FieldTrial.From(worse);
        var run = trial.Runs.Single(r => r.Mode == TrialMode.ForImplement);
        var checks = TrialJudge.Against(run, TrialReplay.Drive(run, Machine, run.Mode));
        Assert.That(checks.Any(c => !c.Pass), Is.True, string.Join("\n", checks));
        Assert.That(TrialJudge.NeverWorse(trial).Any(c => !c.Pass), Is.True, "and worse than tractor-only on the same pass");
    }

    [Test]
    public void A_curved_pass_is_driven_again_on_its_own_line()
    {
        var course = Courses.TerraceCurve();
        var trial = FieldTrial.From(TrialReader.Read(new StringReader(Day(course, TrialMode.TractorOnly, "2L", 10 * 360000))));
        var run = trial.Runs.Single();
        Assert.That(run.Curved, Is.True);
        var path = TrialReplay.PathOf(run);
        // every point of the original course's path from the stretch's start on lies on the rebuilt one
        var worst = 0.0;
        for (double s = 5; s < run.LengthM - 5; s += 5)
        {
            var p = course.Path.At(s);
            worst = Math.Max(worst, Math.Abs(path.Project(p.E, p.N).Lateral));
        }
        TestContext.Out.WriteLine($"turned {run.TurnedDeg:F0}°, the rebuilt line within {worst * 100:F1} cm of the course's");
        Assert.That(worst, Is.LessThan(0.10));
    }

    private static TrialRow Row(double t, bool autoSteer, string steer, string off = "", string told = "") =>
        new(t, true, 2, 0, 0, true, 0, 2 * t, 0, 2 * t - 6, 1, 0, autoSteer, "4L", steer, "Puma+Drill", off, told);

    [Test]
    public void Every_stop_while_steering_for_the_implement_must_have_a_reason()
    {
        var rows = new List<TrialRow>
        {
            Row(0.0, true, "steering"), Row(0.1, false, "on"), Row(0.2, false, "on", off: "Implement steering: implement fix lost"),
            Row(1.0, true, "steering"), Row(1.1, false, "on", told: "Toast: AutoSteer off: the steer switch"),
            Row(5.0, true, "steering"), Row(5.1, false, "on"), Row(5.2, false, "on"),
            Row(9.0, true, "off"), Row(9.1, false, "off"),
        };
        var trial = FieldTrial.From(rows);
        Assert.That(trial.Stops, Has.Count.EqualTo(4));
        var checks = TrialJudge.Stops(trial);
        Assert.Multiple(() =>
        {
            Assert.That(checks, Has.Count.EqualTo(3), "the stop with tractor-only steering is listed, not judged");
            Assert.That(checks[0].Pass, Is.True);
            Assert.That(checks[0].Note, Is.EqualTo("Implement steering: implement fix lost"));
            Assert.That(checks[1].Pass, Is.True);
            Assert.That(checks[1].Note, Does.Contain("steer switch"));
            Assert.That(checks[2].Pass, Is.False, "the app said nothing");
            Assert.That(TrialJudge.Report(trial), Does.Contain("Verdict: 1 of 3 checks failed."));
        });
    }

    [Test]
    public void A_file_from_before_the_trials_says_so()
    {
        var header = string.Join(",", ImplementLogWriter.AppColumns.Where(c => c != "impl_xte_cm"));
        var ex = Assert.Throws<InvalidDataException>(() => TrialReader.Read(new StringReader(header + "\n")));
        Assert.That(ex!.Message, Does.Contain("before the field trials"));
    }
}
