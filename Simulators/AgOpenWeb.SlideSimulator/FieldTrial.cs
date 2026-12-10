// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System.Globalization;
using System.Text;
using AgOpenWeb.Models.ImplementSteer;

namespace AgOpenWeb.SlideSimulator;

/// <summary>One row of an implement GPS file as the field trials read it (phase 10 of the plan for steering a passive
/// implement): the file's own columns, read by name, the trial's columns among them.</summary>
/// <param name="T">Seconds of the day: the tractor receiver's time, else the implement's, else the tablet's.</param>
/// <param name="Usable">Paired to its own tractor fix, both RTK fixed, a pose solved, and the implement measured against
/// its pass.</param>
/// <param name="ImplXteCm">The implement's working point right of its pass, as its receiver measured it
/// (<c>impl_xte_cm</c>).</param>
/// <param name="Steer">The steering for the implement (<c>off</c>, <c>on</c>, <c>steering</c>; empty: the file does not
/// say).</param>
/// <param name="Off">Why the app took AutoSteer off just before this row (<c>autosteer_off</c>).</param>
/// <param name="Told">What the operator was told just before this row (<c>told</c>).</param>
public readonly record struct TrialRow(double T, bool Usable, double SpeedMs, double HeadingRad, double RollDeg,
    bool ImplementRoll, double PivotE, double PivotN, double WorkE, double WorkN, double ImplXteCm, double TractorXteCm,
    bool AutoSteer, string Pass, string Steer, string Profiles, string Off, string Told);

/// <summary>Reads a day's implement GPS file for the field trials, by column names.</summary>
public static class TrialReader
{
    public static List<TrialRow> Read(string file)
    {
        using var r = new StreamReader(file);
        return Read(r);
    }

    public static List<TrialRow> Read(TextReader r)
    {
        var rows = new List<TrialRow>();
        string? header = r.ReadLine();
        if (header is null) return rows;
        var names = header.Split(',');
        int Col(string name) => Array.IndexOf(names, name);
        int cT = Col("tractor_time"), cIt = Col("implement_time"), cUtc = Col("tablet_utc"), cPaired = Col("paired"),
            cIf = Col("impl_fix"), cTf = Col("tractor_fix"), cPose = Col("no_pose"), cSpeed = Col("tractor_speed_kmh"),
            cHead = Col("tractor_heading"), cRoll = Col("tractor_roll"), cIr = Col("impl_roll_raw"), cPe = Col("pivot_e"),
            cPn = Col("pivot_n"), cWe = Col("work_e"), cWn = Col("work_n"), cXte = Col("impl_xte_cm"), cTx = Col("xte_cm"),
            cAuto = Col("autosteer"), cPass = Col("pass"), cSteer = Col("impl_steer"), cProf = Col("profiles"),
            cOff = Col("autosteer_off"), cTold = Col("told");
        if (cXte < 0)
            throw new InvalidDataException(
                "This implement GPS file has no impl_xte_cm column: it was written by an app from before the field trials");
        if (cHead < 0 || cPe < 0 || cPn < 0 || cWe < 0 || cWn < 0 || cSpeed < 0)
            throw new InvalidDataException("Not an implement GPS file: a column the trials are read from is missing");

        var fields = new List<string>(80);
        string? line;
        while ((line = r.ReadLine()) != null)
        {
            ImplementLogReader.Split(line, fields);
            string F(int c) => c >= 0 && c < fields.Count ? fields[c] : "";
            double t = ImplementLogReader.TimeOfDay(F(cT));
            if (double.IsNaN(t)) t = ImplementLogReader.TimeOfDay(F(cIt));
            if (double.IsNaN(t) && DateTime.TryParse(F(cUtc), CultureInfo.InvariantCulture,
                    DateTimeStyles.AdjustToUniversal | DateTimeStyles.AssumeUniversal, out var utc))
                t = utc.TimeOfDay.TotalSeconds;
            if (double.IsNaN(t)) continue;
            double xte = ImplementLogReader.Num(F(cXte));
            bool usable = F(cPaired) != "0" && (cIf < 0 || F(cIf) == "4") && (cTf < 0 || F(cTf) == "4")
                && (cPose < 0 || F(cPose).Length == 0) && double.IsFinite(xte);
            rows.Add(new TrialRow(t, usable, ImplementLogReader.Num(F(cSpeed)) / 3.6,
                ImplementLogReader.Num(F(cHead)) * Math.PI / 180, ImplementLogReader.Num(F(cRoll)),
                double.IsFinite(ImplementLogReader.Num(F(cIr))),
                ImplementLogReader.Num(F(cPe)), ImplementLogReader.Num(F(cPn)),
                ImplementLogReader.Num(F(cWe)), ImplementLogReader.Num(F(cWn)), xte, ImplementLogReader.Num(F(cTx)),
                cAuto < 0 || F(cAuto) == "1", F(cPass), F(cSteer), F(cProf), F(cOff), F(cTold)));
        }
        return rows;
    }
}

/// <summary>How a stretch was steered.</summary>
public enum TrialMode
{
    /// <summary>Tractor-only: the app's own line guidance, the steering for the implement off.</summary>
    TractorOnly,
    /// <summary>The steering for the implement steered.</summary>
    ForImplement,
}

/// <summary>The implement's error over a stretch, centimetres.</summary>
public sealed record TrialStats(double MeanAbsCm, double P95AbsCm, double MaxAbsCm, double BiasCm, double TractorP95Cm, int Rows)
{
    public static TrialStats Of(IReadOnlyList<double> implementCm, IReadOnlyList<double> tractorCm)
    {
        if (implementCm.Count == 0) return new(double.NaN, double.NaN, double.NaN, double.NaN, double.NaN, 0);
        var abs = implementCm.Select(Math.Abs).OrderBy(x => x).ToArray();
        var tr = tractorCm.Where(double.IsFinite).Select(Math.Abs).OrderBy(x => x).ToArray();
        return new(abs.Average(), P95(abs), abs[^1], implementCm.Average(), tr.Length == 0 ? double.NaN : P95(tr), abs.Length);
    }

    public static double P95(double[] sorted) => sorted[(int)(0.95 * (sorted.Length - 1))];
}

/// <summary>
/// One stretch of a field trial: AutoSteer on one pass, one way of steering, forward, every row usable, no gap over a
/// second and no turn. The first <see cref="FieldTrial.SettleM"/> are the tractor coming onto the line and are not
/// judged; the rest is. What the simulator needs to drive it again is kept: the pass's line and the ground's cross slope
/// along it (the tractor's roll where it drove).
/// </summary>
public sealed record TrialRun(TrialMode Mode, string Pass, string Profiles, double FromT, double ToT, double LengthM,
    double SpeedMs, double RollMeanDeg, double RollP5Deg, double RollP95Deg, double TurnedDeg, double Hz, bool ImplementRoll,
    TrialStats Stats, IReadOnlyList<(double S, double E, double N)> Line, IReadOnlyList<(double S, double RollDeg)> Roll)
{
    public double Mph => SpeedMs / 0.44704;
    public bool Curved => TurnedDeg >= FieldTrial.CurvedDeg;

    public string Name => string.Create(CultureInfo.InvariantCulture,
        $"{Clock(FromT)}-{Clock(ToT)} pass {(Pass.Length == 0 ? "?" : Pass)}, " +
        $"{(Mode == TrialMode.ForImplement ? "steering for the implement" : "tractor-only")}");

    internal static string Clock(double t)
    {
        int s = (int)Math.Round(t);
        return string.Create(CultureInfo.InvariantCulture, $"{s / 3600 % 24:00}:{s / 60 % 60:00}:{s % 60:00}");
    }
}

/// <summary>AutoSteer going off during a trial, and why.</summary>
/// <param name="WhileSteering">The steering for the implement was steering just before.</param>
/// <param name="Reason">What the app said (its reason for taking AutoSteer off, or what it told the operator then);
/// empty: nothing.</param>
public sealed record TrialStop(double T, string Pass, bool WhileSteering, string Reason)
{
    public bool Clear => Reason.Length > 0;
}

/// <summary>
/// A day of field trials read from the app's implement GPS file (phase 10 of the plan for steering a passive implement):
/// the stretches driven, each way of steering, with the implement's error as its receiver measured it, and every time
/// AutoSteer went off with what the app said. Pure: the rows in, the report out.
/// </summary>
public sealed class FieldTrial
{
    /// <summary>The first metres of a stretch, the tractor coming onto its line, are not judged.</summary>
    public const double SettleM = 30;
    /// <summary>A stretch is judged only with this much after its settling.</summary>
    public const double MinJudgedM = 50;
    /// <summary>Rows further apart than this (seconds) end a stretch.</summary>
    public const double MaxGapS = 1.0;
    /// <summary>The heading turning more than this between two rows (degrees) is a turn: it ends a stretch.</summary>
    public const double TurnJumpDeg = 20;
    /// <summary>A stretch whose line turns more than this in all is a curve.</summary>
    public const double CurvedDeg = 10;
    /// <summary>Below this speed (m/s) a row is not driving.</summary>
    public const double MinSpeedMs = 1.0;
    /// <summary>What the app said within this many seconds of AutoSteer going off is its reason.</summary>
    public const double ReasonWindowS = 2.0;

    public List<TrialRun> Runs { get; } = new();
    public List<TrialStop> Stops { get; } = new();
    public int Rows { get; private set; }

    public static FieldTrial From(IReadOnlyList<TrialRow> rows)
    {
        var trial = new FieldTrial { Rows = rows.Count };
        trial.Cut(rows);
        trial.FindStops(rows);
        return trial;
    }

    private static TrialMode? ModeOf(in TrialRow r) => r.Steer switch
    {
        "steering" => TrialMode.ForImplement,
        "off" or "" => TrialMode.TractorOnly,
        _ => null,   // "on": the setting on, not steering now (settling, a turn): neither
    };

    private void Cut(IReadOnlyList<TrialRow> rows)
    {
        var run = new List<TrialRow>();
        TrialMode? mode = null;
        for (int i = 0; i < rows.Count; i++)
        {
            var r = rows[i];
            var m = ModeOf(r);
            bool driving = r.AutoSteer && r.Usable && m is not null && r.SpeedMs >= MinSpeedMs && double.IsFinite(r.HeadingRad);
            bool joins = driving && run.Count > 0 && m == mode && r.Pass == run[^1].Pass
                && r.T - run[^1].T <= MaxGapS && r.T >= run[^1].T
                && Math.Abs(AngleDiff(r.HeadingRad, run[^1].HeadingRad)) * 180 / Math.PI <= TurnJumpDeg;
            if (!joins) { Close(run, mode); run.Clear(); }
            if (driving) { run.Add(r); mode = m; }
        }
        Close(run, mode);
    }

    private void Close(List<TrialRow> rows, TrialMode? mode)
    {
        if (rows.Count < 2 || mode is not TrialMode m) return;
        // distance along the tractor's track
        var s = new double[rows.Count];
        for (int i = 1; i < rows.Count; i++)
            s[i] = s[i - 1] + Math.Sqrt(Sq(rows[i].PivotE - rows[i - 1].PivotE) + Sq(rows[i].PivotN - rows[i - 1].PivotN));
        double length = s[^1];
        if (length < SettleM + MinJudgedM) return;

        // the pass's line: each working point less its distance off, square to the way driven
        var line = new List<(double S, double E, double N)>(rows.Count);
        var roll = new List<(double S, double RollDeg)>(rows.Count);
        var impl = new List<double>();
        var tractor = new List<double>();
        var rolls = new List<double>();
        double speed = 0;
        for (int i = 0; i < rows.Count; i++)
        {
            var r = rows[i];
            double h = r.HeadingRad, d = r.ImplXteCm / 100;
            line.Add((s[i], r.WorkE - d * Math.Cos(h), r.WorkN + d * Math.Sin(h)));
            if (double.IsFinite(r.RollDeg)) roll.Add((s[i], r.RollDeg));
            if (s[i] < SettleM) continue;
            impl.Add(r.ImplXteCm);
            tractor.Add(r.TractorXteCm);
            if (double.IsFinite(r.RollDeg)) rolls.Add(r.RollDeg);
            speed += r.SpeedMs;
        }
        speed /= impl.Count;
        // how far the pass's line turns: its own headings, averaged over metres (a receiver's heading turns a little at
        // every fix)
        var heads = TrialReplay.Headings(TrialReplay.Resample(line));
        double turned = 0;
        for (int i = 1; i < heads.Length; i++) turned += Math.Abs(AngleDiff(heads[i], heads[i - 1]));
        var sortedRoll = rolls.OrderBy(x => x).ToArray();
        double duration = rows[^1].T - rows[0].T;
        Runs.Add(new TrialRun(m, rows[0].Pass, rows[0].Profiles, rows[0].T, rows[^1].T, length, speed,
            rolls.Count == 0 ? double.NaN : rolls.Average(),
            sortedRoll.Length == 0 ? double.NaN : sortedRoll[(int)(0.05 * (sortedRoll.Length - 1))],
            sortedRoll.Length == 0 ? double.NaN : sortedRoll[(int)(0.95 * (sortedRoll.Length - 1))],
            turned * 180 / Math.PI, duration > 0 ? (rows.Count - 1) / duration : double.NaN,
            rows.Count(r => r.ImplementRoll) * 2 > rows.Count,
            TrialStats.Of(impl, tractor), line, roll));
    }

    private void FindStops(IReadOnlyList<TrialRow> rows)
    {
        for (int i = 1; i < rows.Count; i++)
        {
            if (!(rows[i - 1].AutoSteer && !rows[i].AutoSteer)) continue;
            double t = rows[i].T;
            var said = new List<string>();
            // the app's reason first, then what it told: both are written in the rows after the cycle that took AutoSteer
            // off (the last row with it on may already carry them), until it is on again or the window ends
            for (int pass = 0; pass < 2; pass++)
                for (int k = i - 1; k < rows.Count && rows[k].T <= t + ReasonWindowS && (k < i || !rows[k].AutoSteer); k++)
                {
                    string what = pass == 0 ? rows[k].Off : rows[k].Told;
                    if (what.Length > 0 && what != "(no reason given)" && !said.Contains(what)) said.Add(what);
                }
            Stops.Add(new TrialStop(t, rows[i - 1].Pass, rows[i - 1].Steer == "steering", string.Join(" | ", said)));
        }
    }

    /// <summary>The stretches driven both ways on the same pass: the steering for the implement against tractor-only on the
    /// same ground.</summary>
    public IEnumerable<(TrialRun TractorOnly, TrialRun ForImplement)> Pairs()
    {
        foreach (var f in Runs.Where(r => r.Mode == TrialMode.ForImplement && r.Pass.Length > 0))
        {
            var t = Runs.Where(r => r.Mode == TrialMode.TractorOnly && r.Pass == f.Pass)
                .OrderBy(r => Math.Abs(r.Mph - f.Mph)).FirstOrDefault();
            if (t is not null) yield return (t, f);
        }
    }

    private static double Sq(double x) => x * x;

    internal static double AngleDiff(double a, double b)
    {
        double d = (a - b) % (2 * Math.PI);
        if (d > Math.PI) d -= 2 * Math.PI;
        if (d < -Math.PI) d += 2 * Math.PI;
        return d;
    }
}

/// <summary>The machine a trial is driven again with in the simulator: the profiles' tractor and implement, and the
/// operator's Pure Pursuit.</summary>
public sealed record TrialMachine(TractorSpec Tractor, ImplementSpec Implement, PurePursuitTuning Tuning);

/// <summary>What the simulator gives for a stretch, over several seeds (the receivers' noise and the soil's wander).</summary>
public sealed record TrialSimulated(TrialStats Mean, double P95SpreadCm, double MeanSpreadCm, int Seeds, int Stops);

/// <summary>
/// Drives a trial's stretch again in the simulator (phase 5b's second world, <see cref="DynamicRig"/>): the same pass's
/// line, the ground falling across it as the tractor's roll said where it drove, the same speed and receiver rate, the
/// same tractor and implement, steered the same way; then measures the implement as the app measures it (the
/// <c>impl_xte_cm</c> of the file the simulator writes, read by the same <see cref="TrialReader"/>). What the simulator
/// cannot know is left as an ordinary field's: the soil (no hidden pull: the implement's own openers only), the
/// tractor's and the implement's masses and tyres, a map of the ground ahead (none: physics, the tractor's track and
/// learning on the job only).
/// </summary>
public static class TrialReplay
{
    /// <summary>A straight run-in before the stretch's line, so the simulator settles as the tractor did.</summary>
    public const double LeadInM = 60;
    /// <summary>The line is rebuilt at this spacing, metres.</summary>
    public const double StepM = 2;
    /// <summary>A line turning less than this in all (degrees) is driven as one straight, fitted.</summary>
    /// <summary>How far on the path being built takes out its offset from the measured line.</summary>
    public const double PullBackM = 4;
    public const double StraightDeg = 1.5;
    /// <summary>Seeds per way of steering.</summary>
    public const int DefaultSeeds = 3;

    /// <summary>The stretch's pass as a path, from <see cref="LeadInM"/> before its start.</summary>
    public static GuidePath PathOf(TrialRun run)
    {
        var pts = Resample(run.Line);
        if (pts.Count < 2) throw new ArgumentException("A stretch with no line", nameof(run));
        // a straight one: the line fitted through every point
        var (fitHeading, e0, n0) = FitStraight(pts);
        double turned = 0;
        var heads = Headings(pts);
        for (int i = 1; i < heads.Length; i++) turned += Math.Abs(FieldTrial.AngleDiff(heads[i], heads[i - 1]));
        if (turned * 180 / Math.PI < StraightDeg)
        {
            double len = Math.Sqrt(Sq(pts[^1].E - pts[0].E) + Sq(pts[^1].N - pts[0].N));
            return GuidePath.From(e0 - Math.Sin(fitHeading) * LeadInM, n0 - Math.Cos(fitHeading) * LeadInM,
                fitHeading * 180 / Math.PI).Straight(LeadInM + len);
        }
        double h0 = heads[0];
        var path = GuidePath.From(pts[0].E - Math.Sin(h0) * LeadInM, pts[0].N - Math.Cos(h0) * LeadInM, h0 * 180 / Math.PI)
            .Straight(LeadInM);
        // the smoothed headings alone cut every bend (a heading over 8 m turns 4 m early), so each piece is also
        // aimed back at the measured line: what the line is offset from the path being built is taken out over
        // PullBackM, the headings staying smooth and the path staying on the points
        double h = h0, pe = pts[0].E, pn = pts[0].N;
        for (int i = 1; i < pts.Count; i++)
        {
            double seg = Math.Sqrt(Sq(pts[i].E - pts[i - 1].E) + Sq(pts[i].N - pts[i - 1].N));
            if (seg < 1e-6) continue;
            double along = i < heads.Length ? heads[i] : heads[^1];
            double off = (pts[i].E - pe) * Math.Cos(along) - (pts[i].N - pn) * Math.Sin(along);
            double target = along + Math.Atan(off / PullBackM);
            double turn = FieldTrial.AngleDiff(target, h);
            if (Math.Abs(turn) < 1e-5) path = path.Straight(seg);
            else path = path.Arc(seg / Math.Abs(turn), turn * 180 / Math.PI);
            double chord = Math.Abs(turn) < 1e-5 ? seg : 2 * seg / Math.Abs(turn) * Math.Sin(Math.Abs(turn) / 2);
            pe += chord * Math.Sin(h + turn / 2);
            pn += chord * Math.Cos(h + turn / 2);
            h = target;
        }
        return path;
    }

    /// <summary>The stretch's course: its path and the ground falling across it as the tractor's roll said.</summary>
    public static Course CourseOf(TrialRun run)
    {
        var path = PathOf(run);
        var roll = Smooth(run.Roll, 5);
        var cross = new (double Station, double Deg)[Math.Max(1, roll.Count)];
        if (roll.Count == 0) cross[0] = (0, 0);
        for (int i = 0; i < roll.Count; i++) cross[i] = (LeadInM + roll[i].S, roll[i].RollDeg);
        return new Course($"trial {run.Name}", new PathAlignedSlope(path, cross), path);
    }

    /// <summary>The stretch driven again, steered <paramref name="mode"/>, over <paramref name="seeds"/> seeds.</summary>
    public static TrialSimulated Drive(TrialRun run, TrialMachine machine, TrialMode mode, int seeds = DefaultSeeds)
    {
        var stats = new List<TrialStats>();
        int stops = 0;
        for (int k = 1; k <= seeds; k++)
        {
            var (s, stopped) = DriveOnce(run, machine, mode, k);
            if (stopped) stops++;
            if (s.Rows > 0) stats.Add(s);
        }
        if (stats.Count == 0) return new TrialSimulated(TrialStats.Of(Array.Empty<double>(), Array.Empty<double>()), double.NaN, double.NaN, seeds, stops);
        var mean = new TrialStats(stats.Average(x => x.MeanAbsCm), stats.Average(x => x.P95AbsCm), stats.Max(x => x.MaxAbsCm),
            stats.Average(x => x.BiasCm), stats.Average(x => x.TractorP95Cm), stats.Sum(x => x.Rows));
        return new TrialSimulated(mean, stats.Max(x => x.P95AbsCm) - stats.Min(x => x.P95AbsCm),
            stats.Max(x => x.MeanAbsCm) - stats.Min(x => x.MeanAbsCm), seeds, stops);
    }

    private static (TrialStats Stats, bool Stopped) DriveOnce(TrialRun run, TrialMachine m, TrialMode mode, int seed)
    {
        var course = CourseOf(run);
        var path = course.Path;
        double hz = NearestRate(run.Hz);
        var sensors = new SensorSpec { TractorHz = hz, ImplementHz = hz, ImplementRoll = run.ImplementRoll, Seed = seed };
        var rig = new DynamicRig(m.Tractor, m.Implement, course.Terrain, DynamicWorld.Default with { Seed = 10 + seed });
        ISteerer steerer = mode == TrialMode.ForImplement
            ? new ImplementLineSteerer(m.Tractor, m.Implement, path, m.Tuning) { Ground = new GroundLearning() }
            : new TractorOnlySteerer(m.Tractor, path, m.Tuning);
        var sim = new SlideSimulation(rig, path, sensors, steerer).StartOnPath(run.SpeedMs);
        var csv = new StringWriter(CultureInfo.InvariantCulture);
        using (var writer = new ImplementLogWriter(csv, rig, path) { SteerMode = mode == TrialMode.ForImplement ? "steering" : "off" })
            sim.Run((path.Length + 20) / Math.Max(run.SpeedMs, 0.5) + 10, writer);
        var rows = TrialReader.Read(new StringReader(csv.ToString()));
        double from = LeadInM + FieldTrial.SettleM, to = LeadInM + run.LengthM;
        var impl = new List<double>();
        var tractor = new List<double>();
        foreach (var r in rows)
        {
            if (!r.Usable) continue;
            double st = path.Project(r.PivotE, r.PivotN).Station;
            if (st < from || st > to) continue;
            impl.Add(r.ImplXteCm);
            tractor.Add(r.TractorXteCm);
        }
        bool stopped = steerer is ImplementLineSteerer ils && ils.Stops > 0;
        return (TrialStats.Of(impl, tractor), stopped);
    }

    private static double NearestRate(double hz) =>
        !double.IsFinite(hz) ? 10 : hz >= 35 ? 50 : hz >= 15 ? 20 : 10;

    /// <summary>The line every <see cref="StepM"/> along its own length, each point the mean of the measured ones about
    /// it (the receivers' noise averaged out).</summary>
    internal static List<(double E, double N)> Resample(IReadOnlyList<(double S, double E, double N)> line)
    {
        var outPts = new List<(double E, double N)>();
        if (line.Count < 2) return outPts;
        double end = line[^1].S;
        int j = 0;
        for (double s = 0; s <= end + 1e-9; s += StepM)
        {
            double sumE = 0, sumN = 0; int n = 0;
            while (j < line.Count && line[j].S < s - StepM) j++;
            for (int k = j; k < line.Count && line[k].S <= s + StepM; k++) { sumE += line[k].E; sumN += line[k].N; n++; }
            if (n > 0) outPts.Add((sumE / n, sumN / n));
        }
        return outPts;
    }

    internal static double[] Headings(List<(double E, double N)> pts)
    {
        // each point's heading over 2 points either side (8 m: the points are already means over 4 m of the line),
        // so 2 cm of noise is not a bend and a bend that starts sharply is not started 10 m early
        var h = new double[pts.Count];
        for (int i = 0; i < pts.Count; i++)
        {
            int a = Math.Max(0, i - 2), b = Math.Min(pts.Count - 1, i + 2);
            if (a == b) { h[i] = i > 0 ? h[i - 1] : 0; continue; }
            h[i] = Math.Atan2(pts[b].E - pts[a].E, pts[b].N - pts[a].N);
        }
        return h;
    }

    private static (double Heading, double E0, double N0) FitStraight(List<(double E, double N)> pts)
    {
        double me = pts.Average(p => p.E), mn = pts.Average(p => p.N);
        double see = 0, snn = 0, sen = 0;
        foreach (var p in pts) { see += Sq(p.E - me); snn += Sq(p.N - mn); sen += (p.E - me) * (p.N - mn); }
        double angle = 0.5 * Math.Atan2(2 * sen, see - snn);   // the principal axis, from east
        double de = Math.Cos(angle), dn = Math.Sin(angle);
        // the way driven: first point to last
        if ((pts[^1].E - pts[0].E) * de + (pts[^1].N - pts[0].N) * dn < 0) { de = -de; dn = -dn; }
        double heading = Math.Atan2(de, dn);
        double t0 = (pts[0].E - me) * de + (pts[0].N - mn) * dn;
        return (heading, me + t0 * de, mn + t0 * dn);
    }

    private static List<(double S, double RollDeg)> Smooth(IReadOnlyList<(double S, double RollDeg)> roll, double halfM)
    {
        var outList = new List<(double, double)>();
        if (roll.Count == 0) return outList;
        double end = roll[^1].S;
        int j = 0;
        for (double s = 0; s <= end + 1e-9; s += StepM)
        {
            double sum = 0; int n = 0;
            while (j < roll.Count && roll[j].S < s - halfM) j++;
            for (int k = j; k < roll.Count && roll[k].S <= s + halfM; k++) { sum += roll[k].RollDeg; n++; }
            if (n > 0) outList.Add((s, sum / n));
        }
        return outList;
    }

    private static double Sq(double x) => x * x;
}

/// <summary>One check of a trial against the simulator.</summary>
public sealed record TrialCheck(string Run, string What, double Field, double Simulator, double Tolerance, bool Pass, string Note)
{
    public override string ToString() => string.Create(CultureInfo.InvariantCulture,
        $"{(Pass ? "OK  " : "FAIL")} {Run}: {What}: field {Field:0.0} cm, simulator {Simulator:0.0} cm (within {Tolerance:0.0}){(Note.Length > 0 ? " - " + Note : "")}");
}

/// <summary>
/// The phase 10 gate on a day's trials: "matches the simulator; no stop without a clear reason". Every number here is
/// Simulator-only until trials argue it (the plan's rule).
/// </summary>
public static class TrialJudge
{
    /// <summary>A field number matches the simulator's within the larger of this (cm) and <see cref="ShareTolerance"/> of
    /// the simulator's, plus the simulator's own spread over its seeds. Simulator-only.</summary>
    public const double FloorToleranceCm = 2.0;
    /// <summary>Simulator-only: the soil and the machine's masses are not known.</summary>
    public const double ShareTolerance = 0.5;

    public static double Tolerance(double simulatorCm, double spreadCm) =>
        Math.Max(FloorToleranceCm, ShareTolerance * simulatorCm) + (double.IsFinite(spreadCm) ? spreadCm : 0);

    /// <summary>The stretch against the simulator's drive of it.</summary>
    public static List<TrialCheck> Against(TrialRun run, TrialSimulated sim)
    {
        var checks = new List<TrialCheck>();
        var f = run.Stats;
        var s = sim.Mean;
        if (s.Rows == 0)
        {
            checks.Add(new TrialCheck(run.Name, "driven again", double.NaN, double.NaN, 0, false,
                "the simulator could not drive this stretch"));
            return checks;
        }
        double tolP95 = Tolerance(s.P95AbsCm, sim.P95SpreadCm);
        checks.Add(new TrialCheck(run.Name, "95th percentile", f.P95AbsCm, s.P95AbsCm, tolP95,
            Math.Abs(f.P95AbsCm - s.P95AbsCm) <= tolP95,
            f.P95AbsCm < s.P95AbsCm - tolP95 ? "much better in the field than the simulator: check the measures in the profiles" : ""));
        double tolMean = Tolerance(s.MeanAbsCm, sim.MeanSpreadCm);
        checks.Add(new TrialCheck(run.Name, "mean", f.MeanAbsCm, s.MeanAbsCm, tolMean,
            Math.Abs(f.MeanAbsCm - s.MeanAbsCm) <= tolMean, ""));
        if (sim.Stops > 0)
            checks.Add(new TrialCheck(run.Name, "the simulator stopped", double.NaN, double.NaN, 0, false,
                $"{sim.Stops} of {sim.Seeds} simulated drives took AutoSteer off"));
        return checks;
    }

    /// <summary>The two ways on the same pass: never worse than tractor-only (T's first rule), with no tolerance.</summary>
    public static List<TrialCheck> NeverWorse(FieldTrial trial)
    {
        var checks = new List<TrialCheck>();
        foreach (var (t, f) in trial.Pairs())
        {
            checks.Add(new TrialCheck($"pass {f.Pass}", "95th percentile against tractor-only", f.Stats.P95AbsCm,
                t.Stats.P95AbsCm, 0, f.Stats.P95AbsCm <= t.Stats.P95AbsCm,
                string.Create(CultureInfo.InvariantCulture, $"tractor-only at {t.Mph:0.0} mph, for the implement at {f.Mph:0.0} mph; \"simulator\" here is tractor-only")));
            checks.Add(new TrialCheck($"pass {f.Pass}", "mean against tractor-only", f.Stats.MeanAbsCm,
                t.Stats.MeanAbsCm, 0, f.Stats.MeanAbsCm <= t.Stats.MeanAbsCm, ""));
        }
        return checks;
    }

    /// <summary>"No stop without a clear reason": every time AutoSteer went off while steering for the implement, the app
    /// said why.</summary>
    public static List<TrialCheck> Stops(FieldTrial trial) =>
        trial.Stops.Where(s => s.WhileSteering).Select(s => new TrialCheck(
            $"{TrialRun.Clock(s.T)} pass {(s.Pass.Length == 0 ? "?" : s.Pass)}", "AutoSteer off", double.NaN, double.NaN, 0, s.Clear,
            s.Clear ? s.Reason : "the app said nothing: the AutoSteer button, the steer switch, or a stop it did not name (check your notes)"))
        .ToList();

    /// <summary>The day in words: each stretch, its numbers and the simulator's, every stop, and the verdict.</summary>
    public static string Report(FieldTrial trial, Func<TrialRun, TrialMode, TrialSimulated?>? simulate = null)
    {
        var inv = CultureInfo.InvariantCulture;
        var b = new StringBuilder();
        b.Append(inv, $"Field trial: {trial.Rows} rows, {trial.Runs.Count} stretches judged, AutoSteer went off {trial.Stops.Count} times\n\n");
        var all = new List<TrialCheck>();
        foreach (var run in trial.Runs)
        {
            var s = run.Stats;
            b.Append(inv, $"{run.Name} ({run.Profiles})\n");
            b.Append(inv, $"  {run.LengthM:0} m at {run.Mph:0.0} mph, {(run.Curved ? $"curving {run.TurnedDeg:0}°" : "straight")}, roll {run.RollMeanDeg:0.0}° (from {run.RollP5Deg:0.0} to {run.RollP95Deg:0.0}), {run.Hz:0} Hz{(run.ImplementRoll ? "" : ", no implement roll sensor")}\n");
            b.Append(inv, $"  implement off its pass: mean {s.MeanAbsCm:0.0} cm, 95% within {s.P95AbsCm:0.0} cm, worst {s.MaxAbsCm:0.0} cm, leaning {s.BiasCm:+0.0;-0.0} cm (+ right); tractor 95% within {s.TractorP95Cm:0.0} cm\n");
            if (simulate?.Invoke(run, run.Mode) is { } sim)
            {
                b.Append(inv, $"  simulator on this ground: mean {sim.Mean.MeanAbsCm:0.0} cm, 95% within {sim.Mean.P95AbsCm:0.0} cm, leaning {sim.Mean.BiasCm:+0.0;-0.0} cm ({sim.Seeds} drives)\n");
                var checks = Against(run, sim);
                foreach (var c in checks) b.Append("  ").Append(c).Append('\n');
                all.AddRange(checks);
            }
            b.Append('\n');
        }
        var never = NeverWorse(trial);
        if (never.Count > 0)
        {
            b.Append("Both ways on the same pass:\n");
            foreach (var c in never) b.Append("  ").Append(c).Append('\n');
            b.Append('\n');
            all.AddRange(never);
        }
        if (trial.Stops.Count > 0)
        {
            b.Append("AutoSteer off:\n");
            foreach (var st in trial.Stops)
                b.Append(inv, $"  {TrialRun.Clock(st.T)} pass {(st.Pass.Length == 0 ? "?" : st.Pass)}{(st.WhileSteering ? ", steering for the implement" : "")}: {(st.Clear ? st.Reason : "the app said nothing")}\n");
            b.Append('\n');
        }
        var stops = Stops(trial);
        all.AddRange(stops);
        int failed = all.Count(c => !c.Pass);
        b.Append(failed == 0 ? "Verdict: matches the simulator; no stop without a clear reason.\n"
            : $"Verdict: {failed} of {all.Count} checks failed.\n");
        return b.ToString();
    }
}
