// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System.Globalization;
using System.Text;
using AgOpenWeb.Models.GPS;

namespace AgOpenWeb.SlideSimulator;

/// <summary>
/// Writes the simulation as the app's implement GPS file (<c>ImplementGps_yyyy-MM-dd.csv</c>, Network IO › Implement GPS)
/// writes a day on the tractor: one row per implement fix, each column under the app's own name, the implement's pose
/// solved by the app's own <see cref="ImplementGpsGeometry.Solve"/> (a tow-between's by
/// <see cref="ImplementGpsGeometry.SolveTowBetween"/>) against a no-slip model of the implement trailing from the pin
/// (as the app's model trails; a tow-between's tool from the model's cart). So a simulated day and a recorded day are read by the same code
/// (<see cref="ImplementLogReader"/>, <see cref="SlipSignature"/>). After the app's columns come the truth's
/// (<c>truth_...</c>), which a recorded day has not.
/// </summary>
public sealed class ImplementLogWriter : ISimObserver, IDisposable
{
    /// <summary>The app's columns written, in the app's order; the others are left out (a reader goes by name).</summary>
    public static readonly string[] AppColumns =
    {
        "tractor_time", "implement_time", "paired", "time_diff_s", "impl_sentence", "impl_fix", "impl_roll_raw", "impl_roll_used",
        "antenna_e", "antenna_n", "centre_e", "centre_n", "impl_heading", "work_e", "work_n",
        "model_work_e", "model_work_n", "model_heading", "across_cm", "along_cm", "heading_diff",
        "pin_e", "pin_n", "pivot_e", "pivot_n", "tractor_heading", "tractor_speed_kmh", "tractor_roll", "steer_angle", "xte_cm",
        "autosteer", "pass", "behind_pin", "antenna_height", "antenna_right", "tractor_fix", "no_pose", "impl_work_input",
        "tow_between", "tank_to_hitch", "antenna_behind_hitch", "hitch_e", "hitch_n", "tank_heading",
        "impl_xte_cm", "impl_steer",
    };

    public static readonly string[] TruthColumns =
    {
        "truth_across_cm", "truth_work_off_path_cm", "truth_pivot_off_path_cm", "truth_impl_slip_deg", "truth_rear_slip_deg",
        "truth_steering_slip", "truth_tractor_roll", "truth_impl_roll", "truth_curvature",
    };

    public static string Header => string.Join(",", AppColumns.Concat(TruthColumns));

    private readonly TextWriter _out;
    private readonly bool _own;
    private readonly IRig _rig;
    private readonly GuidePath _path;
    private bool _haveTractor;
    private TractorFix _tractor;
    private double _pivotE, _pivotN, _pinE, _pinN, _heading;
    private bool _modelPlaced;
    private double _modelE, _modelN;     // the model's working point, trailing from the pin (a tow-between's: from the cart)
    private double _modelHitchE, _modelHitchN;   // a tow-between: the model cart's rear hitch, trailing from the pin
    private readonly StringBuilder _b = new(512);

    public long Rows { get; private set; }

    /// <summary>What the file's <c>impl_steer</c> says of this run (the app's words: <c>off</c> tractor-only,
    /// <c>steering</c> for the implement); empty by default.</summary>
    public string SteerMode { get; init; } = "";

    /// <summary>What the file's <c>pass</c> says (the app's pass label); empty by default.</summary>
    public string Pass { get; init; } = "";

    public ImplementLogWriter(TextWriter output, IRig rig, GuidePath path, bool ownWriter = false)
    {
        _out = output; _rig = rig; _path = path; _own = ownWriter;
        _out.WriteLine(Header);
    }

    public static ImplementLogWriter ToFile(string file, IRig rig, GuidePath path) =>
        new(new StreamWriter(file, false, new UTF8Encoding(false)), rig, path, ownWriter: true);

    public void OnFrame(in SimFrame frame)
    {
        if (frame.HasTractor) TakeTractor(frame.Tractor);
        if (frame.HasImplement && _haveTractor) Write(frame);
    }

    private void TakeTractor(in TractorFix f)
    {
        var t = _rig.Tractor;
        double h = f.HeadingDeg * Math.PI / 180;
        var (de, dn, _) = GroundPoint.FromAntenna(h, f.RollDeg, f.PitchDeg, t.AntennaHeight);
        double fe = Math.Sin(h), fn = Math.Cos(h), re = Math.Cos(h), rn = -Math.Sin(h);
        _pivotE = f.AntennaE + de - fe * t.AntennaAhead - re * t.AntennaRight;
        _pivotN = f.AntennaN + dn - fn * t.AntennaAhead - rn * t.AntennaRight;
        _pinE = _pivotE - fe * _rig.PinBehind;
        _pinN = _pivotN - fn * _rig.PinBehind;
        _heading = h;
        _tractor = f;
        _haveTractor = true;

        // the app's model: a trailed tool's working point follows its pin at the hitch length, without slip; a
        // tow-between's cart follows the pin and the tool follows the cart's rear hitch
        double len = _rig.Implement.ToWork;
        bool tbt = _rig.Implement.Linkage == Linkage.TowBetween;
        double cart = _rig.Implement.Tank?.ToRearHitch ?? 0;
        if (!_modelPlaced)
        {
            _modelHitchE = _pinE - fe * cart; _modelHitchN = _pinN - fn * cart;
            double fromE = tbt ? _modelHitchE : _pinE, fromN = tbt ? _modelHitchN : _pinN;
            _modelE = fromE - fe * len; _modelN = fromN - fn * len;
            _modelPlaced = true;
        }
        else
        {
            if (tbt) Follow(_pinE, _pinN, ref _modelHitchE, ref _modelHitchN, cart);
            Follow(tbt ? _modelHitchE : _pinE, tbt ? _modelHitchN : _pinN, ref _modelE, ref _modelN, len);
        }
    }

    private static void Follow(double leadE, double leadN, ref double e, ref double n, double len)
    {
        double dx = leadE - e, dy = leadN - n;
        double d = Math.Sqrt(dx * dx + dy * dy);
        if (d > 1e-9) { e = leadE - dx / d * len; n = leadN - dy / d * len; }
    }

    private void Write(in SimFrame frame)
    {
        var inv = CultureInfo.InvariantCulture;
        var x = frame.Implement;
        var t = _tractor;
        var a = _rig.Implement.Antenna!;
        var b = _b;
        b.Clear();
        void Sep() => b.Append(',');
        void N(double v, string fmt) { if (double.IsFinite(v)) b.Append(v.ToString(fmt, inv)); }
        void Col(double v, string fmt) { Sep(); N(v, fmt); }

        bool tbt = _rig.Implement.Linkage == Linkage.TowBetween;
        bool trailed = tbt || _rig.Implement.Linkage is Linkage.Drawbar or Linkage.SemiMounted;
        double cart = _rig.Implement.Tank?.ToRearHitch ?? 0;
        double modelHeading = tbt ? Math.Atan2(_modelHitchE - _modelE, _modelHitchN - _modelN)
            : Math.Atan2(_pinE - _modelE, _pinN - _modelN);
        if (modelHeading < 0) modelHeading += 2 * Math.PI;
        ImplementGpsPose? pose = tbt
            ? ImplementGpsGeometry.SolveTowBetween(x.AntennaE, x.AntennaN, x.RollDeg, double.NaN, _pinE, _pinN, cart, a.Behind,
                _rig.Implement.ToWork, a.Height, a.Right, _modelE, _modelN, modelHeading)
            : trailed
            ? ImplementGpsGeometry.Solve(x.AntennaE, x.AntennaN, x.RollDeg, double.NaN, _pinE, _pinN, _rig.Implement.ToWork,
                a.Height, a.Right, _modelE, _modelN, modelHeading)
            : null;

        b.Append(Time(t.TimeCs));
        Sep(); b.Append(Time(x.TimeCs));
        Sep(); b.Append(t.TimeCs == x.TimeCs ? '1' : '0');
        Col((x.TimeCs - t.TimeCs) / 100.0, "0.00");
        Sep(); b.Append("PANDA");
        Sep(); b.Append(x.FixQuality.ToString(inv));
        Col(x.RollDeg, "0.00"); Col(x.RollDeg, "0.00");
        Col(x.AntennaE, "0.000"); Col(x.AntennaN, "0.000");
        if (pose is { } p)
        {
            Col(p.CentreE, "0.000"); Col(p.CentreN, "0.000"); Col(p.HeadingRad * 180 / Math.PI, "0.000");
            Col(p.WorkE, "0.000"); Col(p.WorkN, "0.000");
        }
        else b.Append(",,,,,");
        Col(_modelE, "0.000"); Col(_modelN, "0.000"); Col(modelHeading * 180 / Math.PI, "0.000");
        if (pose is { } q) { Col(q.AcrossM * 100, "0.0"); Col(q.AlongM * 100, "0.0"); Col(q.HeadingDiffDeg, "0.000"); }
        else b.Append(",,,");
        Col(_pinE, "0.000"); Col(_pinN, "0.000"); Col(_pivotE, "0.000"); Col(_pivotN, "0.000");
        Col(_heading * 180 / Math.PI, "0.000");
        Col(t.SpeedMs * 3.6, "0.00"); Col(t.RollDeg, "0.00"); Col(t.WheelDeg, "0.00");
        Col(_path.Project(_pivotE, _pivotN).Lateral * 100, "0.0");
        Sep(); b.Append('1');
        Sep(); b.Append(Pass);
        Col(_rig.Implement.ToWork, "0.000"); Col(a.Height, "0.000"); Col(a.Right, "0.000");
        Sep(); b.Append(t.FixQuality.ToString(inv));
        Sep(); if (pose is null) b.Append(tbt ? "chain_apart" : trailed ? "antenna_on_pin" : "not_trailing");
        Sep(); b.Append(x.InWork ? '1' : '0');
        Sep(); b.Append(tbt ? '1' : '0');
        if (tbt) { Col(cart, "0.000"); Col(a.Behind, "0.000"); } else b.Append(",,");
        if (pose is { } h && double.IsFinite(h.HitchE))
        {
            Col(h.HitchE, "0.000"); Col(h.HitchN, "0.000"); Col(h.TankHeadingRad * 180 / Math.PI, "0.000");
        }
        else b.Append(",,,");
        // the field trial's columns: the solved working point against the pass, as the app measures it
        Col(pose is { } w ? _path.Project(w.WorkE, w.WorkN).Lateral * 100 : double.NaN, "0.0");
        Sep(); b.Append(SteerMode);

        // the truth
        var tr = frame.Truth;
        double dE = tr.WorkE - _modelE, dN = tr.WorkN - _modelN;
        double trueAcross = dE * Math.Cos(modelHeading) - dN * Math.Sin(modelHeading);
        Col(trailed ? trueAcross * 100 : double.NaN, "0.00");
        Col(tr.WorkOffPath * 100, "0.00"); Col(tr.PivotOffPath * 100, "0.00");
        Col(tr.ImplementSlip * 180 / Math.PI, "0.000"); Col(tr.RearSlip * 180 / Math.PI, "0.000");
        Col(tr.SteeringSlip, "0.000"); Col(tr.RollDeg, "0.00"); Col(tr.ImplementRollDeg, "0.00"); Col(tr.Curvature, "0.00000");
        _out.WriteLine(b);
        Rows++;
    }

    private static string Time(int cs)
    {
        if (cs < 0) return "";
        int h = cs / 360000, m = cs / 6000 % 60, sec = cs / 100 % 60, hund = cs % 100;
        return string.Create(CultureInfo.InvariantCulture, $"{h:00}:{m:00}:{sec:00}.{hund:00}");
    }

    public void Dispose()
    {
        _out.Flush();
        if (_own) _out.Dispose();
    }
}

/// <summary>One row of an implement GPS file, the columns the slip signature reads.</summary>
/// <param name="T">Seconds of the day, from the tractor's receiver time.</param>
/// <param name="Usable">Paired to its own tractor fix, both RTK fixed, a pose solved.</param>
/// <param name="InWork">The board's WORK input closed; true when the file has no WORK input.</param>
public readonly record struct LogRow(
    double T, bool Usable, bool InWork, double SpeedMs, double HeadingRad, double RollDeg,
    double PivotE, double PivotN, double AcrossCm, double TruthAcrossCm);

/// <summary>Reads an implement GPS file, recorded by the app or written by <see cref="ImplementLogWriter"/>, by its column
/// names: columns it does not need, or that a file lacks, are no matter.</summary>
public static class ImplementLogReader
{
    public static List<LogRow> Read(string file)
    {
        using var r = new StreamReader(file);
        return Read(r);
    }

    public static List<LogRow> Read(TextReader r)
    {
        var rows = new List<LogRow>();
        string? header = r.ReadLine();
        if (header is null) return rows;
        var names = header.Split(',');
        int Col(string name) => Array.IndexOf(names, name);
        int cT = Col("tractor_time"), cPaired = Col("paired"), cIf = Col("impl_fix"), cTf = Col("tractor_fix"),
            cPose = Col("no_pose"), cWork = Col("impl_work_input"), cSpeed = Col("tractor_speed_kmh"),
            cHead = Col("tractor_heading"), cRoll = Col("tractor_roll"), cPe = Col("pivot_e"), cPn = Col("pivot_n"),
            cAcross = Col("across_cm"), cTruth = Col("truth_across_cm");
        if (cT < 0 || cAcross < 0 || cRoll < 0 || cHead < 0 || cPe < 0 || cPn < 0 || cSpeed < 0)
            throw new InvalidDataException("Not an implement GPS file: a column the slip is read from is missing");

        var fields = new List<string>(64);
        string? line;
        while ((line = r.ReadLine()) != null)
        {
            Split(line, fields);
            string F(int c) => c >= 0 && c < fields.Count ? fields[c] : "";
            double t = TimeOfDay(F(cT));
            if (double.IsNaN(t)) continue;
            double across = Num(F(cAcross));
            bool usable = F(cPaired) != "0" && (cIf < 0 || F(cIf) == "4") && (cTf < 0 || F(cTf) == "4")
                && (cPose < 0 || F(cPose).Length == 0) && double.IsFinite(across);
            bool inWork = cWork < 0 || F(cWork) != "0";
            rows.Add(new LogRow(t, usable, inWork, Num(F(cSpeed)) / 3.6, Num(F(cHead)) * Math.PI / 180, Num(F(cRoll)),
                Num(F(cPe)), Num(F(cPn)), across, Num(F(cTruth))));
        }
        return rows;
    }

    internal static void Split(string line, List<string> into)
    {
        into.Clear();
        int i = 0;
        var sb = new StringBuilder();
        while (i <= line.Length)
        {
            sb.Clear();
            if (i < line.Length && line[i] == '"')
            {
                i++;
                while (i < line.Length)
                {
                    if (line[i] == '"' && i + 1 < line.Length && line[i + 1] == '"') { sb.Append('"'); i += 2; }
                    else if (line[i] == '"') { i++; break; }
                    else sb.Append(line[i++]);
                }
                while (i < line.Length && line[i] != ',') i++;
            }
            else
            {
                while (i < line.Length && line[i] != ',') sb.Append(line[i++]);
            }
            into.Add(sb.ToString());
            i++;
        }
    }

    internal static double Num(string s) =>
        double.TryParse(s, NumberStyles.Float, CultureInfo.InvariantCulture, out double v) ? v : double.NaN;

    internal static double TimeOfDay(string s)
    {
        var p = s.Split(':');
        if (p.Length != 3) return double.NaN;
        return Num(p[0]) * 3600 + Num(p[1]) * 60 + Num(p[2]);
    }
}
