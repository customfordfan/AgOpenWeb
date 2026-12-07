// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System.Globalization;
using System.Text;

namespace AgOpenWeb.SlideSimulator;

/// <summary>
/// How an implement slides, read from an implement GPS file (recorded on a tractor, or written by the simulator) the same
/// way for both: the plan's phase 2 gate is that the simulator's signature resembles a recorded one. Everything is read
/// from <c>across_cm</c>, the implement's working centre (its own GPS) against the app's no-slip model, on usable rows
/// (paired, RTK fixed, a pose solved) above 1 m/s.
/// <list type="bullet">
/// <item><see cref="CmPerDegRoll"/>: on straights, how far it sits beside the model per degree of the tractor's roll
/// (+ downhill), and <see cref="BiasCm"/> where it sits on level ground.</item>
/// <item><see cref="CmPerLateralG"/>: in curves, what is left after the roll, per m/s² of the curve's pull (v² κ).</item>
/// <item><see cref="LagM"/>: the distance by which the slide follows the roll (the tractor's roll that best explains it,
/// that many metres back along the track).</item>
/// <item><see cref="NoiseCm"/>: what neither explains; <see cref="JitterCm"/>: how much it changes in a second.</item>
/// </list>
/// </summary>
public sealed record SlipSignature(
    int Rows, double StraightM, double CurveM, double RollP5, double RollP95,
    double CmPerDegRoll, double BiasCm, double R2, double CmPerLateralG, double LagM, double NoiseCm, double JitterCm)
{
    /// <summary>Straights: a curvature under this (1/m), a 300 m radius.</summary>
    public const double StraightCurvature = 1.0 / 300;
    public const double MinSpeed = 1.0;

    public double RollSpan => RollP95 - RollP5;
    /// <summary>How sharply the fit picks <see cref="LagM"/>: the fall of R² 5 m either side of it over what the best
    /// fit leaves unexplained. Under <see cref="SharpLag"/> the roll changed too slowly for a lag to be read.</summary>
    public double LagSharpness { get; init; } = double.NaN;
    public const double SharpLag = 0.5;
    public bool HasLag => LagSharpness >= SharpLag;
    /// <summary>Enough roll to read a slope from (3°) over enough straight ground (200 m).</summary>
    public bool HasSideHill => RollSpan >= 3 && StraightM >= 200;
    public bool HasCurves => CurveM >= 100;

    /// <param name="useTruth">Read the truth's across (the simulator's own) instead of the solved one.</param>
    public static SlipSignature From(IReadOnlyList<LogRow> rows, bool useTruth = false)
    {
        // a run: rows in time order with no gap over a second; the curvature over a second either side
        int n = rows.Count;
        var dist = new double[n];
        var kappa = new double[n];
        var ok = new bool[n];
        for (int i = 1; i < n; i++)
        {
            var a = rows[i - 1]; var b = rows[i];
            bool joined = b.T - a.T > 0 && b.T - a.T <= 1.0 && double.IsFinite(a.PivotE) && double.IsFinite(b.PivotE);
            dist[i] = dist[i - 1] + (joined ? Math.Sqrt(Sq(b.PivotE - a.PivotE) + Sq(b.PivotN - a.PivotN)) : 1e6);
        }
        int lo = 0, hi = 0;
        for (int i = 0; i < n; i++)
        {
            while (lo < i && rows[i].T - rows[lo].T > 1.0) lo++;
            if (hi < i) hi = i;
            while (hi + 1 < n && rows[hi + 1].T - rows[i].T <= 1.0) hi++;
            double ds = dist[hi] - dist[lo];
            kappa[i] = ds > 1 && ds < 1e5 ? GuidePath.Wrap(rows[hi].HeadingRad - rows[lo].HeadingRad) / ds : double.NaN;
            double across = useTruth ? rows[i].TruthAcrossCm : rows[i].AcrossCm;
            ok[i] = rows[i].Usable && rows[i].SpeedMs > MinSpeed && double.IsFinite(kappa[i]) && double.IsFinite(across)
                && double.IsFinite(rows[i].RollDeg);
        }
        double Across(int i) => useTruth ? rows[i].TruthAcrossCm : rows[i].AcrossCm;

        var straight = new List<int>();
        var curve = new List<int>();
        double straightM = 0, curveM = 0;
        for (int i = 0; i < n; i++)
        {
            if (!ok[i]) continue;
            double step = i > 0 && dist[i] - dist[i - 1] < 1e5 ? dist[i] - dist[i - 1] : 0;
            if (Math.Abs(kappa[i]) < StraightCurvature) { straight.Add(i); straightM += step; }
            else { curve.Add(i); curveM += step; }
        }

        var rolls = straight.Select(i => rows[i].RollDeg).OrderBy(r => r).ToArray();
        double p5 = rolls.Length > 0 ? rolls[(int)(0.05 * (rolls.Length - 1))] : double.NaN;
        double p95 = rolls.Length > 0 ? rolls[(int)(0.95 * (rolls.Length - 1))] : double.NaN;

        // the roll that best explains the slide: the tractor's, d metres back along the track
        double RollBack(int i, double d)
        {
            if (d <= 0) return rows[i].RollDeg;
            double at = dist[i] - d;
            int j = i;
            while (j > 0 && dist[j - 1] >= at && dist[i] - dist[j - 1] < 1e5) j--;
            if (j == 0 || dist[i] - dist[j - 1] >= 1e5) return double.NaN;
            double s0 = dist[j - 1], s1 = dist[j];
            double f = s1 > s0 ? (at - s0) / (s1 - s0) : 0;
            return rows[j - 1].RollDeg + (rows[j].RollDeg - rows[j - 1].RollDeg) * f;
        }

        double bestR2 = double.NegativeInfinity, slope = double.NaN, bias = double.NaN, lag = double.NaN, noise = double.NaN;
        var r2At = new double[21];
        Array.Fill(r2At, double.NaN);
        for (double d = 0; d <= 20; d += 1)
        {
            var xs = new List<double>(); var ys = new List<double>();
            foreach (int i in straight)
            {
                double r = RollBack(i, d);
                if (double.IsFinite(r)) { xs.Add(r); ys.Add(Across(i)); }
            }
            if (xs.Count < 20) continue;
            var (m, c, r2, sd) = Fit(xs, ys);
            r2At[(int)d] = r2;
            if (r2 > bestR2 + 1e-4) { bestR2 = r2; slope = m; bias = c; lag = d; noise = sd; }
        }

        // how sharply the fit picks its lag: the fall of R² 5 m either side of the best, against what the best leaves
        // unexplained. A roll that changes over hundreds of metres fits almost as well at any lag: its lag is not read
        double sharp = double.NaN;
        if (double.IsFinite(lag) && bestR2 < 1)
        {
            int b0 = (int)lag;
            double side = Math.Max(b0 >= 5 && double.IsFinite(r2At[b0 - 5]) ? r2At[b0 - 5] : double.NegativeInfinity,
                                   b0 <= 15 && double.IsFinite(r2At[b0 + 5]) ? r2At[b0 + 5] : double.NegativeInfinity);
            if (double.IsFinite(side)) sharp = (bestR2 - side) / (1 - bestR2);
        }

        double perG = double.NaN;
        if (curve.Count >= 20 && double.IsFinite(slope))
        {
            var xs = new List<double>(); var ys = new List<double>();
            foreach (int i in curve)
            {
                xs.Add(Sq(rows[i].SpeedMs) * kappa[i]);
                double r = RollBack(i, lag);
                ys.Add(Across(i) - slope * (double.IsFinite(r) ? r : rows[i].RollDeg) - bias);
            }
            perG = Fit(xs, ys).Slope;
        }

        // how much the slide changes in a second, on straights
        var jumps = new List<double>();
        for (int k = 0, j = 0; k < straight.Count; k++)
        {
            int i = straight[k];
            while (j < k && rows[i].T - rows[straight[j]].T > 1.0) j++;
            if (j < k && Math.Abs(rows[i].T - rows[straight[j]].T - 1.0) < 0.06) jumps.Add(Across(i) - Across(straight[j]));
        }
        double jitter = jumps.Count > 5 ? Math.Sqrt(jumps.Sum(x => x * x) / jumps.Count) : double.NaN;

        return new SlipSignature(straight.Count + curve.Count, straightM, curveM, p5, p95, slope, bias,
            double.IsFinite(bestR2) ? bestR2 : double.NaN, perG, lag, noise, jitter) { LagSharpness = sharp };
    }

    private static (double Slope, double Intercept, double R2, double Sd) Fit(List<double> xs, List<double> ys)
    {
        int n = xs.Count;
        double mx = xs.Average(), my = ys.Average();
        double sxx = 0, sxy = 0, syy = 0;
        for (int i = 0; i < n; i++) { sxx += Sq(xs[i] - mx); sxy += (xs[i] - mx) * (ys[i] - my); syy += Sq(ys[i] - my); }
        if (sxx < 1e-12) return (double.NaN, my, double.NaN, Math.Sqrt(syy / n));
        double m = sxy / sxx, c = my - m * mx;
        double res = syy - m * sxy;
        return (m, c, syy > 0 ? 1 - res / syy : 1, Math.Sqrt(Math.Max(0, res) / n));
    }

    private static double Sq(double x) => x * x;

    /// <summary>The measures compared, each with how far apart the two may be. Bands are wide on purpose: the
    /// simulator's machine is not the logged one, only like it (the plan asks that the slip resembles).</summary>
    public static IReadOnlyList<SignatureCheck> Compare(SlipSignature sim, SlipSignature log)
    {
        var checks = new List<SignatureCheck>();
        if (!log.HasSideHill || !sim.HasSideHill)
        {
            checks.Add(new SignatureCheck("side hill", sim.RollSpan, log.RollSpan, double.NaN, null,
                "not enough side hill to read: 3° of roll over 200 m of straight is needed in both"));
        }
        else
        {
            checks.Add(Band("cm per degree of roll", sim.CmPerDegRoll, log.CmPerDegRoll, Math.Max(0.5, 0.4 * Math.Abs(log.CmPerDegRoll))));
            checks.Add(sim.HasLag && log.HasLag
                ? Band("lag behind the roll, m", sim.LagM, log.LagM, 5)
                : new SignatureCheck("lag behind the roll, m", sim.LagM, log.LagM, 5, null, "(the roll changes too slowly to read a lag)"));
            checks.Add(Band("unexplained, cm", sim.NoiseCm, log.NoiseCm, Math.Max(1.0, log.NoiseCm)));
        }
        checks.Add(Band("change in a second, cm", sim.JitterCm, log.JitterCm, Math.Max(0.7, log.JitterCm)));
        if (sim.HasCurves && log.HasCurves)
            checks.Add(Band("cm per m/s² in curves", sim.CmPerLateralG, log.CmPerLateralG, Math.Max(3, 0.5 * Math.Abs(log.CmPerLateralG))));
        return checks;
    }

    private static SignatureCheck Band(string what, double sim, double log, double tolerance) =>
        new(what, sim, log, tolerance, double.IsFinite(sim) && double.IsFinite(log) ? Math.Abs(sim - log) <= tolerance : null, "");

    public string Describe()
    {
        var inv = CultureInfo.InvariantCulture;
        var b = new StringBuilder();
        b.AppendLine(string.Create(inv, $"rows {Rows}, straight {StraightM:0} m, curves {CurveM:0} m, roll {RollP5:0.0}° to {RollP95:0.0}°"));
        b.AppendLine(string.Create(inv, $"  {CmPerDegRoll:0.00} cm per degree of roll (bias {BiasCm:0.0} cm, R² {R2:0.00}), {LagM:0} m behind the roll (sharpness {LagSharpness:0.00})"));
        b.AppendLine(string.Create(inv, $"  {CmPerLateralG:0.0} cm per m/s² in curves, unexplained {NoiseCm:0.0} cm, {JitterCm:0.0} cm change in a second"));
        return b.ToString();
    }
}

/// <summary>One measure of two signatures side by side. <see cref="Pass"/> null: not judged (not enough data).</summary>
public sealed record SignatureCheck(string What, double Sim, double Log, double Tolerance, bool? Pass, string Note)
{
    public override string ToString() => Pass is null
        ? string.Create(CultureInfo.InvariantCulture, $"{What}: not judged {Note}")
        : string.Create(CultureInfo.InvariantCulture, $"{What}: simulator {Sim:0.00}, log {Log:0.00} (± {Tolerance:0.00}) {(Pass == true ? "OK" : "DIFFERENT")}");
}
