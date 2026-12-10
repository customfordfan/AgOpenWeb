// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;

namespace AgOpenWeb.Models.ImplementSteer;

/// <summary>
/// A sparse Gaussian process (phase 11, the plan's second model of the learned correction): how much more or less the
/// implement slides than physics, the ground's memory and the live bias held say, as a smooth function of
/// <see cref="SlipFeatures"/>, learned from the replays' misses (<see cref="Train"/>), from <see cref="Inducing"/>
/// points chosen among the conditions it was trained on (the subset of regressors, Quiñonero-Candela and Rasmussen
/// 2005). Squared-exponential kernel on the scaled features, one length for all of them.
/// It gives its mean and how sure it is (<see cref="Predict"/>): far from what it was trained on it is not sure at all,
/// and its correction is not used there (the trust gate).
///
/// <para>Immutable once made (<see cref="Train"/>, on the background trainer's thread); its prediction allocates nothing
/// and may be called from any thread. Saved with the vehicle and tool pair as it is (flat arrays).</para>
/// </summary>
public sealed record SparseGp
{
    /// <summary>The inducing points, <see cref="M"/> rows of <see cref="SlipFeatures.Count"/> scaled features.</summary>
    public double[] Inducing { get; init; } = [];
    /// <summary>The weights of the mean: μ(x) = Mean + Σ k(x, z_i) Alpha_i.</summary>
    public double[] Alpha { get; init; } = [];
    /// <summary>K_mm⁻¹ − Σ, flat (M × M): the variance is SignalVar − kᵀ A k.</summary>
    public double[] VarianceForm { get; init; } = [];
    public double Mean { get; init; }
    public double SignalVar { get; init; }
    public double NoiseVar { get; init; }
    public double Length { get; init; } = 1;
    /// <summary>The replays it was trained on, and the share of their misses it took off the replays held back (the
    /// last quarter, in time).</summary>
    public int Trained { get; init; }
    public double Explained { get; init; }

    public int M => Alpha.Length;

    /// <summary>The model's mean and its confidence (0: nothing known here, 1: as sure as the noise allows) at the scaled
    /// features <paramref name="x"/>.</summary>
    public double Predict(ReadOnlySpan<double> x, out double confidence)
    {
        int m = M, d = SlipFeatures.Count;
        if (m == 0 || x.Length < d) { confidence = 0; return Mean; }
        Span<double> k = m <= 128 ? stackalloc double[m] : new double[m];
        double inv = -0.5 / (Length * Length), mu = Mean;
        for (int i = 0; i < m; i++)
        {
            double s = 0;
            for (int j = 0; j < d; j++) { double q = x[j] - Inducing[i * d + j]; s += q * q; }
            k[i] = SignalVar * Math.Exp(s * inv);
            mu += k[i] * Alpha[i];
        }
        double quad = 0;
        for (int i = 0; i < m; i++)
        {
            double row = 0;
            for (int j = 0; j < m; j++) row += VarianceForm[i * m + j] * k[j];
            quad += k[i] * row;
        }
        double var = Math.Max(0, SignalVar - quad);
        confidence = SignalVar > 0 ? Math.Clamp(1 - var / SignalVar, 0, 1) : 0;
        return double.IsFinite(mu) ? mu : Mean;
    }

    /// <summary>The most inducing points (Simulator-only value: 48 hold a field's conditions with room; past it the
    /// background training's time grows as M²·N).</summary>
    public const int MaxInducing = 48;

    /// <summary>
    /// Trains a model on <paramref name="n"/> replays (phase 7's, <see cref="MemoryGainLearner"/>: two seconds along the
    /// tractor's actual path): for each, the working point's miss at its end with the linear model
    /// (<paramref name="miss"/>, metres), how much a slip of one radian more in each of its <paramref name="blocks"/>
    /// parts moves that miss (<paramref name="sens"/>, n × blocks), and the scaled features at its start and in the middle
    /// of each part (<paramref name="x"/>, n × (blocks + 1) × <see cref="SlipFeatures.Count"/>). The model f is the one
    /// whose change from the start, <c>f(x_b) − f(x_0)</c>, added to the slip in each part, best takes the misses away:
    /// a Gaussian process seen through these sums, which are linear in it, so the fit is a least squares on the inducing
    /// points' weights (the subset of regressors, its prior the kernel's). The length, the signal and the noise are chosen
    /// on a small grid by how much a model trained on the first three quarters, in time, takes off the misses of the last
    /// quarter, then trained again on all of it. Null with too few replays, or when no choice takes
    /// <see cref="MinExplained"/> off the misses held back: no pattern the linear model leaves. Runs on the background
    /// trainer's thread.
    /// </summary>
    public static SparseGp? Train(double[] miss, double[] sens, double[] x, int n, int blocks, int maxInducing = MaxInducing)
    {
        const int d = SlipFeatures.Count;
        int row = (blocks + 1) * d;
        if (n < 60 || miss.Length < n || sens.Length < n * blocks || x.Length < n * row) return null;
        int split = n * 3 / 4;
        double mv = 0;
        for (int i = 0; i < n; i++) mv += miss[i] * miss[i];
        mv /= n;
        if (!(mv > 1e-10)) return null;
        double held0 = 0;
        for (int i = split; i < n; i++) held0 += miss[i] * miss[i];
        if (!(held0 > 0)) return null;

        double bestSse = double.PositiveInfinity, bestLength = 1, bestNoise = 1, bestSignal = 1;
        foreach (double length in Lengths)
        foreach (double noise in Noises)
        foreach (double signal in Signals)
        {
            var g = FitWindows(miss, sens, x, 0, split, blocks, length, noise * mv, signal, maxInducing);
            if (g is null) continue;
            double sse = 0;
            for (int i = split; i < n; i++)
            {
                double e = miss[i] + g.MissChange(sens.AsSpan(i * blocks, blocks), x.AsSpan(i * row, row), blocks);
                sse += e * e;
            }
            if (sse < bestSse) { bestSse = sse; bestLength = length; bestNoise = noise; bestSignal = signal; }
        }
        if (!double.IsFinite(bestSse)) return null;
        double explained = 1 - bestSse / held0;
        if (!(explained > MinExplained)) return null;
        var model = FitWindows(miss, sens, x, 0, n, blocks, bestLength, bestNoise * mv, bestSignal, maxInducing);
        return model is null ? null : model with { Trained = n, Explained = explained };
    }

    /// <summary>How much the model changes a replay's miss (linearised by its sensitivities): Σ_b J_b ΔS_b, ΔS_b the
    /// change the planner would be given in part b (<see cref="LearnedSlip.Change"/>).</summary>
    public double MissChange(ReadOnlySpan<double> sens, ReadOnlySpan<double> x, int blocks)
    {
        const int d = SlipFeatures.Count;
        double f0 = Predict(x[..d], out _), dm = 0;
        for (int b = 0; b < blocks; b++) dm += sens[b] * LearnedSlip.Change(this, x.Slice((b + 1) * d, d), f0);
        return dm;
    }

    /// <summary>The share of the misses held back a model must take off to be a candidate at all.</summary>
    public const double MinExplained = 0.03;

    private static readonly double[] Lengths = [1.4, 2.8, 5.6];
    private static readonly double[] Noises = [0.3, 1.0];
    /// <summary>The spread of the correction a priori: 0.5°, 1° and 2° of slip (radians²).</summary>
    private static readonly double[] Signals = [7.6e-5, 3.0e-4, 1.2e-3];

    private static SparseGp? FitWindows(double[] miss, double[] sens, double[] x, int from, int to, int blocks,
        double length, double noiseVar, double signalVar, int maxInducing)
    {
        const int d = SlipFeatures.Count;
        int row = (blocks + 1) * d, n = to - from;
        var z = ChooseInducing(x, from * (blocks + 1), to * (blocks + 1), Math.Min(maxInducing, n / 3));
        int m = z.Length / d;
        if (m < 2) return null;
        double inv = -0.5 / (length * length);
        double K(ReadOnlySpan<double> a, ReadOnlySpan<double> b)
        {
            double s = 0;
            for (int j = 0; j < d; j++) { double q = a[j] - b[j]; s += q * q; }
            return signalVar * Math.Exp(s * inv);
        }
        var kmm = new double[m * m];
        for (int i = 0; i < m; i++)
            for (int j = 0; j <= i; j++)
                kmm[i * m + j] = kmm[j * m + i] = K(z.AsSpan(i * d, d), z.AsSpan(j * d, d)) + (i == j ? 1e-6 * signalVar : 0);
        // (Kmm + Aᵀ A / σn²) α = −Aᵀ miss / σn², a_w = Σ_b J_b (k(x_b) − k(x_0))
        var bm = (double[])kmm.Clone();
        var c = new double[m];
        var a = new double[m];
        var k0 = new double[m];
        for (int w = from; w < to; w++)
        {
            var xw = x.AsSpan(w * row, row);
            if (!double.IsFinite(miss[w])) continue;
            bool ok = true;
            for (int i = 0; i < m; i++) { k0[i] = K(z.AsSpan(i * d, d), xw[..d]); a[i] = 0; }
            for (int b = 0; b < blocks && ok; b++)
            {
                double jb = sens[w * blocks + b];
                if (!double.IsFinite(jb)) { ok = false; break; }
                var xb = xw.Slice((b + 1) * d, d);
                for (int i = 0; i < m; i++) a[i] += jb * (K(z.AsSpan(i * d, d), xb) - k0[i]);
            }
            if (!ok) continue;
            for (int i = 0; i < m; i++)
            {
                double ai = a[i] / noiseVar;
                c[i] -= ai * miss[w];
                for (int j = 0; j <= i; j++) bm[i * m + j] += ai * a[j];
            }
        }
        for (int i = 0; i < m; i++) for (int j = 0; j < i; j++) bm[j * m + i] = bm[i * m + j];
        var sigma = SpdInverse(bm, m);
        var kmmInv = SpdInverse(kmm, m);
        if (sigma is null || kmmInv is null) return null;
        var alpha = new double[m];
        for (int i = 0; i < m; i++) { double s = 0; for (int j = 0; j < m; j++) s += sigma[i * m + j] * c[j]; alpha[i] = s; }
        var form = new double[m * m];
        for (int i = 0; i < m * m; i++) form[i] = kmmInv[i] - sigma[i];
        foreach (double v in alpha) if (!double.IsFinite(v)) return null;
        return new SparseGp
        {
            Inducing = z, Alpha = alpha, VarianceForm = form, Mean = 0, SignalVar = signalVar, NoiseVar = noiseVar,
            Length = length, Trained = n,
        };
    }

    /// <summary>The inducing points: the conditions furthest from those already chosen, starting with the one nearest the
    /// middle of them all (deterministic; spreads them over every condition seen, rare ones included).</summary>
    private static double[] ChooseInducing(double[] x, int from, int to, int m)
    {
        const int d = SlipFeatures.Count;
        int n = to - from;
        if (m < 2 || n < 2) return [];
        Span<double> centre = stackalloc double[d];
        for (int p = from; p < to; p++) for (int j = 0; j < d; j++) centre[j] += x[p * d + j] / n;
        var dist = new double[n];
        int first = from; double best = double.PositiveInfinity;
        for (int p = from; p < to; p++)
        {
            double s = 0;
            for (int j = 0; j < d; j++) { double q = x[p * d + j] - centre[j]; s += q * q; }
            if (s < best) { best = s; first = p; }
        }
        var z = new double[m * d];
        Array.Fill(dist, double.PositiveInfinity);
        int chosen = first;
        for (int c = 0; c < m; c++)
        {
            for (int j = 0; j < d; j++) z[c * d + j] = x[chosen * d + j];
            int next = -1; double far = -1;
            for (int p = from; p < to; p++)
            {
                double s = 0;
                for (int j = 0; j < d; j++) { double q = x[p * d + j] - x[chosen * d + j]; s += q * q; }
                ref double dp = ref dist[p - from];
                if (s < dp) dp = s;
                if (dp > far) { far = dp; next = p; }
            }
            if (next < 0 || far < 1e-8) { Array.Resize(ref z, (c + 1) * d); break; }
            chosen = next;
        }
        return z;
    }

    /// <summary>The inverse of a symmetric positive definite matrix (Cholesky); null when it is not.</summary>
    internal static double[]? SpdInverse(double[] a, int m)
    {
        var l = new double[m * m];
        for (int i = 0; i < m; i++)
        {
            for (int j = 0; j <= i; j++)
            {
                double s = a[i * m + j];
                for (int k = 0; k < j; k++) s -= l[i * m + k] * l[j * m + k];
                if (i == j)
                {
                    if (!(s > 0)) return null;
                    l[i * m + i] = Math.Sqrt(s);
                }
                else l[i * m + j] = s / l[j * m + j];
            }
        }
        // L⁻¹, then (L⁻¹)ᵀ L⁻¹
        var li = new double[m * m];
        for (int i = 0; i < m; i++)
        {
            li[i * m + i] = 1 / l[i * m + i];
            for (int j = 0; j < i; j++)
            {
                double s = 0;
                for (int k = j; k < i; k++) s -= l[i * m + k] * li[k * m + j];
                li[i * m + j] = s / l[i * m + i];
            }
        }
        var inv = new double[m * m];
        for (int i = 0; i < m; i++)
            for (int j = 0; j <= i; j++)
            {
                double s = 0;
                for (int k = i; k < m; k++) s += li[k * m + i] * li[k * m + j];
                inv[i * m + j] = inv[j * m + i] = s;
            }
        return inv;
    }
}
