// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

namespace AgOpenWeb.Models.ImplementSteer;

/// <summary>
/// Builds the <see cref="TerrainSurface"/> from ground points (phase 3 of the plan for steering a passive implement,
/// "Ground ahead"): RTK points only (the caller keeps out the rest), a 1 m grid, each cell's height and slope from a
/// plane fitted to the points within <see cref="FitRadius"/> of its centre.
///
/// <para><b>The fit.</b> Weighted least squares of a plane with one height per source (<see cref="TerrainPoint.Source"/>:
/// an older file and today's passes may sit a few centimetres apart in height and still share their slope), from two
/// kinds of rows: each point's height, and the slope the tractor read standing over it (its roll across its heading, its
/// pitch along it, where it had them). The tractor's reading is what lets a single pass give a cross slope: its points
/// alone lie on a line, and a plane through a line can turn about it. Each row is weighted by
/// exp(−2 d² / r²), d its distance from the cell's centre, nothing past r.</para>
///
/// <para><b>Which radius.</b> <see cref="FitRadius"/> (3 m) first. Too little there (fewer than <see cref="MinPoints"/>
/// heights, or a plane that can still turn): <see cref="MaxReach"/> (6 m). A fit whose heights stray more than
/// <see cref="PoorFitRmsM"/> from it (a terrace ridge across the window): <see cref="NarrowRadius"/> (1.5 m); still poor,
/// the cell is <see cref="TerrainCellState.PoorFit"/>. Nothing within 6 m, or a slope less sure than
/// <see cref="MaxSlopeSigmaDeg"/>: <see cref="TerrainCellState.NoData"/>.</para>
///
/// <para>The numbers marked <i>simulator-only</i> were set on the slide simulator's terrace field and wait for real
/// field logs to be checked.</para>
///
/// <para>Thread: not shared. One thread adds points and builds (the terrain service's worker); the surfaces it builds
/// are read from anywhere. Adding a point allocates only as its cell's list grows.</para>
/// </summary>
public sealed class TerrainSurfaceBuilder
{
    public const double CellSize = 1.0;
    public const double FitRadius = 3.0;
    /// <summary>Simulator-only.</summary>
    public const double NarrowRadius = 1.5;
    public const double MaxReach = 6.0;
    /// <summary>Heights a fit needs. Simulator-only.</summary>
    public const int MinPoints = 4;
    /// <summary>A fit whose heights stray more than this from its plane (root mean square) is poor. Simulator-only.</summary>
    public const double PoorFitRmsM = 0.04;
    /// <summary>A fit the tractor's own slope readings stray more than this from (root mean square, degrees) is poor too: a
    /// terrace ridge between passes a few metres apart bends the ground under each pass, and their heights alone can
    /// still lie near one plane. Simulator-only.</summary>
    public const double PoorFitSlopeRmsDeg = 1.0;
    /// <summary>A slope less sure than this is no data. Simulator-only.</summary>
    public const double MaxSlopeSigmaDeg = 0.6;
    /// <summary>What a point's height is worth against the tractor's slope reading: RTK height noise, and the IMU's.
    /// Simulator-only.</summary>
    public const double HeightSigmaM = 0.02;
    public const double SlopeSigmaDeg = 0.4;
    /// <summary>Sources one fit tells apart; points of others in the window are left out of it.</summary>
    public const int MaxSources = 6;

    private readonly Dictionary<long, List<TerrainPoint>> _buckets = new();
    private readonly HashSet<long> _dirtyTiles = new();
    private Dictionary<long, TerrainSurface.Tile> _tiles = new();
    private int _version;

    /// <summary>Points added so far.</summary>
    public int PointCount { get; private set; }

    /// <summary>Tiles waiting to be built again.</summary>
    public int DirtyTiles => _dirtyTiles.Count;

    public void Add(in TerrainPoint p)
    {
        if (!double.IsFinite(p.E) || !double.IsFinite(p.N) || !double.IsFinite(p.Up)) return;
        int ci = TerrainSurface.CellIndex(p.E), cj = TerrainSurface.CellIndex(p.N);
        long key = TerrainSurface.CellKey(ci, cj);
        if (!_buckets.TryGetValue(key, out var list)) _buckets[key] = list = new List<TerrainPoint>(4);
        list.Add(p);
        PointCount++;
        int reach = (int)Math.Ceiling(MaxReach / CellSize);
        for (int ti = (ci - reach) >> TerrainSurface.TileBits; ti <= (ci + reach) >> TerrainSurface.TileBits; ti++)
            for (int tj = (cj - reach) >> TerrainSurface.TileBits; tj <= (cj + reach) >> TerrainSurface.TileBits; tj++)
                _dirtyTiles.Add(TerrainSurface.CellKey(ti, tj));
    }

    /// <summary>Build the tiles points were added near since the last build, and give the surface: every other tile is
    /// the last build's. <paramref name="notUsed"/>: the cells the live check took out.</summary>
    public TerrainSurface Build(IReadOnlySet<long>? notUsed = null, CancellationToken cancel = default)
    {
        var tiles = new Dictionary<long, TerrainSurface.Tile>(_tiles);
        var done = new List<long>();
        foreach (var key in _dirtyTiles)
        {
            if (cancel.IsCancellationRequested) break;
            var tile = BuildTile((int)(key >> 32), (int)key);
            if (tile.DataCells > 0 || HasAnyPoint(tile)) tiles[key] = tile; else tiles.Remove(key);
            done.Add(key);
        }
        foreach (var k in done) _dirtyTiles.Remove(k);
        _tiles = tiles;
        return new TerrainSurface(tiles, notUsed ?? new HashSet<long>(), ++_version);
    }

    private static bool HasAnyPoint(TerrainSurface.Tile t)
    {
        foreach (var s in t.State) if (s != TerrainCellState.NoData) return true;
        return false;
    }

    private TerrainSurface.Tile BuildTile(int ti, int tj)
    {
        var tile = new TerrainSurface.Tile();
        int e0 = ti << TerrainSurface.TileBits, n0 = tj << TerrainSurface.TileBits;
        var near = Near(e0, n0, TerrainSurface.TileSize);
        if (near.Empty) return tile;
        for (int j = 0; j < TerrainSurface.TileSize; j++)
            for (int i = 0; i < TerrainSurface.TileSize; i++)
            {
                var c = FitCell(e0 + i, n0 + j, near);
                int k = (j << TerrainSurface.TileBits) | i;
                tile.State[k] = c.State;
                tile.Height[k] = (float)c.Height;
                tile.GradE[k] = (float)c.Gradient.East;
                tile.GradN[k] = (float)c.Gradient.North;
                tile.Rms[k] = (float)c.RmsM;
                tile.SlopeSigma[k] = (float)c.SlopeSigmaDeg;
                tile.Radius[k] = (float)c.RadiusM;
                if (c.State == TerrainCellState.Data) tile.DataCells++;
            }
        return tile;
    }

    /// <summary>The cell (<paramref name="ci"/>, <paramref name="cj"/>) fitted from the points added so far.</summary>
    public TerrainCell FitCell(int ci, int cj) => FitCell(ci, cj, Near(ci, cj, 1));

    // The buckets within reach of a block of cells, in an array: a tile's cells look up their points there, not in
    // the dictionary (a cell's fits looked up to 500 buckets each).
    private sealed class Neighbourhood
    {
        public readonly List<TerrainPoint>?[] Lists;
        public readonly int I0, J0, W;
        public bool Empty;
        public Neighbourhood(int i0, int j0, int w) { I0 = i0; J0 = j0; W = w; Lists = new List<TerrainPoint>?[w * w]; }
        public List<TerrainPoint>? At(int bi, int bj) => Lists[(bj - J0) * W + (bi - I0)];
    }

    private Neighbourhood Near(int ci0, int cj0, int size)
    {
        int reach = (int)Math.Ceiling(MaxReach / CellSize);
        var near = new Neighbourhood(ci0 - reach, cj0 - reach, size + 2 * reach);
        bool any = false;
        for (int j = 0; j < near.W; j++)
            for (int i = 0; i < near.W; i++)
                if (_buckets.TryGetValue(TerrainSurface.CellKey(near.I0 + i, near.J0 + j), out var list))
                {
                    near.Lists[j * near.W + i] = list;
                    any = true;
                }
        near.Empty = !any;
        return near;
    }

    private TerrainCell FitCell(int ci, int cj, Neighbourhood near)
    {
        double ce = (ci + 0.5) * CellSize, cn = (cj + 0.5) * CellSize;
        var fit = Fit(ce, cn, FitRadius, near);
        if (!fit.Ok)
        {
            fit = Fit(ce, cn, MaxReach, near);
            if (!fit.Ok) return new TerrainCell(TerrainCellState.NoData, 0, default, 0, 0, 0);
        }
        if (fit.Poor)
        {
            var narrow = Fit(ce, cn, NarrowRadius, near);
            if (narrow.Ok && !narrow.Poor) fit = narrow;
            else return new TerrainCell(TerrainCellState.PoorFit, fit.Height, fit.Gradient, fit.Rms, fit.SigmaDeg, fit.Radius);
        }
        return new TerrainCell(TerrainCellState.Data, fit.Height, fit.Gradient, fit.Rms, fit.SigmaDeg, fit.Radius);
    }

    private readonly record struct PlaneFit(bool Ok, double Height, GroundGradient Gradient, double Rms, double SigmaDeg,
        double Radius, double SlopeRmsDeg)
    {
        public bool Poor => Rms > PoorFitRmsM || SlopeRmsDeg > PoorFitSlopeRmsDeg;
    }

    private PlaneFit Fit(double ce, double cn, double radius, Neighbourhood near)
    {
        const int maxN = 2 + MaxSources;
        Span<double> a = stackalloc double[maxN * maxN];
        Span<double> rhs = stackalloc double[maxN];
        Span<byte> sources = stackalloc byte[MaxSources];
        a.Clear(); rhs.Clear();
        int nSources = 0, heights = 0;
        double z0 = double.NaN;
        double wh = 1 / (HeightSigmaM * HeightSigmaM);
        double ss = SlopeSigmaDeg * Math.PI / 180;
        double ws = 1 / (ss * ss);
        double r2 = radius * radius;
        int ci = TerrainSurface.CellIndex(ce), cj = TerrainSurface.CellIndex(cn);
        int reach = (int)Math.Ceiling(radius / CellSize);
        int n = 0; // unknowns in use: 2 + sources
        for (int pass = 0; pass < 2; pass++)
        {
            // pass 0 finds the sources (so the matrix's size is known), pass 1 adds the rows
            if (pass == 1)
            {
                if (heights < MinPoints || nSources == 0) return default;
                n = 2 + nSources;
            }
            for (int bj = cj - reach; bj <= cj + reach; bj++)
                for (int bi = ci - reach; bi <= ci + reach; bi++)
                {
                    if (near.At(bi, bj) is not { } list) continue;
                    foreach (var p in list)
                    {
                        double dx = p.E - ce, dy = p.N - cn;
                        double d2 = dx * dx + dy * dy;
                        if (d2 > r2) continue;
                        int s = sources[..nSources].IndexOf(p.Source);
                        if (pass == 0)
                        {
                            if (s < 0)
                            {
                                if (nSources == MaxSources) continue;
                                sources[nSources++] = p.Source;
                            }
                            heights++;
                            if (double.IsNaN(z0)) z0 = p.Up;
                            continue;
                        }
                        if (s < 0) continue;
                        double g = Math.Exp(-2 * d2 / r2);
                        // the height row: b dx + c dy + a_s = z
                        AddRow(a, rhs, n, dx, dy, 2 + s, p.Up - z0, g * wh);
                        double sin = Math.Sin(p.HeadingRad), cos = Math.Cos(p.HeadingRad);
                        if (double.IsFinite(p.HeadingRad) && double.IsFinite(p.RollDeg) && Math.Abs(p.RollDeg) < 45)
                            AddRow(a, rhs, n, cos, -sin, -1, -Math.Tan(p.RollDeg * Math.PI / 180), g * ws);   // g·right = −tan roll
                        if (double.IsFinite(p.HeadingRad) && double.IsFinite(p.PitchDeg) && Math.Abs(p.PitchDeg) < 45)
                            AddRow(a, rhs, n, sin, cos, -1, Math.Tan(p.PitchDeg * Math.PI / 180), g * ws);    // g·forward = tan pitch
                    }
                }
        }

        // Cholesky of the normal matrix, then the plane and the slope's variances
        Span<double> l = stackalloc double[maxN * maxN];
        l.Clear();
        for (int i = 0; i < n; i++)
            for (int j = 0; j <= i; j++)
            {
                double sum = a[i * n + j];
                for (int k = 0; k < j; k++) sum -= l[i * n + k] * l[j * n + k];
                if (i == j)
                {
                    if (sum <= 1e-9 * Math.Max(1, a[i * n + i])) return default;   // a plane that can still turn
                    l[i * n + i] = Math.Sqrt(sum);
                }
                else l[i * n + j] = sum / l[j * n + j];
            }
        Span<double> x = stackalloc double[maxN];
        Solve(l, n, rhs, x);
        Span<double> unit = stackalloc double[maxN];
        Span<double> col = stackalloc double[maxN];
        unit.Clear(); unit[0] = 1; Solve(l, n, unit, col);
        double varB = col[0];
        unit.Clear(); unit[1] = 1; Solve(l, n, unit, col);
        double varC = col[1];
        double sigmaDeg = Math.Sqrt(Math.Max(0, varB + varC)) * 180 / Math.PI;
        if (sigmaDeg > MaxSlopeSigmaDeg) return default;

        // the heights' residual, and the newest source's height at the centre
        double sw = 0, swr = 0, sws = 0, swsr = 0;
        int newest = 0;
        for (int s = 1; s < nSources; s++) if (sources[s] > sources[newest]) newest = s;
        for (int bj = cj - reach; bj <= cj + reach; bj++)
            for (int bi = ci - reach; bi <= ci + reach; bi++)
            {
                if (near.At(bi, bj) is not { } list) continue;
                foreach (var p in list)
                {
                    double dx = p.E - ce, dy = p.N - cn;
                    double d2 = dx * dx + dy * dy;
                    if (d2 > r2) continue;
                    int s = sources[..nSources].IndexOf(p.Source);
                    if (s < 0) continue;
                    double g = Math.Exp(-2 * d2 / r2);
                    double res = p.Up - z0 - (x[0] * dx + x[1] * dy + x[2 + s]);
                    sw += g; swr += g * res * res;
                    if (!double.IsFinite(p.HeadingRad)) continue;
                    double sin = Math.Sin(p.HeadingRad), cos = Math.Cos(p.HeadingRad);
                    if (double.IsFinite(p.RollDeg) && Math.Abs(p.RollDeg) < 45)
                    {
                        double r = Math.Atan(-(x[0] * cos - x[1] * sin)) * 180 / Math.PI - p.RollDeg;
                        sws += g; swsr += g * r * r;
                    }
                    if (double.IsFinite(p.PitchDeg) && Math.Abs(p.PitchDeg) < 45)
                    {
                        double r = Math.Atan(x[0] * sin + x[1] * cos) * 180 / Math.PI - p.PitchDeg;
                        sws += g; swsr += g * r * r;
                    }
                }
            }
        double rms = sw > 0 ? Math.Sqrt(swr / sw) : 0;
        double slopeRms = sws > 0 ? Math.Sqrt(swsr / sws) : 0;
        return new PlaneFit(true, z0 + x[2 + newest], new GroundGradient(x[0], x[1]), rms, sigmaDeg, radius, slopeRms);
    }

    /// <summary>Adds w · row rowᵀ to the normal matrix and w · row · target to the right side, the row being
    /// (<paramref name="r0"/>, <paramref name="r1"/>) on the slope and 1 at <paramref name="one"/> (none: −1).</summary>
    private static void AddRow(Span<double> a, Span<double> rhs, int n, double r0, double r1, int one, double target, double w)
    {
        a[0] += w * r0 * r0; a[1] += w * r0 * r1; a[n] += w * r1 * r0; a[n + 1] += w * r1 * r1;
        rhs[0] += w * r0 * target; rhs[1] += w * r1 * target;
        if (one < 0) return;
        a[one] += w * r0; a[n + one] += w * r1;
        a[one * n] += w * r0; a[one * n + 1] += w * r1;
        a[one * n + one] += w;
        rhs[one] += w * target;
    }

    private static void Solve(ReadOnlySpan<double> l, int n, ReadOnlySpan<double> b, Span<double> x)
    {
        Span<double> y = stackalloc double[n];
        for (int i = 0; i < n; i++)
        {
            double s = b[i];
            for (int k = 0; k < i; k++) s -= l[i * n + k] * y[k];
            y[i] = s / l[i * n + i];
        }
        for (int i = n - 1; i >= 0; i--)
        {
            double s = y[i];
            for (int k = i + 1; k < n; k++) s -= l[k * n + i] * x[k];
            x[i] = s / l[i * n + i];
        }
    }
}
