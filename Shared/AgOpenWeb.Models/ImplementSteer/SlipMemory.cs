// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using System.Collections.Generic;

namespace AgOpenWeb.Models.ImplementSteer;

/// <summary>
/// The ground's memory (phase 7, learning on the job): at each place the tractor has driven, how much more its rear axle
/// slid than physics says, kept as the way the ground pushed it (a vector on the field's plane: the extra slip times the
/// tractor's right). A sandy spot, a soft patch or a wet hollow is the same place for every body: the tractor feels it
/// as it crosses it (<see cref="TractorSlipReader"/>), the implement comes to it a hitch length later, and the next pass
/// beside it crosses it again. Kept as a push on the field, a pass the other way reads it with its own right: the ground
/// pushing downhill pushes the other way against a tractor going the other way.
///
/// <para>Soil changes from day to day and from year to year (rain, tillage, a dry spring), so nothing here is taken as
/// lasting: a cell's mean follows its newer readings most, and a cell not driven over fades towards nothing with its
/// age (<see cref="HalfLifeHours"/>); readings older than <see cref="ForgetAfterHours"/> are not read at all. Within a
/// morning's work the ground is as it was read; the next day, after a night's rain perhaps, starts from what the
/// tractor feels then.</para>
///
/// <para>Cells of <see cref="CellM"/> metres, kept in tiles made the first time a tile is driven over (32 m square: a
/// tile made every few hundred metres of new ground, nothing allocated otherwise). One thread: its owner's.</para>
/// </summary>
public sealed class SlipMemory
{
    /// <summary>The cell's side, metres.</summary>
    public const double CellM = 1.0;
    private const int TileCells = 32;
    /// <summary>A cell's mean weighs a new reading at least 1 / this.</summary>
    public const int MaxWeight = 8;
    /// <summary>A cell is read from readings at most this far (metres) when it has none of its own: the pass beside.</summary>
    public const double ReachM = 4.0;
    /// <summary>The extra slip is held to this (radians, 6°).</summary>
    public const double MaxSlip = 0.105;
    /// <summary>A reading's weight halves every this many hours after it was taken: a day's work holds, but a night's
    /// rain can change the ground completely (T, 8 Dec 2026: "it shouldn't carry much weight after more than a
    /// day").</summary>
    public const double HalfLifeHours = 6;
    /// <summary>Readings older than this are not read at all: the next day starts from what the tractor feels then.</summary>
    public const double ForgetAfterHours = 20;

    /// <summary>The reading's own noise (radians): an extra slip under it is read as none, and over it less by it, so
    /// the memory says something only where the ground really did push.</summary>
    public double NoiseFloor { get; set; } = 0.0026;

    private double Floor(double x) => Math.Abs(x) <= NoiseFloor ? 0 : x - Math.Sign(x) * NoiseFloor;

    private sealed class Tile
    {
        public readonly float[] E = new float[TileCells * TileCells], N = new float[TileCells * TileCells];
        public readonly ushort[] Count = new ushort[TileCells * TileCells];
        public readonly double[] First = new double[TileCells * TileCells], Last = new double[TileCells * TileCells];
    }

    private readonly Dictionary<long, Tile> _tiles = new();

    /// <summary>The readings taken.</summary>
    public int Readings { get; private set; }

    public void Clear()
    {
        _tiles.Clear();
        Readings = 0;
    }

    private static long Key(int tx, int ty) => ((long)tx << 32) ^ (uint)ty;

    private Tile? TileAt(int cx, int cy, bool make, out int index)
    {
        int tx = FloorDiv(cx, TileCells), ty = FloorDiv(cy, TileCells);
        index = (cy - ty * TileCells) * TileCells + (cx - tx * TileCells);
        long k = Key(tx, ty);
        if (_tiles.TryGetValue(k, out var t)) return t;
        if (!make) return null;
        t = new Tile();
        _tiles[k] = t;
        return t;
    }

    private static int FloorDiv(int a, int b) => a >= 0 ? a / b : -((-a + b - 1) / b);
    private static int Cell(double x) => (int)Math.Floor(x / CellM);

    /// <summary>A reading: at (<paramref name="e"/>, <paramref name="n"/>) the tractor heading
    /// <paramref name="headingRad"/> slid <paramref name="extraSlip"/> radians more than physics (+ right), at
    /// <paramref name="t"/> seconds.</summary>
    public void Add(double e, double n, double headingRad, double extraSlip, double t)
    {
        if (!double.IsFinite(e) || !double.IsFinite(n) || !double.IsFinite(extraSlip) || !double.IsFinite(headingRad)
            || !double.IsFinite(t)) return;
        extraSlip = Math.Clamp(extraSlip, -MaxSlip, MaxSlip);
        double pe = extraSlip * Math.Cos(headingRad), pn = -extraSlip * Math.Sin(headingRad);
        var tile = TileAt(Cell(e), Cell(n), make: true, out int i)!;
        int c = tile.Count[i];
        // an old reading counts as fewer: a cell last read days ago is mostly read again
        if (c > 0) c = (int)Math.Round(c * Fade(t - tile.Last[i]));
        double w = 1.0 / Math.Min(c + 1, MaxWeight);
        tile.E[i] = (float)(tile.E[i] + (pe - tile.E[i]) * w);
        tile.N[i] = (float)(tile.N[i] + (pn - tile.N[i]) * w);
        if (c == 0) tile.First[i] = t;
        tile.Count[i] = (ushort)Math.Min(ushort.MaxValue, c + 1);
        tile.Last[i] = t;
        Readings++;
    }

    /// <summary>How much a reading <paramref name="ageSeconds"/> old still counts (1 new, 0 forgotten).</summary>
    public static double Fade(double ageSeconds)
    {
        double h = Math.Max(0, ageSeconds) / 3600;
        return h > ForgetAfterHours ? 0 : Math.Pow(0.5, h / HalfLifeHours);
    }

    /// <summary>The extra slip at (<paramref name="e"/>, <paramref name="n"/>) for a body heading
    /// <paramref name="headingRad"/> (radians, + right), at <paramref name="now"/>: the cell's own, else the readings
    /// within <paramref name="reachM"/> weighed by how near; faded with their age. False where none is near. Cells
    /// first read after <paramref name="firstReadBefore"/> are left out: the ground ahead of the tractor is read from
    /// earlier passes only, never from the cells it has just left (they say how it slides now, which its live bias
    /// already has).</summary>
    public bool TryRead(double e, double n, double headingRad, double now, out double extraSlip, double reachM = ReachM,
        double firstReadBefore = double.PositiveInfinity)
    {
        extraSlip = 0;
        if (_tiles.Count == 0 || !double.IsFinite(e) || !double.IsFinite(n)) return false;
        int cx = Cell(e), cy = Cell(n);
        double re = Math.Cos(headingRad), rn = -Math.Sin(headingRad);
        var t = TileAt(cx, cy, make: false, out int i);
        if (t is not null && t.Count[i] > 0 && t.First[i] < firstReadBefore)
        {
            double f = Fade(now - t.Last[i]);
            if (f > 0) { extraSlip = Floor(f * (t.E[i] * re + t.N[i] * rn)); return true; }
        }
        int r = (int)Math.Ceiling(reachM / CellM);
        double sum = 0, wsum = 0, reach2 = reachM * reachM;
        for (int dy = -r; dy <= r; dy++)
            for (int dx = -r; dx <= r; dx++)
            {
                double d2 = (dx * dx + dy * dy) * CellM * CellM;
                if (d2 > reach2 || d2 == 0) continue;
                var tt = TileAt(cx + dx, cy + dy, make: false, out int j);
                if (tt is null || tt.Count[j] == 0 || !(tt.First[j] < firstReadBefore)) continue;
                double f = Fade(now - tt.Last[j]);
                if (f <= 0) continue;
                double w = 1 / d2;
                sum += w * f * (tt.E[j] * re + tt.N[j] * rn); wsum += w;
            }
        if (!(wsum > 0)) return false;
        extraSlip = Floor(sum / wsum);
        return true;
    }
}
