// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

namespace AgOpenWeb.Models.ImplementSteer;

/// <summary>One point of the ground: where it is (field plane metres), its height, and what the tractor standing over it
/// read (its heading, roll and pitch; NaN where there was no reading, as an older elevation row's pitch).</summary>
/// <param name="Source">Which set of points it came from (an older file, today's passes): each source gets a height of
/// its own in a fit, so two sets a few centimetres apart in height (another base station, another year's tillage) share
/// their slope without spoiling it.</param>
public readonly record struct TerrainPoint(
    double E, double N, double Up, double HeadingRad, double RollDeg, double PitchDeg, byte Source);

/// <summary>What a cell of the surface holds.</summary>
public enum TerrainCellState : byte
{
    /// <summary>Nothing logged within <see cref="TerrainSurfaceBuilder.MaxReach"/>, or too little to fit a plane.</summary>
    NoData = 0,
    /// <summary>A plane fitted, good enough to use.</summary>
    Data = 1,
    /// <summary>Points there, but no plane fits them well (a terrace ridge too sharp for even the narrow fit).</summary>
    PoorFit = 2,
    /// <summary>Fitted, but the live check found it disagreeing with the tractor's IMU there: not used.</summary>
    NotUsed = 3,
}

/// <summary>A cell of the surface as read.</summary>
/// <param name="Height">The ground's height at the cell's centre (the newest source's), metres.</param>
/// <param name="Gradient">How the ground rises there.</param>
/// <param name="RmsM">The fit's height residual, metres (root mean square of the points it used).</param>
/// <param name="SlopeSigmaDeg">How sure the slope is, degrees (one standard deviation, from the fit).</param>
/// <param name="RadiusM">The radius the fit took its points from (3 m, 1.5 m narrow on a terrace ridge, 6 m sparse).</param>
public readonly record struct TerrainCell(
    TerrainCellState State, double Height, GroundGradient Gradient, double RmsM, double SlopeSigmaDeg, double RadiusM);

/// <summary>The ground at a point read for a heading: what a body there reads (<see cref="GroundGradient"/>).</summary>
public readonly record struct GroundAttitude(double Height, double RollDeg, double PitchDeg, double SlopeSigmaDeg);

/// <summary>
/// The terrain surface: the field's ground on a 1 m grid, each cell a plane fitted to the logged ground points round it
/// (<see cref="TerrainSurfaceBuilder"/>). A snapshot: never changed once built, so any thread may read it while the next
/// one is built; reading allocates nothing. The cells are kept in tiles of 32 × 32, and a new snapshot shares every tile
/// it did not rebuild with the one before.
///
/// <para>A cell the live check found disagreeing with the tractor's IMU (<see cref="TerrainMapCheck"/>) reads as
/// <see cref="TerrainCellState.NotUsed"/>: the set is carried by the snapshot, made again only when the check adds to
/// it.</para>
/// </summary>
public sealed class TerrainSurface
{
    public const int TileBits = 5;
    public const int TileSize = 1 << TileBits;
    internal const int TileMask = TileSize - 1;

    /// <summary>The cells of one tile, row by row (north index × 32 + east index).</summary>
    internal sealed class Tile
    {
        public readonly TerrainCellState[] State = new TerrainCellState[TileSize * TileSize];
        public readonly float[] Height = new float[TileSize * TileSize];
        public readonly float[] GradE = new float[TileSize * TileSize];
        public readonly float[] GradN = new float[TileSize * TileSize];
        public readonly float[] Rms = new float[TileSize * TileSize];
        public readonly float[] SlopeSigma = new float[TileSize * TileSize];
        public readonly float[] Radius = new float[TileSize * TileSize];
        public int DataCells;
    }

    internal readonly IReadOnlyDictionary<long, Tile> Tiles;
    private readonly IReadOnlySet<long> _notUsed;

    public static readonly TerrainSurface Empty = new(new Dictionary<long, Tile>(), new HashSet<long>(), 0);

    internal TerrainSurface(IReadOnlyDictionary<long, Tile> tiles, IReadOnlySet<long> notUsed, int version)
    {
        Tiles = tiles;
        _notUsed = notUsed;
        Version = version;
        int n = 0;
        foreach (var t in tiles.Values) n += t.DataCells;
        DataCells = n;
    }

    /// <summary>Counts up with every build: a reader can tell a new snapshot.</summary>
    public int Version { get; }

    /// <summary>Cells with a plane fitted (those the live check took out still counted).</summary>
    public int DataCells { get; }

    /// <summary>Cells the live check took out.</summary>
    public int NotUsedCells => _notUsed.Count;

    /// <summary>The same cells with another set taken out by the live check.</summary>
    public TerrainSurface WithNotUsed(IReadOnlySet<long> notUsed) => new(Tiles, notUsed, Version);

    public static int CellIndex(double metres) => (int)Math.Floor(metres / TerrainSurfaceBuilder.CellSize);

    public static long CellKey(int e, int n) => ((long)e << 32) | (uint)n;

    internal static long TileKey(int e, int n) => CellKey(e >> TileBits, n >> TileBits);

    /// <summary>The cell the point (<paramref name="e"/>, <paramref name="n"/>) lies in, whatever its state.</summary>
    public TerrainCell CellAt(double e, double n)
    {
        int ci = CellIndex(e), cj = CellIndex(n);
        if (!Tiles.TryGetValue(TileKey(ci, cj), out var tile)) return default;
        int k = ((cj & TileMask) << TileBits) | (ci & TileMask);
        var state = tile.State[k];
        if (state == TerrainCellState.Data && _notUsed.Count > 0 && _notUsed.Contains(CellKey(ci, cj)))
            state = TerrainCellState.NotUsed;
        return new TerrainCell(state, tile.Height[k], new GroundGradient(tile.GradE[k], tile.GradN[k]),
            tile.Rms[k], tile.SlopeSigma[k], tile.Radius[k]);
    }

    /// <summary>The cell at the point when it is to be used (<see cref="TerrainCellState.Data"/>).</summary>
    public bool TryRead(double e, double n, out TerrainCell cell)
    {
        cell = CellAt(e, n);
        return cell.State == TerrainCellState.Data;
    }

    /// <summary>What a body heading <paramref name="headingRad"/> at the point would read of the ground: its height, roll
    /// (the cross slope, + falling to the right) and pitch (the grade, + uphill ahead). False where the map has no data
    /// or is not used.</summary>
    public bool TryAttitude(double e, double n, double headingRad, out GroundAttitude attitude)
    {
        if (!TryRead(e, n, out var c)) { attitude = default; return false; }
        attitude = new GroundAttitude(c.Height, c.Gradient.RollDeg(headingRad), c.Gradient.PitchDeg(headingRad), c.SlopeSigmaDeg);
        return true;
    }
}
