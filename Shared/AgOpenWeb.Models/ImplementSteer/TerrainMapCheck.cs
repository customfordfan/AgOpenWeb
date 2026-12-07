// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

namespace AgOpenWeb.Models.ImplementSteer;

/// <summary>What one look of the live check found.</summary>
public enum TerrainCheckOutcome : byte
{
    /// <summary>Not looked at: too slow, no roll reading, or no map there.</summary>
    NotChecked,
    Agrees,
    /// <summary>Disagrees, not yet for long enough.</summary>
    Disagrees,
    /// <summary>Disagrees for long enough: the cells along the way are to be taken out of the map.</summary>
    TakeOut,
}

/// <summary>
/// The live check of the map (phase 3, "Checked live"): where the map's slope under the tractor disagrees with the
/// tractor's own roll or pitch by more than <see cref="MaxDiffDeg"/> for <see cref="Seconds"/> running, the map there is
/// not used. Every cell within <see cref="MarkRadiusM"/> of where the tractor was through the spell is taken out, and
/// while the disagreement goes on, those it goes on over too. Agreement, no reading or no map ends a spell.
///
/// <para>Time is the caller's (the receivers' own, or the motion clock's), never an assumed fix rate. The map read must
/// not hold the points the tractor is laying now, or it would only be checked against itself: the terrain service lets
/// today's points into the map only some seconds after they are logged.</para>
///
/// <para>Thread: not shared; one caller (the GPS cycle). The positions of a spell are kept in one array made with it;
/// a look allocates nothing, a take-out adds to the caller's set.</para>
/// </summary>
public sealed class TerrainMapCheck
{
    /// <summary>Simulator-only.</summary>
    public const double MaxDiffDeg = 2.0;
    /// <summary>Simulator-only.</summary>
    public const double Seconds = 3.0;
    public const double MarkRadiusM = 3.0;
    public const double MinSpeed = 1.0;

    private readonly (double E, double N)[] _spell = new (double, double)[4096];
    private int _spellCount, _spellHead = -1;
    private double _spellStart = double.NaN;
    private bool _takingOut;

    /// <summary>The last look's difference, degrees (NaN when not looked at).</summary>
    public double LastDiffDeg { get; private set; } = double.NaN;
    /// <summary>The last look's map roll and pitch, as read for the tractor's heading.</summary>
    public double LastMapRollDeg { get; private set; } = double.NaN;
    public double LastMapPitchDeg { get; private set; } = double.NaN;
    /// <summary>How long the spell has lasted, seconds (0 with none).</summary>
    public double SpellSeconds { get; private set; }
    /// <summary>Spells that took cells out.</summary>
    public int TakeOuts { get; private set; }

    public void Reset()
    {
        _spellCount = 0; _spellHead = -1; _spellStart = double.NaN; _takingOut = false; SpellSeconds = 0;
    }

    /// <summary>One fix: the ground under the tractor (<paramref name="e"/>, <paramref name="n"/>, the map's frame), its
    /// heading, its roll and pitch (NaN: no reading) and speed, at <paramref name="timeS"/> seconds. Cells to take out
    /// are added to <paramref name="takeOut"/> when the outcome is <see cref="TerrainCheckOutcome.TakeOut"/>.</summary>
    public TerrainCheckOutcome Look(TerrainSurface map, double timeS, double e, double n, double headingRad,
        double rollDeg, double pitchDeg, double speed, ISet<long> takeOut)
    {
        LastDiffDeg = LastMapRollDeg = LastMapPitchDeg = double.NaN;
        if (!(Math.Abs(speed) >= MinSpeed) || !double.IsFinite(rollDeg) || !double.IsFinite(timeS)
            || !map.TryAttitude(e, n, headingRad, out var at))
        {
            Reset();
            return TerrainCheckOutcome.NotChecked;
        }
        LastMapRollDeg = at.RollDeg; LastMapPitchDeg = at.PitchDeg;
        double diff = Math.Abs(at.RollDeg - rollDeg);
        if (double.IsFinite(pitchDeg)) diff = Math.Max(diff, Math.Abs(at.PitchDeg - pitchDeg));
        LastDiffDeg = diff;
        if (diff <= MaxDiffDeg)
        {
            Reset();
            return TerrainCheckOutcome.Agrees;
        }
        if (double.IsNaN(_spellStart)) _spellStart = timeS;
        SpellSeconds = timeS - _spellStart;
        _spellHead = (_spellHead + 1) % _spell.Length;
        _spell[_spellHead] = (e, n);
        if (_spellCount < _spell.Length) _spellCount++;
        if (_takingOut)
        {
            Mark(e, n, takeOut);
            return TerrainCheckOutcome.TakeOut;
        }
        if (SpellSeconds < Seconds) return TerrainCheckOutcome.Disagrees;
        _takingOut = true;
        TakeOuts++;
        for (int i = 0; i < _spellCount; i++)
        {
            var (pe, pn) = _spell[(_spellHead - i + _spell.Length) % _spell.Length];
            Mark(pe, pn, takeOut);
        }
        return TerrainCheckOutcome.TakeOut;
    }

    private static void Mark(double e, double n, ISet<long> into)
    {
        int r = (int)Math.Ceiling(MarkRadiusM / TerrainSurfaceBuilder.CellSize);
        int ci = TerrainSurface.CellIndex(e), cj = TerrainSurface.CellIndex(n);
        double r2 = MarkRadiusM * MarkRadiusM;
        for (int j = cj - r; j <= cj + r; j++)
            for (int i = ci - r; i <= ci + r; i++)
            {
                double de = (i + 0.5) * TerrainSurfaceBuilder.CellSize - e, dn = (j + 0.5) * TerrainSurfaceBuilder.CellSize - n;
                if (de * de + dn * dn <= r2) into.Add(TerrainSurface.CellKey(i, j));
            }
    }
}
