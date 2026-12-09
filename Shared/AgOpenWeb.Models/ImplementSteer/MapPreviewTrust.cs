// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

namespace AgOpenWeb.Models.ImplementSteer;

/// <summary>
/// How far the map preview (phase 6) is trusted: the map is read under the tractor at every fix and compared with what
/// the tractor's IMU reads there, both as a slope on the ground (east and north), and the preview is used only as far as
/// the two have agreed over the last <see cref="WindowM"/> metres. The planner adds the IMU's difference from the map to
/// the map's slope ahead (<see cref="PlannerMachine.MapAnchorMetres"/>), so what counts is how much the difference
/// <i>varies</i>, not its size: a map tilted as a whole (its survey, its datum) still gives the slopes ahead right, whichever
/// way the line turns. Trust is earned: none until the map has been checked over <see cref="MinCheckedM"/> metres, full
/// while the difference's spread is at most <see cref="FullTrustDeg"/>, none at <see cref="NoTrustDeg"/> or more, or while
/// the difference itself is over <see cref="MaxOffsetDeg"/> (a map that far off is not this ground). A wrong map (shifted,
/// another field's, a stretch regraded since) is found under the tractor, and the planner falls back to the ground held as
/// it is now (phase 5). A wrong stretch ahead the tractor has not reached yet can't be found: that is the cost of a wrong
/// map, paid where the tractor first meets it (phase 3's check then takes those cells out). Phase 3's live check (<see cref="TerrainMapCheck"/>) still takes the cells
/// out for good; this is the quicker, softer gate.
///
/// <para>Distance is the tractor's own travel, so the trust is the same at any speed and fix rate. Pure state, nothing
/// allocated; one thread (the GPS cycle's in phase 8). Values Simulator-only.</para>
/// </summary>
public sealed class MapPreviewTrust
{
    /// <summary>The metres the difference is averaged over.</summary>
    public const double WindowM = 20;
    /// <summary>The metres the map must have been checked over before it is trusted at all.</summary>
    public const double MinCheckedM = 10;
    /// <summary>The spread of the difference (one standard deviation, degrees) up to which the map is trusted fully, and
    /// from which not at all. Simulator-only values.</summary>
    public const double FullTrustDeg = 0.6, NoTrustDeg = 1.2;
    /// <summary>A mean difference over this, degrees, is not this ground. Simulator-only value.</summary>
    public const double MaxOffsetDeg = 3.0;
    /// <summary>Under this speed the tractor's IMU is not compared (standing, nothing new is learnt).</summary>
    public const double MinSpeed = 0.5;

    private const double Deg = 180.0 / Math.PI;
    private double _meanR, _sqR, _meanP, _sqP, _checked;
    private double _lastE = double.NaN, _lastN;

    /// <summary>The trust now, 0 to 1.</summary>
    public double Trust { get; private set; }
    /// <summary>The difference's spread, degrees, over the window (the larger of its east and north parts).</summary>
    public double SpreadDeg { get; private set; } = double.NaN;
    /// <summary>The difference's mean, degrees, east and north.</summary>
    public double OffsetEastDeg => _meanR;
    public double OffsetNorthDeg => _meanP;
    /// <summary>Metres of the window the map has been checked over.</summary>
    public double CheckedM => _checked;

    public void Reset()
    {
        _meanR = _sqR = _meanP = _sqP = _checked = 0;
        _lastE = double.NaN;
        Trust = 0;
        SpreadDeg = double.NaN;
    }

    /// <summary>One fix: the tractor's rear axle (<paramref name="e"/>, <paramref name="n"/>, the map's frame), its
    /// heading, its IMU roll and pitch (NaN: none), speed and wheelbase (the map is read half way along it, where the
    /// tractor's attitude is).</summary>
    public double Look(TerrainSurface map, double e, double n, double headingRad, double rollDeg, double pitchDeg,
        double speed, double wheelbase)
    {
        double ds = double.IsNaN(_lastE) ? 0 : Math.Sqrt((e - _lastE) * (e - _lastE) + (n - _lastN) * (n - _lastN));
        _lastE = e; _lastN = n;
        if (!(Math.Abs(speed) >= MinSpeed) || !double.IsFinite(rollDeg) || !(ds > 0) || ds > 5) return Trust;
        double me = e + Math.Sin(headingRad) * wheelbase / 2, mn = n + Math.Cos(headingRad) * wheelbase / 2;
        if (!map.TryAttitude(me, mn, headingRad, out var at))
        {
            // no map here: what was checked fades as the tractor goes on
            _checked *= Math.Exp(-ds / WindowM);
            Update();
            return Trust;
        }
        double a = Math.Min(1, ds / WindowM);
        // compared as slopes on the ground (east and north), not as roll and pitch: a map tilted as a whole differs by the
        // same everywhere, which the planner takes out, whichever way the tractor turns
        double p = double.IsFinite(pitchDeg) ? pitchDeg : at.PitchDeg;
        var felt = GroundGradient.FromAttitude(headingRad, rollDeg, p);
        var shown = GroundGradient.FromAttitude(headingRad, at.RollDeg, at.PitchDeg);
        double dr = Math.Atan(felt.East - shown.East) * Deg, dp = Math.Atan(felt.North - shown.North) * Deg;
        if (_checked <= 0) { _meanR = dr; _meanP = dp; _sqR = dr * dr; _sqP = dp * dp; }
        _meanR += (dr - _meanR) * a; _sqR += (dr * dr - _sqR) * a;
        _meanP += (dp - _meanP) * a; _sqP += (dp * dp - _sqP) * a;
        _checked = Math.Min(WindowM, _checked + ds);
        Update();
        return Trust;
    }

    private void Update()
    {
        double sr = Math.Sqrt(Math.Max(0, _sqR - _meanR * _meanR)), sp = Math.Sqrt(Math.Max(0, _sqP - _meanP * _meanP));
        SpreadDeg = Math.Max(sr, sp);
        double t = _checked < MinCheckedM || Math.Abs(_meanR) > MaxOffsetDeg || Math.Abs(_meanP) > MaxOffsetDeg ? 0
            : Math.Clamp((NoTrustDeg - SpreadDeg) / (NoTrustDeg - FullTrustDeg), 0, 1);
        Trust = t;
    }
}
