// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;

namespace AgOpenWeb.Models.ImplementSteer;

/// <summary>
/// The target path ahead, as the planner reads it (the plan's "read ahead"): a point every <see cref="Spacing"/> metres
/// along it, from behind the implement to past the horizon and the look-ahead, each with the path's heading, its
/// curvature, and the roll the tractor read where it drove over that point (the tractor-track preview,
/// <see cref="TakeRollFrom"/>; NaN where it has not been). Filled by its caller every fix from the line steered, then
/// read by the planner. Fixed capacity, nothing allocated after it is made; one thread (its caller's).
/// </summary>
public sealed class LinePreview
{
    /// <summary>The metres between two points (the plan's 0.5 m).</summary>
    public const double Spacing = 0.5;

    private readonly double[] _e, _n, _h, _k, _roll, _gE, _gN, _memory, _learned, _target, _targetH;
    private readonly double[] _fx = new double[SlipFeatures.Count];
    private int _count;

    public LinePreview(int capacity = 400)
    {
        _e = new double[capacity]; _n = new double[capacity]; _h = new double[capacity];
        _k = new double[capacity]; _roll = new double[capacity];
        _gE = new double[capacity]; _gN = new double[capacity]; _memory = new double[capacity];
        _learned = new double[capacity];
        _target = new double[capacity]; _targetH = new double[capacity];
    }

    /// <summary>Points with the ground's slope from the map (<see cref="TakeGroundFrom"/>).</summary>
    public int GroundPoints { get; private set; }

    public int Capacity => _e.Length;
    public int Count => _count;
    /// <summary>The path's station of the first point, metres (the caller's own measure along the line).</summary>
    public double Start { get; private set; }
    public double End => Start + (_count - 1) * Spacing;

    /// <summary>Starts again at <paramref name="startStation"/>.</summary>
    public void Clear(double startStation)
    {
        _count = 0;
        GroundPoints = 0;
        MemoryPoints = 0;
        LearnedPoints = 0;
        HasTarget = false;
        Start = startStation;
        Anchor = startStation;
    }

    /// <summary>The station the rear axle was at when the preview was filled (its start when nobody said): where a walk
    /// along the preview for a point near the tractor starts. Started at the preview's start, the walk could stop on
    /// the other leg of a U-turn, which runs back beside the first.</summary>
    public double Anchor { get; set; }

    /// <summary>The segment at <see cref="Anchor"/>, as a starting hint for <see cref="Project"/>.</summary>
    public int AnchorHint => HintAt(Anchor);

    /// <summary>The next point, <see cref="Spacing"/> on from the last: east, north, heading (radians, 0 north,
    /// clockwise), curvature (1/m, + a bend to the right). False when full.</summary>
    public bool Add(double e, double n, double headingRad, double curvature)
    {
        if (_count >= _e.Length) return false;
        _e[_count] = e; _n[_count] = n; _h[_count] = headingRad; _k[_count] = curvature; _roll[_count] = double.NaN;
        _gE[_count] = double.NaN; _gN[_count] = double.NaN; _memory[_count] = double.NaN;
        _learned[_count] = 0;
        _target[_count] = 0; _targetH[_count] = 0;
        _count++;
        return true;
    }

    public double E(int i) => _e[i];
    public double N(int i) => _n[i];
    public double Heading(int i) => _h[i];
    public double Curvature(int i) => _k[i];
    /// <summary>The roll the tractor read over point <paramref name="i"/>, turned to the path's heading (degrees, + right
    /// side down); NaN where it has not been.</summary>
    public double Roll(int i) => _roll[i];

    /// <summary>The tractor-track preview: each point within <see cref="BorrowedRoll.MaxFromTrackM"/> of the tractor's
    /// track gets the roll the tractor read there. The ground the tractor has just driven is the ground the implement
    /// comes to: a hitch length of preview, from the first metre of the first pass.</summary>
    public void TakeRollFrom(TractorTrack track)
    {
        for (int i = 0; i < _count; i++)
            _roll[i] = BorrowedRoll.TryAt(track, _e[i], _n[i], _h[i], out var r) && r.IsNear ? r.RollDeg : double.NaN;
    }

    /// <summary>The ground's memory along the line (phase 7): each point gets <paramref name="memory"/>'s extra slip
    /// there for a body heading along the line (<see cref="SlipMemory.TryRead"/>); NaN where it has none. Past
    /// <paramref name="tractorStation"/> (the ground the tractor has not reached) only from cells first read before
    /// <paramref name="earlierThan"/>: earlier passes.</summary>
    public void TakeMemoryFrom(SlipMemory memory, double tractorStation, double now, double earlierThan)
    {
        MemoryPoints = 0;
        for (int i = 0; i < _count; i++)
        {
            double before = Start + i * Spacing > tractorStation ? earlierThan : double.PositiveInfinity;
            if (memory.TryRead(_e[i], _n[i], _h[i], now, out double l, SlipMemory.ReachM, before)) { _memory[i] = l; MemoryPoints++; }
            else _memory[i] = double.NaN;
        }
    }

    /// <summary>Points with the ground's memory (<see cref="MemoryAt"/>).</summary>
    public int MemoryPoints { get; private set; }

    /// <summary>The ground's memory at <paramref name="station"/> (phase 7, <see cref="SlipMemory"/>): the extra slip a
    /// body heading along the line gets there, radians; NaN where it is not known.</summary>
    public double MemoryAt(double station)
    {
        if (_count == 0) return double.NaN;
        int i = (int)Math.Round((station - Start) / Spacing);
        return i < 0 || i >= _count ? double.NaN : _memory[i];
    }

    /// <summary>Points where the stronger learning changes the implement's live bias (<see cref="LearnedAt"/>).</summary>
    public int LearnedPoints { get; private set; }

    /// <summary>How far ahead of the implement the stronger learning is read: the seconds of travel it learned over (its
    /// replays are 2 s) and a little more, never more than <see cref="LearnedReachM"/> metres; past it the plan is phase
    /// 7's. Read over the whole horizon the planner leaned on what the model had never been scored on: the terrace curve's
    /// tow-between seeder steered 1.2 cm worse (p95) than phase 7, read over 2.5 s 0.3 cm (Simulator-only value).</summary>
    public const double LearnedReachSeconds = 2.5;
    public const double LearnedReachM = 60;

    /// <summary>The stronger learning's change of the implement's live bias at <paramref name="station"/> (phase 11): 0
    /// where it says nothing.</summary>
    public double LearnedAt(double station)
    {
        if (_count == 0 || LearnedPoints == 0) return 0;
        int i = (int)Math.Round((station - Start) / Spacing);
        return i < 0 || i >= _count ? 0 : _learned[i];
    }

    public void ClearLearned()
    {
        if (LearnedPoints == 0) return;
        Array.Clear(_learned, 0, _count);
        LearnedPoints = 0;
    }

    /// <summary>
    /// The stronger learning along the line (phase 11, <see cref="LearnedSlip"/>): each point from the implement's on
    /// gets the change of the implement's live bias the model in use gives from the conditions where the implement is now
    /// to those when it is there, where it is used. The conditions there: the roll the tractor read over the point (else
    /// the implement's now behind the tractor, the tractor's ahead of it), the pitch and the speed and η as now, the
    /// roll's change from the roll read along the line, and the curve the line has a tractor's length ahead of the point
    /// (where the tractor is while the implement is there).
    /// </summary>
    public void TakeLearnedFrom(LearnedSlip slip, double implementStation, double tractorStation, double implementRollDeg,
        double tractorRollDeg, double pitchDeg, double speed, double eta)
    {
        ClearLearned();
        if (slip.InUse is not { } g || _count == 0) return;
        double lead = Math.Max(0, tractorStation - implementStation);
        int from = Math.Max(0, (int)Math.Floor((implementStation - Start) / Spacing));
        double reach = Math.Min(LearnedReachM, Math.Max(1, double.IsFinite(speed) ? speed : 0) * LearnedReachSeconds);
        int to = Math.Min(_count - 1, (int)Math.Ceiling((implementStation + reach - Start) / Spacing));
        if (from > to) return;
        Features(from, lead, tractorStation, implementRollDeg, tractorRollDeg, pitchDeg, speed, eta);
        double refMean = g.Predict(_fx, out _);
        int n = 0;
        for (int i = from; i <= to; i++)
        {
            Features(i, lead, tractorStation, implementRollDeg, tractorRollDeg, pitchDeg, speed, eta);
            double d = slip.UsedChange(_fx, refMean);
            _learned[i] = d;
            if (d != 0) n++;
        }
        LearnedPoints = n;
    }

    /// <summary>The part of the field (<see cref="SlipFeatures.Region"/>) the implement is in at
    /// <paramref name="implementStation"/>, by the conditions <see cref="TakeLearnedFrom"/> reads there.</summary>
    public int LearnedRegion(double implementStation, double tractorStation, double implementRollDeg, double tractorRollDeg,
        double pitchDeg, double speed, double eta)
    {
        if (_count == 0) return -1;
        double lead = Math.Max(0, tractorStation - implementStation);
        int i = Math.Clamp((int)Math.Floor((implementStation - Start) / Spacing), 0, _count - 1);
        Features(i, lead, tractorStation, implementRollDeg, tractorRollDeg, pitchDeg, speed, eta);
        return SlipFeatures.Region(_fx);
    }

    private void Features(int i, double lead, double tractorStation, double implementRollDeg, double tractorRollDeg,
        double pitchDeg, double speed, double eta)
    {
        double st = Start + i * Spacing;
        double held = st >= tractorStation ? tractorRollDeg : implementRollDeg;
        double roll = double.IsFinite(_roll[i]) ? _roll[i] : held;
        int ki = Math.Clamp((int)Math.Round((st + lead - Start) / Spacing), 0, _count - 1);
        SlipFeatures.Fill(_fx, roll, pitchDeg, _k[ki], speed, eta);
    }

    /// <summary>The map preview (phase 6): each point gets the slope of the map's cell it lies in, where the map has a
    /// plane fitted there and in use (<see cref="TerrainSurface.TryRead"/>); NaN elsewhere. The ground the tractor and the
    /// implement come to over the whole horizon, where the field was driven before (earlier years' elevation logs, or
    /// today's passes).</summary>
    public void TakeGroundFrom(TerrainSurface map)
    {
        int n = 0;
        for (int i = 0; i < _count; i++)
        {
            if (map.TryRead(_e[i], _n[i], out var c)) { _gE[i] = c.Gradient.East; _gN[i] = c.Gradient.North; n++; }
            else { _gE[i] = double.NaN; _gN[i] = double.NaN; }
        }
        GroundPoints = n;
    }

    /// <summary>Sets point <paramref name="i"/>'s ground slope (NaN: none): for a map read another way (the simulator's
    /// looks at the true ground).</summary>
    public void SetGround(int i, GroundGradient g)
    {
        bool had = double.IsFinite(_gE[i]);
        _gE[i] = g.East; _gN[i] = g.North;
        bool has = double.IsFinite(g.East) && double.IsFinite(g.North);
        GroundPoints += (has ? 1 : 0) - (had ? 1 : 0);
    }

    /// <summary>The map's slope at <paramref name="station"/> (the nearest point's); false where it has none.</summary>
    public bool GroundAt(double station, out GroundGradient g)
    {
        int i = _count == 0 ? -1 : (int)Math.Round((station - Start) / Spacing);
        if (i < 0 || i >= _count || !double.IsFinite(_gE[i])) { g = default; return false; }
        g = new GroundGradient(_gE[i], _gN[i]);
        return true;
    }

    /// <summary>The working point's target is not on the path itself (phase 9: a U-turn, a way onto a pass or an S
    /// planned for the tractor, where the implement follows inside the bends): <see cref="SetTarget"/> was called.</summary>
    public bool HasTarget { get; private set; }

    /// <summary>Point <paramref name="i"/>'s target for the working point: <paramref name="lateral"/> metres right of the
    /// path, its heading <paramref name="headingOff"/> radians off the path's (+ clockwise). 0 and 0 on a line.</summary>
    public void SetTarget(int i, double lateral, double headingOff)
    {
        _target[i] = lateral; _targetH[i] = headingOff;
        if (lateral != 0 || headingOff != 0) HasTarget = true;
    }

    /// <summary>The steady miss round a bend the planner's model leaves, measured and taken back, as a gain on the line's
    /// curvature (<see cref="AimTrim"/>, square metres): the working point is aimed <see cref="TrimAt"/> right of its
    /// target. 0: none. Not part of <see cref="TargetAt"/>, which the miss is measured against.</summary>
    public double Trim { get; set; }

    /// <summary>The most <see cref="TrimAt"/> shifts the aim, metres.</summary>
    public double TrimMaxM { get; set; } = 0.3;

    /// <summary>The shift of the working point's aim at <paramref name="station"/>, metres right of its target:
    /// <see cref="Trim"/> times the line's curvature there.</summary>
    public double TrimAt(double station)
    {
        if (Trim == 0 || _count == 0) return 0;
        return Math.Clamp(Trim * CurvatureAt(station), -TrimMaxM, TrimMaxM);
    }

    /// <summary>The line's curvature at <paramref name="station"/> (1/m, between the two nearest points; held past the
    /// ends).</summary>
    public double CurvatureAt(double station)
    {
        if (_count == 0) return 0;
        double x = (station - Start) / Spacing;
        if (x <= 0) return _k[0];
        if (x >= _count - 1) return _k[_count - 1];
        int i = (int)x;
        double f = x - i;
        return _k[i] + (_k[i + 1] - _k[i]) * f;
    }

    /// <summary>The working point's target at <paramref name="station"/>: metres right of the path (between the two
    /// nearest points; held past the ends). 0 on a line.</summary>
    public double TargetAt(double station)
    {
        if (!HasTarget || _count == 0) return 0;
        double x = (station - Start) / Spacing;
        if (x <= 0) return _target[0];
        if (x >= _count - 1) return _target[_count - 1];
        int i = (int)x;
        double f = x - i;
        return _target[i] + (_target[i + 1] - _target[i]) * f;
    }

    /// <summary>The working point's target heading off the path's at <paramref name="station"/>, radians. 0 on a line.</summary>
    public double TargetHeadingAt(double station)
    {
        if (!HasTarget || _count == 0) return 0;
        int i = Math.Clamp((int)Math.Round((station - Start) / Spacing), 0, _count - 1);
        return _targetH[i];
    }

    /// <summary>The point at <paramref name="station"/> (held to the ends; past them the path runs on straight).</summary>
    public void PointAt(double station, out double e, out double n, out double heading)
    {
        double x = (station - Start) / Spacing;
        if (_count < 2) { e = _count == 1 ? _e[0] : 0; n = _count == 1 ? _n[0] : 0; heading = _count == 1 ? _h[0] : 0; return; }
        int i = (int)Math.Floor(x);
        if (i < 0) i = 0;
        if (i > _count - 2) i = _count - 2;
        double f = x - i;
        // along the chord from point i to i + 1 (straight on past either end)
        double ce = _e[i + 1] - _e[i], cn = _n[i + 1] - _n[i];
        e = _e[i] + ce * f;
        n = _n[i] + cn * f;
        double ff = Math.Clamp(f, 0, 1);
        heading = _h[i] + ChainModel.Wrap(_h[i + 1] - _h[i]) * ff;
    }

    /// <summary>The roll at <paramref name="station"/>, NaN where the tractor has not been.</summary>
    public double RollAt(double station)
    {
        if (_count == 0) return double.NaN;
        int i = (int)Math.Round((station - Start) / Spacing);
        return i < 0 || i >= _count ? double.NaN : _roll[i];
    }

    /// <summary>
    /// Where (<paramref name="e"/>, <paramref name="n"/>) lies against the path: its station and how far right of the path
    /// it is. <paramref name="hint"/> is the segment the last answer was on (kept by the caller between calls for a point
    /// that moves along the path); the search walks from it.
    /// </summary>
    public double Project(double e, double n, ref int hint, out double lateral)
    {
        if (_count < 2) { lateral = 0; return Start; }
        int i = Math.Clamp(hint, 0, _count - 2);
        double along = 0, len = Spacing;
        for (int guard = 0; guard < _count; guard++)
        {
            double ce = _e[i + 1] - _e[i], cn = _n[i + 1] - _n[i];
            len = Math.Sqrt(ce * ce + cn * cn);
            if (len < 1e-9) len = 1e-9;
            along = ((e - _e[i]) * ce + (n - _n[i]) * cn) / len;
            if (along < 0 && i > 0) { i--; continue; }
            if (along > len && i < _count - 2) { i++; continue; }
            break;
        }
        hint = i;
        double ue = (_e[i + 1] - _e[i]) / len, un = (_n[i + 1] - _n[i]) / len;
        double de = e - _e[i], dn = n - _n[i];
        lateral = de * un - dn * ue; // + right of the direction of travel
        return Start + i * Spacing + along / len * Spacing;
    }

    /// <summary>The segment nearest <paramref name="station"/>, as a starting hint for <see cref="Project"/>.</summary>
    public int HintAt(double station) =>
        _count < 2 ? 0 : Math.Clamp((int)Math.Floor((station - Start) / Spacing), 0, _count - 2);
}
