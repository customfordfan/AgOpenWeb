// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

namespace AgOpenWeb.Models.ImplementSteer;

/// <summary>A point of the tractor's track: its rear axle's centre on the ground (field plane metres), the ground's
/// height there, and what the tractor read standing on it: heading (radians), roll (+ right side down) and pitch (+ nose
/// up), degrees; NaN where it had no reading. <see cref="Along"/>: metres driven to it since the track began.</summary>
public readonly record struct TrackPoint(
    double E, double N, double Up, double HeadingRad, double RollDeg, double PitchDeg, double Along);

/// <summary>
/// The tractor-track memory (phase 3, "Ground ahead", the first source): the ground the tractor just drove over, a point
/// every <see cref="Spacing"/> (0.25 m) or more, kept for at least the last <see cref="Length"/> metres. The tractor crosses every slope a
/// hitch length before the implement does, so this is the ground ahead of the implement from the first metre of the
/// first pass, and the roll borrowed for an implement with no roll sensor of its own (<see cref="BorrowedRoll"/>).
///
/// <para>Its length is the longer of 50 m and twice the distance from the tractor's antenna to the implement's (the
/// plan: "kept for 50 m ... distance from tractor antenna to implement antenna × 2"), fixed when it is made: every point
/// is in one array made then, and adding or finding one allocates nothing.</para>
///
/// <para>A point more than <see cref="JumpM"/> from the last one (a jump of the fix, a field opened elsewhere) starts the
/// track again: the ground between is not known.</para>
///
/// <para>Thread: not shared. Its owner adds and reads on one thread, or under its own lock (the terrain service).</para>
/// </summary>
public sealed class TractorTrack
{
    public const double Spacing = 0.25;
    public const double MinLength = 50;
    public const double JumpM = 5;

    private readonly TrackPoint[] _points;
    private int _head = -1;   // the newest point's index
    private int _count;
    private double _along;

    /// <param name="antennaToAntennaM">The tractor's antenna to the implement's, metres (0: no implement receiver).</param>
    public TractorTrack(double antennaToAntennaM = 0)
    {
        Length = LengthFor(antennaToAntennaM);
        _points = new TrackPoint[(int)Math.Ceiling(Length / Spacing) + 1];
    }

    /// <summary>The metres kept: 50, or twice the antennas' distance if that is longer.</summary>
    public static double LengthFor(double antennaToAntennaM) =>
        Math.Max(MinLength, double.IsFinite(antennaToAntennaM) ? 2 * Math.Abs(antennaToAntennaM) : 0);

    public double Length { get; }

    public int Count => _count;

    /// <summary>The newest point (default with none).</summary>
    public TrackPoint Newest => _count == 0 ? default : _points[_head];

    public void Clear()
    {
        _head = -1; _count = 0; _along = 0;
    }

    /// <summary>The tractor's rear axle now: kept when it is <see cref="Spacing"/> or more from the last point kept.</summary>
    /// <returns>Whether it was kept.</returns>
    public bool Add(double e, double n, double up, double headingRad, double rollDeg, double pitchDeg)
    {
        if (!double.IsFinite(e) || !double.IsFinite(n)) return false;
        if (_count > 0)
        {
            var last = _points[_head];
            double de = e - last.E, dn = n - last.N;
            double d = Math.Sqrt(de * de + dn * dn);
            if (d > JumpM) Clear();
            else if (d < Spacing) return false;
            else _along += d;
        }
        _head = (_head + 1) % _points.Length;
        _points[_head] = new TrackPoint(e, n, up, headingRad, rollDeg, pitchDeg, _along);
        if (_count < _points.Length) _count++;
        return true;
    }

    /// <summary>The <paramref name="i"/>-th point back from the newest (0 the newest).</summary>
    public TrackPoint Back(int i) => _points[(_head - i + _points.Length) % _points.Length];

    /// <summary>The point nearest (<paramref name="e"/>, <paramref name="n"/>), and how far it is.</summary>
    public bool TryNearest(double e, double n, out TrackPoint point, out double distance)
    {
        point = default; distance = double.PositiveInfinity;
        double best = double.PositiveInfinity;
        for (int i = 0; i < _count; i++)
        {
            var p = Back(i);
            double de = p.E - e, dn = p.N - n;
            double d2 = de * de + dn * dn;
            if (d2 < best) { best = d2; point = p; }
        }
        if (_count == 0) return false;
        distance = Math.Sqrt(best);
        return true;
    }

    /// <summary>The point <paramref name="metresBack"/> behind the newest along the track (the nearest kept), false when
    /// the track is not that long.</summary>
    public bool TryBack(double metresBack, out TrackPoint point)
    {
        point = default;
        if (_count == 0) return false;
        double target = _points[_head].Along - metresBack;
        if (Back(_count - 1).Along > target + Spacing) return false;
        for (int i = 0; i < _count; i++)
        {
            var p = Back(i);
            if (p.Along <= target) { point = p; return true; }
        }
        point = Back(_count - 1);
        return true;
    }
}
