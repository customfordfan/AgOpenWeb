// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using System.Collections.Generic;
using AgOpenWeb.Models.Base;

namespace AgOpenWeb.Models.ImplementSteer;

/// <summary>
/// The line the app steers (a pass: its points as the guidance has them, offset, extended and bent round obstacles)
/// read into a <see cref="LinePreview"/> for the planner (phase 8): a point every <see cref="LinePreview.Spacing"/>
/// in the way it is driven, from <see cref="Behind"/> metres behind the rear axle (past the implement) to
/// <see cref="Ahead"/> ahead (past the horizon and the look-ahead). Stations are metres along the line, the same from one
/// fix to the next while the line is the same (a plan made at one fix is carried to the next); a closed line's laps
/// count on. Past an open line's ends it runs on straight, as the slide simulator's path does. Headings and curvatures
/// are read over chords of <see cref="ChordM"/> each side, so a polyline's corners don't read as spikes of curvature.
///
/// <para>Nothing allocated per fix once warm (the line's lengths are kept while it is the same). One thread: its
/// owner's (the GPS cycle).</para>
/// </summary>
public sealed class LineWindow
{
    public const double Behind = 30;
    public const double Ahead = 70;
    public const double ChordM = 1.0;

    private double[] _cum = new double[256];
    private IReadOnlyList<Vec3>? _points;
    private int _count;
    private double _total, _firstE, _firstN, _lastE, _lastN;
    private bool _closed, _sameWay;
    private double _shiftE, _shiftN;
    private int _hint;
    private int _laps;
    private double _lastU = double.NaN;

    /// <summary>The rear axle's station on the line at the last <see cref="Fill"/>.</summary>
    public double PivotStation { get; private set; }
    /// <summary>The rear axle's distance right of the line at the last <see cref="Fill"/>, metres.</summary>
    public double PivotLateral { get; private set; }

    /// <summary>
    /// Reads <paramref name="points"/> (driven in the order of its points when <paramref name="sameWay"/>, else from
    /// its last point back) moved by (<paramref name="shiftE"/>, <paramref name="shiftN"/>) into <paramref name="line"/>
    /// round the rear axle at (<paramref name="pivotE"/>, <paramref name="pivotN"/>), in the shifted frame. False with a
    /// line of fewer than two points or no length. <paramref name="moved"/>: another line than at the last call (its
    /// stations start again).
    /// </summary>
    public bool Fill(IReadOnlyList<Vec3> points, bool closed, bool sameWay, double shiftE, double shiftN,
        double pivotE, double pivotN, LinePreview line, out bool moved)
    {
        moved = false;
        int n = points.Count;
        if (n < 2) { _points = null; return false; }
        bool same = n == _count && closed == _closed && sameWay == _sameWay && shiftE == _shiftE && shiftN == _shiftN
            && points[0].Easting == _firstE && points[0].Northing == _firstN
            && points[n - 1].Easting == _lastE && points[n - 1].Northing == _lastN;
        if (!same || !ReferenceEquals(points, _points))
        {
            if (_cum.Length < n + 1) _cum = new double[Math.Max(n + 1, _cum.Length * 2)];
            _cum[0] = 0;
            for (int i = 1; i < n; i++)
            {
                double de = points[i].Easting - points[i - 1].Easting, dn = points[i].Northing - points[i - 1].Northing;
                _cum[i] = _cum[i - 1] + Math.Sqrt(de * de + dn * dn);
            }
            double total = _cum[n - 1];
            if (closed)
            {
                double de = points[0].Easting - points[n - 1].Easting, dn = points[0].Northing - points[n - 1].Northing;
                total += Math.Sqrt(de * de + dn * dn);
                _cum[n] = total;
            }
            moved = !same;
            _total = total;
            _points = points;
            if (moved)
            {
                _count = n; _closed = closed; _sameWay = sameWay; _shiftE = shiftE; _shiftN = shiftN;
                _firstE = points[0].Easting; _firstN = points[0].Northing;
                _lastE = points[n - 1].Easting; _lastN = points[n - 1].Northing;
                _hint = -1; _laps = 0; _lastU = double.NaN; _seg = 0;
            }
        }
        if (!(_total > 0.5)) return false;

        double u = Project(pivotE - shiftE, pivotN - shiftN, out double lateral);
        if (_closed)
        {
            if (double.IsFinite(_lastU))
            {
                double du = u - _lastU;
                if (du < -_total / 2) _laps++;
                else if (du > _total / 2) _laps--;
            }
            _lastU = u;
        }
        double uAll = u + _laps * _total;
        double s = _sameWay ? uAll : -uAll;
        PivotStation = s;
        PivotLateral = _sameWay ? lateral : -lateral;

        double from = Math.Floor((s - Behind) / LinePreview.Spacing) * LinePreview.Spacing;
        line.Clear(from);
        line.Anchor = s;
        int count = Math.Min(line.Capacity, (int)((Behind + Ahead) / LinePreview.Spacing));
        for (int i = 0; i < count; i++)
        {
            double st = from + i * LinePreview.Spacing;
            At(st - ChordM, out double ae, out double an);
            At(st + ChordM, out double be, out double bn);
            At(st, out double e, out double no);
            double h = Math.Atan2(be - ae, bn - an);
            // the curvature over two chords: the heading of the chord ahead less the one behind, over a chord
            double h1 = Math.Atan2(e - ae, no - an), h2 = Math.Atan2(be - e, bn - no);
            double k = ChainModel.Wrap(h2 - h1) / ChordM;
            line.Add(e + shiftE, no + shiftN, h, k);
        }
        return true;
    }

    /// <summary>The line's point at station <paramref name="station"/> (the way it is driven), unshifted.</summary>
    private void At(double station, out double e, out double n)
    {
        double u = _sameWay ? station : -station;
        if (_closed)
        {
            u %= _total;
            if (u < 0) u += _total;
            PointAtLength(u, out e, out n);
            return;
        }
        if (u < 0)
        {
            Dir(0, out double fe, out double fn);
            e = _points![0].Easting + fe * u; n = _points[0].Northing + fn * u;
            return;
        }
        double end = _cum[_count - 1];
        if (u > end)
        {
            Dir(_count - 2, out double fe, out double fn);
            e = _points![_count - 1].Easting + fe * (u - end); n = _points[_count - 1].Northing + fn * (u - end);
            return;
        }
        PointAtLength(u, out e, out n);
    }

    private void Dir(int i, out double fe, out double fn)
    {
        var p = _points!;
        int j = i + 1 < p.Count ? i + 1 : 0;
        double de = p[j].Easting - p[i].Easting, dn = p[j].Northing - p[i].Northing;
        double len = Math.Sqrt(de * de + dn * dn);
        if (len < 1e-9) { fe = 0; fn = 1; return; }
        fe = de / len; fn = dn / len;
    }

    private int _seg;

    private void PointAtLength(double u, out double e, out double n)
    {
        int segs = _closed ? _count : _count - 1;
        int i = Math.Clamp(_seg, 0, segs - 1);
        while (i > 0 && _cum[i] > u) i--;
        while (i < segs - 1 && _cum[i + 1] < u) i++;
        _seg = i;
        var p = _points!;
        int j = i + 1 < _count ? i + 1 : 0;
        double len = _cum[i + 1] - _cum[i];
        double f = len > 1e-9 ? (u - _cum[i]) / len : 0;
        e = p[i].Easting + (p[j].Easting - p[i].Easting) * f;
        n = p[i].Northing + (p[j].Northing - p[i].Northing) * f;
    }

    /// <summary>The length along the line (in its points' order) of the point nearest (<paramref name="e"/>,
    /// <paramref name="n"/>), and its distance right of the line (in that order). Looked for near the last one, all
    /// along it on a new line.</summary>
    private double Project(double e, double n, out double lateral)
    {
        int segs = _closed ? _count : _count - 1;
        int lo = 0, hi = segs - 1;
        if (_hint >= 0)
        {
            // within 60 m of the last segment either way
            lo = _hint; hi = _hint;
            while (lo > 0 && _cum[_hint] - _cum[lo] < 60) lo--;
            while (hi < segs - 1 && _cum[hi + 1] - _cum[_hint + 1] < 60) hi++;
            if (_closed && (lo == 0 || hi == segs - 1)) { lo = 0; hi = segs - 1; }
        }
        double best = double.PositiveInfinity, bestU = 0, bestLat = 0;
        int bestI = 0;
        var p = _points!;
        int last = _count - 1;
        for (int i = lo; i <= hi; i++)
        {
            int j = i + 1 < _count ? i + 1 : 0;
            double ax = p[i].Easting, ay = p[i].Northing;
            double dx = p[j].Easting - ax, dy = p[j].Northing - ay;
            double len2 = dx * dx + dy * dy;
            if (len2 < 1e-12) continue;
            double t = ((e - ax) * dx + (n - ay) * dy) / len2;
            // an open line's ends run on straight
            double tc = !_closed && i == 0 ? Math.Min(t, 1) : !_closed && i == last - 1 ? Math.Max(t, 0) : Math.Clamp(t, 0, 1);
            if (!_closed && i == 0 && i == last - 1) tc = t;
            double px = ax + dx * tc, py = ay + dy * tc;
            double d2 = (e - px) * (e - px) + (n - py) * (n - py);
            if (d2 < best)
            {
                best = d2; bestI = i;
                double len = Math.Sqrt(len2);
                bestU = _cum[i] + tc * len;
                // + right of the direction of the points: the cross product of the segment and the point
                bestLat = (dy * (e - ax) - dx * (n - ay)) / len;
            }
        }
        _hint = bestI;
        lateral = bestLat;
        return bestU;
    }
}
