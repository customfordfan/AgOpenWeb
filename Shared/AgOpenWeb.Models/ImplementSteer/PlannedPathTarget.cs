// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using System.Collections.Generic;
using AgOpenWeb.Models.Base;

namespace AgOpenWeb.Models.ImplementSteer;

/// <summary>
/// Where the implement's working point should go on a path planned for the tractor (phase 9 of the plan: a U-turn, a
/// way onto a pass, an S beside a fence, the way to a recorded path): the path its working point would draw if the
/// tractor's rear axle drove the path exactly and nothing slid, the chain model's own kinematics with every slip 0. The
/// planner then holds the working point on that path against what slides, as it holds it on a line, and the tractor's
/// own line is still the path planned: a turn planned and checked for the tractor (its fence and obstacle checks follow
/// the implement inside the bends the same way) is driven as planned, the implement where the plan put it.
///
/// <para>Made once for each path (<see cref="Build"/>), from the bodies' headings as the estimator has them when the
/// path is taken, the rear axle put on the path; a path cut behind the tractor (a way through the headland trimmed as
/// it is driven) keeps it. Read into the planner's line at each fix (<see cref="Fill"/>): the working point's target
/// beside the path and its heading against the path's. Nothing allocated per fix (only when a path is built). One
/// thread: its owner's (the GPS cycle).</para>
/// </summary>
public sealed class PlannedPathTarget
{
    /// <summary>The path is walked in steps of this many metres.</summary>
    public const double Step = 0.1;
    /// <summary>The working point's path is kept every this many steps.</summary>
    private const int KeepEvery = 2;
    /// <summary>The path runs on straight this far past its end (the implement settles behind it).</summary>
    public const double RunOn = 30;
    /// <summary>A new path that starts within this of the last one's, and ends where it ended, is a cut of it.</summary>
    public const double SamePathM = 0.3;

    private double[] _pe = new double[1024], _pn = new double[1024];
    private int _pCount;
    private double[] _we = new double[512], _wn = new double[512], _wh = new double[512];
    private double[] _sig = new double[512], _lat = new double[512], _dh = new double[512];
    private int _wCount;
    /// <summary>The resampled point the first working point was kept at, and the resampled point the path given now
    /// starts at (a cut moves it on): stations along the path given are (index - origin) times <see cref="Step"/>.</summary>
    private int _startIndex, _originIndex;
    /// <summary>The resampled point at the path's own end (the run-on starts there).</summary>
    private int _endIndex;
    /// <summary>How far behind the rear axle the working point is along a straight path, metres.</summary>
    private double _chain;
    private IReadOnlyList<Vec3>? _source;
    private int _sourceCount;
    private double _firstE, _firstN, _lastE, _lastN, _shiftE, _shiftN;

    /// <summary>A path has been built and not forgotten.</summary>
    public bool Ready => _wCount >= 2;

    /// <summary>Points on the working point's path (tests and the view).</summary>
    public int Count => _wCount;
    public double E(int i) => _we[i];
    public double N(int i) => _wn[i];
    public double Heading(int i) => _wh[i];

    /// <summary>Forgets the path: the next one is built afresh.</summary>
    public void Forget() { _wCount = 0; _pCount = 0; _source = null; }

    /// <summary><paramref name="path"/>, moved by (<paramref name="shiftE"/>, <paramref name="shiftN"/>), is the one
    /// built, or a cut of it (it ends where the last ended and starts on it).</summary>
    public bool Matches(IReadOnlyList<Vec3> path, double shiftE, double shiftN)
    {
        if (!Ready || path.Count < 2 || shiftE != _shiftE || shiftN != _shiftN) return false;
        var f = path[0]; var l = path[^1];
        if (ReferenceEquals(path, _source) && path.Count == _sourceCount && f.Easting == _firstE && f.Northing == _firstN
            && l.Easting == _lastE && l.Northing == _lastN) return true;
        if (Math.Abs(l.Easting - _lastE) > 1e-6 || Math.Abs(l.Northing - _lastN) > 1e-6) return false;
        double fe = f.Easting + shiftE, fn = f.Northing + shiftN;
        double most = SamePathM * SamePathM;
        for (int i = 0; i < _pCount; i++)
        {
            double de = _pe[i] - fe, dn = _pn[i] - fn;
            if (de * de + dn * dn <= most)
            {
                _source = path; _sourceCount = path.Count; _firstE = f.Easting; _firstN = f.Northing;
                _originIndex = i;
                return true;
            }
        }
        return false;
    }

    /// <summary>
    /// The working point's path for <paramref name="path"/> (the tractor's rear axle's, driven in its points' order),
    /// moved by (<paramref name="shiftE"/>, <paramref name="shiftN"/>) into the steering's frame, from the chain as
    /// <paramref name="now"/> has it: its rear axle put on the path where it is nearest, its bodies' headings as they
    /// are (NaN: in line with the path). False with a path of no length.
    /// </summary>
    public bool Build(IReadOnlyList<Vec3> path, double shiftE, double shiftN, in ChainState now, ChainGeometry g)
    {
        Forget();
        if (path.Count < 2) return false;
        // the path every Step metres, run on straight past its end
        double total = 0;
        for (int i = 1; i < path.Count; i++)
            total += Math.Sqrt(Sq(path[i].Easting - path[i - 1].Easting) + Sq(path[i].Northing - path[i - 1].Northing));
        if (!(total > 0.5)) return false;
        int n = (int)Math.Ceiling((total + RunOn) / Step) + 1;
        if (_pe.Length < n) { _pe = new double[n]; _pn = new double[n]; }
        int seg = 0;
        double segStart = 0;
        double SegLen(int k) => Math.Sqrt(Sq(path[k + 1].Easting - path[k].Easting) + Sq(path[k + 1].Northing - path[k].Northing));
        double lenSeg = SegLen(0);
        double endE = 0, endN = 0;
        {
            // the last segment of some length gives the run-on's direction
            int k = path.Count - 2;
            while (k > 0 && SegLen(k) < 1e-6) k--;
            double d = Math.Max(1e-9, SegLen(k));
            endE = (path[k + 1].Easting - path[k].Easting) / d; endN = (path[k + 1].Northing - path[k].Northing) / d;
        }
        for (int i = 0; i < n; i++)
        {
            double u = i * Step;
            double e, no;
            if (u >= total)
            {
                e = path[^1].Easting + endE * (u - total); no = path[^1].Northing + endN * (u - total);
            }
            else
            {
                while (seg < path.Count - 2 && segStart + lenSeg < u) { segStart += lenSeg; seg++; lenSeg = SegLen(seg); }
                double f = lenSeg > 1e-9 ? Math.Clamp((u - segStart) / lenSeg, 0, 1) : 0;
                e = path[seg].Easting + (path[seg + 1].Easting - path[seg].Easting) * f;
                no = path[seg].Northing + (path[seg + 1].Northing - path[seg].Northing) * f;
            }
            _pe[i] = e + shiftE; _pn[i] = no + shiftN;
        }
        _pCount = n;

        // the rear axle put on the path where it is nearest
        int start = 0;
        double best = double.PositiveInfinity;
        for (int i = 0; i < n; i++)
        {
            double d = Sq(_pe[i] - now.E) + Sq(_pn[i] - now.N);
            if (d < best) { best = d; start = i; }
        }
        var s = now;
        s.E = _pe[start]; s.N = _pn[start]; s.Heading = HeadingAt(start);
        if (!double.IsFinite(s.Psi1)) s.Psi1 = s.Heading;
        if (!double.IsFinite(s.Psi2)) s.Psi2 = s.Psi1;
        {
            var inLine = s; inLine.Psi1 = inLine.Heading; inLine.Psi2 = inLine.Heading;
            var wp0 = ChainModel.WorkingPoint(inLine, g);
            _chain = Math.Sqrt(Sq(wp0.E - inLine.E) + Sq(wp0.N - inLine.N));
        }
        _startIndex = start; _originIndex = 0;
        _endIndex = Math.Min(n - 1, (int)Math.Round(total / Step));
        int keep = (n - start) / KeepEvery + 2;
        if (_we.Length < keep)
        {
            _we = new double[keep]; _wn = new double[keep]; _wh = new double[keep];
            _sig = new double[keep]; _lat = new double[keep]; _dh = new double[keep];
        }
        int w = 0;
        Keep(s, g, ref w);
        for (int i = start + 1; i < n; i++)
        {
            var (pe0, pn0) = ChainModel.Pin(s, g);
            double psi1Was = s.Psi1;
            s.E = _pe[i]; s.N = _pn[i]; s.Heading = HeadingAt(i);
            if (g.Bodies > 0)
            {
                var (pe1, pn1) = ChainModel.Pin(s, g);
                double b1 = g.Bodies == 2 ? g.TankToAxle : g.ToolToAxle;
                s.Psi1 += ChainModel.BodyRate(s.Psi1, pe1 - pe0, pn1 - pn0, b1, 0, 0);
                if (g.Bodies == 2)
                {
                    double he0 = pe0 - Math.Sin(psi1Was) * g.TankToRearHitch, hn0 = pn0 - Math.Cos(psi1Was) * g.TankToRearHitch;
                    double he1 = pe1 - Math.Sin(s.Psi1) * g.TankToRearHitch, hn1 = pn1 - Math.Cos(s.Psi1) * g.TankToRearHitch;
                    s.Psi2 += ChainModel.BodyRate(s.Psi2, he1 - he0, hn1 - hn0, g.ToolToAxle, 0, 0);
                }
            }
            if ((i - start) % KeepEvery == 0 || i == n - 1) Keep(s, g, ref w);
        }
        _wCount = w;
        _source = path; _sourceCount = path.Count;
        _firstE = path[0].Easting; _firstN = path[0].Northing;
        _lastE = path[^1].Easting; _lastN = path[^1].Northing;
        _shiftE = shiftE; _shiftN = shiftN;
        return _wCount >= 2;
    }

    private void Keep(in ChainState s, ChainGeometry g, ref int w)
    {
        if (w >= _we.Length) return;
        var wp = ChainModel.WorkingPoint(s, g);
        _we[w] = wp.E; _wn[w] = wp.N; _wh[w] = wp.Heading;
        w++;
    }

    /// <summary>The path's heading at resampled point <paramref name="i"/>, over a chord of a metre each side.</summary>
    private double HeadingAt(int i)
    {
        int c = (int)Math.Round(1.0 / Step);
        int a = Math.Max(0, i - c), b = Math.Min(_pCount - 1, i + c);
        if (b == a) return 0;
        return Math.Atan2(_pe[b] - _pe[a], _pn[b] - _pn[a]);
    }

    /// <summary>The working point's target at each point of <paramref name="line"/> (filled from the path built, in the
    /// same frame): how far right of the path the working point's path lies where it comes to that point, and its
    /// heading against the path's. Before where it starts, its first; past its end, its last.</summary>
    public void Fill(LinePreview line)
    {
        if (!Ready || line.Count < 2) return;
        // each working point is looked for on the line starting where the rear axle was when it was kept, less the
        // chain: a walk from the line's start, or from the tractor, could stop on the other leg of a U-turn
        int m = 0;
        double lo = line.Start - _chain - 2, hi = line.End + 2;
        for (int j = 0; j < _wCount; j++)
        {
            int idx = j == _wCount - 1 ? _pCount - 1 : _startIndex + j * KeepEvery;
            double near = (idx - _originIndex) * Step - _chain;
            if (near < lo || near > hi) continue;
            int hint = line.HintAt(near);
            double st = line.Project(_we[j], _wn[j], ref hint, out double lat);
            line.PointAt(st, out _, out _, out double h);
            // never back along the line: a point that projects behind the one before takes its station
            _sig[m] = m > 0 && st < _sig[m - 1] ? _sig[m - 1] : st;
            _lat[m] = lat;
            _dh[m] = ChainModel.Wrap(_wh[j] - h);
            m++;
        }
        if (m < 2) return;
        SetTargets(line, m);
    }

    /// <summary>
    /// After the path, on the line it hands over to (the pass a U-turn, a way onto a pass or an S ends on): the working
    /// point still settles behind the tractor onto it (the path's run-on), so its target is where it settles, not the
    /// line itself. Asked to be on the line at once, the planner pulled a trailed drill past it: 11 cm over a hard fence
    /// after the S where tractor-only went 3 cm. False when the path did not end on this <paramref name="line"/> (within
    /// <see cref="SamePathM"/> and 10°) or the tractor (the line's <see cref="LinePreview.Anchor"/>) is past the run-on:
    /// the target is forgotten then.
    /// </summary>
    public bool FillOnto(LinePreview line)
    {
        if (!Ready || line.Count < 2 || _endIndex <= 0) return false;
        int hint = line.AnchorHint;
        double se = line.Project(_pe[_endIndex], _pn[_endIndex], ref hint, out double endLat);
        if (Math.Abs(endLat) > SamePathM) return false;
        line.PointAt(se, out _, out _, out double lh);
        if (Math.Abs(ChainModel.Wrap(HeadingAt(_endIndex) - lh)) > 10 * Math.PI / 180) return false;
        int h2 = hint;
        double runOnEnd = line.Project(_pe[_pCount - 1], _pn[_pCount - 1], ref h2, out _);
        if (line.Anchor > runOnEnd) return false;
        // the working point from where the rear axle was a chain and 10 m before the path's end: before that it is on
        // the path's own bends, which may fold back across the line (a U-turn's other leg)
        int from = _endIndex - (int)Math.Ceiling((_chain + 10) / Step);
        int m = 0;
        hint = line.HintAt(se - _chain - 12);
        for (int j = 0; j < _wCount; j++)
        {
            int idx = j == _wCount - 1 ? _pCount - 1 : _startIndex + j * KeepEvery;
            if (idx < from) continue;
            double st = line.Project(_we[j], _wn[j], ref hint, out double lat);
            line.PointAt(st, out _, out _, out double h);
            _sig[m] = m > 0 && st < _sig[m - 1] ? _sig[m - 1] : st;
            _lat[m] = lat;
            _dh[m] = ChainModel.Wrap(_wh[j] - h);
            m++;
        }
        if (m < 2) return false;
        SetTargets(line, m);
        return true;
    }

    private void SetTargets(LinePreview line, int m)
    {
        int k = 0;
        for (int i = 0; i < line.Count; i++)
        {
            double s = line.Start + i * LinePreview.Spacing;
            while (k < m - 2 && _sig[k + 1] < s) k++;
            double lat, dh;
            if (s <= _sig[0]) { lat = _lat[0]; dh = _dh[0]; }
            else if (s >= _sig[m - 1]) { lat = _lat[m - 1]; dh = _dh[m - 1]; }
            else
            {
                double span = _sig[k + 1] - _sig[k];
                double f = span > 1e-9 ? Math.Clamp((s - _sig[k]) / span, 0, 1) : 0;
                lat = _lat[k] + (_lat[k + 1] - _lat[k]) * f;
                dh = _dh[k] + ChainModel.Wrap(_dh[k + 1] - _dh[k]) * f;
            }
            line.SetTarget(i, lat, dh);
        }
    }

    private static double Sq(double x) => x * x;
}
