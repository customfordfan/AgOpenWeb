// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;

namespace AgOpenWeb.Models.ImplementSteer;

/// <summary>The tractor's rear slip read a moment late (<see cref="TractorSlipReader"/>): the slip, where the rear axle
/// was then, and what it read standing there.</summary>
public readonly record struct TractorSlipReading(double T, double E, double N, double SlipRad, double RollDeg,
    double PitchDeg, double Speed, double Curvature, double BackM, double HeadingRad);

/// <summary>
/// The ground's memory's reading (phase 7): the tractor's rear axle's slip, its travel against its heading, read over a
/// short window centred on a moment just past, from the rear axle's own places (the fixes taken back to the axle) and
/// the headings the receiver gave. Late by half the window, but steadier and sooner than the estimator's live bias: the
/// chord of a second's travel holds the axle's course to a tenth of a degree with RTK, and the headings over it are
/// averaged. The implement comes to that ground a hitch length later, so there is time to read it. Fixed buffers;
/// nothing allocated per fix. One thread (its caller's).
/// </summary>
public sealed class TractorSlipReader
{
    private const int Capacity = 128;
    private readonly double[] _t = new double[Capacity], _e = new double[Capacity], _n = new double[Capacity],
        _h = new double[Capacity], _roll = new double[Capacity], _pitch = new double[Capacity],
        _v = new double[Capacity], _along = new double[Capacity];
    private int _head = -1, _count;

    /// <param name="windowSeconds">The window the slip is read over (the reading is half of it late).</param>
    public TractorSlipReader(double windowSeconds = 1.0) { WindowSeconds = windowSeconds; }

    public double WindowSeconds { get; }

    /// <summary>Under this speed nothing is read (m/s).</summary>
    public const double MinSpeed = 1.0;

    public void Reset() { _head = -1; _count = 0; }

    /// <summary>A fix: the rear axle's place (field plane), its heading (radians), the roll and pitch read, the speed.
    /// True when a reading for the moment half a window back is ready (<paramref name="reading"/>).</summary>
    public bool Add(double t, double e, double n, double headingRad, double rollDeg, double pitchDeg, double speed,
        out TractorSlipReading reading)
    {
        reading = default;
        if (!double.IsFinite(t) || !double.IsFinite(e) || !double.IsFinite(n) || !double.IsFinite(headingRad)) return false;
        if (_count > 0 && !(t > _t[_head])) { Reset(); }
        double along = 0;
        if (_count > 0)
        {
            double de = e - _e[_head], dn = n - _n[_head];
            along = _along[_head] + Math.Sqrt(de * de + dn * dn);
        }
        _head = (_head + 1) % Capacity;
        _t[_head] = t; _e[_head] = e; _n[_head] = n; _h[_head] = headingRad; _roll[_head] = rollDeg;
        _pitch[_head] = pitchDeg; _v[_head] = speed; _along[_head] = along;
        if (_count < Capacity) _count++;

        // the oldest fix within the window, and the one nearest its middle
        int first = -1;
        for (int i = 0; i < _count; i++)
        {
            int k = Idx(i);
            if (t - _t[k] > WindowSeconds + 1e-6) break;
            first = i;
        }
        if (first < 2 || t - _t[Idx(first)] < 0.8 * WindowSeconds) return false;
        int a = Idx(first);
        double ce = e - _e[a], cn = n - _n[a];
        double chord = Math.Sqrt(ce * ce + cn * cn);
        if (chord < MinSpeed * 0.8 * WindowSeconds) return false;
        double course = Math.Atan2(ce, cn);
        // the headings' mean over the window, against the course
        double sum = 0; int m = 0;
        for (int i = 0; i <= first; i++)
        {
            int k = Idx(i);
            if (_v[k] < MinSpeed) return false;
            sum += ChainModel.Wrap(course - _h[k]);
            m++;
        }
        double slip = sum / m;
        int mid = Idx(first / 2);
        // the curvature over the window: the headings' change over the way driven
        double turn = ChainModel.Wrap(headingRad - _h[a]);
        double kappa = turn / chord;
        reading = new TractorSlipReading(_t[mid], _e[mid], _n[mid], slip, _roll[mid], _pitch[mid], _v[mid], kappa,
            _along[_head] - _along[mid], _h[mid]);
        return double.IsFinite(slip);
    }

    private int Idx(int back) => (_head - back + Capacity) % Capacity;
}
