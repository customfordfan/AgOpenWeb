// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;

namespace AgOpenWeb.Models.ImplementSteer;

/// <summary>
/// The tractor path the planner gives (the plan's output: "a tractor path, followed by the operator's own Pure
/// Pursuit"): the target line moved sideways by an offset that varies along it, given at a few knots (stations of the
/// line) and straight between them, held past the first and the last. A tractor path is the line plus
/// <see cref="OffsetAt"/> to its right. Fixed capacity; one thread (its owner's).
/// </summary>
public sealed class LinePlan
{
    private readonly double[] _station, _offset;

    public LinePlan(int knots = ImplementLinePlanner.DefaultKnots)
    {
        if (knots < 2) throw new ArgumentOutOfRangeException(nameof(knots));
        _station = new double[knots];
        _offset = new double[knots];
    }

    public int Knots => _station.Length;
    /// <summary>A path is there to follow (a solve has given one, and none has failed since twice running).</summary>
    public bool Valid { get; set; }
    public double Station(int i) => _station[i];
    public double Offset(int i) => _offset[i];

    internal double[] Stations => _station;
    internal double[] Offsets => _offset;

    public void Set(int i, double station, double offset)
    {
        _station[i] = station;
        _offset[i] = offset;
    }

    /// <summary>No offset anywhere: the target line itself (the tractor-only guidance).</summary>
    public void Zero(double fromStation, double spacing)
    {
        for (int i = 0; i < _station.Length; i++) { _station[i] = fromStation + i * spacing; _offset[i] = 0; }
    }

    /// <summary>How far right of the target line the tractor path is at <paramref name="station"/>, metres.</summary>
    public double OffsetAt(double station) => OffsetAt(_station, _offset, station);

    internal static double OffsetAt(double[] stations, double[] offsets, double station)
    {
        int n = stations.Length;
        if (station <= stations[0]) return offsets[0];
        if (station >= stations[n - 1]) return offsets[n - 1];
        // the knots are evenly spaced
        double span = stations[n - 1] - stations[0];
        double x = (station - stations[0]) / span * (n - 1);
        int i = Math.Min(n - 2, (int)x);
        double f = x - i;
        return offsets[i] + (offsets[i + 1] - offsets[i]) * f;
    }

    /// <summary>This plan as <paramref name="other"/> moved <paramref name="shift"/> metres to the line's right at every
    /// knot.</summary>
    /// <summary>A copy of <paramref name="other"/> with its offsets times <paramref name="share"/>, then moved by
    /// <paramref name="shift"/>.</summary>
    public void CopyScaledShifted(LinePlan other, double share, double shift)
    {
        CopyFrom(other);
        for (int i = 0; i < _offset.Length; i++) _offset[i] = _offset[i] * share + shift;
    }

    public void CopyShifted(LinePlan other, double shift)
    {
        CopyFrom(other);
        for (int i = 0; i < _offset.Length; i++) _offset[i] += shift;
    }

    public void CopyFrom(LinePlan other)
    {
        if (other.Knots != Knots) throw new ArgumentException("another number of knots", nameof(other));
        Array.Copy(other._station, _station, Knots);
        Array.Copy(other._offset, _offset, Knots);
        Valid = other.Valid;
    }

    /// <summary>
    /// Pure Pursuit's goal on the tractor path: the look-ahead on from the rear axle's station of the line, moved the
    /// path's offset there to the line's right. The simulated follower and the planner's model of it both take the goal
    /// here, so what is planned is what is followed.
    /// </summary>
    public static void Goal(LinePreview line, double[] stations, double[] offsets, double pivotStation, double lookAhead,
        out double e, out double n)
    {
        double gs = pivotStation + lookAhead;
        line.PointAt(gs, out e, out n, out double h);
        double d = OffsetAt(stations, offsets, gs);
        e += Math.Cos(h) * d;
        n -= Math.Sin(h) * d;
    }

    /// <summary>The goal on this path (<see cref="Goal(LinePreview, double[], double[], double, double, out double, out double)"/>).</summary>
    public void Goal(LinePreview line, double pivotStation, double lookAhead, out double e, out double n) =>
        Goal(line, _station, _offset, pivotStation, lookAhead, out e, out n);
}
