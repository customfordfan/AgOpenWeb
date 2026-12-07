// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using AgOpenWeb.SlideSimulator;

namespace AgOpenWeb.SlideSimulator.Tests;

/// <summary>Every epoch of a run, kept.</summary>
public sealed class Recording : ISimObserver
{
    public readonly List<SimFrame> Frames = new();

    public void OnFrame(in SimFrame frame) => Frames.Add(frame);

    public IEnumerable<Truth> Truths => Frames.Where(f => f.HasTractor).Select(f => f.Truth);

    /// <summary>The truth between two stations of the path.</summary>
    public List<Truth> Between(double from, double to) => Truths.Where(t => t.Station >= from && t.Station <= to).ToList();
}

public static class Drive
{
    public static (SlideSimulation Sim, Recording Rec) Run(Course course, ImplementSpec implement, double speedMs = 4.47,
        SensorSpec? sensors = null, TractorSpec? tractor = null, double seconds = 600, bool inWork = true)
    {
        var sim = Sim.On(course, implement, speedMs, sensors, tractor);
        sim.Rig.InWork = inWork;
        var rec = new Recording();
        sim.Run(seconds, rec);
        return (sim, rec);
    }

    public static double Mean(this IEnumerable<double> v) => v.DefaultIfEmpty(double.NaN).Average();

    public static double P95Abs(this IEnumerable<double> v)
    {
        var a = v.Select(Math.Abs).OrderBy(x => x).ToArray();
        return a.Length == 0 ? double.NaN : a[(int)(0.95 * (a.Length - 1))];
    }

    public const double Deg = 180 / Math.PI;
}
