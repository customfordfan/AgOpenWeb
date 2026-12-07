// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;

namespace AgOpenWeb.Models.ImplementSteer;

/// <summary>The steering as the prediction runs it: the wheels follow the angle asked after a dead time, late (first
/// order), and no faster than the measured wheel speed. The values are the vehicle's calibrations (the Steer Wizard's
/// wheel speed and reaction).</summary>
/// <param name="RateDegS">The fastest the wheels turn, degrees a second.</param>
/// <param name="LagS">The wheels' lag behind the angle asked, seconds.</param>
/// <param name="DelayS">The dead time before they start, seconds.</param>
public readonly record struct SteeringResponse(double RateDegS, double LagS, double DelayS)
{
    /// <summary>Wheels turning at 15°/s (the app's value when not measured), 0.15 s late, 0.05 s dead time.</summary>
    public static readonly SteeringResponse Default = new(15, 0.15, 0.05);
}

/// <summary>
/// Where the chain will be: the state the estimator has now run on through the model with the angles that will be asked,
/// the steering as <see cref="SteeringResponse"/>, the slips as physics plus the live biases, the ground's slope held as
/// it is now (phase 6 reads it from the map instead). Pure; nothing allocated.
/// </summary>
public static class ChainPredictor
{
    /// <summary>The step the prediction is run in, seconds.</summary>
    public const double Step = 0.02;

    /// <summary>
    /// The state <paramref name="seconds"/> on from <paramref name="now"/>, with the angles asked
    /// (<paramref name="commandsDeg"/>, one every <paramref name="commandStep"/> seconds from now; the last one held,
    /// and before the dead time has passed the wheels keep going where they were going).
    /// </summary>
    public static ChainState Ahead(in ChainState now, ChainGeometry g, ChainSlips slips,
        SteeringResponse steering, ReadOnlySpan<double> commandsDeg, double commandStep, double seconds)
    {
        var s = now;
        if (!(seconds > 0)) return s;
        bool wheels = double.IsFinite(s.WheelDeg);
        double wheel = wheels ? s.WheelDeg : 0;
        int steps = (int)Math.Ceiling(seconds / Step);
        double h = seconds / steps;
        for (int i = 0; i < steps; i++)
        {
            double t = i * h;
            if (wheels && commandsDeg.Length > 0 && commandStep > 0)
            {
                double since = t - steering.DelayS;
                double target = since < 0 ? wheel
                    : commandsDeg[Math.Min(commandsDeg.Length - 1, (int)Math.Floor(since / commandStep))];
                double want = wheel + (target - wheel) * Math.Min(1, h / Math.Max(1e-6, steering.LagS));
                double max = steering.RateDegS * h;
                wheel += Math.Clamp(want - wheel, -max, max);
                s.WheelDeg = wheel;
            }
            ChainModel.Step(ref s, g, slips, h);
        }
        return s;
    }
}
