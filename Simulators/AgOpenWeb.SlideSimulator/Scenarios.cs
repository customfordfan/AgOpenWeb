// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

namespace AgOpenWeb.SlideSimulator;

/// <summary>A ground and a path to drive on it.</summary>
public sealed record Course(string Name, ITerrain Terrain, GuidePath Path);

/// <summary>
/// The plan's scenarios (its test plan, "every scenario ... at 6, 10 and 12 mph, with a 3-point tool, a drawbar planter
/// and a tow-between seeder, at 10, 20 and 50 Hz"): the grounds and paths, ready to drive with any machine.
/// </summary>
public static class Courses
{
    /// <summary>Flat firm ground, a straight 400 m pass north.</summary>
    public static Course Flat() =>
        new("flat", PlaneGround.Flat(), GuidePath.From(0, 0, 0).Straight(400));

    /// <summary>A flat field as one really is: level, but with a small side pull that wanders along the pass (soil that
    /// changes, old ruts, downforce uneven across the implement), <paramref name="slip"/> of the weight at most (0.4 %
    /// by default, about what a quarter of a degree of slope gives). Simulator-only: the size is an estimate, not
    /// measured. <see cref="Flat"/> is the same pass with none, as a reference for the physics.</summary>
    public static Course FlatField(double slip = 0.004, int seed = 7) =>
        new("flat field", PlaneGround.Flat(new SoilMap(1, 0, 0, slip, seed)), GuidePath.From(0, 0, 0).Straight(400));

    /// <summary>A steady side hill: a straight 400 m pass with the ground falling <paramref name="crossDeg"/> to its
    /// right.</summary>
    public static Course SideHill(double crossDeg = 8, SoilMap? soil = null)
    {
        var path = GuidePath.From(0, 0, 0).Straight(400);
        return new($"side hill {crossDeg:0.#}°", new PathAlignedSlope(path, crossDeg, 0, soil), path);
    }

    /// <summary>The plan's terrace curve: 80 m straight, a 40 m radius curve turning 120° left (the ground falling to the
    /// outside, as round the nose of a terraced hill), 100 m straight; 8° across and 4 % downhill all the way.</summary>
    public static Course TerraceCurve(double radius = 40, double crossDeg = 8, double gradePercent = 4, SoilMap? soil = null)
    {
        var path = GuidePath.From(0, 0, 0).Straight(80).Arc(radius, -120).Straight(100);
        return new($"terrace curve R{radius:0}", new PathAlignedSlope(path, crossDeg, gradePercent, soil), path);
    }

    /// <summary>An S-curve of 25 m radius: 60 m straight, 60° right, 60° left, 80 m straight, on a 5° side hill.</summary>
    public static Course SCurve(double radius = 25, double crossDeg = 5)
    {
        var path = GuidePath.From(0, 0, 0).Straight(60).Arc(radius, 60).Arc(radius, -60).Straight(80);
        return new($"S-curve R{radius:0}", new PathAlignedSlope(path, crossDeg), path);
    }

    /// <summary>A straight pass whose ground falls 6° right, levels, then falls 6° left.</summary>
    public static Course SlopeChangesSides()
    {
        var path = GuidePath.From(0, 0, 0).Straight(500);
        return new("slope changes sides",
            new PathAlignedSlope(path, new[] { (100.0, 6.0), (200.0, 6.0), (300.0, -6.0), (500.0, -6.0) }), path);
    }

    /// <summary>A 5° side hill with a sandy strip across the pass (grip 0.6), and a curve in it, for the steering slip.</summary>
    public static Course SandyStrip()
    {
        var path = GuidePath.From(0, 0, 0).Straight(60).Arc(30, 90).Straight(60);
        var soil = new SoilMap(1, 0, 0, 0, 1, new SoilMap.Strip(0, 0, 0, 200, 0.6));
        return new("sandy strip", new PathAlignedSlope(path, 5, 0, soil), path);
    }

    /// <summary>A sandy strip that only covers part of a path: grip 0.6 within <paramref name="halfWidth"/> of the line
    /// through (<paramref name="e"/>, <paramref name="n"/>) at <paramref name="headingDeg"/>.</summary>
    public static SoilMap Sand(double e, double n, double headingDeg, double halfWidth, double grip = 0.6) =>
        new(1, 0, 0, 0, 1, new SoilMap.Strip(e, n, headingDeg, halfWidth, grip));

    /// <summary>A terraced spur as most hillsides are: its sides 3° steeper where a spur juts out and 3° gentler in the
    /// coves between (5 to 11°, a cove and a spur every 160 m), the same terraces, hidden side pull and contour pass 40 m
    /// out as <see cref="IowaTerraces"/>, without its sandy strip (soil a slope map cannot see; <see cref="IowaTerraces"/>
    /// and <see cref="SandyStrip"/> keep it). Along the pass the ground under the tractor tilts more and less, and the pass
    /// climbs and falls: what a map of the field shows ahead and the tractor's own roll does not.</summary>
    public static Course IowaTerracesCoves(double fromRidge = 40)
    {
        var field = new TerraceField(slopeWaveDeg: 3, soil: new SoilMap(1, 0, 0, 0.006, 51501));
        return new($"terraced coves and spurs, contour {fromRidge:0} m", field, field.ContourPass(fromRidge));
    }

    /// <summary>The south-west Iowa terraced spur, and its contour pass 40 m out (the 40 m terrace round the nose).</summary>
    public static Course IowaTerraces(double fromRidge = 40)
    {
        var field = new TerraceField();
        return new($"SW Iowa terraces, contour {fromRidge:0} m", field, field.ContourPass(fromRidge));
    }
}

/// <summary>Builds a simulation from the pieces in one call.</summary>
public static class Sim
{
    public static SlideSimulation On(Course course, ImplementSpec implement, double speedMs,
        SensorSpec? sensors = null, TractorSpec? tractor = null, ISteerer? steerer = null, double realTimeFactor = 0,
        DynamicWorld? world = null)
    {
        var t = tractor ?? TractorSpec.RowCrop;
        if (world?.Ruts is { Path: null } ruts) world = world with { Ruts = ruts with { Path = course.Path } };
        IRig rig = world is null ? new SlidingRig(t, implement, course.Terrain) : new DynamicRig(t, implement, course.Terrain, world);
        var sim = new SlideSimulation(rig, course.Path, sensors ?? new SensorSpec(), steerer) { RealTimeFactor = realTimeFactor };
        return sim.StartOnPath(speedMs);
    }
}
