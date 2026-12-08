// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using AgOpenWeb.Models.ImplementSteer;

namespace AgOpenWeb.SlideSimulator;

/// <summary>
/// Terrain maps for the map preview (phase 6): built by the app's own <see cref="TerrainSurfaceBuilder"/> from elevation
/// logs as earlier seasons would have written them round a course, the ground under the tractor every 2.9 m along passes
/// a few metres apart, with an RTK receiver's height noise and an IMU's roll and pitch noise, each season a few
/// centimetres higher or lower. The logs are sampled straight from the ground (phase 3's gate drives them through the
/// simulator; this is the same ground, quicker), and may be made wrong on purpose: a map shifted, tilted, of a field that
/// falls the other way, or of a stretch since regraded. Simulator-only.
/// </summary>
public static class ElevationMaps
{
    /// <summary>A height that a map is built from: the ground as it was logged.</summary>
    public delegate double Heights(double e, double n);

    /// <summary>Passes either side of the course's path, this far out, metres.</summary>
    public const double HalfWidth = 30;
    /// <summary>The passes logged, metres apart (four seasons of a 12 m planter, each a quarter over).</summary>
    public const double PassSpacing = 3.05;
    /// <summary>A row of the log every this many metres along a pass (as <c>ElevationLogService</c> writes them).</summary>
    public const double RowSpacing = 2.9;
    /// <summary>The noise of a logged point: RTK height (one standard deviation), IMU roll and pitch.</summary>
    public const double HeightNoiseM = 0.012, AttitudeNoiseDeg = 0.15;
    private static readonly double[] SeasonHeight = { 0.03, -0.02, 0.0, 0.05 };

    /// <summary>The map of <paramref name="course"/>'s ground as logged, read from <paramref name="heights"/> (the course's
    /// own ground when null).</summary>
    public static TerrainSurface Logged(Course course, Heights? heights = null, int seed = 1)
    {
        heights ??= course.Terrain.Height;
        var rng = new Random(seed);
        var b = new TerrainSurfaceBuilder();
        var path = course.Path;
        int passes = (int)(2 * HalfWidth / PassSpacing);
        for (int k = 0; k <= passes; k++)
        {
            double lat = -HalfWidth + k * PassSpacing;
            int season = k % SeasonHeight.Length;
            for (double s = -40; s <= path.Length + 40; s += RowSpacing)
            {
                var p = path.At(Math.Clamp(s, 0, path.Length));
                double run = s < 0 ? s : s > path.Length ? s - path.Length : 0;
                double e = p.E + Math.Sin(p.Heading) * run + Math.Cos(p.Heading) * lat;
                double n = p.N + Math.Cos(p.Heading) * run - Math.Sin(p.Heading) * lat;
                double h = p.Heading;
                var g = new GroundGradient(
                    (heights(e + TerrainSlope.HalfSpan, n) - heights(e - TerrainSlope.HalfSpan, n)) / (2 * TerrainSlope.HalfSpan),
                    (heights(e, n + TerrainSlope.HalfSpan) - heights(e, n - TerrainSlope.HalfSpan)) / (2 * TerrainSlope.HalfSpan));
                b.Add(new TerrainPoint(e, n, heights(e, n) + SeasonHeight[season] + Gauss(rng) * HeightNoiseM, h,
                    g.RollDeg(h) + Gauss(rng) * AttitudeNoiseDeg, g.PitchDeg(h) + Gauss(rng) * AttitudeNoiseDeg, (byte)season));
            }
        }
        return b.Build();
    }

    /// <summary>The ground moved <paramref name="east"/>, <paramref name="north"/> metres: a map logged on another
    /// base station's position, or the field's plane set up elsewhere.</summary>
    public static Heights Shifted(ITerrain t, double east, double north) => (e, n) => t.Height(e - east, n - north);

    /// <summary>The ground with a tilt of <paramref name="deg"/> falling towards <paramref name="towardsDeg"/> added: a
    /// map wrong in its slope everywhere.</summary>
    public static Heights Tilted(ITerrain t, double deg, double towardsDeg)
    {
        double k = Math.Tan(deg * Math.PI / 180), s = Math.Sin(towardsDeg * Math.PI / 180), c = Math.Cos(towardsDeg * Math.PI / 180);
        return (e, n) => t.Height(e, n) - k * (e * s + n * c);
    }

    /// <summary>The ground mirrored across the path: a map of a field that falls the other way (the wrong field's file).</summary>
    public static Heights Mirrored(Course course) => (e, n) =>
    {
        var p = course.Path.Project(e, n);
        double lat = -p.Lateral;
        return course.Terrain.Height(p.E + Math.Cos(p.Heading) * lat, p.N - Math.Sin(p.Heading) * lat);
    };

    /// <summary>The ground as it was before a stretch of the path from <paramref name="from"/> to <paramref name="to"/>
    /// metres was regraded: there the map is level, the field is not.</summary>
    public static Heights Regraded(Course course, double from, double to) => (e, n) =>
    {
        var p = course.Path.Project(e, n);
        if (p.Station < from || p.Station > to) return course.Terrain.Height(e, n);
        return course.Terrain.Height(p.E, p.N);
    };

    private static double Gauss(Random r)
    {
        double u1 = 1 - r.NextDouble(), u2 = r.NextDouble();
        return Math.Sqrt(-2 * Math.Log(u1)) * Math.Cos(2 * Math.PI * u2);
    }
}
