// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System.Globalization;
using System.Text;
using AgOpenWeb.Models.GPS;
using AgOpenWeb.Models.ImplementSteer;
using AgOpenWeb.Services;
using AgOpenWeb.Services.Fields;

namespace AgOpenWeb.SlideSimulator.Tests;

/// <summary>
/// Ground maps made the way the app makes them from a field's files (phase 8's gate of AgOpenGPS's elevation files): an
/// earlier season's passes round a course logged by a tractor with its antenna 3 m up, written as this app's
/// <c>elevation.csv</c> or as AgOpenGPS's <c>Elevation.txt</c> (with an IMU's roll, or from a receiver with no tilt sensor),
/// then imported (<see cref="ElevationLogService.ImportAgOpenGpsFile"/>), read (<see cref="ElevationLogService.Read"/>)
/// and built (<see cref="TerrainSurfaceService.AddRows"/>) by the app's own code. The ground, the passes, the seasons and
/// the noise are <see cref="ElevationMaps.Logged"/>'s; each season's passes are driven as a snake, so each season is one
/// run of the log (a source of its own), as a day's work is.
/// </summary>
internal static class ElevationFileMaps
{
    public enum Writer
    {
        /// <summary>This app's elevation log: the ground under the tractor, from its roll and pitch.</summary>
        App,
        /// <summary>AgOpenGPS with an IMU (or a dual antenna): the antenna's place moved sideways by its roll, the
        /// antenna's height less the antenna height straight down, the heading in radians, the IMU's roll.</summary>
        AgOpenGpsWithRoll,
        /// <summary>AgOpenGPS with no tilt sensor: the antenna's place as it is, the roll 88888.</summary>
        AgOpenGpsNoRoll,
    }

    public const double AntennaHeight = 3.0;
    private static readonly double[] SeasonHeight = { 0.03, -0.02, 0.0, 0.05 };

    public static TerrainSurface Build(Course course, Writer writer, int seed = 1)
    {
        string dir = Path.Combine(Path.GetTempPath(), "aow-elevgate-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(dir);
        try
        {
            Write(course, writer, dir, seed);
            if (writer != Writer.App) ElevationLogService.ImportAgOpenGpsFile(dir);
            var rows = ElevationLogService.Read(dir, AntennaHeight);
            var b = new TerrainSurfaceBuilder();
            TerrainSurfaceService.AddRows(b, rows, null, out _, out _);
            return b.Build();
        }
        finally
        {
            try { Directory.Delete(dir, true); } catch (IOException) { }
        }
    }

    private static void Write(Course course, Writer writer, string dir, int seed)
    {
        var rng = new Random(seed);
        var heights = course.Terrain;
        var path = course.Path;
        var inv = CultureInfo.InvariantCulture;
        var app = new ElevationLogService { IsEnabled = true };
        var aog = new StringBuilder();
        aog.AppendLine("2026-December-09 10:00:00 AM").AppendLine("$FieldDir").AppendLine("Elevation").AppendLine("$Offsets")
            .AppendLine("0,0").AppendLine("Convergence").AppendLine("0").AppendLine("StartFix").AppendLine("45,-93")
            .AppendLine("Latitude,Longitude,Elevation,Quality,Easting,Northing,Heading,Roll");
        int passes = (int)(2 * ElevationMaps.HalfWidth / ElevationMaps.PassSpacing);
        // a row every 3 m (the log takes one after 2.9 m)
        const double step = 3.0;
        for (int season = 0; season < SeasonHeight.Length; season++)
        {
            bool back = false;
            for (int k = season; k <= passes; k += SeasonHeight.Length, back = !back)
            {
                double lat = -ElevationMaps.HalfWidth + k * ElevationMaps.PassSpacing;
                double from = -40, to = path.Length + 40;
                for (double t = 0; t <= to - from; t += step)
                {
                    double s = back ? to - t : from + t;
                    var p = path.At(Math.Clamp(s, 0, path.Length));
                    double run = s < 0 ? s : s > path.Length ? s - path.Length : 0;
                    double e = p.E + Math.Sin(p.Heading) * run + Math.Cos(p.Heading) * lat;
                    double n = p.N + Math.Cos(p.Heading) * run - Math.Sin(p.Heading) * lat;
                    double h = back ? p.Heading + Math.PI : p.Heading;
                    h = (h % (2 * Math.PI) + 2 * Math.PI) % (2 * Math.PI);
                    var g = TerrainSlope.At(heights, e, n);
                    double z = heights.Height(e, n) + SeasonHeight[season] + Gauss(rng) * ElevationMaps.HeightNoiseM;
                    double roll = g.RollDeg(h), pitch = g.PitchDeg(h);
                    // the antenna over the ground, leaning with the tractor
                    var (dE, dN, dUp) = GroundPoint.FromAntenna(h, roll, pitch, AntennaHeight);
                    double ae = e - dE, an = n - dN, au = z - dUp;
                    double rollRead = roll + Gauss(rng) * ElevationMaps.AttitudeNoiseDeg;
                    double pitchRead = pitch + Gauss(rng) * ElevationMaps.AttitudeNoiseDeg;
                    double hDeg = h * 180 / Math.PI;
                    if (writer == Writer.App)
                    {
                        app.LogPoint(45, -93, au, AntennaHeight, 4, ae, an, hDeg, rollRead, pitchRead, hDeg);
                        continue;
                    }
                    // AgOpenGPS (Position.designer.cs): pn.fix moved sideways by sin(roll) × −antenna height when the IMU
                    // reads a roll; pn.altitude − antenna height; pivotAxlePos.heading (radians); ahrs.imuRoll (88888: none)
                    double fe = ae, fn = an;
                    bool hasRoll = writer == Writer.AgOpenGpsWithRoll;
                    if (hasRoll)
                    {
                        double rcd = Math.Sin(rollRead * Math.PI / 180) * -AntennaHeight;
                        fe += Math.Cos(-h) * rcd;
                        fn += Math.Sin(-h) * rcd;
                    }
                    aog.Append("45.0000000,-93.0000000,")
                        .Append(Math.Round(au - AntennaHeight, 3).ToString(inv)).Append(",4,")
                        .Append(fe.ToString("N2", inv)).Append(',').Append(fn.ToString("N2", inv)).Append(',')
                        .Append(h.ToString("N3", inv)).Append(',')
                        .Append(hasRoll ? Math.Round(rollRead, 3).ToString(inv) : "88888").Append("\r\n");
                }
            }
        }
        if (writer == Writer.App) app.Flush(dir);
        else File.WriteAllText(Path.Combine(dir, "Elevation.txt"), aog.ToString());
    }

    private static double Gauss(Random r)
    {
        double u1 = 1 - r.NextDouble(), u2 = r.NextDouble();
        return Math.Sqrt(-2 * Math.Log(u1)) * Math.Cos(2 * Math.PI * u2);
    }
}
