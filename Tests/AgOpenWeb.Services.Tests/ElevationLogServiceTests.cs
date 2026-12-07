// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using System.IO;
using System.Linq;
using AgOpenWeb.Models.GPS;
using AgOpenWeb.Services;

namespace AgOpenWeb.Services.Tests;

/// <summary>The elevation log is elevation.csv: a header row, then a row per sample (#112: the
/// header is there even when the log was switched on for an existing field). Each row is the ground under the
/// tractor, its antenna taken back down its up axis through the roll and the pitch.</summary>
[TestFixture]
public class ElevationLogServiceTests
{
    private string _dir = null!;

    [SetUp]
    public void SetUp()
    {
        _dir = Path.Combine(Path.GetTempPath(), "aow-elev-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(_dir);
    }

    [TearDown]
    public void TearDown() { try { Directory.Delete(_dir, true); } catch { } }

    private string Csv => Path.Combine(_dir, ElevationLogService.FileName);

    [Test]
    public void FirstFlush_WritesTheHeaderFirst()
    {
        var svc = new ElevationLogService { IsEnabled = true };
        svc.LogPoint(32.5, -87.1, 100, 3, 4, 0, 0, 0, 0, 0, 0);
        svc.LogPoint(32.6, -87.2, 101, 3, 4, 10, 10, 0, 0, 0, 0);
        svc.Flush(_dir);

        Assert.That(File.ReadAllBytes(Csv)[0], Is.EqualTo((byte)'l'), "no byte-order mark");
        var lines = File.ReadAllLines(Csv);
        Assert.That(lines[0], Is.EqualTo("latitude,longitude,elevation,fixQuality,easting,northing,heading,roll,pitch"));
        Assert.That(lines[1], Is.EqualTo("32.500000000,-87.100000000,97.000,4,0.000,0.000,0.000,0.000,0.000"),
            "on level ground the antenna less its height, as before");
        Assert.That(lines, Has.Length.EqualTo(3));
    }

    [Test]
    public void LaterFlushes_AppendWithoutAnotherHeader()
    {
        var svc = new ElevationLogService { IsEnabled = true };
        svc.LogPoint(32.5, -87.1, 100, 3, 4, 0, 0, 0, 0, 0, 0);
        svc.Flush(_dir);
        svc.LogPoint(32.6, -87.2, 101, 3, 4, 10, 10, 0, 0, 0, 0);
        svc.Flush(_dir);

        var lines = File.ReadAllLines(Csv);
        Assert.That(lines, Has.Length.EqualTo(3));
        Assert.That(lines.Count(l => l.StartsWith("latitude,")), Is.EqualTo(1));
    }

    [Test]
    public void AgOpenGPS_ElevationTxt_IsImportedThenDeleted()
    {
        File.WriteAllLines(Path.Combine(_dir, "Elevation.txt"), new[]
        {
            "2025-June-15 10:30:00 AM", "$FieldDir", "Elevation", "$Offsets", "0,0", "Convergence", "0", "StartFix", "32.5,-87.1",
            "Latitude,Longitude,Elevation,Quality,Easting,Northing,Heading,Roll",
            "32.5000000,-87.1000000,97.000,4,0.000,0.000,0.000,0.000",
            "32.6000000,-87.2000000,98.000,4,10.000,10.000,0.000,0.000",
        });

        ElevationLogService.ImportAgOpenGpsFile(_dir);

        Assert.That(File.Exists(Path.Combine(_dir, "Elevation.txt")), Is.False);
        var lines = File.ReadAllLines(Csv);
        Assert.That(lines, Has.Length.EqualTo(3));
        Assert.That(lines[0], Is.EqualTo(ElevationLogService.Header));
        Assert.That(lines[1], Does.EndWith(",0.000,"), "an empty pitch: read as an older row");
        var read = ElevationLogService.Read(_dir, 3.0);
        Assert.That(read, Has.Count.EqualTo(2));
        Assert.That(read.All(p => p.Older), Is.True);
        Assert.That(read[0].Elevation, Is.EqualTo(97.0).Within(1e-9), "level ground: the row as it was");
    }

    [Test]
    public void A_file_begun_before_the_pitch_column_gets_it_before_new_rows_go_in()
    {
        File.WriteAllLines(Csv, new[]
        {
            ElevationLogService.OlderHeader,
            "32.5000000,-87.1000000,97.000,4,0.000,0.000,0.000,0.000",
        });
        var svc = new ElevationLogService { IsEnabled = true };
        svc.LogPoint(32.6, -87.2, 101, 3, 4, 10, 10, 0, 0, 0, 0);
        svc.Flush(_dir);

        var lines = File.ReadAllLines(Csv);
        Assert.That(lines, Has.Length.EqualTo(3));
        Assert.That(lines[0], Is.EqualTo(ElevationLogService.Header));
        Assert.That(lines[1], Is.EqualTo("32.5000000,-87.1000000,97.000,4,0.000,0.000,0.000,0.000,"));
        var read = ElevationLogService.Read(_dir, 3.0);
        Assert.That(read.Select(p => p.Older), Is.EqualTo(new[] { true, false }));
        Assert.That(File.Exists(Csv + ".new"), Is.False);
    }

    [Test]
    public void An_older_row_is_read_with_the_correction_from_its_own_roll()
    {
        // logged as the antenna less its height straight down, tilted 8° right heading north
        const double h = 3.2;
        File.WriteAllLines(Csv, new[]
        {
            ElevationLogService.OlderHeader,
            string.Create(System.Globalization.CultureInfo.InvariantCulture, $"52.0000000,5.0000000,{100 - h:F3},4,50.000,60.000,0.000,8.000"),
        });
        var p = ElevationLogService.Read(_dir, h).Single();
        Assert.That(p.Older, Is.True);
        Assert.That(p.Pitch, Is.EqualTo(0));
        double r = 8 * Math.PI / 180;
        Assert.That(p.Easting, Is.EqualTo(50 - h * Math.Sin(r)).Within(1e-6));
        Assert.That(p.Northing, Is.EqualTo(60).Within(1e-6));
        Assert.That(p.Elevation, Is.EqualTo(100 - h * Math.Cos(r)).Within(1e-6));
        Assert.That(p.Longitude, Is.LessThan(5.0), "moved west with it");
    }

    [Test]
    public void A_roll_or_pitch_that_is_no_reading_logs_the_ground_straight_under_the_antenna()
    {
        var svc = new ElevationLogService { IsEnabled = true };
        svc.LogPoint(32.5, -87.1, 100, 3, 4, 0, 0, 90, 88888, 65535, 90);
        svc.Flush(_dir);
        var p = ElevationLogService.Read(_dir, 3).Single();
        Assert.That((p.Easting, p.Northing, p.Elevation, p.Roll, p.Pitch), Is.EqualTo((0.0, 0.0, 97.0, 0.0, 0.0)));
    }

    /// <summary>The phase 1 gate: a tractor standing on a side hill, its wheels on the ground and its antenna along the
    /// ground's own normal, the roll and the pitch read off the slope as an inclinometer would. Every point logged lands
    /// on the ground under the tractor within 2 cm, across and along, and in height, at every heading.</summary>
    [Test]
    public void Side_hill_points_land_under_the_wheels_within_2_cm()
    {
        const double h = 3.2, lat0 = 52.0, lon0 = 5.0;
        var svc = new ElevationLogService { IsEnabled = true };
        var expected = new System.Collections.Generic.List<(double E, double N, double Up, double Lat, double Lon)>();
        int k = 0;
        foreach (double slopeDeg in new[] { 4.0, 8.0, 12.0 })
        foreach (double downhillDeg in new[] { 0.0, 70.0, 200.0 })
        foreach (double headingDeg in new[] { 0.0, 45.0, 90.0, 135.0, 180.0, 225.0, 270.0, 315.0 })
        {
            double s = slopeDeg * Math.PI / 180, d = downhillDeg * Math.PI / 180, th = headingDeg * Math.PI / 180;
            // the ground's normal leans to the downhill side
            var nrm = (E: Math.Sin(s) * Math.Sin(d), N: Math.Sin(s) * Math.Cos(d), U: Math.Cos(s));
            // the tractor's forward axis: its heading laid on the slope
            var f = (E: Math.Sin(th), N: Math.Cos(th), U: 0.0);
            double fn = f.E * nrm.E + f.N * nrm.N;
            var F = Norm((f.E - fn * nrm.E, f.N - fn * nrm.N, -fn * nrm.U));
            // right = forward x up
            var R = Norm((F.N * nrm.U - F.U * nrm.N, F.U * nrm.E - F.E * nrm.U, F.E * nrm.N - F.N * nrm.E));
            double pitchDeg = Math.Asin(F.U) * 180 / Math.PI;      // nose up +
            double rollDeg = -Math.Asin(R.U) * 180 / Math.PI;      // right side down +

            // the ground point, 30 m apart each, and the antenna on its normal
            double gE = 30.0 * k, gN = 7.0 * k, gUp = 100 + 0.5 * k;
            k++;
            var (gLat, gLon) = GroundPoint.Move(lat0, lon0, gE, gN);
            double aE = gE + h * nrm.E, aN = gN + h * nrm.N, aUp = gUp + h * nrm.U;
            var (aLat, aLon) = GroundPoint.Move(lat0, lon0, aE, aN);
            svc.LogPoint(aLat, aLon, aUp, h, 4, aE, aN, headingDeg, rollDeg, pitchDeg, headingDeg);
            expected.Add((gE, gN, gUp, gLat, gLon));
        }
        svc.Flush(_dir);

        var read = ElevationLogService.Read(_dir, h);
        Assert.That(read, Has.Count.EqualTo(expected.Count));
        for (int i = 0; i < read.Count; i++)
        {
            var p = read[i];
            var x = expected[i];
            Assert.That(p.Older, Is.False);
            Assert.That(Math.Sqrt((p.Easting - x.E) * (p.Easting - x.E) + (p.Northing - x.N) * (p.Northing - x.N)),
                Is.LessThan(0.02), $"point {i}: across and along");
            Assert.That(Math.Abs(p.Elevation - x.Up), Is.LessThan(0.02), $"point {i}: height");
            double latM = (p.Latitude - x.Lat) * 111_250, lonM = (p.Longitude - x.Lon) * 111_250 * Math.Cos(lat0 * Math.PI / 180);
            Assert.That(Math.Sqrt(latM * latM + lonM * lonM), Is.LessThan(0.02), $"point {i}: latitude and longitude");
        }

        // the antenna less its height straight down was off by 0.45 m across at 8°
        var straightDown = h * Math.Sin(8 * Math.PI / 180);
        Assert.That(straightDown, Is.GreaterThan(0.4));
    }

    private static (double E, double N, double U) Norm((double E, double N, double U) v)
    {
        double l = Math.Sqrt(v.E * v.E + v.N * v.N + v.U * v.U);
        return (v.E / l, v.N / l, v.U / l);
    }
}
