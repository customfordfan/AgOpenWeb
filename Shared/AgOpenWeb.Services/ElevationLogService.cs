// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using AgOpenWeb.Models.GPS;
using AgOpenWeb.Services.Interfaces;

namespace AgOpenWeb.Services;

/// <summary>
/// Logs the ground's height to elevation.csv in the field directory: one header row, then a row per sample once the
/// vehicle has moved more than 2.9 m (AgOpenGPS's sampling). Each row is the ground under the tractor's antenna, the
/// antenna taken back down the tractor's own up axis by its height through the roll and the pitch
/// (<see cref="GroundPoint"/>): its latitude, longitude, easting and northing too, not only its height. The tractor's
/// receiver only, never an implement's (an implement rises, lowers and works at different heights).
///
/// <para>Rows written before the <c>pitch</c> column (and AgOpenGPS's <c>Elevation.txt</c>) are the antenna's place
/// less its height straight down: their <c>pitch</c> cell is empty, and <see cref="Read"/> corrects them from their own
/// roll (pitch 0) and marks them as older.</para>
///
/// <para>Thread: the host loop owns it (the view model logs each fix and flushes on save there).</para>
/// </summary>
public class ElevationLogService : IElevationLogService
{
    public const string FileName = "elevation.csv";
    public const string Header = "latitude,longitude,elevation,fixQuality,easting,northing,heading,roll,pitch";
    /// <summary>The header before the pitch column: its rows are the antenna less its height straight down.</summary>
    public const string OlderHeader = "latitude,longitude,elevation,fixQuality,easting,northing,heading,roll";

    private const double MinDistanceMeters = 2.9;
    private const double MinDistanceSq = MinDistanceMeters * MinDistanceMeters;

    private readonly StringBuilder _buffer = new();
    private double _lastEasting = double.NaN;
    private double _lastNorthing = double.NaN;

    public bool IsEnabled { get; set; }

    public void LogPoint(double latitude, double longitude, double altitude,
        double antennaHeight, int fixQuality,
        double easting, double northing, double heading, double roll, double pitch, double vehicleHeadingDeg)
    {
        if (!IsEnabled) return;

        // Distance gate: only log when moved >2.9m
        if (!double.IsNaN(_lastEasting))
        {
            double dx = easting - _lastEasting;
            double dy = northing - _lastNorthing;
            if (dx * dx + dy * dy < MinDistanceSq)
                return;
        }

        _lastEasting = easting;
        _lastNorthing = northing;

        // the ground under the antenna, along the tractor's up axis (a roll or pitch that is no reading is 0)
        double rollUsed = GroundPoint.Angle(roll), pitchUsed = GroundPoint.Angle(pitch);
        double h = double.IsFinite(antennaHeight) ? antennaHeight : 0;
        double headingDeg = double.IsFinite(vehicleHeadingDeg) ? vehicleHeadingDeg : heading;
        var (dE, dN, dUp) = GroundPoint.FromAntenna(headingDeg * Math.PI / 180.0, rollUsed, pitchUsed, h);
        var (lat, lon) = GroundPoint.Move(latitude, longitude, dE, dN);

        _buffer.AppendLine(string.Format(CultureInfo.InvariantCulture,
            "{0:F9},{1:F9},{2:F3},{3},{4:F3},{5:F3},{6:F3},{7:F3},{8:F3}",
            lat, lon, altitude + dUp, fixQuality,
            easting + dE, northing + dN, heading, rollUsed, pitchUsed));
    }

    public void Flush(string fieldDirectory)
    {
        if (_buffer.Length == 0) return;
        AppendRows(fieldDirectory, _buffer.ToString());
        _buffer.Clear();
    }

    public void Clear()
    {
        _buffer.Clear();
        _lastEasting = double.NaN;
        _lastNorthing = double.NaN;
    }

    // Plain UTF-8: a byte-order mark shows up as junk before "latitude" in some CSV tools.
    private static readonly Encoding Utf8 = new UTF8Encoding(encoderShouldEmitUTF8Identifier: false);

    private static void AppendRows(string fieldDirectory, string rows)
    {
        var path = Path.Combine(fieldDirectory, FileName);
        if (!File.Exists(path))
            File.WriteAllText(path, Header + Environment.NewLine, Utf8);
        else
            UpgradeOlderFile(path);
        File.AppendAllText(path, rows, Utf8);
    }

    /// <summary>A file begun before the pitch column gets it, empty on each of its rows (so they read as older), once,
    /// before rows with a pitch go in: one header for every row. Written aside and put in its place whole.</summary>
    private static void UpgradeOlderFile(string path)
    {
        string? first;
        using (var r = new StreamReader(path, Utf8)) first = r.ReadLine();
        if (first == null || first.Trim() != OlderHeader) return;
        string temp = path + ".new";
        using (var r = new StreamReader(path, Utf8))
        using (var w = new StreamWriter(temp, false, Utf8))
        {
            r.ReadLine();
            w.WriteLine(Header);
            string? line;
            while ((line = r.ReadLine()) != null)
            {
                if (line.Trim().Length == 0) continue;
                w.WriteLine(line.TrimEnd() + ",");
            }
        }
        File.Move(temp, path, overwrite: true);
    }

    /// <summary>One point of the ground, as <see cref="Read"/> gives it. <see cref="Older"/>: the row was the antenna
    /// less its height straight down (written before the pitch column, or AgOpenGPS's), corrected here from its own roll
    /// with pitch 0 and the antenna height given, which may not be the one it was logged with.</summary>
    public readonly record struct GroundSample(
        double Latitude, double Longitude, double Elevation, int FixQuality,
        double Easting, double Northing, double Heading, double Roll, double Pitch, bool Older);

    /// <summary>The ground points of a field's elevation.csv, each the ground under the tractor (older rows corrected
    /// from their own roll, pitch 0, and marked); rows that do not read are left out. Empty with no file.</summary>
    /// <param name="antennaHeight">The tractor's antenna height, for the older rows only.</param>
    public static List<GroundSample> Read(string fieldDirectory, double antennaHeight)
    {
        var list = new List<GroundSample>();
        var path = Path.Combine(fieldDirectory, FileName);
        if (!File.Exists(path)) return list;
        var inv = CultureInfo.InvariantCulture;
        double h = double.IsFinite(antennaHeight) ? antennaHeight : 0;
        foreach (var raw in File.ReadLines(path, Utf8))
        {
            var f = raw.Trim().Split(',');
            if (f.Length < 8 || !double.TryParse(f[0], NumberStyles.Float, inv, out double lat)) continue;
            var v = new double[8];
            bool ok = true;
            for (int i = 0; i < 8 && ok; i++)
                ok = double.TryParse(f[i], NumberStyles.Float, inv, out v[i]);
            if (!ok) continue;
            int quality = (int)v[3];
            bool older = f.Length < 9 || f[8].Trim().Length == 0;
            if (!older && double.TryParse(f[8], NumberStyles.Float, inv, out double pitch))
            {
                list.Add(new GroundSample(v[0], v[1], v[2], quality, v[4], v[5], v[6], v[7], pitch, false));
                continue;
            }
            if (!older) continue;   // a pitch that does not read
            // the antenna less its height straight down: the antenna back, then down its up axis through the roll
            double roll = GroundPoint.Angle(v[7]);
            var (dE, dN, dUp) = GroundPoint.FromAntenna(v[6] * Math.PI / 180.0, roll, 0, h);
            var (glat, glon) = GroundPoint.Move(v[0], v[1], dE, dN);
            list.Add(new GroundSample(glat, glon, v[2] + h + dUp, quality, v[4] + dE, v[5] + dN, v[6], roll, 0, true));
        }
        return list;
    }

    /// <summary>
    /// Import AgOpenGPS's Elevation.txt (field metadata lines, then a
    /// "Latitude,Longitude,Elevation,Quality,Easting,Northing,Heading,Roll" header and rows in
    /// that order) into elevation.csv, then delete it.
    /// </summary>
    public static void ImportAgOpenGpsFile(string fieldDirectory)
    {
        var path = Path.Combine(fieldDirectory, "Elevation.txt");
        if (!File.Exists(path))
            return;
        var lines = File.ReadAllLines(path);
        int header = Array.FindIndex(lines, l => l.TrimStart().StartsWith("Latitude,", StringComparison.OrdinalIgnoreCase));
        var rows = header < 0 ? Enumerable.Empty<string>() : lines.Skip(header + 1)
            .Select(l => l.Trim())
            .Where(l => l.Split(',') is { Length: 8 } f &&
                        f.All(x => double.TryParse(x, NumberStyles.Float, CultureInfo.InvariantCulture, out _)));
        // read as older rows: the antenna less its height straight down, an empty pitch
        var text = string.Concat(rows.Select(r => r + "," + Environment.NewLine));
        if (text.Length > 0)
            AppendRows(fieldDirectory, text);
        File.Delete(path);
    }
}
