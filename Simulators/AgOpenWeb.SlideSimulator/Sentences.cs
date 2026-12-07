// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System.Globalization;
using System.Text;
using AgOpenWeb.Models;

namespace AgOpenWeb.SlideSimulator;

/// <summary>
/// The fixes as the AiO boards send them: <c>$PAOGI</c> for the tractor's dual receiver (heading and roll from the
/// antennas), <c>$PANDA</c> for a single receiver with an IMU, and the implement board's <c>$PANDA</c> with its WORK input.
/// The field's plane is put on the earth at <see cref="Origin"/> (south-west Iowa by default) with the app's own
/// <see cref="LocalPlane"/>, so the app reads a fix back to the same east and north. For the phases that feed the real
/// GPS cycle and the implement port.
/// </summary>
public sealed class Sentences(double originLatitude = 41.0200, double originLongitude = -95.4500)
{
    private readonly LocalPlane _plane = new(new Wgs84(originLatitude, originLongitude), new SharedFieldProperties());

    public Wgs84 Origin => _plane.Origin;

    public LocalPlane Plane => _plane;

    /// <summary>The tractor's fix: <c>$PAOGI</c> with a heading, or <c>$PANDA</c> with the IMU's heading when
    /// <paramref name="dual"/> is false.</summary>
    public string Tractor(in TractorFix f, bool dual = true) =>
        Build(dual ? "PAOGI" : "PANDA", f.TimeCs, f.AntennaE, f.AntennaN, f.AntennaUp, f.FixQuality, f.SpeedMs,
            f.HeadingDeg, f.RollDeg, f.PitchDeg, f.YawRateDegS, null);

    /// <summary>The implement board's fix: <c>$PANDA</c> with its IMU's heading and roll (65535 and empty with no
    /// IMU), and W1 / W0 for the WORK input.</summary>
    public string Implement(in ImplementFix f) =>
        Build("PANDA", f.TimeCs, f.AntennaE, f.AntennaN, f.AntennaUp, f.FixQuality, 0, f.HeadingDeg, f.RollDeg, double.NaN, double.NaN,
            f.InWork ? "W1" : "W0");

    private string Build(string kind, int timeCs, double e, double n, double up, int fix, double speedMs,
        double heading, double roll, double pitch, double yawRate, string? work)
    {
        var ci = CultureInfo.InvariantCulture;
        var ll = _plane.ConvertGeoCoordToWgs84(new GeoCoord(n, e));
        bool paogi = kind == "PAOGI";
        var sb = new StringBuilder(160);
        sb.Append('$').Append(kind).Append(',');
        int h = timeCs / 360000, m = timeCs / 6000 % 60, s = timeCs / 100 % 60, hund = timeCs % 100;
        sb.Append(string.Create(ci, $"{h:00}{m:00}{s:00}.{hund:00}")).Append(',');
        sb.Append(Degrees(Math.Abs(ll.Latitude), 2)).Append(',').Append(ll.Latitude >= 0 ? 'N' : 'S').Append(',');
        sb.Append(Degrees(Math.Abs(ll.Longitude), 3)).Append(',').Append(ll.Longitude >= 0 ? 'E' : 'W').Append(',');
        sb.Append(fix.ToString(ci)).Append(",14,0.7,");
        sb.Append(up.ToString("0.000", ci)).Append(",1.0,");
        sb.Append((speedMs / 0.514444).ToString("0.000", ci)).Append(',');
        if (double.IsFinite(heading)) sb.Append(paogi ? heading.ToString("0.00", ci) : ((int)Math.Round(heading * 10)).ToString(ci));
        else if (!paogi) sb.Append("65535");
        sb.Append(',');
        if (double.IsFinite(roll)) sb.Append(paogi ? roll.ToString("0.00", ci) : ((int)Math.Round(roll * 10)).ToString(ci));
        sb.Append(',');
        if (double.IsFinite(pitch)) sb.Append(pitch.ToString("0.00", ci));
        sb.Append(',');
        if (double.IsFinite(yawRate)) sb.Append(yawRate.ToString("0.00", ci));
        if (work != null) sb.Append(',').Append(work);
        byte sum = 0;
        for (int i = 1; i < sb.Length; i++) sum ^= (byte)sb[i];
        sb.Append('*').Append(sum.ToString("X2", ci));
        return sb.ToString();
    }

    private static string Degrees(double value, int degreeDigits)
    {
        int d = (int)value;
        double minutes = (value - d) * 60;
        return d.ToString(new string('0', degreeDigits), CultureInfo.InvariantCulture)
            + minutes.ToString("00.0000000", CultureInfo.InvariantCulture);
    }
}
