// AgOpenWeb
// Copyright (C) 2024-2025 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

namespace AgOpenWeb.Services.Interfaces;

/// <summary>
/// Logs the ground under the tractor to the field's elevation.csv when enabled and a field is open
/// (lat, lon, elevation, fix quality, easting, northing, heading, roll, pitch): the antenna taken back down
/// the tractor's up axis through its roll and pitch. Only logs when vehicle moves >2.9m since last sample.
/// </summary>
public interface IElevationLogService
{
    bool IsEnabled { get; set; }

    /// <summary>Log the ground under the antenna if the distance gate is satisfied (>2.9m since last).</summary>
    /// <param name="latitude">The antenna's (the tractor's receiver), as are longitude, altitude, easting and northing.</param>
    /// <param name="heading">The fix's heading, degrees, written to the file as it is.</param>
    /// <param name="roll">The tractor's roll, degrees, + right side down.</param>
    /// <param name="pitch">The tractor's pitch, degrees, + nose up; 0 with no pitch sensor.</param>
    /// <param name="vehicleHeadingDeg">The tractor's heading, degrees, that the antenna is taken back along.</param>
    void LogPoint(double latitude, double longitude, double altitude,
        double antennaHeight, int fixQuality,
        double easting, double northing, double heading, double roll, double pitch, double vehicleHeadingDeg);

    /// <summary>Flush buffered rows to elevation.csv (starting it with its header row).</summary>
    void Flush(string fieldDirectory);

    /// <summary>Clear buffer (on field close).</summary>
    void Clear();
}
