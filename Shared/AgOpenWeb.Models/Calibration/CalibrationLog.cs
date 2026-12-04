// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using System.Collections.Generic;

namespace AgOpenWeb.Models.Calibration;

/// <summary>
/// The calibrations measured on the vehicle profile in use (<see cref="Configuration.ConfigurationStore.Calibrations"/>;
/// fork only): every step that measures adds what it measured here, and <c>CalibrationHistoryService</c> writes each
/// one to that vehicle's history file as it comes (<see cref="Recorded"/>) and puts the vehicle's history back here when
/// another vehicle profile is in use. A later feature reads the last one of a kind with <see cref="Latest"/>.
/// <para>A record stays in <see cref="Unwritten"/> until the history service has it on the disk: one added while no
/// service follows (after the backend's stop: the next start writes it, on Android and iOS where the process outlives
/// the backend), or one the disk refused (written before the next one).</para>
/// <para>Thread: the host loop's, where the steer wizard, the line tune and the AutoSteer page run; nothing here
/// locks.</para>
/// </summary>
public sealed class CalibrationLog
{
    /// <summary>The records kept in memory (the newest); the history file keeps every one.</summary>
    public const int Kept = 500;

    private readonly List<CalibrationRecord> _records = new();
    private readonly List<CalibrationRecord> _unwritten = new();
    private readonly Func<string> _vehicle;

    public CalibrationLog(Func<string> vehicle) => _vehicle = vehicle;

    /// <summary>The clock a record is stamped with; tests set it.</summary>
    public Func<DateTimeOffset> Clock { get; set; } = () => DateTimeOffset.UtcNow;

    /// <summary>The vehicle's records, oldest first.</summary>
    public IReadOnlyList<CalibrationRecord> Records => _records;

    /// <summary>A record was added (not when the history is put back): it is written to the history file.</summary>
    public event Action<CalibrationRecord>? Recorded;

    /// <summary>The records not on the disk yet, oldest first, whatever vehicle they were measured on (at most
    /// <see cref="Kept"/>: the oldest is let go past that).</summary>
    public IReadOnlyList<CalibrationRecord> Unwritten => _unwritten;

    /// <summary>Keep <paramref name="record"/>, stamped with the time and the vehicle profile in use when it has none
    /// (a run that names the vehicle it started on keeps that one).</summary>
    public CalibrationRecord Add(CalibrationRecord record)
    {
        if (record.When == default)
            record.When = Clock();
        string current = _vehicle() ?? "";
        if (string.IsNullOrEmpty(record.Vehicle))
            record.Vehicle = current;
        // One measured on a vehicle profile that is no longer in use (a run that ended as another was loaded) goes to
        // that vehicle's file only.
        if (record.Vehicle == current)
            Keep(record);
        _unwritten.Add(record);
        if (_unwritten.Count > Kept)
            _unwritten.RemoveRange(0, _unwritten.Count - Kept);
        Recorded?.Invoke(record);
        return record;
    }

    /// <summary>The history service has <paramref name="record"/> on the disk.</summary>
    public void Written(CalibrationRecord record) => _unwritten.Remove(record);

    /// <summary>A vehicle profile renamed: the records of it not on the disk yet go to the new name's history.</summary>
    public void Renamed(string oldName, string newName)
    {
        foreach (var r in _unwritten)
            if (r.Vehicle == oldName)
                r.Vehicle = newName;
    }

    /// <summary>The history of another vehicle profile, read from its file (oldest first), with that vehicle's records
    /// not on the disk yet after it: nothing is written.</summary>
    public void Replace(IEnumerable<CalibrationRecord> records)
    {
        _records.Clear();
        foreach (var r in records)
            Keep(r);
        string current = _vehicle() ?? "";
        foreach (var r in _unwritten)
            if (r.Vehicle == current && !_records.Contains(r))
                Keep(r);
    }

    /// <summary>The newest record of <paramref name="kind"/>, or of that kind with that outcome; null when there is none.</summary>
    public CalibrationRecord? Latest(string kind, string? outcome = null)
    {
        for (int i = _records.Count - 1; i >= 0; i--)
            if (_records[i].Kind == kind && (outcome == null || _records[i].Outcome == outcome))
                return _records[i];
        return null;
    }

    private void Keep(CalibrationRecord record)
    {
        _records.Add(record);
        if (_records.Count > Kept)
            _records.RemoveRange(0, _records.Count - Kept);
    }
}
