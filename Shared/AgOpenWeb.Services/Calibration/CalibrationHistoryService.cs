// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using System.Collections.Generic;
using System.ComponentModel;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using System.Text.Json;
using System.Text.Json.Serialization;
using AgOpenWeb.Models.Calibration;
using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Services.Interfaces;
using AgOpenWeb.Services.Threading;
using Microsoft.Extensions.Logging;

namespace AgOpenWeb.Services.Calibration;

/// <summary>
/// Each vehicle profile's calibration history (fork only): every value a calibration measured (the steer wizard's
/// zeros, motor test, locks, circles and wheel tuning, Smart WAS, Tune on Line), with the date, the setting it gave
/// and whether the setting was changed from it, even when nothing reads it yet. Renato's rule (30 Nov 2026): a value
/// measured once and thrown away has to be measured again on the tractor when a later feature needs it. The steps add
/// what they measured to <see cref="ConfigurationStore.Calibrations"/>; this writes each record, as it comes, as one
/// JSON line of <c>&lt;data folder&gt;/Calibrations/&lt;vehicle profile&gt;.jsonl</c>, puts the vehicle's history back
/// in the store when another vehicle profile is in use (loaded, saved as a new one, renamed), moves the file with a
/// rename, and writes the bug report's <c>calibrations.txt</c> (<see cref="Report"/>). The file is never deleted:
/// deleting a vehicle profile leaves its history, and a profile made again under that name finds it.
///
/// <para><b>Thread.</b> The host loop owns the history: the steps add records there (the steer wizard, the line tune and
/// the AutoSteer page run there), the vehicle profile changes there (the picker's commands), and the bug report is read
/// there; each record is written there, one small append. <see cref="Start"/> and <see cref="Stop"/> run there, called
/// by the backend (<c>WebBackend</c>); debug and test builds fail a write from another thread.</para>
/// </summary>
public sealed class CalibrationHistoryService
{
    public const string FolderName = "Calibrations";
    public const string Extension = ".jsonl";

    /// <summary>The records the bug report lists in full (the newest); the file keeps every one.</summary>
    public const int ReportedInFull = 100;

    private static readonly JsonSerializerOptions Json = new()
    {
        PropertyNamingPolicy = JsonNamingPolicy.CamelCase,
        PropertyNameCaseInsensitive = true,
        WriteIndented = false,
        NumberHandling = JsonNumberHandling.AllowNamedFloatingPointLiterals,
        // The operator's profile names and the steps' words (°, accents) as they are: read as JSON, never as HTML.
        Encoder = System.Text.Encodings.Web.JavaScriptEncoder.UnsafeRelaxedJsonEscaping,
    };

    private readonly ConfigurationStore _store;
    private readonly IConfigurationService? _configService;
    private readonly IUiDispatcher _host;
    private readonly ILogger? _log;
    private string _vehicle = "";
    private bool _started;

    public CalibrationHistoryService(ConfigurationStore store, IUiDispatcher host,
        IConfigurationService? configService = null, ILoggerFactory? logs = null, string? folder = null)
    {
        _store = store;
        _host = host;
        _configService = configService;
        _log = logs?.CreateLogger("Calibration");
        Folder = folder ?? Path.Combine(AppDataRoot.Documents, FolderName);
    }

    /// <summary>The folder the histories are in, one file per vehicle profile.</summary>
    public string Folder { get; }

    /// <summary>A record that could not be written (the disk), for the bug report: the last one's reason.</summary>
    public string? LastWriteError { get; private set; }

    /// <summary>Follow the store's records and the vehicle profile in use, and read that vehicle's history. On the host
    /// loop, once, by the backend, after the profiles are loaded.</summary>
    public void Start()
    {
        OwnerThread.Assert(_host, "The calibration history");
        if (_started)
            return;
        _started = true;
        _store.Calibrations.Recorded += Write;
        _store.PropertyChanged += OnStoreChanged;
        if (_configService != null)
            _configService.VehicleProfileRenamed += OnVehicleRenamed;
        ReadVehicle();
    }

    /// <summary>Stop following (the backend's stop). Every record is on disk already.</summary>
    public void Stop()
    {
        if (!_started)
            return;
        _started = false;
        _store.Calibrations.Recorded -= Write;
        _store.PropertyChanged -= OnStoreChanged;
        if (_configService != null)
            _configService.VehicleProfileRenamed -= OnVehicleRenamed;
    }

    /// <summary>The history file of <paramref name="vehicle"/> in <paramref name="folder"/>.</summary>
    public static string FileFor(string folder, string vehicle) => Path.Combine(folder, SafeName(vehicle) + Extension);

    /// <summary>A vehicle profile's name as a file name: what a file name can't hold becomes "_".</summary>
    internal static string SafeName(string vehicle)
    {
        if (string.IsNullOrWhiteSpace(vehicle))
            return "_";
        var bad = Path.GetInvalidFileNameChars();
        var sb = new StringBuilder(vehicle.Length);
        foreach (char c in vehicle.Trim())
            sb.Append(Array.IndexOf(bad, c) >= 0 || c is '/' or '\\' or ':' ? '_' : c);
        string name = sb.ToString();
        return name is "." or ".." ? "_" : name;
    }

    /// <summary>One record as its line of the history file.</summary>
    public static string ToLine(CalibrationRecord record) => JsonSerializer.Serialize(record, Json);

    /// <summary>A line of the history file read back, or null when it is not a record (a line cut short by a power cut).</summary>
    public static CalibrationRecord? FromLine(string line)
    {
        if (string.IsNullOrWhiteSpace(line))
            return null;
        try
        {
            var r = JsonSerializer.Deserialize<CalibrationRecord>(line, Json);
            return r is { Kind.Length: > 0 } ? r : null;
        }
        catch (JsonException)
        {
            return null;
        }
    }

    /// <summary>Every record of <paramref name="vehicle"/>'s history, oldest first; none when there is no file.</summary>
    public IReadOnlyList<CalibrationRecord> Read(string vehicle)
    {
        var list = new List<CalibrationRecord>();
        string path = FileFor(Folder, vehicle);
        try
        {
            if (File.Exists(path))
                foreach (var line in File.ReadLines(path, Encoding.UTF8))
                    if (FromLine(line) is { } r)
                        list.Add(r);
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException)
        {
            _log?.LogWarning("The calibration history of {Vehicle} could not be read: {Error}", vehicle, ex.Message);
        }
        return list;
    }

    private void Write(CalibrationRecord record)
    {
        OwnerThread.Assert(_host, "The calibration history");
        string path = FileFor(Folder, record.Vehicle);
        try
        {
            Directory.CreateDirectory(Folder);
            File.AppendAllText(path, ToLine(record) + "\n", new UTF8Encoding(false));
            LastWriteError = null;
            _log?.LogInformation("[Calibration] {Title} ({Outcome}) kept for {Vehicle}: {Summary}",
                CalibrationKinds.Title(record.Kind), record.Outcome, record.Vehicle, record.Summary);
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException)
        {
            // Still in memory and in this session's bug report; the next record tries the disk again.
            LastWriteError = ex.Message;
            _log?.LogWarning("[Calibration] {Title} measured on {Vehicle} could not be written to {Path}: {Error}",
                CalibrationKinds.Title(record.Kind), record.Vehicle, path, ex.Message);
        }
    }

    // A vehicle profile loaded, saved as a new one or renamed: the history in the store becomes that vehicle's.
    private void OnStoreChanged(object? sender, PropertyChangedEventArgs e)
    {
        if (e.PropertyName == nameof(ConfigurationStore.ActiveVehicleProfileName))
            ReadVehicle();
    }

    private void ReadVehicle()
    {
        OwnerThread.Assert(_host, "The calibration history");
        _vehicle = _store.ActiveVehicleProfileName ?? "";
        _store.Calibrations.Replace(Read(_vehicle));
    }

    // A vehicle profile renamed: its history goes with it (the active one's name changed before this, and found none).
    private void OnVehicleRenamed(object? sender, VehicleProfileRename e)
    {
        OwnerThread.Assert(_host, "The calibration history");
        string from = FileFor(Folder, e.OldName), to = FileFor(Folder, e.NewName);
        try
        {
            if (File.Exists(from) && !string.Equals(from, to, StringComparison.Ordinal))
            {
                // A history kept under the new name before (a profile of that name deleted) is kept: this one is added to it.
                if (File.Exists(to))
                {
                    File.AppendAllText(to, File.ReadAllText(from, Encoding.UTF8), new UTF8Encoding(false));
                    File.Delete(from);
                }
                else
                {
                    File.Move(from, to);
                }
                _log?.LogInformation("[Calibration] The history of {Old} now belongs to {New}", e.OldName, e.NewName);
            }
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException)
        {
            _log?.LogWarning("[Calibration] The history of {Old} could not be moved to {New}: {Error}", e.OldName, e.NewName, ex.Message);
        }
        if (string.Equals(_store.ActiveVehicleProfileName, e.NewName, StringComparison.Ordinal))
            ReadVehicle();
    }

    /// <summary>
    /// The bug report's <c>calibrations.txt</c>: the vehicle in use's history, newest first (the newest
    /// <see cref="ReportedInFull"/> in full: every value, table and note), and the other vehicles that have one.
    /// </summary>
    public string Report()
    {
        var sb = new StringBuilder();
        var records = _store.Calibrations.Records;
        string vehicle = _store.ActiveVehicleProfileName ?? "";
        sb.Append(Inv($"Calibrations measured on the vehicle profile \"{vehicle}\": {records.Count}"));
        sb.Append(Inv($" (file {FolderName}/{SafeName(vehicle)}{Extension})"));
        sb.Append(records.Count > ReportedInFull ? Inv($", the newest {ReportedInFull} below.\n") : ".\n");
        if (LastWriteError != null)
            sb.Append("The last record could not be written to the disk: ").Append(LastWriteError).Append('\n');
        var others = OtherVehicles(vehicle);
        if (others.Count > 0)
            sb.Append("Other vehicle profiles with a calibration history: ").Append(string.Join(", ", others)).Append('\n');
        foreach (var r in records.Reverse().Take(ReportedInFull))
            Describe(sb.Append('\n'), r);
        return sb.ToString();
    }

    /// <summary>One record in words, all its numbers, as in <c>calibrations.txt</c>.</summary>
    public static StringBuilder Describe(StringBuilder sb, CalibrationRecord r)
    {
        sb.Append(r.When.UtcDateTime.ToString("yyyy-MM-dd HH:mm:ss", CultureInfo.InvariantCulture)).Append(" UTC  ")
          .Append(CalibrationKinds.Title(r.Kind)).Append(": ").Append(r.Outcome);
        if (!string.IsNullOrEmpty(r.Vehicle))
            sb.Append(" (").Append(r.Vehicle).Append(')');
        sb.Append('\n');
        if (r.Summary.Length > 0)
            sb.Append("  ").Append(r.Summary).Append('\n');
        if (r.Values.Count > 0)
            sb.Append("  ").Append(string.Join(", ", r.Values.Select(kv => kv.Key + " " + Num(kv.Value)))).Append('\n');
        foreach (var (name, table) in r.Tables)
        {
            sb.Append("  ").Append(name).Append(": ").Append(string.Join(" | ", table.Columns)).Append('\n');
            foreach (var row in table.Rows)
                sb.Append("    ").Append(string.Join(" | ", row.Select(Num))).Append('\n');
        }
        foreach (var note in r.Notes)
            sb.Append("  · ").Append(note).Append('\n');
        return sb;
    }

    private List<string> OtherVehicles(string vehicle)
    {
        try
        {
            if (!Directory.Exists(Folder))
                return new List<string>();
            string mine = SafeName(vehicle);
            return Directory.GetFiles(Folder, "*" + Extension)
                .Select(Path.GetFileNameWithoutExtension)
                .Where(n => n != null && !string.Equals(n, mine, StringComparison.Ordinal))
                .Select(n => n!)
                .OrderBy(n => n, StringComparer.OrdinalIgnoreCase)
                .ToList();
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException)
        {
            return new List<string>();
        }
    }

    private static string Num(double v) => v.ToString("0.####", CultureInfo.InvariantCulture);

    private static string Inv(FormattableString s) => s.ToString(CultureInfo.InvariantCulture);
}
