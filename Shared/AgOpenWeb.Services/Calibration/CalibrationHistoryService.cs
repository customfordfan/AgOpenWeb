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
/// <para>Nothing measured is lost to the disk: a record the disk refused stays in the store's
/// <see cref="CalibrationLog.Unwritten"/> and is written before the next one, and the next start writes what was
/// added after a stop. A rename the disk refused is tried again at the next record and the next profile change, and
/// until then the renamed profile's history is read from both files. Only the newest <see cref="CalibrationLog.Kept"/>
/// records are read; the report counts every line.</para>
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

    /// <summary>A history on its way to a new name (<see cref="MoveHistory"/>): never a history file's name.</summary>
    private const string MovingExtension = ".moving";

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

    private static readonly UTF8Encoding Utf8 = new(false);

    private readonly ConfigurationStore _store;
    private readonly IConfigurationService? _configService;
    private readonly IUiDispatcher _host;
    private readonly ILogger? _log;
    private string _vehicle = "";
    private int _vehicleLines;
    private bool _started;

    // Renames whose history could not be moved yet (old name, new name): tried again, read from both until then.
    private readonly List<(string Old, string New)> _moves = new();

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
        FinishMoves();
        Flush(); // what was added while no service followed (after a stop), or refused by the disk before it
        ReadVehicle();
    }

    /// <summary>Stop following (the backend's stop). A record added after it stays in the store's
    /// <see cref="CalibrationLog.Unwritten"/>, written by the next start.</summary>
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

    /// <summary>
    /// A vehicle profile's name as a file name, one file per name: what a file name can't hold on some head (and a
    /// space or a dot at either end, and "%" itself) is written as "%" and its two hex digits, so two names never share
    /// a file ("A:B" is <c>A%3AB</c>, "A_B" stays <c>A_B</c>), and no profile ("") is "%". An ordinary name is itself.
    /// </summary>
    internal static string SafeName(string vehicle)
    {
        if (string.IsNullOrEmpty(vehicle))
            return "%";
        var bad = Path.GetInvalidFileNameChars();
        var sb = new StringBuilder(vehicle.Length);
        for (int i = 0; i < vehicle.Length; i++)
        {
            char c = vehicle[i];
            bool end = (i == 0 || i == vehicle.Length - 1) && (c is ' ' or '.');
            if (end || c < ' ' || c is '%' or '/' or '\\' or ':' or '*' or '?' or '"' or '<' or '>' or '|' || Array.IndexOf(bad, c) >= 0)
                sb.Append('%').Append(((int)c).ToString("X2", CultureInfo.InvariantCulture));
            else
                sb.Append(c);
        }
        return sb.ToString();
    }

    /// <summary>The vehicle profile a history file's name is for (<see cref="SafeName"/> read back).</summary>
    internal static string NameOf(string safeName)
    {
        if (safeName == "%")
            return "";
        var sb = new StringBuilder(safeName.Length);
        for (int i = 0; i < safeName.Length; i++)
        {
            if (safeName[i] == '%' && i + 2 < safeName.Length
                && int.TryParse(safeName.AsSpan(i + 1, 2), NumberStyles.HexNumber, CultureInfo.InvariantCulture, out int code))
            {
                sb.Append((char)code);
                i += 2;
            }
            else
            {
                sb.Append(safeName[i]);
            }
        }
        return sb.ToString();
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

    /// <summary>
    /// The newest <see cref="CalibrationLog.Kept"/> records of <paramref name="vehicle"/>'s history, oldest first; none
    /// when there is no file. A history whose move to this name stopped half way (<see cref="MoveHistory"/>) is read
    /// with it, in time order.
    /// </summary>
    public IReadOnlyList<CalibrationRecord> Read(string vehicle) => ReadHistory(vehicle, out _);

    private List<CalibrationRecord> ReadHistory(string vehicle, out int lines)
    {
        string file = FileFor(Folder, vehicle);
        var list = ReadNewest(file, out lines);
        int read = list.Count > 0 ? 1 : 0;
        var more = new List<string> { file + MovingExtension };
        foreach (var (old, renamed) in _moves)
            if (renamed == vehicle)
                more.Add(FileFor(Folder, old));
        foreach (var path in more)
        {
            var part = ReadNewest(path, out int partLines);
            lines += partLines;
            if (part.Count > 0)
            {
                list.AddRange(part);
                read++;
            }
        }
        if (read > 1)
            list = list.OrderBy(r => r.When).TakeLast(CalibrationLog.Kept).ToList();
        return list;
    }

    // The newest records of one file, without holding the rest: a history of years is read in the time a few hundred
    // records take to parse. Lines counts every record line in it (one cut short by a power cut is not one).
    private List<CalibrationRecord> ReadNewest(string path, out int lines)
    {
        lines = 0;
        var newest = new Queue<string>();
        try
        {
            if (!File.Exists(path))
                return new List<CalibrationRecord>();
            foreach (var line in File.ReadLines(path, Encoding.UTF8))
            {
                if (!line.TrimEnd().EndsWith('}'))
                    continue;
                lines++;
                newest.Enqueue(line);
                if (newest.Count > CalibrationLog.Kept)
                    newest.Dequeue();
            }
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException)
        {
            _log?.LogWarning("[Calibration] {Path} could not be read: {Error}", path, ex.Message);
        }
        var list = new List<CalibrationRecord>(newest.Count);
        foreach (var line in newest)
            if (FromLine(line) is { } r)
                list.Add(r);
        return list;
    }

    private void Write(CalibrationRecord record) => Flush();

    /// <summary>
    /// Every record not on the disk yet (<see cref="CalibrationLog.Unwritten"/>), oldest first, each appended to its
    /// vehicle's file. One the disk refuses stays there with the rest after it: in memory, in this session's bug report,
    /// and tried again before the next record and at the next start.
    /// </summary>
    private void Flush()
    {
        OwnerThread.Assert(_host, "The calibration history");
        TryMovesAgain();
        var log = _store.Calibrations;
        while (log.Unwritten.Count > 0)
        {
            var record = log.Unwritten[0];
            string path = FileFor(Folder, record.Vehicle);
            try
            {
                Directory.CreateDirectory(Folder);
                File.AppendAllText(path, ToLine(record) + "\n", Utf8);
            }
            catch (Exception ex) when (ex is IOException or UnauthorizedAccessException)
            {
                LastWriteError = ex.Message;
                _log?.LogWarning("[Calibration] {Title} measured on {Vehicle} could not be written to {Path} ({Count} waiting): {Error}",
                    CalibrationKinds.Title(record.Kind), record.Vehicle, path, log.Unwritten.Count, ex.Message);
                return;
            }
            log.Written(record);
            if (record.Vehicle == _vehicle)
                _vehicleLines++;
            LastWriteError = null;
            _log?.LogInformation("[Calibration] {Title} ({Outcome}) kept for {Vehicle}: {Summary}",
                CalibrationKinds.Title(record.Kind), record.Outcome, record.Vehicle, record.Summary);
        }
    }

    // A vehicle profile loaded, saved as a new one or renamed: the history in the store becomes that vehicle's.
    private void OnStoreChanged(object? sender, PropertyChangedEventArgs e)
    {
        if (e.PropertyName == nameof(ConfigurationStore.ActiveVehicleProfileName))
            ReadVehicle();
    }

    private void ReadVehicle(bool tryMovesAgain = true)
    {
        OwnerThread.Assert(_host, "The calibration history");
        if (tryMovesAgain)
            TryMovesAgain();
        _vehicle = _store.ActiveVehicleProfileName ?? "";
        _store.Calibrations.Replace(ReadHistory(_vehicle, out _vehicleLines));
    }

    // A vehicle profile renamed: its history goes with it (the active one's name changed before this, and found none).
    private void OnVehicleRenamed(object? sender, VehicleProfileRename e)
    {
        OwnerThread.Assert(_host, "The calibration history");
        _store.Calibrations.Renamed(e.OldName, e.NewName); // its records not on the disk yet go to the new name
        for (int i = 0; i < _moves.Count; i++)
            if (_moves[i].New == e.OldName)
                _moves[i] = (_moves[i].Old, e.NewName); // a move into the old name not made yet goes on to the new one
        if (!MoveHistory(e.OldName, e.NewName) && !_moves.Contains((e.OldName, e.NewName)))
            _moves.Add((e.OldName, e.NewName));
        if (string.Equals(_store.ActiveVehicleProfileName, e.NewName, StringComparison.Ordinal))
            ReadVehicle(tryMovesAgain: false);
    }

    private void TryMovesAgain()
    {
        if (_moves.Count == 0)
            return;
        foreach (var move in _moves.ToList())
            if (MoveHistory(move.Old, move.New))
                _moves.Remove(move);
    }

    /// <summary>
    /// <paramref name="oldName"/>'s history to <paramref name="newName"/>'s file, in two steps that can each be made
    /// again. First out of the old name's way, to the new name's <see cref="MovingExtension"/> file: on a disk that
    /// ignores case, a rename by case alone is one file under both names, and added to itself it was deleted. Then onto
    /// the new name, merged in time order with a history kept under it before (a profile of that name deleted).
    /// True when it is all under the new name; false when the disk refused a step: the move is tried again from where
    /// it stopped, and a <see cref="MovingExtension"/> file left by a stop is finished at the next start.
    /// </summary>
    private bool MoveHistory(string oldName, string newName)
    {
        string from = FileFor(Folder, oldName), to = FileFor(Folder, newName), moving = to + MovingExtension;
        if (string.Equals(from, to, StringComparison.Ordinal))
            return true;
        try
        {
            // A move into the old name that stopped half way is part of its history (not on a case-only rename,
            // where on a disk that ignores case it is the new name's own).
            string comingIn = from + MovingExtension;
            foreach (var path in new[] { from, comingIn })
            {
                if (path == comingIn && string.Equals(comingIn, moving, StringComparison.OrdinalIgnoreCase))
                    continue;
                if (!File.Exists(path))
                    continue;
                if (File.Exists(moving))
                    Merge(path, moving);
                else
                    File.Move(path, moving);
            }
            if (File.Exists(moving))
            {
                MoveIn(moving, to);
                _log?.LogInformation("[Calibration] The history of {Old} now belongs to {New}", oldName, newName);
            }
            return true;
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException)
        {
            _log?.LogWarning("[Calibration] The history of {Old} could not be moved to {New} yet: {Error}", oldName, newName, ex.Message);
            return false;
        }
    }

    // The second step of a move: the moving file onto the history's own name.
    private static void MoveIn(string moving, string to)
    {
        if (File.Exists(to))
            Merge(moving, to);
        else
            File.Move(moving, to);
    }

    /// <summary><paramref name="from"/>'s records added to <paramref name="into"/>'s in time order (a line in both is
    /// kept once), written aside and put in its place whole, then <paramref name="from"/> deleted.</summary>
    private static void Merge(string from, string into)
    {
        var lines = new List<(string Line, DateTimeOffset When)>();
        var seen = new HashSet<string>(StringComparer.Ordinal);
        foreach (var path in new[] { into, from })
            foreach (var line in File.ReadLines(path, Encoding.UTF8))
                if (FromLine(line) is { } r && seen.Add(line))
                    lines.Add((line, r.When));
        string aside = into + ".merging";
        File.WriteAllText(aside, string.Concat(lines.OrderBy(l => l.When).Select(l => l.Line + "\n")), Utf8);
        File.Move(aside, into, overwrite: true);
        File.Delete(from);
    }

    // A move the app was closed in the middle of: its moving file goes onto the name it was for.
    private void FinishMoves()
    {
        try
        {
            if (!Directory.Exists(Folder))
                return;
            foreach (var moving in Directory.GetFiles(Folder, "*" + Extension + MovingExtension))
                MoveIn(moving, moving[..^MovingExtension.Length]);
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException)
        {
            _log?.LogWarning("[Calibration] A history left half moved could not be finished yet: {Error}", ex.Message);
        }
    }

    /// <summary>
    /// The bug report's <c>calibrations.txt</c>: the vehicle in use's history, newest first (the newest
    /// <see cref="ReportedInFull"/> in full: every value, table and note), and the other vehicles that have one.
    /// </summary>
    public string Report()
    {
        var sb = new StringBuilder();
        var log = _store.Calibrations;
        var records = log.Records;
        string vehicle = _store.ActiveVehicleProfileName ?? "";
        // Every record of the history, not only those read (the newest CalibrationLog.Kept).
        int waiting = log.Unwritten.Count(r => r.Vehicle == vehicle);
        int total = vehicle == _vehicle ? _vehicleLines + waiting : records.Count;
        sb.Append(Inv($"Calibrations measured on the vehicle profile \"{vehicle}\": {Math.Max(total, records.Count)}"));
        sb.Append(Inv($" (file {FolderName}/{SafeName(vehicle)}{Extension})"));
        sb.Append(records.Count > ReportedInFull ? Inv($", the newest {ReportedInFull} below.\n") : ".\n");
        if (log.Unwritten.Count > 0)
            sb.Append(Inv($"Not written to the disk yet: {log.Unwritten.Count} (tried again with the next record and at the next start).\n"));
        if (LastWriteError != null)
            sb.Append("The last record could not be written to the disk: ").Append(LastWriteError).Append('\n');
        if (_moves.Count > 0)
            sb.Append("Not moved yet with a rename: ").Append(string.Join(", ", _moves.Select(m => m.Old + " -> " + m.New))).Append('\n');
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
                .Where(f => f.EndsWith(Extension, StringComparison.Ordinal))
                .Select(Path.GetFileNameWithoutExtension)
                .Where(n => n != null && !string.Equals(n, mine, StringComparison.Ordinal))
                .Select(n => NameOf(n!) is { Length: > 0 } name ? name : "(no profile)")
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
