// AgOpenWeb
// Copyright (C) 2024-2025 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using System.Collections.Generic;
using Microsoft.Extensions.Logging;

namespace AgOpenWeb.Services.Logging;

/// <summary>
/// A log entry captured by the in-memory logger.
/// </summary>
public sealed class LogEntry
{
    public DateTime Timestamp { get; init; }
    public LogLevel Level { get; init; }
    public string Category { get; init; } = string.Empty;
    public string Message { get; init; } = string.Empty;
}

/// <summary>
/// Stores log entries in memory for the log viewer and the bug report's <c>logs.txt</c>. Thread-safe.
/// <para>The Debug and Trace lines are kept apart from the rest, each kind in a ring of its own (fork only). In one
/// ring of 2000 lines the Debug lines, two thirds and more of them (the U-turn planner's own), pushed the rest out,
/// and a tester's dumps of 3 Dec 2026 reached back 19 to 35 minutes: what the operator did, was told and switched
/// earlier in the day (a nudge, a toast, AutoSteer on and off) was gone. The last 2000 Debug lines are still kept,
/// and up to 10000 of the others, some eight hours of a working day at that day's rate.</para>
/// </summary>
public sealed class LogStore
{
    /// <summary>Debug and Trace lines kept, the last ones.</summary>
    public const int MaxEntries = 2000;

    /// <summary>Information, Warning, Error and Critical lines kept, the last ones (fork only).</summary>
    public const int MaxImportantEntries = 10000;

    private static readonly Lazy<LogStore> _instance = new(() => new LogStore());
    public static LogStore Instance => _instance.Value;

    private readonly object _lock = new();
    private readonly Ring _debug = new(MaxEntries);
    private readonly Ring _important = new(MaxImportantEntries);
    private long _sequence; // the order lines came in, across both rings

    private long _version;

    public event Action? LogAdded;

    /// <summary>Lines added (or the log cleared) so far: a cheap "did it change" for a loop,
    /// without copying the log (#604).</summary>
    public long Version => System.Threading.Interlocked.Read(ref _version);

    public void Add(LogEntry entry)
    {
        lock (_lock)
        {
            (entry.Level < LogLevel.Information ? _debug : _important).Add(++_sequence, entry);
            System.Threading.Interlocked.Increment(ref _version);
        }
        LogAdded?.Invoke();
    }

    /// <summary>Every line kept, oldest first.</summary>
    public List<LogEntry> GetSnapshot() => GetLast(int.MaxValue);

    /// <summary>The last <paramref name="count"/> lines kept, oldest first, without copying the rest (the viewer's few).</summary>
    public List<LogEntry> GetLast(int count)
    {
        lock (_lock)
        {
            int n = Math.Min(Math.Max(0, count), _debug.Count + _important.Count);
            var lines = new LogEntry[n];
            // the two rings merged by the order the lines came in, from the newest back
            int d = _debug.Count - 1, i = _important.Count - 1;
            for (int k = n - 1; k >= 0; k--)
            {
                bool takeDebug = i < 0 || (d >= 0 && _debug[d].Sequence > _important[i].Sequence);
                lines[k] = takeDebug ? _debug[d--].Entry : _important[i--].Entry;
            }
            return new List<LogEntry>(lines);
        }
    }

    public void Clear()
    {
        lock (_lock)
        {
            _debug.Clear();
            _important.Clear();
            System.Threading.Interlocked.Increment(ref _version);
        }
        LogAdded?.Invoke();
    }

    // The last lines of one kind, oldest at 0; the oldest is overwritten once full. Under the store's lock.
    private sealed class Ring
    {
        private readonly (long Sequence, LogEntry Entry)[] _items;
        private int _start, _count;

        public Ring(int capacity) => _items = new (long, LogEntry)[capacity];

        public int Count => _count;

        public (long Sequence, LogEntry Entry) this[int index] => _items[(_start + index) % _items.Length];

        public void Add(long sequence, LogEntry entry)
        {
            if (_count < _items.Length)
            {
                _items[(_start + _count) % _items.Length] = (sequence, entry);
                _count++;
            }
            else
            {
                _items[_start] = (sequence, entry);
                _start = (_start + 1) % _items.Length;
            }
        }

        public void Clear()
        {
            Array.Clear(_items);
            _start = 0;
            _count = 0;
        }
    }
}

/// <summary>
/// Logger that writes to the shared LogStore for display in the log viewer.
/// </summary>
internal sealed class InMemoryLogger : ILogger
{
    private readonly string _category;

    public InMemoryLogger(string category) => _category = category;

    public IDisposable? BeginScope<TState>(TState state) where TState : notnull => null;

    public bool IsEnabled(LogLevel logLevel) => logLevel >= LogLevel.Debug;

    public void Log<TState>(LogLevel logLevel, EventId eventId, TState state,
        Exception? exception, Func<TState, Exception?, string> formatter)
    {
        if (!IsEnabled(logLevel)) return;

        // One entry is one line of a bug report's logs.txt. A message can hold text from outside
        // the app (what a page says of itself and why it closed, a name typed on a screen, a
        // device's name on the network), and a line break in it started lines of its own that
        // read as the app's: CR and LF in it are written as \r and \n. An exception keeps its
        // own lines below.
        var message = formatter(state, exception);
        if (message.AsSpan().IndexOfAny('\r', '\n') >= 0)
            message = message.Replace("\r", "\\r").Replace("\n", "\\n");
        if (exception != null)
            message += Environment.NewLine + exception;

        LogStore.Instance.Add(new LogEntry
        {
            Timestamp = DateTime.Now,
            Level = logLevel,
            Category = _category,
            Message = message
        });
    }
}

/// <summary>
/// Logger provider that creates InMemoryLogger instances.
/// Register in DI to capture all log output for the log viewer.
/// </summary>
public sealed class InMemoryLoggerProvider : ILoggerProvider
{
    public ILogger CreateLogger(string categoryName) => new InMemoryLogger(categoryName);
    public void Dispose() { }
}
