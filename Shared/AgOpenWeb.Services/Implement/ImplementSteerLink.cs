// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using System.Collections.Concurrent;
using System.Threading;
using AgOpenWeb.Models.GPS;
using AgOpenWeb.Models.ImplementSteer;
using AgOpenWeb.Models.Timing;

namespace AgOpenWeb.Services.Implement;

/// <summary>What the host loop gives the GPS cycle for steering the tractor for the implement: the setting, the chain
/// planned for (null with <see cref="WhyNot"/>), the implement roll's own settings, and what was learned for this
/// vehicle and tool pair before.</summary>
public sealed record ImplementSteerSettings(bool On, ProfileChain? Chain, string? WhyNot, int Stamp, string Pair,
    bool RollInvert, double RollZero, MemoryGainState? Learned);

/// <summary>An implement fix as the steering takes it: the fix, and the motion clock's seconds when it was heard.</summary>
public readonly record struct HeardImplementFix(ImplementGpsFix Fix, double HeardS);

/// <summary>What the cycle's steering for the implement shows (phase 8's screen): one object replaced whole.</summary>
/// <param name="On">The setting is on.</param>
/// <param name="Steering">It steers the tractor now (AutoSteer on a line, every input healthy).</param>
/// <param name="WhyNot">Why it can't steer with these settings (the setting's own refusal), or null.</param>
/// <param name="Settled">The estimator has settled: the planner steers from it.</param>
/// <param name="MapUsed">The ground map ahead is used (trusted at least half).</param>
/// <param name="LearningUsed">What was learned of the ground is used (a gain over 0 learned).</param>
/// <param name="RollBorrowed">The implement has no roll sensor: its roll is borrowed from the tractor's track.</param>
/// <param name="TractorRoll">The tractor's roll correction is there (dual antenna or IMU).</param>
/// <param name="MeasuredErrorM">The working point's distance right of its line now, metres (NaN: not known).</param>
/// <param name="PredictedErrorM">The largest the plan expects over its horizon, metres (NaN: no plan).</param>
/// <param name="Confidence">How much of the plan is used (the planner's own share, 0 to 1).</param>
/// <param name="MapTrust">How much the map is trusted, 0 to 1.</param>
/// <param name="LearnedGain">The gain learned on the ground's memory (0: physics only).</param>
/// <param name="SolveMs">The last plan's time, milliseconds.</param>
/// <param name="PathE">The working point's predicted path, east (the cycle's plane, the Offset Fix added); null: none.</param>
/// <param name="PathN">The same, north.</param>
/// <param name="AverageErrorM">The working point's average distance from its line, metres, either side (NaN: none yet).</param>
/// <param name="BorrowedRollDeg">With no roll sensor on the implement, the roll borrowed for it from the tractor's track
/// with its last fix, degrees, + right side down (NaN: none, or it has its own).</param>
public sealed record ImplementSteerView(bool On, bool Steering, string? WhyNot, bool Settled, bool MapUsed, bool LearningUsed,
    bool RollBorrowed, bool TractorRoll, double MeasuredErrorM, double PredictedErrorM, double Confidence, double MapTrust,
    double LearnedGain, double SolveMs, float[]? PathE, float[]? PathN, double AverageErrorM = double.NaN,
    double BorrowedRollDeg = double.NaN)
{
    public static readonly ImplementSteerView Off = new(false, false, null, false, false, false, false, false,
        double.NaN, double.NaN, 0, 0, 0, 0, null, null);
}

/// <summary>A stop: its cause in words and the log block of the last 10 s.</summary>
public sealed record ImplementSteerStopReport(SteerStop Stop, string Text, string LogBlock);

/// <summary>
/// The one bridge between the host loop's <see cref="ImplementSteerService"/>, the implement receiver and the GPS
/// cycle's <c>ImplementSteerStep</c> (phase 8). Every member is safe from any thread: the settings and the view are one
/// object replaced whole (<see cref="Volatile"/>), implement fixes and stops are queues, the learned state one object.
/// <para><b>Thread.</b> Written by the host loop (<see cref="Settings"/>), the receiver's task or the host loop
/// (<see cref="Heard"/>), and the GPS cycle's worker (<see cref="View"/>, <see cref="ReportStop"/>,
/// <see cref="Learned"/>); read the other way round.</para>
/// </summary>
public sealed class ImplementSteerLink
{
    /// <summary>Implement fixes waiting for the cycle: 5 s at 20 Hz; the oldest go first.</summary>
    public const int MaxQueued = 100;

    private ImplementSteerSettings _settings = new(false, null, null, 0, "", false, 0, null);
    private ImplementSteerView _view = ImplementSteerView.Off;
    private (string Pair, MemoryGainState State)? _learned;
    private readonly ConcurrentQueue<HeardImplementFix> _fixes = new();
    private readonly ConcurrentQueue<ImplementSteerStopReport> _stops = new();

    public ImplementSteerSettings Settings
    {
        get => Volatile.Read(ref _settings);
        set => Volatile.Write(ref _settings, value);
    }

    public ImplementSteerView View
    {
        get => Volatile.Read(ref _view);
        set => Volatile.Write(ref _view, value);
    }

    private ISlipModelTrainer? _trainer;

    /// <summary>Trains the stronger learning's model away from the cycle (phase 11, <see cref="ImplementModelTrainer"/>);
    /// joined once by <c>WebBackend</c> before the first fix. Null (a rig without it): trained in the cycle.</summary>
    public ISlipModelTrainer? Trainer
    {
        get => Volatile.Read(ref _trainer);
        set => Volatile.Write(ref _trainer, value);
    }

    /// <summary>The ground map the cycle reads (the terrain service's snapshot); null: none.</summary>
    public Func<TerrainSurface>? Map { get; set; }

    /// <summary>An implement fix heard (the receiver's task, or the host loop for the simulator's). Kept only while the
    /// setting is on.</summary>
    public void Heard(ImplementGpsFix fix)
    {
        if (!Settings.On) return;
        _fixes.Enqueue(new HeardImplementFix(fix, MotionClock.GetTimestamp() / (double)Clock.Current.Frequency));
        while (_fixes.Count > MaxQueued && _fixes.TryDequeue(out _)) { }
    }

    public bool TryTakeFix(out HeardImplementFix fix) => _fixes.TryDequeue(out fix);

    /// <summary>The last tractor fix the cycle saw, whatever the setting: when (the monotonic clock's milliseconds,
    /// 0: none yet), whether it had the tractor's roll (dual antenna or IMU) and RTK fixed. The setting is refused
    /// switched on without them (<c>ImplementSteerService.Set</c>).</summary>
    public long LastFixMs { get => Interlocked.Read(ref _lastFixMs); private set => Interlocked.Exchange(ref _lastFixMs, value); }
    public bool LastFixHadRoll => _lastFixRoll;
    public bool LastFixRtk => _lastFixRtk;
    private long _lastFixMs;
    private volatile bool _lastFixRoll, _lastFixRtk;

    /// <summary>The cycle's tractor fix (its thread).</summary>
    public void SawTractorFix(bool roll, bool rtk)
    {
        _lastFixRoll = roll; _lastFixRtk = rtk;
        LastFixMs = Environment.TickCount64;
    }

    public void ReportStop(ImplementSteerStopReport report) => _stops.Enqueue(report);
    public bool TryTakeStop(out ImplementSteerStopReport report) => _stops.TryDequeue(out report!);

    /// <summary>What the cycle learned for a pair (written as it learns, saved by the host loop).</summary>
    public (string Pair, MemoryGainState State)? Learned
    {
        get { lock (_stops) return _learned; }
        set { lock (_stops) _learned = value; }
    }
}
