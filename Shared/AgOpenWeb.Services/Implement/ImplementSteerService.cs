// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using System.Globalization;
using System.IO;
using System.Text;
using System.Text.Json;
using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Models.ImplementSteer;
using AgOpenWeb.Services.Interfaces;
using AgOpenWeb.Services.Threading;
using Microsoft.Extensions.Logging;

namespace AgOpenWeb.Services.Implement;

/// <summary>
/// Steering the tractor so the implement stays on the line (passive implement steering, phase 8; fork only): Network
/// IO › Implement GPS › <i>Steer the tractor for the implement</i> (<see cref="ConnectionConfig.ImplementSteerEnabled"/>,
/// off by default). The steering itself runs in the GPS cycle (<c>ImplementSteerStep</c>, the planner validated in the
/// slide simulator, <see cref="ImplementSteerCore"/>); this service gives it its settings, keeps what it learned for each
/// vehicle and tool pair (<c>&lt;data folder&gt;/ImplementSteer/&lt;vehicle&gt;+&lt;tool&gt;.json</c>), and tells the
/// operator each stop (a toast) with the last 10 s in the log. With the simulator as the GPS source what is learned is
/// kept apart (<c>&lt;vehicle&gt;+&lt;tool&gt;+simulator.json</c>, <see cref="SimulatorPairName"/>): the simulated
/// implement slides as the model says, so its lessons are not the machine's and never reach the field.
///
/// <para><b>Thread.</b> The host loop owns its state: its 5 Hz timer fires there, <see cref="Set"/> is called there by the
/// web command, and debug and test builds fail a call from another thread (<see cref="OwnerThread"/>). It crosses to the
/// GPS cycle through <see cref="Link"/> only (settings in, one object replaced whole; fixes, stops and what was learned
/// out, each queued or replaced whole). The files are small and written on the host loop.</para>
/// </summary>
public sealed class ImplementSteerService
{
    public const string FolderName = "ImplementSteer";
    public static readonly TimeSpan TickInterval = TimeSpan.FromMilliseconds(200);
    /// <summary>What was learned is saved at most this often (and when the pair changes, and at the stop).</summary>
    public const double SaveEverySeconds = 30;
    /// <summary>A tractor fix older than this is no fix to switch the setting on with.</summary>
    public const long FixFreshMs = 2000;

    private readonly ConfigurationStore _store;
    private readonly IUiDispatcher _host;
    private readonly IGpsPipelineService? _pipeline;
    private readonly ILogger? _log;
    private readonly IUiTimer _timer;
    private string _pair = "";
    private (string Pair, MemoryGainState State)? _saved;
    private long _savedMs;
    private bool _stopped;

    public ImplementSteerService(ConfigurationStore store, IUiDispatcher host, IUiTimerFactory timers,
        IGpsPipelineService? pipeline = null, ILoggerFactory? logs = null, string? folder = null)
    {
        _store = store;
        _host = host;
        _pipeline = pipeline;
        _log = logs?.CreateLogger("ImplementSteer");
        Folder = folder ?? Path.Combine(AppDataRoot.Documents, FolderName);
        _timer = timers.Create();
        _timer.Interval = TickInterval;
        _timer.Tick += (_, _) => Tick();
    }

    /// <summary>The link the GPS cycle steers through (given to it by the backend).</summary>
    public ImplementSteerLink Link { get; } = new();

    /// <summary>Where what each pair learned is kept.</summary>
    public string Folder { get; }

    /// <summary>What the screens show (from the cycle).</summary>
    public ImplementSteerView View => Link.View;

    /// <summary>Something the operator must be told (a toast), on the host loop.</summary>
    public event Action<string>? Notice;

    public void Start()
    {
        Tick();
        _timer.Start();
    }

    /// <summary>The backend going: the timer stopped and what was learned saved. From the stopping thread.</summary>
    public void Stop()
    {
        if (_stopped) return;
        _stopped = true;
        _timer.Stop();
        SaveLearned(force: true);
    }

    /// <summary>The operator's switch. Switched on, it is refused (and the reason returned, also told) with AutoSteer
    /// on, without the setting's own needs (<see cref="ProfileChain.WhyNot"/>), without a tractor fix in the last
    /// <see cref="FixFreshMs"/>, without the tractor's roll or RTK. Off is always taken with AutoSteer off.</summary>
    public string? Set(bool on)
    {
        OwnerThread.Assert(_host, "Implement steering's switch");
        var c = _store.Connections;
        if (c.ImplementSteerEnabled == on) return null;
        string? refused = null;
        if (_pipeline?.IsAutoSteerEngaged == true)
            refused = "Turn AutoSteer off first: the steering is never changed under the tractor";
        else if (on)
        {
            refused = ProfileChain.WhyNot(_store.Vehicle, _store.Tool, c, _store.Guidance);
            long age = Environment.TickCount64 - Link.LastFixMs;
            if (refused is null && (Link.LastFixMs == 0 || age > FixFreshMs))
                refused = "No GPS fix from the tractor";
            else if (refused is null && !Link.LastFixHadRoll)
                refused = "The tractor has no roll: steering for the implement needs a dual antenna or an IMU on the tractor";
            else if (refused is null && !Link.LastFixRtk)
                refused = "The tractor's GPS is not RTK fixed";
        }
        if (refused is not null)
        {
            string text = (on ? "Steering for the implement not switched on: " : "Steering for the implement not switched off: ") + refused;
            _log?.LogInformation("[Implement steer] {Text}", text);
            Notice?.Invoke(text);
            return refused;
        }
        c.ImplementSteerEnabled = on;
        _log?.LogInformation("[Implement steer] Switched {OnOff}", on ? "on" : "off");
        Tick();
        return null;
    }

    /// <summary>The 5 Hz look: the settings for the cycle, the stops told, what was learned saved.</summary>
    internal void Tick()
    {
        OwnerThread.Assert(_host, "Implement steering's tick");
        var v = _store.Vehicle; var t = _store.Tool; var c = _store.Connections; var g = _store.Guidance;
        string pair = PairName(_store.ActiveVehicleProfileName, _store.ActiveToolProfileName);
        if (_pipeline?.IsSimulatorEnabled == true) pair = SimulatorPairName(pair);
        if (pair != _pair)
        {
            SaveLearned(force: true);
            _pair = pair;
        }
        bool on = c.ImplementSteerEnabled;
        string? why = ProfileChain.WhyNot(v, t, c, g);
        int stamp = why is null ? ProfileChain.Stamp(v, t, c, g, _store.AutoSteer, _store.Calibrations) : 0;
        var now = Link.Settings;
        if (now.On != on || now.WhyNot != why || now.Stamp != stamp || now.Pair != pair
            || now.RollInvert != c.ImplementGpsRollInvert || now.RollZero != c.ImplementGpsRollZero)
        {
            var learned = now.Pair == pair && now.Learned is not null ? now.Learned : Load(pair);
            var chain = why is null ? ProfileChain.From(v, t, c, g, _store.AutoSteer, _store.Calibrations) : null;
            Link.Settings = new ImplementSteerSettings(on, chain, why, stamp, pair, c.ImplementGpsRollInvert,
                c.ImplementGpsRollZero, learned);
        }
        while (Link.TryTakeStop(out var stop))
        {
            _log?.LogWarning("{Block}", stop.LogBlock);
            if (stop.Stop != SteerStop.NotSetUp || on) Notice?.Invoke(stop.Text);
        }
        SaveLearned(force: false);
    }

    private void SaveLearned(bool force)
    {
        if (Link.Learned is not { } learned || learned.Equals(_saved)) return;
        long nowMs = Environment.TickCount64;
        if (!force && _saved is not null && nowMs - _savedMs < SaveEverySeconds * 1000) return;
        _savedMs = nowMs;
        _saved = learned;
        try
        {
            Directory.CreateDirectory(Folder);
            string file = FileFor(learned.Pair);
            File.WriteAllText(file + ".new", JsonSerializer.Serialize(learned.State));
            File.Move(file + ".new", file, overwrite: true);
            // the cycle starts from it next time the steering is built for this pair
            if (Link.Settings is { } s && s.Pair == learned.Pair) Link.Settings = s with { Learned = learned.State };
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException)
        {
            _log?.LogWarning("[Implement steer] What {Pair} learned was not saved: {Error}", learned.Pair, ex.Message);
        }
    }

    /// <summary>What this pair learned before, or null.</summary>
    public MemoryGainState? Load(string pair)
    {
        try
        {
            string file = FileFor(pair);
            if (!File.Exists(file)) return null;
            var state = JsonSerializer.Deserialize<MemoryGainState>(File.ReadAllText(file));
            return state is { Scores: not null } && double.IsFinite(state.Gain) ? state : null;
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException or JsonException)
        {
            _log?.LogWarning("[Implement steer] What {Pair} learned could not be read: {Error}", pair, ex.Message);
            return null;
        }
    }

    public string FileFor(string pair) => Path.Combine(Folder, pair + ".json");

    /// <summary>The pair's file name: each name with <c>%XX</c> for a character a file name cannot hold, a <c>%</c> or
    /// a <c>+</c>, joined by <c>+</c>, so two pairs never share a file.</summary>
    public static string PairName(string vehicle, string tool) => Safe(vehicle) + "+" + Safe(tool);

    /// <summary>The pair's name while the simulator drives: a third part no profile name can make (a <c>+</c> in a
    /// name is written <c>%2B</c>), so the simulator's file is never a real pair's.</summary>
    public static string SimulatorPairName(string pair) => pair + "+simulator";

    private static string Safe(string name)
    {
        var bad = Path.GetInvalidFileNameChars();
        var b = new StringBuilder();
        foreach (char ch in name ?? "")
        {
            if (ch is '%' or '+' or '/' or '\\' or ':' or '*' or '?' or '"' or '<' or '>' or '|' || ch < 32 || Array.IndexOf(bad, ch) >= 0)
                b.Append('%').Append(((int)ch).ToString("X2", CultureInfo.InvariantCulture));
            else b.Append(ch);
        }
        return b.Length == 0 ? "%" : b.ToString();
    }
}
