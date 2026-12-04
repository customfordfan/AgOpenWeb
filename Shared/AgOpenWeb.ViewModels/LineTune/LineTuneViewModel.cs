// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System.ComponentModel;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using AgOpenWeb.Models;
using AgOpenWeb.Models.Calibration;
using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Models.Pipeline;
using AgOpenWeb.Models.State;
using AgOpenWeb.Services.Interfaces;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;

namespace AgOpenWeb.ViewModels.LineTune;

/// <summary>
/// The AutoSteer page's <em>Tune on the line</em> panel: runs a <see cref="LineTuneRun"/> on the
/// GPS cycles (<see cref="OnCycle"/>, host loop), moves the line through the same intent as the
/// nudge buttons, and steers the values it tries through the pipeline's gains override, so the
/// settings change only on <see cref="AcceptCommand"/>. Fork only.
/// </summary>
public sealed partial class LineTuneViewModel : ObservableObject, ILineTuneActions
{
    private static readonly CultureInfo Inv = CultureInfo.InvariantCulture;

    private readonly IGpsPipelineService _pipeline;
    private readonly IPipelineIntents _intents;
    private readonly IConfigurationService _configService;
    private readonly Stopwatch _clock = Stopwatch.StartNew();
    private LineTuneRun? _run;
    private bool _settingByUs;

    /// <summary>Injectable clock (seconds) for tests.</summary>
    internal Func<double> NowS { get; set; }

    /// <summary>What each run does, one line each (<see cref="LineTuneRun.Log"/>): the app's log.</summary>
    public Action<string>? Log { get; set; }

    public LineTuneViewModel(IGpsPipelineService pipeline, IPipelineIntents intents, IConfigurationService configService)
    {
        _pipeline = pipeline;
        _intents = intents;
        _configService = configService;
        NowS = () => _clock.Elapsed.TotalSeconds;
        StartCommand = new RelayCommand(Start);
        StopCommand = new RelayCommand(() => _run?.Stop("Stopped."));
        AcceptCommand = new RelayCommand(Accept);
        DiscardCommand = new RelayCommand(Discard);
        Guidance.PropertyChanged += OnGuidanceSettingChanged;
        _configService.Store.AutoSteer.PropertyChanged += OnSteeringSettingChanged;
        _configService.Store.Vehicle.PropertyChanged += OnSteeringSettingChanged;
        _configService.Store.PropertyChanged += OnStoreChanged;
    }

    private GuidanceConfig Guidance => _configService.Store.Guidance;

    public IRelayCommand StartCommand { get; }
    public IRelayCommand StopCommand { get; }
    public IRelayCommand AcceptCommand { get; }
    public IRelayCommand DiscardCommand { get; }

    public LineTuneStage Stage => _run?.Stage ?? LineTuneStage.Idle;
    public bool Active => _run?.Active == true;
    /// <summary>Stanley steers (else Pure Pursuit): what the run tunes.</summary>
    public bool Stanley => _run?.Stanley ?? Guidance.IsStanley;
    public string Description => _run?.Description ?? "";
    public string ResultText => _run?.ResultText ?? "";
    public string Measurements => _run?.Measurements ?? "";
    /// <summary>Values tried so far.</summary>
    public int LevelsTried => _run?.Levels.Count ?? 0;

    private void Start()
    {
        if (Active)
            return;
        var g = Guidance;
        var run = new LineTuneRun(this,
            new GuidanceGainsOverride(g.GoalPointLookAheadHold, g.StanleyDistanceErrorGain, g.StanleyHeadingErrorGain),
            g.IsStanley, g.GoalPointLookAheadMult, g.GoalPointAcquireFactor, g.MinLookAheadDistance)
        {
            Log = Log,
        };
        string vehicle = _configService.Store.ActiveVehicleProfileName;
        run.Ended = () => KeepRun(run, vehicle);
        _run = run;
        _run.Start();
    }

    private void Accept()
    {
        if (_run is not { Stage: LineTuneStage.Result, Found: { } f })
            return;
        var g = Guidance;
        _settingByUs = true;
        try
        {
            if (_run.Stanley)
            {
                g.StanleyDistanceErrorGain = f.StanleyDistanceGain;
                g.StanleyHeadingErrorGain = f.StanleyHeadingGain;
            }
            else
            {
                g.GoalPointLookAheadHold = f.LookAheadHold;
            }
        }
        finally { _settingByUs = false; }
        var store = _configService.Store;
        store.MarkChanged();
        string vehicle = store.ActiveVehicleProfileName;
        string saved = "";
        if (!string.IsNullOrEmpty(vehicle))
        {
            // The values are in use whatever the disk says: a save that fails is told, not thrown
            // past the page with the result still asking to be taken.
            try
            {
                _configService.SaveProfiles(vehicle, store.ActiveToolProfileName);
                saved = " and saved with the vehicle " + vehicle;
            }
            catch (Exception ex) when (ex is IOException or UnauthorizedAccessException)
            {
                saved = ", but not saved with the vehicle " + vehicle + " (" + ex.Message + "): save the profile again";
            }
        }
        string values = _run.Stanley
            ? string.Create(Inv, $"Aggressiveness {f.StanleyDistanceGain:0.0#}, Overshoot Reduction {f.StanleyHeadingGain:0.0#}")
            : string.Create(Inv, $"Steer Response {f.LookAheadHold:0.0#}");
        KeepAnswer(_run, CalibrationOutcomes.Taken, $"Taken: {values}.");
        _run.MarkAccepted($"In use now{saved}: {values}.");
    }

    private void Discard()
    {
        if (_run is not { Stage: LineTuneStage.Result })
            return;
        KeepAnswer(_run, CalibrationOutcomes.KeptOld, "Kept the old values.");
        _run.MarkAccepted("The old values stay.");
    }

    private static readonly string[] LevelColumns =
    {
        "value", "headingTrial", "finished", "good",
        "outSizeM", "outRiseS", "outSettleS", "outOvershootM", "outSwings", "outOffsetM", "outSettled",
        "backSizeM", "backRiseS", "backSettleS", "backOvershootM", "backSwings", "backOffsetM", "backSettled",
    };

    /// <summary>
    /// A run that tried a value, in the vehicle's calibration history (fork only): each value tried with how the
    /// tractor came onto the line moved out and back, the gains it started with and the ones found, whatever it ended in.
    /// A value being tried when the run stopped is kept with the moves it made (finished 0). A run that never moved the
    /// line measured nothing, and keeps nothing.
    /// </summary>
    private void KeepRun(LineTuneRun run, string vehicle)
    {
        var levels = run.Levels.Select(l => (Level: l, Finished: true)).ToList();
        if (run.Unfinished is { Out: not null } unfinished)
            levels.Add((unfinished, false));
        if (levels.Count == 0)
            return;
        string outcome = run.Stage switch
        {
            LineTuneStage.Result => CalibrationOutcomes.Found,
            LineTuneStage.Failed => CalibrationOutcomes.NotSet,
            _ => CalibrationOutcomes.Stopped,
        };
        // The settings the run started with: a run ends as another vehicle profile is loaded, part way through it.
        var record = Gains(new CalibrationRecord(CalibrationKinds.LineTune, outcome, FirstSentence(run.ResultText)), run)
            .Value("speedKmh", run.RunSpeedKmh)
            .Value("stepM", LineTuneRun.StepM)
            .Value("lookAheadMult", run.SpeedFactor)
            .Value("acquireFactor", run.AcquireFactor)
            .Value("minLookAheadM", run.MinLookAhead);
        record.Vehicle = vehicle;
        foreach (var (l, finished) in levels)
        {
            var o = l.Out;
            var b = l.Back;
            record.Row("levels", LevelColumns, l.Value, l.HeadingTrial ? 1 : 0, finished ? 1 : 0, l.Good(LineTuneRun.StepM) ? 1 : 0,
                o?.SizeM ?? double.NaN, o?.RiseS ?? double.NaN, o?.SettleS ?? double.NaN, o?.OvershootM ?? double.NaN,
                o?.Swings ?? 0, o?.OffsetM ?? double.NaN, o is { Settled: true } ? 1 : 0,
                b?.SizeM ?? double.NaN, b?.RiseS ?? double.NaN, b?.SettleS ?? double.NaN, b?.OvershootM ?? double.NaN,
                b?.Swings ?? 0, b?.OffsetM ?? double.NaN, b is { Settled: true } ? 1 : 0);
        }
        record.Note(run.ResultText).Note(run.Measurements);
        _configService.Store.Calibrations.Add(record);
    }

    /// <summary>The operator's answer to the value found, in the calibration history.</summary>
    private void KeepAnswer(LineTuneRun run, string outcome, string summary) =>
        _configService.Store.Calibrations.Add(
            Gains(new CalibrationRecord(CalibrationKinds.LineTune, outcome, summary), run));

    private static CalibrationRecord Gains(CalibrationRecord record, LineTuneRun run)
    {
        var o = run.Operator;
        record.Value("stanley", run.Stanley)
            .Value("lookAheadHoldBefore", o.LookAheadHold)
            .Value("stanleyDistanceGainBefore", o.StanleyDistanceGain)
            .Value("stanleyHeadingGainBefore", o.StanleyHeadingGain);
        if (run.Found is { } f)
            record.Value("lookAheadHold", f.LookAheadHold)
                .Value("stanleyDistanceGain", f.StanleyDistanceGain)
                .Value("stanleyHeadingGain", f.StanleyHeadingGain);
        return record;
    }

    private static string FirstSentence(string text)
    {
        int end = text.IndexOf(". ", StringComparison.Ordinal);
        return end < 0 ? text : text[..(end + 1)];
    }

    /// <summary>The browser holding control went away: AutoSteer goes off, and the run ends.</summary>
    public void OnControlEnded() => _run?.Stop("The browser in control went away.");

    // A steering setting changed by hand while the run measures: what it measures is not
    // what the operator set any more. After the run, the value found was measured with the old ones.
    private void OnGuidanceSettingChanged(object? sender, PropertyChangedEventArgs e)
    {
        if (_settingByUs || _run == null)
            return;
        switch (e.PropertyName)
        {
            case nameof(GuidanceConfig.IsPurePursuit):
            case nameof(GuidanceConfig.GoalPointLookAheadHold):
            case nameof(GuidanceConfig.GoalPointLookAheadMult):
            case nameof(GuidanceConfig.GoalPointAcquireFactor):
            case nameof(GuidanceConfig.MinLookAheadDistance):
            case nameof(GuidanceConfig.StanleyDistanceErrorGain):
            case nameof(GuidanceConfig.StanleyHeadingErrorGain):
            case nameof(GuidanceConfig.PurePursuitIntegralGain):
            case nameof(GuidanceConfig.StanleyIntegralGainAB):
                _run.Stop("A steering setting was changed.");
                _run.DropResult("A steering setting was changed.");
                break;
        }
    }

    // The same for what the steer module and the guidance take from the AutoSteer and vehicle
    // settings (the sliders beside this panel): the wheels answer another way after a change.
    private void OnSteeringSettingChanged(object? sender, PropertyChangedEventArgs e)
    {
        if (_run == null)
            return;
        switch (e.PropertyName)
        {
            case nameof(AutoSteerConfig.WasOffset):
            case nameof(AutoSteerConfig.CountsPerDegree):
            case nameof(AutoSteerConfig.Ackermann):
            case nameof(AutoSteerConfig.ProportionalGain):
            case nameof(AutoSteerConfig.MaxPwm):
            case nameof(AutoSteerConfig.MinPwm):
            case nameof(AutoSteerConfig.InvertWas):
            case nameof(AutoSteerConfig.InvertMotor):
            case nameof(AutoSteerConfig.SideHillCompensation):
            case nameof(VehicleConfig.Wheelbase):
            case nameof(VehicleConfig.MaxSteerAngle):
            case nameof(VehicleConfig.MaxAngularVelocity):
            case nameof(VehicleConfig.AntennaPivot):
            case nameof(VehicleConfig.AntennaOffset):
                _run.Stop("A steering setting was changed.");
                _run.DropResult("A steering setting was changed.");
                break;
        }
    }

    // Another vehicle profile loaded (or the profile saved under another name): the run and a
    // value found belong to the vehicle they were measured on, whatever its guidance values are.
    private void OnStoreChanged(object? sender, PropertyChangedEventArgs e)
    {
        if (e.PropertyName != nameof(ConfigurationStore.ActiveVehicleProfileName) || _run == null)
            return;
        _run.Stop("Another vehicle profile was loaded.");
        _run.DropResult("Another vehicle profile was loaded.");
    }

    /// <summary>One GPS cycle, on the host loop (MainViewModel.ApplyGpsCycleResult).</summary>
    public void OnCycle(GpsCycleResult r, object? selectedTrack)
    {
        if (!Active)
            return;
        var g = r.Guidance;
        var turn = r.YouTurn;
        double room = turn is { IsEnabled: true } && turn.DistanceToHeadland < 1e6 ? turn.DistanceToHeadland : double.PositiveInfinity;
        bool fixOk = r.GpsValid && (r.FixQuality == 4 || r.SentenceType == GpsSentenceType.Simulator);
        var s = new LineTuneSample(
            TimeS: NowS(),
            Engaged: r.IsAutoSteerEngaged,
            SpeedKmh: Math.Abs(r.Speed) * 3.6,
            Xte: g?.CrossTrackError ?? 0,
            NudgeOffset: g?.NudgeOffset ?? 0,
            HeadingSameWay: g?.IsHeadingSameWay ?? true,
            Track: selectedTrack,
            Pass: g?.HowManyPathsAway ?? 0,
            Turning: turn is { IsExecuting: true },
            RoomAheadM: room,
            FixOk: fixOk,
            Reverse: r.IsReverse,
            Contour: g?.IsContourMode == true);
        _run!.OnSample(s);
    }

    // ------------------------------------------------------------ ILineTuneActions

    void ILineTuneActions.Nudge(double meters) => _intents.RequestGuidanceNudge(meters);

    void ILineTuneActions.SetGains(GuidanceGainsOverride? gains) => _pipeline.SetGuidanceGainsOverride(gains);
}
