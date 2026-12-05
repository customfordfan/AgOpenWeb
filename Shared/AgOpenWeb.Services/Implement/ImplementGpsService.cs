// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using System.Collections.Generic;
using AgOpenWeb.Models;
using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Models.GPS;
using AgOpenWeb.Models.State;   // GpsCycleResult
using AgOpenWeb.Models.Tool;
using AgOpenWeb.Services.Interfaces;
using AgOpenWeb.Services.Threading;
using Microsoft.Extensions.Logging;

namespace AgOpenWeb.Services.Implement;

/// <summary>What the implement's GPS says, for the screens (read off the host loop: one object, replaced whole).</summary>
/// <param name="Listening">UDP 9990 is open.</param>
/// <param name="Error">Why it is not, or why the file is not written.</param>
/// <param name="Heard">A fix came in the last 2 s.</param>
/// <param name="TimeDiffS">The implement's fix time less the tractor's; NaN when one of them carries no time (the simulator).</param>
/// <param name="Why">Why no implement is drawn, as a short name the page puts into words (<c>ImplementGpsLog.NoPoseName</c>,
/// or "nothing_yet", "silent", "wait_tractor"); null when one is.</param>
/// <param name="AntennaAcrossM">The antenna against the model's working centre, as <c>AcrossM</c>.</param>
/// <param name="SampleMs">When the last pose was made (<see cref="Environment.TickCount64"/>); 0 none.</param>
/// <param name="LogName">The day's file inside the data folder (not the tablet's whole path: every browser reads this).</param>
/// <param name="Lost">Fixes that reached the port and are not in the file: too many a second, the app busy, the disk.</param>
/// <param name="Repeated">Fixes that came twice and were taken once.</param>
/// <param name="OtherSender">A second address sending positions while the first is heard; its fixes are not used.</param>
/// <param name="WorkInput">The board's WORK input as it last said it, with a position or without one; Unknown when the
/// board is not heard or its firmware does not send it.</param>
/// <param name="WorkUse">What that input does for the sections (<see cref="ImplementWorkSwitch"/>).</param>
/// <param name="SteerOn"><i>Move the line so the implement stays on it</i> is on (and Implement GPS).</param>
/// <param name="LineShiftM">How far the tractor's line is moved now, + right of the way driven
/// (<see cref="ImplementLineShift.ShiftM"/>).</param>
/// <param name="LineWouldM">How far it would be moved, with the option off too (<see cref="ImplementLineShift.WouldM"/>).</param>
/// <param name="LineMeasuring">The implement's slip is being measured on this pass (<see cref="ImplementLineShift.Measuring"/>).</param>
public sealed record ImplementGpsView(
    bool Enabled, bool Listening, string? Error, string? Sender, string? Sentence, bool Heard, double RateHz,
    int FixQuality, int Satellites, double AgeS, bool Paired, double TimeDiffS, double ReceiverHeadingDeg,
    double RollRawDeg, double RollUsedDeg, bool HasPose, double AcrossM, double AlongM, double HeadingDiffDeg,
    double ReceiverHeadingDiffDeg, double AntennaAcrossM, double AntennaAlongM, string? Why, long SampleMs,
    long Refused, string? LogName, long LogRows, double AntennaHeight, double AntennaRight, bool RollInvert,
    double RollZero, double BehindPin, bool Trailed, long Lost = 0, long Repeated = 0, string? OtherSender = null,
    long FromOthers = 0, ImplementWorkInput WorkInput = ImplementWorkInput.Unknown,
    ImplementWorkUse WorkUse = ImplementWorkUse.Off, bool SteerOn = false, double LineShiftM = 0, double LineWouldM = 0,
    bool LineMeasuring = false)
{
    public static readonly ImplementGpsView Off = new(false, false, null, null, null, false, 0, 0, 0, double.NaN, false,
        0, double.NaN, double.NaN, double.NaN, false, 0, 0, 0, double.NaN, 0, 0, null, 0, 0, null, 0, 0, 0, false, 0, 0, false);
}

/// <summary>
/// A GPS on a trailed implement (fork only; Network IO › Implement GPS, off by default). An AiO board on the
/// implement, in its "Implement" role (renatorgr/Boards), sends its fixes to UDP 9990; each is put beside the
/// tractor's fix of the same instant (<see cref="ImplementGpsTracker"/>), solved for where the implement really is
/// (<see cref="ImplementGpsGeometry"/>: its heading from the antenna to the tractor's pin, the antenna's height through
/// the roll and its side offset taken out, the working centre the model's distance behind the pin), drawn beside the
/// model (the Tick's implement part) and written to a file of the day (<see cref="ImplementGpsLog"/>). It changes
/// nothing the model does: it shows how far the model's implement is from the real one (a trailed drill on a slope
/// slides downhill; the model follows the pin) and records it. When asked (off by default) it moves the line the
/// tractor steers on a pass by that slip, the other way, slowly and within limits (<see cref="ImplementLineShift"/>,
/// <see cref="LineShiftChanged"/>), so the implement works on the pass.
/// One thing it can do for the model's work, when asked (off by default): the board's WORK input, a sensor that says
/// the implement is in work or lifted, in the place of the tractor module's work switch
/// (<see cref="WorkSwitchHigh"/>, <see cref="ImplementWorkSwitch"/>).
///
/// <para>A service of its own (it was a part of the view model until the rules of the MainViewModel refactor came to
/// the fork): registered in <c>BackendServices</c>, started and stopped by <c>WebBackend</c>. The view model keeps three
/// forwards, the field's plane when it changes (<see cref="SetLocalPlane"/>, pushed as the pipeline's is: a service
/// does not take the application's state), the tractor's fix of each GPS cycle (<see cref="OnCycle"/>) and the work
/// switch's level (<see cref="WorkSwitchHigh"/>), and shows what <see cref="FailureReported"/> says.</para>
///
/// <para><b>Thread.</b> The host loop owns all of its state: its 5 Hz timer fires there, the view model calls
/// <see cref="SetLocalPlane"/>, <see cref="OnCycle"/> and <see cref="WorkSwitchHigh"/> there, and debug and test builds fail a call from another
/// thread (<see cref="OwnerThread"/>). Three things cross to other threads. The port is read on
/// <see cref="ImplementGpsReceiver"/>'s own task, which only queues the fixes and keeps the WORK input in one atomic
/// value; the host loop takes them from there. The file is written on <see cref="ImplementGpsLog"/>'s worker, which
/// the host loop only hands rows to, never waiting for the disk. <see cref="View"/> is one object, replaced whole
/// (volatile), read by the web server's threads for the Status and Tick frames. <see cref="Stop"/> may come from any
/// thread: it sets a flag the host loop reads and closes the port and the file, and touches nothing else.</para>
/// </summary>
public sealed class ImplementGpsService : IDisposable
{
    private const long BindRetryMs = 5000;

    /// <summary>How far back a bug report's copy of the implement's rows reaches: as far as its GPS log.</summary>
    public static readonly TimeSpan RecentSpan = ImplementGpsRecentRows.Span;
    private static readonly TimeSpan StatusInterval = TimeSpan.FromMilliseconds(200);

    private readonly ConfigurationStore _configStore;
    private readonly IUiDispatcher _dispatcher;
    private readonly ILogger<ImplementGpsService> _logger;
    private readonly IUiTimer _statusTimer;
    private readonly ImplementGpsTracker _tracker = new();
    private readonly List<ImplementGpsSample> _samples = new();
    // the rows of the last RecentSpan, as written to the day's file, for a bug report (RecentCsv)
    private readonly ImplementGpsRecentRows _recent = new();

    // set by the host loop, read by Stop from any thread
    private volatile ImplementGpsReceiver? _receiver;
    private volatile ImplementGpsLog? _log;
    private volatile bool _stopping;
    private volatile ImplementGpsView _view = ImplementGpsView.Off;

    private LocalPlane? _plane;                 // the field's, as the view model last pushed it
    private ImplementGpsSample? _last;
    private long _lastFixMs, _lastPoseMs;
    private int _rateCount;
    private long _rateFromMs;
    private double _rateHz;
    private string? _why;
    private long _bindTriedMs;
    private string? _bindError;
    private bool _workWasInWork;                // the work switch was "in work" by it at the last look

    // The line moved for the implement's slip (ImplementLineShift): stepped once per tractor fix, from the slips the
    // fixes drained since the last step measured (their mean), over the distance the tractor drove. The slips summed
    // are all of one pass (_slipPass, the pass of the tractor fixes they were paired with): those of another are not
    // that pass's measure.
    private readonly ImplementLineShift _lineShift = new();
    private double _slipSum;
    private int _slipCount;
    private object? _slipPass;
    private double _lastPivotE = double.NaN, _lastPivotN = double.NaN;
    private double _pushedShift;
    private LinePass? _pushedPass;               // the pass the shift pushed is for (null with no shift)
    private string? _shiftTool;                  // the tool profile the shift and its measures are of (null: not looked at yet)

    /// <summary>A trusted slip needs the implement nearly behind the model's (degrees off its heading): further, the
    /// rig is turning and the model's own lag in the turn is in the measure.</summary>
    public const double SlipMaxHeadingDiffDeg = 5.0;

    /// <summary>A trusted slip needs the tractor moving at least this fast (km/h).</summary>
    public const double SlipMinSpeedKmh = 2.0;

    public ImplementGpsService(
        ConfigurationStore configStore,
        IUiDispatcher uiDispatcher,
        IUiTimerFactory uiTimerFactory,
        ILogger<ImplementGpsService> logger)
    {
        _configStore = configStore;
        _dispatcher = uiDispatcher;
        _logger = logger;
        _statusTimer = uiTimerFactory.Create();
        _statusTimer.Interval = StatusInterval;
        _statusTimer.Tick += (_, _) => StatusTick();
    }

    /// <summary>The implement GPS as the screens show it.</summary>
    public ImplementGpsView View => _view;

    /// <summary>Something the operator must be told (a toast), on the host loop. The view model shows it.</summary>
    public event Action<string>? FailureReported;

    /// <summary>The line steered on one pass is to be moved this far right of the way driven (metres; 0 none), on the
    /// host loop, after a tractor fix, when it changed: the shift, then the pass it is for (the line, its pass, the way
    /// along it; no line with no shift). <c>WebBackend.WireCrossServices</c> gives it to the GPS cycle
    /// (<c>IGpsPipelineService.SetImplementLineShift</c>), which moves the line of that pass and of no other: it
    /// steers another pass before this service has heard of it.</summary>
    public event Action<double, Models.Track.Track?, int, bool>? LineShiftChanged;

    /// <summary>Starts the 5 Hz look at the setting and at what was heard. Called once, on the host loop, by the
    /// backend (<c>WebBackend.StartServices</c>); the port is only opened with the setting on.</summary>
    public void Start() => _statusTimer.Start();

    /// <summary>The backend going (Android and iOS outlive it): the port and the file closed, from any thread, and
    /// never opened again by this service. Called by <c>WebBackend.StopServices</c>; a second call does nothing more.</summary>
    public void Stop()
    {
        _stopping = true;
        _receiver?.Dispose();
        _log?.Dispose();
    }

    public void Dispose() => Stop();

    /// <summary>A datagram given to the listener as if it came in on its port at <paramref name="arrivedMs"/>; nothing
    /// with the listener off. For tests.</summary>
    public void Hear(ReadOnlySpan<byte> datagram, long arrivedMs) => _receiver?.Take(datagram, arrivedMs);

    /// <summary>Opens or closes UDP 9990 with the setting (looked at 5 times a second, so the setting's order of
    /// loading doesn't matter). A port that could not be opened (another program on it) is tried again every
    /// <see cref="BindRetryMs"/>, so it comes by itself once the port is free.</summary>
    private void SyncListener()
    {
        bool want = _configStore.Connections.ImplementGpsEnabled && !_stopping;
        long now = Environment.TickCount64;
        if (want && _receiver is { Error: not null } failed && now - _bindTriedMs >= BindRetryMs)
        {
            failed.Dispose();
            _receiver = null;
        }
        if (want && _receiver == null)
        {
            var r = new ImplementGpsReceiver();
            bool open = r.Start();
            _receiver = r;
            _bindTriedMs = now;
            _log ??= new ImplementGpsLog(AppDataRoot.Documents);
            // a new session: nothing of the last one is "heard" or drawn
            _tracker.Clear();
            _last = null;
            _why = null;
            _lastFixMs = 0; _lastPoseMs = 0;
            _rateFromMs = now; _rateCount = 0; _rateHz = 0;
            if (open) _logger.LogInformation("[ImplementGps] Listening on UDP {Port}", ImplementGpsReceiver.Port);
            else if (r.Error != _bindError) _logger.LogWarning("[ImplementGps] {Error}", r.Error);   // once, not every 5 s
            _bindError = r.Error;
            if (_stopping) Stop();   // the backend went while the port was being opened: closed again
        }
        else if (!want && _receiver != null)
        {
            StopListening();
            _logger.LogInformation("[ImplementGps] Stopped");
        }
    }

    /// <summary>Switched off: the port closed, what was already heard written (each beside the nearest tractor fix,
    /// none waited for), the file closed without waiting for the disk.</summary>
    private void StopListening()
    {
        _receiver?.Dispose();          // no more datagrams; the queue is still there to empty
        Drain(flush: true);
        _receiver = null;
        _bindError = null;
        _log?.CloseFile();
        _tracker.Clear();
        _last = null;
        _why = null;
        _lastFixMs = 0; _lastPoseMs = 0;
        // The line is not put back at once: with AutoSteer on that would move the line steered by up to 20 cm in one
        // fix. With nothing more measured and the option off it eases back to its pass at 2 cm a metre as the tractor
        // drives (OnCycle steps it on until it is there), as switching the option off does.
        _slipSum = 0; _slipCount = 0; _slipPass = null;
        _view = ImplementGpsView.Off;
    }

    /// <summary>The shift told to the GPS cycle, with the pass it is for (<see cref="ImplementLineShift.Pass"/>), when
    /// either changed. The cycle steers a new pass before this service gets that cycle's result and puts the shift
    /// to 0 for it; told with its pass, the last pass's shift (+ right of the way that pass was driven) moves no other
    /// pass's line meanwhile (Sourcery on fork #524).</summary>
    private void PushLineShift()
    {
        double shift = _lineShift.ShiftM;
        LinePass? pass = shift != 0 && _lineShift.Pass is LinePass on ? on : null;
        if (pass == null) shift = 0;   // a shift is some pass's
        if (shift == _pushedShift && Nullable.Equals(pass, _pushedPass)) return;
        _pushedShift = shift;
        _pushedPass = pass;
        LineShiftChanged?.Invoke(shift, pass?.Track, pass?.Pass ?? 0, pass?.SameWay ?? false);
    }

    /// <summary>The board's WORK input now: what its last sentence said, with a position or without one (a board whose
    /// receiver sees no satellites still says whether the implement is in work), and not known once nothing was heard
    /// from it for <see cref="ImplementWorkSwitch.SilentMs"/> (the board off, its cable out) or with the listener off.
    /// Read from the receiver as it is heard: the work switch does not wait for the tractor's fix.</summary>
    private ImplementWorkInput WorkInputNow(long now) =>
        _receiver?.WorkInputAt(now, ImplementWorkSwitch.SilentMs) ?? ImplementWorkInput.Unknown;

    /// <summary>The work switch comes from the implement's board, not the tractor's module: Implement GPS on and its
    /// <i>Its WORK input is the work switch</i> on.</summary>
    public bool OwnsWorkSwitch =>
        _configStore.Connections.ImplementGpsEnabled && _configStore.Connections.ImplementGpsWorkSwitch;

    /// <summary>The work switch's level from the implement board's WORK input, for the view model's look at the
    /// module's switches (each tractor fix). An input that is not known reads as not in work; when that takes the
    /// implement out of work (the board went silent with the sections on by it) the operator is told once, since the
    /// sections go off and stay off until the board is heard in work again or they are turned on by hand.</summary>
    public bool WorkSwitchHigh(ToolConfig tool)
    {
        OwnerThread.Assert(_dispatcher, "The implement GPS's work switch");
        var input = WorkInputNow(Environment.TickCount64);
        bool high = ImplementWorkSwitch.High(input, tool.IsWorkSwitchActiveLow);
        bool inWork = ImplementWorkSwitch.InWork(input, tool.IsWorkSwitchActiveLow);
        if (_workWasInWork && !inWork && input == ImplementWorkInput.Unknown && tool.IsWorkSwitchEnabled)
        {
            _logger.LogWarning("[ImplementGps] WORK input lost while in work: read as not in work");
            FailureReported?.Invoke("Implement GPS: its WORK input is no longer heard and reads as not in work, so the sections are switched off. Turn them on by hand to go on.");
        }
        _workWasInWork = inWork;
        return high;
    }

    private ImplementGpsFitting FittingNow()
    {
        var c = _configStore.Connections;
        var tool = _configStore.Tool;
        return new ImplementGpsFitting(RigGeometry.ToolBehindPivot(tool), c.ImplementGpsAntennaHeight,
            c.ImplementGpsAntennaRight, c.ImplementGpsRollInvert, c.ImplementGpsRollZero,
            RigGeometry.Mount(tool) == ToolMount.Trailing);
    }

    /// <summary>The field's plane (null: none), pushed by the view model whenever it changes (a field opened or
    /// closed, the first fix making one), as the pipeline gets it. The tractor's fixes kept are in the old plane's
    /// metres, so another plane forgets them.</summary>
    public void SetLocalPlane(LocalPlane? plane)
    {
        OwnerThread.Assert(_dispatcher, "The implement GPS's plane");
        if (ReferenceEquals(plane, _plane)) return;
        _plane = plane;
        _tracker.ClearTractor();
    }

    /// <summary>Each tractor fix: kept for the implement's fixes of the same instant, then those solved. Nothing with
    /// the listener off.</summary>
    /// <remarks>A fix the fix checks turn down is kept too, when it has a position: the checks turn a fix down when its
    /// corrections are older than Max differential age (5 s), and the app goes on steering by it with the line held.
    /// On a farm with poor mobile signal that is a minute at a time, every time the corrections stop; the file lost the
    /// tractor for all of it (a tester's field day, 3 Dec 2026: ten times in 34 minutes). Its fix quality goes into the
    /// file (<c>tractor_fix</c>), so a reader can leave such rows out.</remarks>
    public void OnCycle(GpsCycleResult result)
    {
        OwnerThread.Assert(_dispatcher, "The implement GPS's tractor fixes");
        var pass = PassOf(result);
        if (_receiver == null)
        {
            // Switched off: nothing is heard or measured, and the shift is still stepped with every fix. A line moved
            // eases back to its pass as the tractor drives, the measures kept leave their window as they get 10 m
            // back, and the place the next step is measured from follows the tractor. Stepped only while the line was
            // moved, that place stayed where the listener stopped: switched on again within 5 m, the first fix was one
            // step of all the way driven meanwhile, with the old measures still in the window, and a slip heard with it
            // moved the line by up to 10 cm in that one fix (Sourcery on fork #524).
            StepLineShift(result, pass);
            return;
        }
        if ((result.GpsValid || result.FixQuality > 0) && result.IsToolPositionReady)
        {
            var g = result.Guidance;
            _tracker.AddTractor(new TractorEpoch(
                result.FixTimeCentiseconds,
                result.HitchEasting, result.HitchNorthing,
                result.ToolEasting, result.ToolNorthing, result.ToolHeadingRadians,
                result.Easting, result.Northing, result.Heading * Math.PI / 180.0,
                result.Speed * 3.6, result.RollDegrees, g?.SteerAngle ?? double.NaN,
                // the cycle's guidance flag: the snapshot's IsGuidanceActive is never set by the cycle, so the
                // file's xte_cm and pass were empty all day (a tester's drill, 3 Dec 2026)
                g is { HasGuidance: true } ? g.CrossTrackError : double.NaN,
                result.IsAutoSteerEngaged, g is { HasGuidance: true } ? g.CurrentLineLabel : "",
                result.DriftEasting, result.DriftNorthing, result.FixQuality, result.RtkHoldM, pass),
                Environment.TickCount64);
        }
        Drain();
        StepLineShift(result, pass);
    }

    /// <summary>What the tractor is on, for <see cref="ImplementLineShift.Step"/>: the same for the whole of one pass driven
    /// one way (the track, the pass, the way along it), null on none (a U-turn, a way onto the line, contour, no line,
    /// backing).</summary>
    internal static object? PassOf(GpsCycleResult result)
    {
        var g = result.Guidance;
        if (g is not { ActiveTrack: { } track, IsContourMode: false } || result.IsReverse) return null;
        if (result.YouTurn is { IsTriggered: true } or { IsExecuting: true }) return null;
        // a way being driven onto a line; one only offered (Ask, the dead end's way through the headland, from 80 m
        // before the end of the pass) leaves the tractor on its pass, and the end of the pass is where a slope's slip
        // matters as much as anywhere
        if (result.LineEntryPath != null && result.LineEntryOfferPass == null) return null;
        return new LinePass(track, g.HowManyPathsAway, g.IsHeadingSameWay);
    }

    private readonly record struct LinePass(Models.Track.Track Track, int Pass, bool SameWay);

    /// <summary>A slip measured on this fix that can be trusted: both receivers RTK fixed, the same instant, the implement
    /// in work by its board's WORK input, the tractor moving and the implement nearly behind the model's.</summary>
    internal static bool SlipTrusted(in ImplementGpsSample s, bool workActiveLow) =>
        s.Pose is { } p && s.Paired && s.Fix.FixQuality == 4 && s.Tractor.FixQuality == 4
        && s.Tractor.SpeedKmh >= SlipMinSpeedKmh && Math.Abs(p.HeadingDiffDeg) <= SlipMaxHeadingDiffDeg
        && ImplementWorkSwitch.InWork(s.Fix.WorkInput, workActiveLow);

    /// <param name="pass">What the tractor is on now (<see cref="PassOf"/>): the slips drained are taken only when
    /// they were measured on it. An implement fix waits up to <see cref="ImplementGpsTracker.HoldMs"/> for its own
    /// tractor fix, so one drained just after a U-turn or a lateral move can be the last pass's, and its slip is that
    /// pass's, on the other side once driven the other way.</param>
    private void StepLineShift(GpsCycleResult result, object? pass)
    {
        double step = 0;
        if (double.IsFinite(_lastPivotE) && double.IsFinite(result.Easting) && double.IsFinite(result.Northing))
            step = Math.Sqrt((result.Easting - _lastPivotE) * (result.Easting - _lastPivotE)
                + (result.Northing - _lastPivotN) * (result.Northing - _lastPivotN));
        _lastPivotE = result.Easting; _lastPivotN = result.Northing;
        double slip = _slipCount > 0 && pass != null && Equals(_slipPass, pass) ? _slipSum / _slipCount : double.NaN;
        _slipSum = 0; _slipCount = 0; _slipPass = null;
        if (ForgetShiftOfAnotherTool()) return;
        var c = _configStore.Connections;
        bool enabled = c.ImplementGpsEnabled && c.ImplementGpsSteer;
        _lineShift.Step(step, pass, slip, enabled);
        PushLineShift();
    }

    /// <summary>The shift and what it was measured from are one implement's. Not a trailing tool (the tool's type
    /// changed, or another tool profile): they were the trailed implement's, and are forgotten; the guidance moves no
    /// line for such a tool (GuidanceStep), so that changes nothing steered, and a trailing tool chosen again starts
    /// from 0, never from a shift kept while the tractor stood. Another tool profile in use
    /// (<see cref="ConfigurationStore.ActiveToolProfileName"/>: loaded, renamed or saved under another name, as each
    /// implement keeps its own headland), trailing too: forgotten as well, the line back on its pass at once. Two
    /// trailed implements slide differently, and the second one started from the first one's shift and from its slips
    /// in the window (Sourcery on fork #524). The tractor's fixes kept for pairing go with it: the model's implement
    /// in them is the last profile's. A measure of the profile in use changed in place is not another implement: the
    /// slips measured against the changed model take over in the window, and the line follows at its 2 cm a metre.
    /// Looked at with each tractor fix and on the 5 Hz look too, so a change with no fixes coming (the receiver silent)
    /// is seen as well.</summary>
    /// <returns>Nothing is stepped with this fix: the tool is not a trailing one, or it is another implement than at
    /// the last look.</returns>
    private bool ForgetShiftOfAnotherTool()
    {
        string tool = _configStore.ActiveToolProfileName ?? "";
        bool another = _shiftTool != null && !string.Equals(tool, _shiftTool, StringComparison.Ordinal);
        _shiftTool = tool;
        if (!another && RigGeometry.Mount(_configStore.Tool) == ToolMount.Trailing) return false;
        if (_lineShift.ShiftM != 0 || _lineShift.WouldM != 0 || _lineShift.MeasuredM != 0) _lineShift.Reset();
        _slipSum = 0; _slipCount = 0; _slipPass = null;
        if (another) _tracker.ClearTractor();
        PushLineShift();
        return true;
    }

    /// <param name="flush">The listener is stopping: nothing waits for a tractor fix still to come.</param>
    private void Drain(bool flush = false)
    {
        var r = _receiver;
        if (r == null) return;
        long now = Environment.TickCount64;
        while (r.TryTake(out var fix, out long arrived))
        {
            _tracker.AddImplement(fix, arrived);
            _lastFixMs = arrived;
            _rateCount++;
        }
        _samples.Clear();
        var plane = _plane;
        var fitting = FittingNow();
        _tracker.Drain(flush ? now + ImplementGpsTracker.HoldMs + 1 : now, fitting, (lat, lon) =>
        {
            if (plane == null) return null;
            var g = plane.ConvertWgs84ToGeoCoord(new Wgs84(lat, lon));
            return (g.Easting, g.Northing);
        }, _samples);
        if (_samples.Count == 0) return;

        var utc = DateTime.UtcNow;
        var log = _log;
        bool activeLow = _configStore.Tool.IsWorkSwitchActiveLow;
        foreach (var s in _samples)
        {
            if (s.Tractor.LineKey is { } on && SlipTrusted(s, activeLow))
            {
                // the slips of one pass only, the newest pass's (the fixes come in the order they were made)
                if (!Equals(on, _slipPass)) { _slipSum = 0; _slipCount = 0; _slipPass = on; }
                _slipSum += s.Pose!.Value.AcrossM;
                _slipCount++;
            }
            string row = ImplementGpsLog.Row(utc, s, fitting, _lineShift.WouldM, _lineShift.ShiftM);
            log?.Add(utc, row);
            _recent.Add(now, row);
            _last = s;
            if (s.Pose != null) _lastPoseMs = now;
        }
        var last = _samples[^1];
        _why = last.Pose != null ? null : ImplementGpsLog.NoPoseName(last.NoPose);
        if (!flush) PublishView(now);
    }

    /// <summary>The rows of the last <see cref="RecentSpan"/> as the day's file has them, under its header line, for a
    /// bug report (<c>implement_gps_log.csv</c>); null when none were made then (the setting off, nothing heard). A
    /// report carried the tractor's GPS log and not the implement's, so the drill's real place, its angle to the
    /// tractor and its WORK input had to be asked for as a file of their own (a tester's field day, 3 Dec 2026).
    /// On the host loop, where the bug report reads the app's state.</summary>
    /// <remarks>The rows this run of the app made, every one heard, a row the file did not take too (the disk full, the
    /// day's 512 MB reached): a report is about what the app saw. Not read from the file: the host loop never waits for
    /// the disk, and after a restart the day's file still has the rows before it (Sourcery on fork #476). Their age is
    /// by the monotonic clock (<see cref="ImplementGpsRecentRows"/>). The fixes heard since the last look are taken
    /// first, as a look takes them, so the report ends with the newest (Sourcery on fork #521); a fix heard in the last
    /// half second that still waits for its tractor fix (<see cref="ImplementGpsTracker.HoldMs"/>) has no row yet and
    /// is not in it.</remarks>
    public string? RecentCsv()
    {
        OwnerThread.Assert(_dispatcher, "The implement GPS's recent rows");
        Drain();
        return _recent.Csv(ImplementGpsLog.Header, Environment.TickCount64);
    }

    /// <summary>5 Hz, on the host loop: the listener opened or closed with the setting, fixes waited out, the rate,
    /// the view (also with the tractor's GPS silent). The timer's tick; public for tests.</summary>
    public void StatusTick()
    {
        OwnerThread.Assert(_dispatcher, "The implement GPS");
        SyncListener();
        if (_stopping) _statusTimer.Stop();   // the backend went: what was heard is written, nothing more to look at
        // the input not looked at as the work switch (the option or the listener off, Tool › Switches › Work switch off):
        // when it is again, it starts afresh, and a board not heard yet then is not told as one lost in work
        if (!OwnsWorkSwitch || !_configStore.Tool.IsWorkSwitchEnabled) _workWasInWork = false;
        ForgetShiftOfAnotherTool();
        var r = _receiver;
        if (r == null) return;
        Drain();
        long now = Environment.TickCount64;
        if (now - _rateFromMs >= 1000)
        {
            _rateHz = _rateCount * 1000.0 / (now - _rateFromMs);
            _rateCount = 0;
            _rateFromMs = now;
        }
        PublishView(now);
    }

    private void PublishView(long now)
    {
        var r = _receiver;
        if (r == null) { _view = ImplementGpsView.Off; return; }
        var c = _configStore.Connections;
        var fitting = FittingNow();
        bool heard = _lastFixMs != 0 && now - _lastFixMs < 2000;
        var s = _last;
        var fix = s?.Fix ?? default;
        var pose = s?.Pose;
        bool fresh = pose != null && now - _lastPoseMs < 2000;
        double antAcross = 0, antAlong = 0;
        if (s is { } sv && pose != null)
        {
            double de = sv.AntennaE - sv.Tractor.ModelWorkE, dn = sv.AntennaN - sv.Tractor.ModelWorkN, h = sv.Tractor.ModelHeadingRad;
            antAcross = de * Math.Cos(h) - dn * Math.Sin(h);
            antAlong = de * Math.Sin(h) + dn * Math.Cos(h);
        }
        string? why = !heard ? (_lastFixMs == 0 ? "nothing_yet" : "silent")
            : s == null ? "wait_tractor" : _why;
        var log = _log;
        string? error = r.Error ?? log?.Error;
        var tool = _configStore.Tool;
        var workInput = WorkInputNow(now);
        _view = new ImplementGpsView(
            true, r.Error == null, error, r.Sender, r.LastType, heard, heard ? _rateHz : 0,
            fix.FixQuality, fix.Satellites, fix.Age, s?.Paired ?? false,
            s is { } t && t.Fix.TimeCentiseconds >= 0 && t.Tractor.TimeCentiseconds >= 0 ? t.TimeDiffCentiseconds / 100.0 : double.NaN,
            fix.Heading, fix.Roll, s?.RollUsed ?? double.NaN,
            fresh, pose?.AcrossM ?? 0, pose?.AlongM ?? 0, pose?.HeadingDiffDeg ?? 0, pose?.ReceiverHeadingDiffDeg ?? double.NaN,
            antAcross, antAlong, why, fresh ? _lastPoseMs : 0,
            r.Refused, log?.CurrentName, log?.Written ?? 0,
            c.ImplementGpsAntennaHeight, c.ImplementGpsAntennaRight, c.ImplementGpsRollInvert, c.ImplementGpsRollZero,
            fitting.BehindPin, fitting.Trailed,
            r.Lost + _tracker.Lost + (log?.Dropped ?? 0), r.Repeated, r.OtherSenderAt(now), r.FromOthers,
            workInput, ImplementWorkSwitch.Use(c.ImplementGpsWorkSwitch, tool.IsWorkSwitchEnabled, workInput, tool.IsWorkSwitchActiveLow),
            c.ImplementGpsSteer, _lineShift.ShiftM, _lineShift.WouldM, _lineShift.Measuring);
    }
}
