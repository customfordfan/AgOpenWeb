// AgOpenWeb
// Copyright (C) 2024-2025 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;

using AgOpenWeb.Models;
using AgOpenWeb.Models.Base;
using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Models.Guidance;
using AgOpenWeb.Models.Pipeline;
using AgOpenWeb.Models.State;
using AgOpenWeb.Models.Timing;
using AgOpenWeb.Models.YouTurn;
using AgOpenWeb.Services.AutoSteer;
using AgOpenWeb.Services.Contour;
using AgOpenWeb.Services.Geometry;
using AgOpenWeb.Services.Gps;
using AgOpenWeb.Services.Headland;
using AgOpenWeb.Services.Interfaces;
using AgOpenWeb.Services.YouTurn;
using Microsoft.Extensions.Logging;

namespace AgOpenWeb.Services.Pipeline;

/// <summary>
/// Orchestrates the GPS processing pipeline on a background thread.
/// Subscribes to <see cref="IGpsService.GpsDataUpdated"/>, runs all heavy computation
/// off the UI thread, and fires <see cref="CycleCompleted"/> with an immutable result snapshot.
/// </summary>
public sealed class GpsPipelineService : IGpsPipelineService
{
    // Lookahead time (seconds) used for auto-track-select in free-drive mode.
    // Matches AgOpen's setAS_guidanceLookAheadTime default. See #261.

    // An obstacle chosen as U-turn this far ahead (plus ObstacleStopSeconds of travel) with no
    // turn planned before it takes AutoSteer off.
    internal const double ObstacleStopDistance = 10.0;
    internal const double ObstacleStopSeconds = 2.0;
    // Heading into a Go around obstacle counts only this far off the steered line (5b'').
    private const double GoAroundOffLine = 1.5;

    // ── Dependencies ────────────────────────────────────────────────────
    private readonly IGpsService _gpsService;
    private readonly IToolPositionService _toolPositionService;
    private readonly ISectionControlService _sectionControlService;
    private readonly ICoverageMapService _coverageMapService;
    // The coverage test the U-turn planner reads worked passes from; one delegate, not one per cycle.
    private readonly Func<double, double, bool> _isPointCovered;
    private readonly IAutoSteerService _autoSteerService;
    private readonly IAudioService _audioService;
    private readonly IPipelineIntents _intents;
    // Where the fix puts the vehicle: plane, heading, reversing, roll, pivot, with their own state (PoseStep).
    private readonly PoseStep _poseStep;
    // The contour (#110): its strips, line and steering, its own state (ContourStep).
    private readonly ContourStep _contourStep;
    // Out of bounds, the steering speed limits and the RTK alarm, with their own state (AutoSteerRules).
    private readonly AutoSteerRules _autoSteerRules;
    // The tool in the headland, the hydraulic lift and the headland distance, with their own state (HeadlandStep).
    private readonly HeadlandStep _headlandStep;
    private readonly ILogger<GpsPipelineService> _logger;
    private readonly ConfigurationStore _configStore;

    // ── Events ──────────────────────────────────────────────────────────
    public event Action<GpsCycleResult>? CycleCompleted;

    /// <summary>
    /// Fired inside ProcessCycle just after the canonical pose is published
    /// to <see cref="IPositionEstimator"/>, before the cycle reads section
    /// state to build <see cref="GpsCycleResult"/>. Argument is the timestamp
    /// of the publish (matches the snapshot's TimestampTicks).
    ///
    /// Production: no subscriber — the host control loop runs on its own
    /// thread and ticks at a fixed cadence regardless of GPS arrivals.
    /// Tests: subscribe a synchronous control-loop tick so GpsCycleResult.
    /// SectionStates reflects the section state at this GPS frame's pose
    /// (no one-frame lag).
    /// </summary>
    public event Action<long>? PoseEstimatorUpdated;

    // ── Re-entrancy guard ───────────────────────────────────────────────
    private int _processing; // 0 = idle, 1 = processing

    // ── Subscription tracking ───────────────────────────────────────────
    private bool _isStarted;

    // ── Operational state (written from UI thread, read from background) ─
    private readonly object _stateLock = new();

    private bool _autoSteerEngaged;
    private Models.Track.Track? _activeTrack;

    // Going round obstacles chosen as Go around: the pass bent round them (GoAroundPasses), one
    // object for the U-turn planner, the guidance (GuidanceStep: the line steered and shown) and
    // the guards here. Fork only.
    private readonly Track.GoAroundPasses _goAround;
    /// <summary>The bent passes and pins steered by: the U-turn planner's own object (for tests).</summary>
    internal Track.GoAroundPasses GoAround => _goAround;
    // Phase D D3: passNumber / nudgeOffset live on _guidance.Working as the single
    // source of truth. The separate _passNumber / _nudgeOffset fields used to be
    // pushed here by SetActiveTrack; that path now writes directly to the
    // working state (still UI-thread under lock — retires fully in D4/D5/D6
    // when snap / nudge / set-active-track all become intents).

    private bool _youTurnEnabled;
    // One-shot direction override for the next armed automatic turn. The UI
    // toggle pre-flips this while idle; the cycle mirrors it into
    // _youTurn.NextUTurnDirectionLeftOverride and the state machine consumes
    // and clears it during turn creation. Mirrors legacy SwapDirection.
    private bool? _nextUTurnDirectionLeftOverride;
    private int _uTurnSkipRows;
    private bool _isSkipWorkedMode;
    private bool _isAlternateSkipMode; // AgOpenGPS SkipMode.Alternative (#111)
    private double _headlandCalculatedWidth;
    private double _headlandDistanceConfig;
    private List<Vec3>? _headlandLine;
    private Boundary? _boundary;
    private readonly Extras.ObstaclesAsOfficial _obstaclesAsOfficial = new(); // the cycle's, with the obstacles extra off (fork only)
    private double _driftE;
    private double _driftN;
    private bool _hasActiveField;
    // The UI's committed LocalPlane (State.Field.LocalPlane), pushed by SetLocalPlane whenever
    // it changes: field open, the cycle's own first-fix / re-anchor commits, field close.
    private LocalPlane? _committedLocalPlane;
    private bool _simulatorEnabled;
    private bool _simulatorSteersModule;
    private bool _headlandOn;
    // Set by SetYouTurnConfig when the skip pattern changes, so the cycle drops the snake
    // sequence and the next turn rebuilds it for the new pattern.
    private bool _snakeResetPending;

    // ── YouTurn + Guidance working state (Phase C) ──────────────────────
    // POCOs mirroring State.YouTurn and the subset of State.Guidance that
    // the YouTurn state machine reads/writes. Single-writer contract —
    // only mutated on the cycle worker thread, via state-machine Tick /
    // TriggerManual / ClearState. ApplyGpsCycleResult mirrors back to the
    // observable State.* on the UI thread.
    // The U-turn: its working state, the turn line and a curve's opening, its own (UTurnStep).
    private readonly UTurnStep _uTurnStep;
    // The planner itself, for the fork's checks that ask it outside the U-turn step: the way
    // onto a pass, the end-of-pass, obstacle and outside-fence stops. Fork only.
    private readonly YouTurnStateMachine _youTurnStateMachine;
    // The guidance: its working state, the steering's memory and the lines shown, its own (GuidanceStep).
    private readonly GuidanceStep _guidance;
    private ImplementSteerStep? _implementSteer; // fork only: steering for the implement (phase 8)

    /// <summary>
    /// Steering the tractor for an implement with its own GPS (passive implement steering, fork only): the link the
    /// cycle shares with <c>ImplementSteerService</c> (its settings in, the implement's fixes, the view, the stops and
    /// what was learned out). Set once, before the first fix, by the backend; null: not in this app.
    /// </summary>
    public Implement.ImplementSteerLink? ImplementSteer
    {
        set
        {
            _implementSteer = value is null ? null : new ImplementSteerStep(value);
            _guidance.ImplementSteer = _implementSteer;
        }
    }

    /// <summary>Tests only: the guidance asks this for the implement's angle instead of the link's step (phase 9's
    /// tests of which path each kind of guidance hands it).</summary>
    internal IImplementLineSteering? ImplementSteeringForTests { set => _guidance.ImplementSteer = value; }

    // ── Joining a new line at the start of the pass (fork only) ─────────
    // GuidanceConfig.LineEntryMode: the way through the headland to the start of the pass, driven
    // (_lineEntryPath, for the pass and nudge it was planned on) or offered to the operator
    // (_lineEntryOffer, until its time runs out). Cycle-owned.
    private List<Vec3>? _lineEntryPath;
    private int _lineEntryPass;
    private double _lineEntryNudge;
    private List<Vec3>? _lineEntryOffer;
    private int _lineEntryOfferPass;
    private double _lineEntryOfferNudge;
    private long _lineEntryOfferUntilMs;
    // The offer ended in this cycle with AutoSteer still steering the nearest point: the operator
    // chose to keep it, did not answer in time, or the way could not be planned again.
    private bool _lineEntryOfferUntaken;
    private string? _lineEntryNotice;
    private bool _lineEntryWasEngaged;
    private Models.Track.Track? _lineEntryTrack;
    private List<Vec3>? _lineEntryTrackPoints; // the track's points then: an edit replaces the list
    // The way being driven is to the pass AutoSteer chose itself as the nearest still to do
    // (NearestOpenPassEntry): kept whatever the entry mode, as the pass was not the operator's.
    private bool _lineEntryChosen;

    /// <summary>How long the way to the start of the pass stays offered (Ask), ms.</summary>
    internal const long LineEntryOfferMs = 30_000;

    // ── Stepping onto a line beside a hard fence (fork only) ────────────
    // The S that keeps the implement inside the fence (SideStep), for the pass, nudge and track it
    // was planned on. Cycle-owned.
    private List<Vec3>? _sideStepPath;
    private int _sideStepPass;
    private double _sideStepNudge;
    private Models.Track.Track? _sideStepTrack;

    // ── The way through the headland at a dead end (fork only) ──────────
    // No U-turn at the end of the pass ahead: a way on through the headland to a pass still to do,
    // looked for in the background, offered or driven (HeadlandWayStep). Driven, it is the way onto
    // a line above (_lineEntryPath). Cycle-owned.
    private readonly HeadlandWayStep _headlandWay;
    private readonly Func<HeadlandWayInput?> _prepareHeadlandWay;

    /// <summary>AutoSteer off when it joins a line beside a hard fence and no S onto it keeps the implement inside.</summary>
    public const string SideStepNoRoomReason =
        "AutoSteer off: no room to move onto this line here without the implement crossing the fence. Move over by hand.";

    /// <summary>Why AutoSteer went off with the tractor outside a hard fence on a line that stays outside.</summary>
    internal const string OutsideFenceReason =
        "AutoSteer off: the tractor is outside the field and the line does not lead into it. Drive into the field by hand.";

    /// <summary>How far outside a hard fence the pivot and the implement must both be before
    /// <see cref="OutsideFenceReason"/> is looked at: driving along the fence a little over it is not outside.</summary>
    internal const double OutsideFenceMargin = 1.0;

    // End of a pass with no U-turn at a hard boundary (fork only): armed while the pivot is in the
    // cultivated area, looked at once as it gets HeadlandEntryCheckAfter metres into the headland.
    private bool _headlandEntryArmed;
    private Vec2? _headlandEntryAt;
    // A turn was planned or driven since the entry: the end is looked at when that turn is gone
    // and no other has taken its place for HeadlandEntryTurnWait cycles.
    private bool _headlandEntryTurnSeen;
    private readonly PolygonIndexCache _headlandEntryTurnLineIndex = new(); // the turn area, with U-turns off
    private int _headlandEntryNoTurnCycles;

    // A line joined in the headland that runs along it, out of the field with no crop on it, the
    // fence further than YouTurnPathingService.FaceFieldReach ahead (fork only): watched until the
    // fence is HeadlandPassStopReach ahead, then AutoSteer off. Kept for that pass of that track,
    // with AutoSteer on, until the tractor has been MinRunAfterGap in the crop.
    private bool _headlandPassWatch;
    private Models.Track.Track? _headlandPassWatchTrack;
    private int _headlandPassWatchPass;
    private Vec2? _headlandPassCropFrom;

    /// <summary>
    /// GPS cycles without a planned turn before a turn lost in the headland counts as lost: one
    /// dropped by a nudge, the skip or the arrow is planned again within a cycle or two.
    /// </summary>
    internal const int HeadlandEntryTurnWait = 5;

    /// <summary>
    /// How far into the headland the tractor is when the end of its pass is looked at: the turn
    /// the snake order makes in the headland is planned on the first cycle there.
    /// </summary>
    internal const double HeadlandEntryCheckAfter = 1.0;


    // ── Logging throttle ────────────────────────────────────────────────
    private int _cycleCounter;

    private readonly IPositionEstimator? _positionEstimator;

    public GpsPipelineService(
        IGpsService gpsService,
        IToolPositionService toolPositionService,
        ITrackGuidanceService trackGuidanceService,
        ISectionControlService sectionControlService,
        ICoverageMapService coverageMapService,
        IAutoSteerService autoSteerService,
        YouTurnGuidanceService youTurnGuidanceService,
        YouTurnStateMachine youTurnStateMachine,
        IAudioService audioService,
        IPipelineIntents intents,
        IGpsHeadingFusionService headingFusion,
        ILogger<GpsPipelineService> logger,
        ConfigurationStore configStore,
        IPositionEstimator? positionEstimator = null,
        Track.GoAroundPasses? goAround = null)
    {
        _gpsService = gpsService;
        // One set of bent passes and pins for the pipeline and the U-turn planner: given by the
        // host, else the planner's own. Each made its own when the host gave none (every scenario
        // rig), so the planner never saw a pin and planned from a pass the pipeline did not steer.
        _goAround = goAround ?? youTurnStateMachine?.GoAround ?? new Track.GoAroundPasses(configStore, new PolygonOffsetService());
        _toolPositionService = toolPositionService;
        _sectionControlService = sectionControlService;
        _coverageMapService = coverageMapService;
        _isPointCovered = coverageMapService.IsPointCovered;
        _autoSteerService = autoSteerService;
        _guidance = new GuidanceStep(configStore, trackGuidanceService, youTurnGuidanceService, autoSteerService, logger,
            audioService, _goAround); // fork only: its alarms, and the bent passes shared with the planner
        _uTurnStep = new UTurnStep(youTurnStateMachine, audioService, configStore, _isPointCovered, logger);
        _youTurnStateMachine = youTurnStateMachine; // fork only
        _headlandWay = new HeadlandWayStep(youTurnStateMachine, logger); // fork only
        _prepareHeadlandWay = PrepareHeadlandWay; // one delegate: the cycle makes none (Sourcery on fork #412)
        _audioService = audioService;
        _contourStep = new ContourStep(configStore, sectionControlService, _isPointCovered, audioService);
        _autoSteerRules = new AutoSteerRules(configStore, audioService);
        _headlandStep = new HeadlandStep(configStore, sectionControlService);
        _intents = intents;
        _poseStep = new PoseStep(configStore, headingFusion);
        _logger = logger;
        if (youTurnStateMachine?.GoAround is { } planners && !ReferenceEquals(_goAround, planners))
            _logger.LogWarning("[Go around] The pipeline and the U-turn planner were given two sets of bent passes: the planner does not see the sides the pipeline holds round an obstacle");
        _configStore = configStore;
        _positionEstimator = positionEstimator;
    }

    // ══════════════════════════════════════════════════════════════════════
    // Lifecycle
    // ══════════════════════════════════════════════════════════════════════

    public void Start()
    {
        if (_isStarted) return;
        _isStarted = true;
        _gpsService.GpsDataUpdated += OnGpsDataUpdated;
        _logger.LogInformation("GpsPipelineService started");
    }

    public void Stop()
    {
        if (!_isStarted) return;
        _isStarted = false;
        _gpsService.GpsDataUpdated -= OnGpsDataUpdated;
        _logger.LogInformation("GpsPipelineService stopped");
    }

    // ══════════════════════════════════════════════════════════════════════
    // Operational state setters (called from UI thread)
    // ══════════════════════════════════════════════════════════════════════

    public void SetAutoSteerEngaged(bool engaged)
    {
        lock (_stateLock)
        {
            _autoSteerEngaged = engaged;
            // Reset guidance state when disengaging so we do global search on next engage.
            // The cycle's own state: the cycle resets it at its next start (TakeHostChanges).
            if (!engaged) _steeringResetPending = true;
        }
    }

    public void SetActiveTrack(Models.Track.Track? track, int passNumber, double nudgeOffset)
    {
        lock (_stateLock)
        {
            // A track chosen anew (not the same one pushed again) is named, so the cycle logs what it opens with
            // and tells a nudge kept on it (fork only); a push of the same track before that cycle keeps the name.
            string? chosen = track == null ? null
                : !ReferenceEquals(track, _activeTrack) ? track.Name : _pendingTrack?.Chosen;
            _activeTrack = track;
            // The pass, the nudge and the guidance's memory are the cycle's: it takes them at its
            // next start (TakeHostChanges), so a cycle under way finishes on the track it began.
            _pendingTrack = (passNumber, nudgeOffset, chosen);
        }
    }

    // What the host loop changed in the cycle's own state, taken by the next cycle at its start.
    // Under _stateLock.
    private (int PassNumber, double NudgeOffset, string? Chosen)? _pendingTrack;
    private bool _steeringResetPending;
    private bool _fieldOpenedPending;

    /// <summary>
    /// The host loop's changes to the cycle's own state, applied at the start of a cycle, before
    /// anything in it reads that state. Applied in the middle of a cycle, they were undone by it
    /// or mixed with it: a reset of the guidance's memory overwritten by that cycle's guidance,
    /// a track's pass reported with the previous track. Caller holds _stateLock.
    /// </summary>
    private void TakeHostChanges()
    {
        if (_pendingTrack is { } t)
        {
            _guidance.TrackChosen(t.PassNumber, t.NudgeOffset, t.Chosen);
            _pendingTrack = null;
        }
        if (_steeringResetPending)
        {
            _guidance.ForgetSteering();
            _steeringResetPending = false;
        }
        if (_fieldOpenedPending)
        {
            _poseStep.FieldOpened();
            _fieldOpenedPending = false;
        }
    }

    public void SetYouTurnEnabled(bool enabled)
    {
        lock (_stateLock) _youTurnEnabled = enabled;
    }

    /// <summary>
    /// One-shot direction override for the *next* armed automatic U-turn. The
    /// UI's direction toggle invokes this while idle; the cycle mirrors the
    /// flag into <see cref="YouTurnWorkingState.NextUTurnDirectionLeftOverride"/>,
    /// the state machine consumes it during the next turn-creation tick, and
    /// then clears it. <c>null</c> means no override.
    /// </summary>
    public void SetNextUTurnDirectionLeftOverride(bool? leftOverride)
    {
        lock (_stateLock) _nextUTurnDirectionLeftOverride = leftOverride;
    }

    /// <summary>
    /// Push YouTurn configuration values (skip-rows, skip-worked mode,
    /// headland geometry). Phase C C4 adds this so the cycle worker's
    /// YouTurn tick can build its own TickContext without reaching into
    /// the MVM.
    /// </summary>
    public void SetYouTurnConfig(int uTurnSkipRows, bool isSkipWorkedMode, double headlandCalculatedWidth, double headlandDistance,
        bool isAlternateSkipMode = false)
    {
        lock (_stateLock)
        {
            // A new skip pattern invalidates a snake sequence built for the old one.
            if (uTurnSkipRows != _uTurnSkipRows || isSkipWorkedMode != _isSkipWorkedMode
                || isAlternateSkipMode != _isAlternateSkipMode)
                _snakeResetPending = true;
            _uTurnSkipRows = uTurnSkipRows;
            _isSkipWorkedMode = isSkipWorkedMode;
            _isAlternateSkipMode = isAlternateSkipMode;
            _headlandCalculatedWidth = headlandCalculatedWidth;
            _headlandDistanceConfig = headlandDistance;
        }
    }

    public void SetHeadlandLine(IReadOnlyList<Vec3>? headlandLine)
    {
        lock (_stateLock)
        {
            // Copy to our own list so caller can mutate theirs safely
            _headlandLine = headlandLine != null ? new List<Vec3>(headlandLine) : null;
        }
    }

    public void SetBoundary(Boundary? boundary)
    {
        lock (_stateLock) _boundary = boundary;
    }

    public void SetDriftCompensation(double driftE, double driftN)
    {
        lock (_stateLock) { _driftE = driftE; _driftN = driftN; }
    }

    // Recorded route playback (P7): the line AutoSteer follows while a route plays, set from
    // the UI thread, followed by the cycle.
    private PathPlanning.RecordedRouteGuide? _recordedPath;

    public void SetRecordedPathGuidance(IReadOnlyList<Vec3>? approach, IReadOnlyList<Vec3>? route, int routeStartIndex) =>
        Volatile.Write(ref _recordedPath, route is { Count: >= 2 } ? new PathPlanning.RecordedRouteGuide(approach, route, routeStartIndex) : null);

    // The contour's switch, lock and strips, from the host loop (ContourStep).
    public void SetContourMode(bool on) => _contourStep.SetContourMode(on);
    public bool ToggleContourLock() => _contourStep.ToggleContourLock();
    public void LoadContours(IEnumerable<List<Vec3>> strips) => _contourStep.LoadContours(strips);
    public void ResetContours() => _contourStep.ResetContours();
    public List<List<Vec3>> TakeContoursToSave() => _contourStep.TakeContoursToSave();

    public void SetHasActiveField(bool hasActiveField)
    {
        lock (_stateLock)
        {
            // Reset the one-shot warning latch on the false->true transition so
            // re-opening (or opening a different) field gets a fresh shot at
            // the warning.
            if (hasActiveField && !_hasActiveField)
                _fieldOpenedPending = true; // the latch is the cycle's: reset at its next start
            _hasActiveField = hasActiveField;
        }
    }

    /// <summary>
    /// The UI's committed LocalPlane. The cycle converts WGS84 against it, drops its own
    /// first-fix cache once this matches it, and runs the origin guard on it.
    /// </summary>
    public void SetLocalPlane(LocalPlane? localPlane)
    {
        lock (_stateLock) _committedLocalPlane = localPlane;
    }

    /// <summary>Whether the internal simulator is the GPS source (no steer speed limits then, #106).
    /// It does not steer the real module (<see cref="HoldSteeringOnTheSimulator"/>).</summary>
    public bool IsSimulatorEnabled { get { lock (_stateLock) return _simulatorEnabled; } }

    public void SetSimulatorEnabled(bool enabled)
    {
        lock (_stateLock) _simulatorEnabled = enabled;
        HoldSteeringOnTheSimulator();
    }

    /// <summary>The operator let the simulator move the real steering, for a bench test. Off, a
    /// simulated drive never asks the steer module to steer (the default).</summary>
    public void SetSimulatorSteersModule(bool steers)
    {
        lock (_stateLock) _simulatorSteersModule = steers;
        HoldSteeringOnTheSimulator();
    }

    // The simulator's time-lapse (sim 10x, fork only): fixes processed inline, in order.
    private volatile bool _simulatorTimeLapse;

    public void SetSimulatorTimeLapse(bool on) => _simulatorTimeLapse = on;

    /// <inheritdoc />
    /// <remarks>A tuning run's gains (Steer Response, Stanley), read by the line's guidance only
    /// (GuidanceStep). Fork only.</remarks>
    public void SetGuidanceGainsOverride(Models.Pipeline.GuidanceGainsOverride? gains) => _guidance.SetGainsOverride(gains);

    /// <summary>A front implement's line is followed by <see cref="Track.FrontToolFollower"/> near it
    /// (true, the default); false leaves it to Pure Pursuit, as before, for tests that compare the two.
    /// Fork only.</summary>
    public bool FrontToolFollowerEnabled
    {
        get => _guidance.FrontToolFollowerEnabled;
        set => _guidance.FrontToolFollowerEnabled = value;
    }

    /// <summary>
    /// The simulator does not steer the real module. The steer module stays on the network
    /// while the simulator runs; PGN 254 status 1 with the simulator's speed made it open the
    /// lock valve and drive the steering valve of a parked tractor. So the status stays 0
    /// while the simulator is the chosen source, from the moment it is chosen and not from the
    /// next fix (the receiver's first fixes arrive before the simulator's timer notices them
    /// and stops), unless the operator let it move the steering for a bench test. AutoSteer
    /// stays engaged in the app, so the simulator follows the line.
    /// </summary>
    private void HoldSteeringOnTheSimulator()
    {
        bool hold, simulator;
        lock (_stateLock) { simulator = _simulatorEnabled; hold = simulator && !_simulatorSteersModule; }
        _autoSteerService.SetSimulatorHoldsSteering(hold);
        _autoSteerService.SetSimulatorIsSource(simulator);
    }

    /// <summary>The headland toggle: the distance HUD and the hydraulic lift follow it (#106).</summary>
    public void SetHeadlandOn(bool on)
    {
        lock (_stateLock) _headlandOn = on;
    }

    // ══════════════════════════════════════════════════════════════════════
    // Read-back properties
    // ══════════════════════════════════════════════════════════════════════

    public bool IsAutoSteerEngaged { get { lock (_stateLock) return _autoSteerEngaged; } }
    /// <summary>The U-turn's working state, for tests that set a turn up (UTurnStep).</summary>
    internal YouTurnWorkingState YouTurnWorking => _uTurnStep.Working;
    /// <summary>The guidance step, for tests that read its working state or steering memory.</summary>
    internal GuidanceStep Guidance => _guidance;
    public double SimulatorSteerAngle => _guidance.SimulatorSteerAngle;

    // ══════════════════════════════════════════════════════════════════════
    // GPS event handler
    // ══════════════════════════════════════════════════════════════════════

    /// <summary>
    /// When true, ProcessCycle runs synchronously on the calling thread instead
    /// of Task.Run. Eliminates async timing issues in tests: every GPS frame
    /// produces its result before the next frame is sent.
    /// Switching it on waits for a cycle already running in the background: the scenario rigs
    /// switch to it after turning off the simulator, whose last fix still had its cycle running,
    /// and the rig's first fix entered a second cycle (the ISOBUS harness, 1 Dec 2026).
    /// </summary>
    public bool SynchronousMode
    {
        get => _synchronousMode;
        set
        {
            _synchronousMode = value;
            if (value && !SpinWait.SpinUntil(() => Volatile.Read(ref _processing) == 0, TimeSpan.FromSeconds(10)))
                throw new InvalidOperationException("Synchronous mode: the GPS cycle running in the background did not finish in 10 s.");
        }
    }
    private volatile bool _synchronousMode;

    /// <summary>
    /// The search for a way through the headland at a dead end runs in the cycle, to its end, so a test
    /// sees it found in the cycle that looked (fork only). Otherwise it runs in the background in every
    /// mode: a synchronous cycle or the simulator's time-lapse waited up to its whole budget for it.
    /// </summary>
    internal bool HeadlandWayInline { get; set; }

    /// <summary>A search for a way through the headland is running in the background (the tests).</summary>
    internal bool HeadlandWaySearching => _headlandWay.Searching;

    // #169 stall diagnostics (see OnGpsDataUpdated).
    private static readonly TimeSpan StallLogThreshold = TimeSpan.FromSeconds(1);
    private static readonly TimeSpan SlowCycleLogThreshold = TimeSpan.FromMilliseconds(500);
    private long _lastGpsInputTicks;
    private int _droppedWhileBusy;
    private TimeSpan? _planningBudget; // this cycle's time for the U-turn search (ProcessCycle)

    private void OnGpsDataUpdated(object? sender, GpsData data)
    {
        if (SynchronousMode)
        {
            // Test mode: process inline, no back-pressure, no threading
            try { ProcessCycle(data); }
            catch (Exception ex) { _logger.LogError(ex, "GpsPipelineService.ProcessCycle failed"); }
            return;
        }

        if (_simulatorTimeLapse)
        {
            // Time-lapse (fork only): the simulator sends a few fixes per timer tick, each a
            // tenth of a second of driving after the last, and steers each step by the angle
            // the cycle before gave. So every fix is processed, in order, before the call
            // returns: none dropped as "busy", and the simulator can't run ahead of the
            // guidance (a slow cycle slows the time-lapse down instead). A cycle still in
            // flight from before the time-lapse is waited for: two cycles never overlap.
            var spin = new SpinWait();
            while (Interlocked.CompareExchange(ref _processing, 1, 0) != 0) spin.SpinOnce();
            try { ProcessCycle(data); }
            catch (Exception ex) { _logger.LogError(ex, "GpsPipelineService.ProcessCycle failed"); }
            finally { Volatile.Write(ref _processing, 0); }
            return;
        }

        // #169 stall diagnostics: a gap in GPS input (receiver, network or the UDP
        // thread) vs. a slow cycle (the pipeline itself) look the same on screen.
        long now = System.Diagnostics.Stopwatch.GetTimestamp();
        long prev = Interlocked.Exchange(ref _lastGpsInputTicks, now);
        if (prev != 0 && System.Diagnostics.Stopwatch.GetElapsedTime(prev, now) > StallLogThreshold)
            _logger.LogWarning("[Pipeline] No GPS input for {Ms:F0} ms", System.Diagnostics.Stopwatch.GetElapsedTime(prev, now).TotalMilliseconds);

        // Production mode: Task.Run with single-cycle-in-flight back-pressure
        if (Interlocked.CompareExchange(ref _processing, 1, 0) != 0)
        {
            Interlocked.Increment(ref _droppedWhileBusy);
            return;
        }

        Task.Run(() =>
        {
            long c0 = System.Diagnostics.Stopwatch.GetTimestamp();
            try
            {
                ProcessCycle(data, live: true);
                var took = System.Diagnostics.Stopwatch.GetElapsedTime(c0);
                int dropped = Interlocked.Exchange(ref _droppedWhileBusy, 0);
                if (took > SlowCycleLogThreshold)
                    _logger.LogWarning("[Pipeline] Cycle took {Ms:F0} ms ({Dropped} fixes dropped while busy)",
                        took.TotalMilliseconds, dropped);
            }
            catch (Exception ex)
            {
                _logger.LogError(ex, "GpsPipelineService.ProcessCycle failed");
            }
            finally
            {
                Volatile.Write(ref _processing, 0);
            }
        });
    }

    // ══════════════════════════════════════════════════════════════════════
    // Core cycle — runs on background thread
    // ══════════════════════════════════════════════════════════════════════

    /// <summary>
    /// One GPS cycle (Plans/Completed/MAINVIEWMODEL_REFACTOR_PLAN.md item 8): the steps in their order. Each
    /// step's state is its own (PoseStep, UTurnStep, AutoSteerRules, ContourStep, GuidanceStep,
    /// HeadlandStep); what one works out reaches the next as a declared argument or result.
    /// <list type="number">
    /// <item>The host loop's changes to the cycle's state (TakeHostChanges), then the intents: a
    /// lateral move applies to the pass of a track chosen since the last cycle.</item>
    /// <item>Fix quality: labels the fix, never stops the cycle.</item>
    /// <item>The inputs, under the state lock: one consistent copy for the cycle.</item>
    /// <item>The track, the skip pattern, the turn lines (TurnLines), the U-turn's switch, the
    /// contour switch and a recorded path playing.</item>
    /// <item>The fix's pose (PoseStep): the plane, the fused heading, reversing, the roll, the
    /// pivot; reversing told to the guidance, AutoSteer and the sections.</item>
    /// <item>The pose to the estimator (PublishPose), for the control tick and the render pull.</item>
    /// <item>The U-turn (UTurnStep), before the guidance: completing a turn moves the pass, and
    /// steering the old pass for one fix put a spike in the wheels at every turn's exit.</item>
    /// <item>The tool's position, as the control tick last left it.</item>
    /// <item>The AutoSteer rules (ApplyAutoSteerRules), before the guidance: a disengage steers
    /// nothing this fix.</item>
    /// <item>The contour (ContourStep).</item>
    /// <item>The guidance (GuidanceStep): the line shown, the steering, free drive. A tool-steer
    /// step would follow here, on the guidance's results and the tool's position.</item>
    /// <item>The headland and the lift (HeadlandStep), and the machine state, before the PGNs read it.</item>
    /// <item>The PGNs (SendPgns).</item>
    /// <item>The headland distance (HeadlandStep), and the RTK alarm, after the PGNs as before.</item>
    /// <item>The snapshot: the one way out to the host loop (CycleCompleted).</item>
    /// </list>
    /// Debug and test builds fail a cycle entered while another runs (the production path drops
    /// a fix that arrives while one runs; a test's synchronous mode does not).
    /// </summary>
    private void ProcessCycle(GpsData data, bool live = false)
    {
#if DEBUG
        if (Interlocked.Exchange(ref _cycleRunning, 1) != 0)
            throw new InvalidOperationException("A GPS cycle was entered while another was running: the cycle's state has one writer at a time.");
        try
        {
            RunCycle(data, live);
        }
        finally
        {
            Volatile.Write(ref _cycleRunning, 0);
        }
#else
        RunCycle(data, live);
#endif
    }

#if DEBUG
    private int _cycleRunning;
#endif

    private void RunCycle(GpsData data, bool live)
    {
        _cycleCounter++;
        // A live cycle (a receiver, or the simulator at 1x) is on the clock of the AutoSteer guard (#169):
        // the snake's search for a U-turn stops before it makes this cycle late and goes on in the next
        // (YouTurnStateMachine.LiveCyclePlanningBudget; fork only). The tests' synchronous cycles and the
        // time-lapse, which waits for each cycle, search to the end as before.
        _planningBudget = live ? YouTurnStateMachine.LiveCyclePlanningBudget : null;

        // PERF-05 #3: GPS pipeline cycle = one full ProcessCycle invocation
        // (background thread, fires per GPS fix). Captures everything from
        // intent drain through the CycleCompleted event raise — guidance,
        // youturn, snapshot build, etc. Marker: .perf_gps_pipeline.
        bool perfGps = AgOpenWeb.Models.Diagnostics.DiagFlags.PerfGpsPipeline;
        long perfT0 = perfGps ? System.Diagnostics.Stopwatch.GetTimestamp() : 0;
        long perfA0 = perfGps ? GC.GetAllocatedBytesForCurrentThread() : 0;

        var config = _configStore;

        // The host loop's changes to the cycle's state first: a lateral move drained below
        // applies to the pass of a track chosen since the last cycle, as when they were written
        // at once.
        // ── Step 1: the host loop's changes, then the intents ────────────
        lock (_stateLock) TakeHostChanges();
        // A warning to slow down left by a cycle that failed before telling it is never told late (fork only).
        _guidance.DropUntoldSlowDown();

        // ── Step 1 (cont.): drain intents — see Plans/threading_model.svg cycle worker lane.
        // Phase C consumes ManualYouTurn + ClearYouTurn here; Phase D extends
        // with Guidance writers (snap in D4, nudge in D5). Clear runs before
        // any state-machine call this cycle so a clear + manual pair resolves
        // cleanly (clear first, then manual triggers a fresh turn from the
        // empty state). Snap applies to HowManyPathsAway before the display-
        // track computation so this cycle's visuals reflect the new pass.
        var intents = _intents.Drain();
        if (intents.ClearYouTurn)
            _uTurnStep.Clear();
        // A lateral move is not made onto a pass wholly outside a hard outer boundary (fork only).
        Models.Track.Track? snapTrack = null;
        Boundary? snapBoundary = null;
        if (intents.GuidanceSnap.HasValue) lock (_stateLock) { snapTrack = _activeTrack; snapBoundary = _boundary; }
        _guidance.ApplyIntents(intents, _uTurnStep, snapTrack, snapBoundary);

        // ── Step 2: fix-quality status. The validator labels the fix; it does not
        // abort the cycle. Pre-Phase-B, NmeaParserService ran the same checks and
        // still fired GpsDataUpdated on rejection (with IsValid = false) so the
        // pipeline kept ticking and the UI — including latency display, PGN
        // heartbeat to modules, and fix-quality indicator — stayed live. An
        // earlier version of this gate early-returned here, which froze the
        // latency display and stopped PGN output whenever a real hardware fix
        // fell below MinFixQuality (default 4 = RTK Fixed). The rejection reason
        // propagates into the final GpsCycleResult's StatusMessage; downstream
        // consumers decide what to do with a low-quality fix by checking
        // data.IsValid or result.FixQuality.
        string? fixRejectionReason = null;
        if (!GpsFixQualityValidator.IsAcceptable(
                data.FixQuality, data.Hdop, data.DifferentialAge, out fixRejectionReason, _configStore))
        {
            data.IsValid = false;
        }

        // ── Step 3: the inputs, under the state lock ─────────────────────
        bool autoSteerEngaged;
        Models.Track.Track? track;
        int passNumber;
        double nudgeOffset;
        bool youTurnEnabled;
        int uTurnSkipRows;
        bool isSkipWorkedMode;
        bool isAlternateSkipMode;
        double headlandCalculatedWidth;
        double headlandDistanceConfig;
        List<Vec3>? headlandLine;
        Boundary? boundary;
        double driftE, driftN;
        bool hasActiveField;
        bool? nextUTurnDirectionOverride;
        LocalPlane? committedLocalPlane;
        bool simulatorEnabled;
        bool headlandOn;
        bool resetSnake;

        lock (_stateLock)
        {
            autoSteerEngaged = _autoSteerEngaged;
            track = _activeTrack;
            // Stamp which track this cycle's pass number / nudge belong to, so the VM can
            // tell a mirror of the current track's values from a stale one right after a
            // track switch (SaveTracksToFile, #107).
            _guidance.Stamp(track);
            // Phase D D3: pass number / nudge offset live on _guidance.Working as
            // the single source of truth. Still read under lock here because
            // SetActiveTrack (UI-thread) writes them under the same lock.
            passNumber = _guidance.PassNumber;
            nudgeOffset = _guidance.NudgeOffset;
            youTurnEnabled = _youTurnEnabled;
            uTurnSkipRows = _uTurnSkipRows;
            isSkipWorkedMode = _isSkipWorkedMode;
            isAlternateSkipMode = _isAlternateSkipMode;
            headlandCalculatedWidth = _headlandCalculatedWidth;
            headlandDistanceConfig = _headlandDistanceConfig;
            headlandLine = _headlandLine;
            boundary = _boundary;
            driftE = _driftE;
            driftN = _driftN;
            hasActiveField = _hasActiveField;
            committedLocalPlane = _committedLocalPlane;
            simulatorEnabled = _simulatorEnabled;
            headlandOn = _headlandOn;
            resetSnake = _snakeResetPending;
            _snakeResetPending = false;
            // Snapshot the pending direction override and clear it so the UI
            // can post a new one for the *next* turn even while this cycle
            // hasn't yet armed the current one — last-wins.
            nextUTurnDirectionOverride = _nextUTurnDirectionLeftOverride;
            _nextUTurnDirectionLeftOverride = null;
        }
        // Fork Extras › Go around, low obstacles and the obstacle tools, switched off: the obstacles as official reads them.
        if (!config.ForkExtras.IsOn(ForkExtra.Obstacles)) boundary = _obstaclesAsOfficial.For(boundary);

        // ── Step 4: the track, the skip pattern, the turn lines, the switches ──
        _uTurnStep.OnTrack(track);

        if (resetSnake)
        {
            _uTurnStep.ResetSnake();
        }

        TurnLines(track, boundary, headlandOn, ref headlandLine, ref headlandCalculatedWidth,
            out bool noPassOffset, out List<Vec3>? turnLine, out List<Vec3>? workHeadland);

        _uTurnStep.Mirror(youTurnEnabled, nextUTurnDirectionOverride);
        bool isYouTurnTriggered = _uTurnStep.IsTriggered;
        bool isInYouTurn = _uTurnStep.IsExecuting;
        List<Vec3>? youTurnPath = _uTurnStep.TurnPath;
        bool contourOn;
        contourOn = _contourStep.IsOn;
        _guidance.SetContourMode(contourOn);
        var recordedPath = contourOn ? null : Volatile.Read(ref _recordedPath);

        var pos = data.CurrentPosition;
        bool hasTrack = track != null && track.Points.Count >= 2;

        // ── Step 5: the fix's pose (PoseStep) ────────────────────────────
        _poseStep.SimulatorEnabled = simulatorEnabled; // the RTK hold is never used with it (fork only)
        _poseStep.Locate(data, ref pos, committedLocalPlane, hasActiveField, driftE, driftN,
            out LocalPlane? firstFixLocalPlane, out LocalPlane? replacementLocalPlane, out double replacementDistanceKm,
            out FarFromFieldWarning? farFromFieldWarning, out LocalPlane? headingPlane, out string? jumpNotice,
            out double antennaE, out double antennaN,
            out double driftedEasting, out double driftedNorthing, out double headingRad);
        // RTK lost and the line held (fork only): its notice, and the RTK lost sound when the hold
        // reaches its limit.
        string? rtkHoldNotice = _poseStep.RtkHoldNotice;
        if (_poseStep.RtkHoldLimitReached && _configStore.Connections.RtkLostAlarm)
            _audioService.Play(SoundEffect.RtkLost);
        _guidance.SetReverse(_poseStep.IsReverse);
        _autoSteerService.SetReverse(_poseStep.IsReverse); // deadzone is off in reverse (#110)
        _sectionControlService.IsReversing = _poseStep.IsReverse; // Auto sections off in reverse (#173)

        // ── Step 6: the pose to the estimator ────────────────────────────
        PublishPose(data, pos, driftedEasting, driftedNorthing, headingRad);

        // ── (2c) Joining a new line at the start of the pass (fork only) ──
        // AutoSteer engaged, the line moved a pass, or another track chosen, with the tractor in the
        // headland: by GuidanceConfig.LineEntryMode the way through the headland to the start of
        // the pass is driven, or offered with a sound (the nearest point is steered meanwhile).
        bool joinedNewLine = UpdateLineEntry(in intents, config, autoSteerEngaged, track, passNumber, nudgeOffset,
            headlandLine, boundary, contourOn || recordedPath != null, isSkipWorkedMode,
            driftedEasting, driftedNorthing, headingRad, turnLine, workHeadland);
        // AutoSteer may have chosen the pass to join (the nearest one still to do).
        passNumber = _guidance.Working.HowManyPathsAway;

        // ── (2d) Stepping onto a line beside a hard fence (fork only) ──
        // AutoSteer joining a line sideways with the implement near a hard fence: the way onto it
        // is an S that keeps the implement inside (SideStep). No S fits: AutoSteer off below (5b'''').
        bool sideStepNoRoom = UpdateSideStep(in intents, config, autoSteerEngaged, joinedNewLine, track, passNumber,
            nudgeOffset, boundary, headlandLine, youTurnEnabled, contourOn || recordedPath != null,
            driftedEasting, driftedNorthing, headingRad, pos.Speed);

        // ── Step 7: the U-turn (UTurnStep), before the guidance: completing a turn moves the pass ──
        var youTurnTickEffects = _uTurnStep.Tick(intents.ManualYouTurn, autoSteerEngaged, youTurnEnabled,
            pos, driftedEasting, driftedNorthing, track, boundary, turnLine, workHeadland,
            uTurnSkipRows, isSkipWorkedMode, headlandCalculatedWidth, headlandDistanceConfig,
            isAlternateSkipMode, contourOn, recordedPath, _guidance.Working,
            // Fork only: where the crop ends (the end-of-pass checks), this cycle's time for the
            // snake's search, the time-lapse, and a way onto the line being driven.
            headlandLine, _planningBudget, _simulatorTimeLapse ? SimulatorTimeLapse.Scale : 1.0,
            _lineEntryPath != null || _sideStepPath != null,
            out bool hasValidHeadlandLine, out bool hasTickableTrack, out var tickCtx);

        // Refresh the locals the downstream guidance branch reads — the tick
        // (or a drained intent above) may have updated them. CompleteTurn
        // advances HowManyPathsAway to the next pass on the same tick that
        // clears IsTriggered/TurnPath, so we MUST re-read passNumber and
        // nudgeOffset here. Without the refresh, track guidance on the
        // completion tick used the *previous* pass's offset — so pivot was
        // ~one-pass-width off the wrong AB line and the algorithm produced
        // a hard-side steer for one tick (visible front-wheel spike), which
        // showed up as a leftward coverage curve at U-turn exit (worse at
        // higher speed because lateral excursion scales with velocity).
        isYouTurnTriggered = _uTurnStep.IsTriggered;
        isInYouTurn = _uTurnStep.IsExecuting;
        youTurnPath = _uTurnStep.TurnPath;
        passNumber = _guidance.PassNumber;
        nudgeOffset = _guidance.NudgeOffset;

        if (_uTurnStep.OnYouTurnSwitch(youTurnEnabled))
        {
            isYouTurnTriggered = false;
            isInYouTurn = false;
            youTurnPath = null;
        }

        // ── (7b) The way through the headland at a dead end (HeadlandWayStep, fork only) ──
        // No U-turn at the end of the pass ahead: a way on past the crop's end, through the
        // headland and into a pass still to do at its start, looked for in the background and
        // offered or driven by GuidanceConfig.DeadEndWay. Driven, it is the way onto a line.
        var headlandWay = UpdateHeadlandWay(in intents, config, autoSteerEngaged, youTurnEnabled, track, ref passNumber,
            nudgeOffset, headlandLine, boundary, contourOn || recordedPath != null, in tickCtx,
            driftedEasting, driftedNorthing, headingRad, pos.Speed);
        bool headlandWayDriven = _headlandWay.Drives(_lineEntryPath);

        // ── Step 8: the tool's position ─────────────────────────────────
        // ToolPositionService is updated by ControlLoopService at 100 Hz
        // (ControlTick). The pipeline used to call
        // Update here too, but that created a dual-writer race on Torriem
        // state — pipeline fed GPS-anchored pose at 10 Hz while the control
        // loop fed dead-reckoned pose at 100 Hz, causing the trailing-tool
        // atan2 baseline to thrash. Single writer now; we just read the
        // latest snapshot (lock-free, at most ~10 ms stale).
        var toolPos = _toolPositionService.ToolPosition;
        var hitchPos = _toolPositionService.HitchPosition;
        double toolHeading = _toolPositionService.ToolHeading;
        bool isToolReady = _toolPositionService.IsToolPositionReady;
        double toolWidth = config.ActualToolWidth;


        // Map positions are now sent via GpsCycleResult → ViewModel → MapRenderState.
        // The pipeline does NOT call _mapService directly.

        // ── Step 9: the AutoSteer rules, before the guidance ─────────────
        // A turn planned or driven before the rules: the fork's headland watch below counts it
        // when the rules drop it with AutoSteer off (fork only).
        bool turnBeforeRules = _uTurnStep.TurnPath != null || _uTurnStep.IsExecuting;
        ApplyAutoSteerRules(pos, boundary, turnLine, youTurnEnabled, hasValidHeadlandLine, simulatorEnabled,
            driftedEasting, driftedNorthing, ref autoSteerEngaged, out bool autoSteerDisengaged, out string? disengageReason,
            ref isYouTurnTriggered, ref isInYouTurn, ref youTurnPath);
        bool rulesDroppedTurn = turnBeforeRules && _uTurnStep.TurnPath == null && !_uTurnStep.IsExecuting; // fork only

        // (7b) An obstacle changed under the way through the headland being driven: it was kept
        // clear of the obstacles as they were, and is not planned again. AutoSteer off with the alarm.
        if (headlandWay.Action == HeadlandWayStep.Action.Stop && autoSteerEngaged)
        {
            autoSteerEngaged = false;
            autoSteerDisengaged = true;
            disengageReason = headlandWay.Reason;
            lock (_stateLock) _autoSteerEngaged = false;
            _audioService.Play(SoundEffect.UTurnTooClose);
        }

        // ── Step 9 (cont.), fork only: the fork's AutoSteer guards, after the rules as before ──
        // (5b') An obstacle chosen as U-turn ahead and no turn to take before it (lost, missed,
        // aborted, no room, or U-turn switched off): AutoSteer off with the alarm while there is
        // room to stop or steer round it by hand, 10 m plus 2 s of travel ahead of the pivot.
        // A turn planned counts as before it only with the tractor outside the obstacle's turn line.
        // Not on the way through the headland at a dead end: it keeps clear of every obstacle as a
        // turn does, and a look straight ahead of the tractor or along the pass sees obstacles it
        // goes round.
        if (autoSteerEngaged && hasTickableTrack && boundary != null && boundary.InnerBoundaries.Count > 0 && !headlandWayDriven)
        {
            double reach = ObstacleStopDistance + ObstacleStopSeconds * Math.Abs(pos.Speed);
            int inner = _youTurnStateMachine.ObstacleAheadWithoutTurn(in tickCtx, _uTurnStep.Working, reach, _goAround.CurrentBlocked);
            if (inner >= 0)
            {
                autoSteerEngaged = false;
                autoSteerDisengaged = true;
                // With U-turns switched off, say so: "no U-turn before it" read as no room to turn,
                // and the switch is one touch from AutoSteer (Couto da Ribeira, 20 Nov 2026). Fork only.
                disengageReason = youTurnEnabled
                    ? $"AutoSteer off: Inner {inner + 1} ahead and no U-turn before it. Steer by hand."
                    : $"AutoSteer off: Inner {inner + 1} ahead and automatic U-turns are switched off. Steer by hand.";
                lock (_stateLock) _autoSteerEngaged = false;
                _audioService.Play(SoundEffect.UTurnTooClose);
            }
            // (5b''') An obstacle changed under a turn being driven (another choice, made hard,
            // added or moved) and the rest of the turn, or the next pass's first metres, run into
            // it: a turn being driven is not planned again, so AutoSteer goes off with the alarm.
            else if ((inner = _youTurnStateMachine.ObstacleChangedUnderTurn(in tickCtx, _uTurnStep.Working, _goAround.CurrentBlocked)) >= 0)
            {
                autoSteerEngaged = false;
                autoSteerDisengaged = true;
                disengageReason = $"AutoSteer off: Inner {inner + 1} changed under the turn. Steer by hand.";
                lock (_stateLock) _autoSteerEngaged = false;
                _audioService.Play(SoundEffect.UTurnTooClose);
            }
            // (5b'') The net under going around: the bent line keeps the tractor clear of a Go
            // around obstacle by construction, so a tractor heading into one within the same
            // reach is off that line. Off it by more than the safety margin (the room the bend
            // gave the implement is spent) AutoSteer goes off with the alarm; a tractor on the
            // line, or lagging it a little on the way into the bend, drives on.
            else if (!_uTurnStep.IsExecuting && Math.Abs(_guidance.LastLineXte) > GoAroundOffLine)
            {
                int round = _goAround.ObstacleAhead(boundary, driftedEasting, driftedNorthing, headingRad, reach);
                if (round >= 0)
                {
                    autoSteerEngaged = false;
                    autoSteerDisengaged = true;
                    disengageReason = $"AutoSteer off: Inner {round + 1} ahead and the tractor off the line round it. Steer by hand.";
                    lock (_stateLock) _autoSteerEngaged = false;
                    _audioService.Play(SoundEffect.UTurnTooClose);
                }
            }
        }

        // (5b'''') The end of the pass at a hard outer boundary with no U-turn planned or driven
        // there ("End of field reached", no turn that fits, U-turn off): AutoSteer off with the
        // alarm as the tractor enters the headland heading out, so the operator has the headland
        // to turn by hand. Left on, it steers on along the line and through the fence (as
        // AgOpenGPS, which only sends geoStop). Once per entry, a metre in; with automatic U-turns
        // switched off, at the turn line. Fork only.
        if (boundary?.OuterBoundary is { IsHard: true, IsValid: true } fence && hasValidHeadlandLine && hasTickableTrack)
        {
            if (_headlandStep.IsInCrop(headlandLine!, driftedEasting, driftedNorthing))
            {
                _headlandEntryArmed = true;
                _headlandEntryAt = null;
                _headlandEntryTurnSeen = false;
                _headlandEntryNoTurnCycles = 0;
            }
            else if (_headlandEntryArmed)
            {
                var at = _headlandEntryAt ??= new Vec2(driftedEasting, driftedNorthing);
                double de = driftedEasting - at.Easting, dn = driftedNorthing - at.Northing;
                // A turn planned or driven here is the end of this pass taken care of, so the end
                // is not looked at while there is one. It stays to be looked at, though: a planned
                // turn lost in the headland (the obstacles changed, U-turn switched off, a turn
                // that no longer fits) left AutoSteer steering on to the fence, the one look
                // having been spent a metre in, when the turn was still there. A turn planned
                // again at once (a nudge, the skip, the arrow) is not a turn lost.
                // The way through the headland at a dead end, driven or offered, too (fork only); an
                // offer that ended unanswered leaves the end to be looked at at once.
                bool turnHere = rulesDroppedTurn || _uTurnStep.TurnPath != null || _uTurnStep.IsExecuting
                    || headlandWayDriven || _headlandWay.Offer != null;
                if (headlandWay.Action == HeadlandWayStep.Action.OfferEnded) _headlandEntryTurnSeen = false;
                if (turnHere) { _headlandEntryTurnSeen = true; _headlandEntryNoTurnCycles = 0; }
                else _headlandEntryNoTurnCycles++;
                bool atLook = de * de + dn * dn >= HeadlandEntryCheckAfter * HeadlandEntryCheckAfter;
                // With automatic U-turns switched off the operator drives the headland on the line,
                // as far as a turn would have taken the tractor: the end is looked at as the
                // tractor, or the implement's working centre (a front implement gets there first),
                // leaves the turn line, the fence moved in by the U-turn distance. A metre into a
                // 24 m headland, AutoSteer went off with 130 m of the pass still to the fence
                // (Couto da Ribeira, 20 Nov 2026). The fence guard keeps watching the implement.
                if (atLook && !youTurnEnabled && turnLine is { Count: >= 3 })
                    atLook = !_headlandEntryTurnLineIndex.Contains(turnLine, driftedEasting, driftedNorthing)
                        || (_toolPositionService.HasPosition && !_headlandEntryTurnLineIndex.Contains(turnLine, toolPos.Easting, toolPos.Northing));
                if (atLook && !turnHere
                    && (!_headlandEntryTurnSeen || _headlandEntryNoTurnCycles > HeadlandEntryTurnWait))
                {
                    _headlandEntryArmed = false;
                    // A line joined in the headland along it (_headlandPassWatch) crosses a sliver of
                    // crop: its end is the fence ahead, watched below, not the sliver's edge.
                    if (autoSteerEngaged && !_poseStep.IsReverse && !_headlandPassWatch && fence.IsPointInside(driftedEasting, driftedNorthing)
                        && _youTurnStateMachine.EndOfPassWithoutTurn(in tickCtx, _guidance.Working, _uTurnStep.Working,
                            _guidance.SteeredLineNow(track, config)))
                    {
                        autoSteerEngaged = false;
                        autoSteerDisengaged = true;
                        disengageReason = youTurnEnabled
                            ? "AutoSteer off: end of the pass and no U-turn here. Turn by hand."
                            : "AutoSteer off: end of the pass and automatic U-turns are switched off. Turn by hand.";
                        lock (_stateLock) _autoSteerEngaged = false;
                        _audioService.Play(SoundEffect.UTurnTooClose);
                    }
                }
            }
        }
        else
        {
            _headlandEntryArmed = false;
            _headlandEntryAt = null;
            _headlandEntryTurnSeen = false;
            _headlandEntryNoTurnCycles = 0;
        }

        // (5b'''') AutoSteer joining a line (engaged, the line moved a pass, another track) with the
        // tractor in the headland facing out of the field: the line, driven the way it faces, runs
        // to a hard fence before any crop, within FaceFieldReach, so AutoSteer would steer it there.
        // AutoSteer off with the alarm, and the operator is told to turn the tractor to the field.
        // Not when a way to the start of the pass is driven or offered (Joining a new line in the
        // headland), which turns round through the headland when it fits; looked at again when an
        // offer (Ask) is answered with "keep", cannot be planned again, or is left unanswered: the
        // nearest point is then what is steered, and facing the fence that is the way to it.
        // With the fence further ahead the line runs along the headland: AutoSteer drives it and
        // goes off before the fence (_headlandPassWatch, below). Walked to MaxWalkToFence, the look
        // refused pass 13L on Tapada da Casa (23 Nov 2026), in the headland band along the west
        // fence with the north fence 155 m ahead, and its strip stayed unsprayed. Fork only.
        if ((joinedNewLine || _lineEntryOfferUntaken) && autoSteerEngaged && !_poseStep.IsReverse && !_uTurnStep.IsExecuting
            && _lineEntryPath == null && _lineEntryOffer == null
            && boundary?.OuterBoundary is { IsHard: true, IsValid: true } && hasValidHeadlandLine && hasTickableTrack
            && InHeadland(boundary, headlandLine!, driftedEasting, driftedNorthing))
        {
            var steeredNow = _guidance.SteeredLineNow(track, config);
            _headlandPassWatch = false;
            if (_youTurnStateMachine.LineAheadLeavesField(in tickCtx, _guidance.Working, steeredNow,
                    YouTurnPathingService.FaceFieldReach))
            {
                autoSteerEngaged = false;
                autoSteerDisengaged = true;
                disengageReason = "AutoSteer off: the line ahead runs out of the field. Turn the tractor to face the field.";
                lock (_stateLock) _autoSteerEngaged = false;
                _lineEntryNotice = null; // "joining it at the nearest point" is not what happens
                _audioService.Play(SoundEffect.UTurnTooClose);
            }
            else if (_youTurnStateMachine.LineAheadLeavesField(in tickCtx, _guidance.Working, steeredNow))
            {
                _headlandPassWatch = true;
                _headlandPassWatchTrack = track;
                _headlandPassWatchPass = passNumber;
                _headlandPassCropFrom = null;
            }
        }
        else if (joinedNewLine)
            _headlandPassWatch = false;

        // (5b'''') A line joined in the headland that runs along it, out of the field with no crop on
        // it (above): AutoSteer off with the alarm as the fence comes within HeadlandPassStopReach
        // ahead on the line, so the operator has room to turn by hand. Nothing else stops it in
        // time: the end of a pass is looked at as the tractor leaves the crop, which it never
        // enters, and the fence guard only 2 s before an end of the implement crosses the fence.
        // Not while a U-turn, a way to the start of a pass or an S onto the line is planned or
        // driven. The watch ends with AutoSteer off, another pass or track, or MinRunAfterGap in
        // the crop (the pass goes on into the field: its end is looked at as any other's). Fork only.
        if (_headlandPassWatch)
        {
            if (!autoSteerEngaged || !ReferenceEquals(track, _headlandPassWatchTrack) || passNumber != _headlandPassWatchPass
                || boundary?.OuterBoundary is not { IsHard: true, IsValid: true } || !hasValidHeadlandLine || !hasTickableTrack)
                _headlandPassWatch = false;
            else if (!InHeadland(boundary, headlandLine!, driftedEasting, driftedNorthing))
            {
                if (GeometryMath.IsPointInPolygon(headlandLine!, driftedEasting, driftedNorthing))
                {
                    var from = _headlandPassCropFrom ??= new Vec2(driftedEasting, driftedNorthing);
                    double ce = driftedEasting - from.Easting, cn = driftedNorthing - from.Northing;
                    if (ce * ce + cn * cn >= YouTurnPathingService.MinRunAfterGap * YouTurnPathingService.MinRunAfterGap)
                        _headlandPassWatch = false;
                }
            }
            else
            {
                _headlandPassCropFrom = null;
                if (!_poseStep.IsReverse && !_uTurnStep.IsExecuting && _uTurnStep.TurnPath == null
                    && _lineEntryPath == null && _lineEntryOffer == null && _sideStepPath == null
                    && _youTurnStateMachine.LineAheadLeavesField(in tickCtx, _guidance.Working, _guidance.SteeredLineNow(track, config),
                        YouTurnPathingService.HeadlandPassStopReach))
                {
                    _headlandPassWatch = false;
                    autoSteerEngaged = false;
                    autoSteerDisengaged = true;
                    disengageReason = HeadlandPassEndReason;
                    lock (_stateLock) _autoSteerEngaged = false;
                    _audioService.Play(SoundEffect.UTurnTooClose);
                }
            }
        }

        // (5b'''') AutoSteer joining a line sideways beside a hard fence, with no S onto it that keeps
        // the implement inside (SideStep): off with the alarm, the operator moves over by hand.
        // Fork only.
        if (sideStepNoRoom && autoSteerEngaged)
        {
            autoSteerEngaged = false;
            autoSteerDisengaged = true;
            disengageReason = SideStepNoRoomReason;
            lock (_stateLock) _autoSteerEngaged = false;
            _audioService.Play(SoundEffect.UTurnTooClose);
        }

        // (5b'''') A hard outer boundary and no U-turn driven (a turn keeps the implement off the
        // fence itself): an end of the implement heading out across the fence within 2 s of travel
        // takes AutoSteer off with the alarm (HardFenceGuard). Only with the tractor inside the
        // fence, going forward. Along the curve steered (the last cycle's steer angle, the one the
        // line asked for when AutoSteer has just gone on), not straight ahead, which leaves a bend;
        // a cycle with no line steered before it waits for the next. A turn planned ahead keeps the
        // implement off the fence from where it starts, so the look-ahead stops there; the pass up
        // to it is the guard's: with a turn planned at the far end the guard was off for the whole
        // pass, and the pass, driven through a stretch outside the turn line (PassEnds.Find), took
        // a 12 m boom's end 1.1 m over a spike of the fence (the beta robot on Quinta Torta,
        // simulator). Fork only.
        if (autoSteerEngaged && !_poseStep.IsReverse && !_uTurnStep.IsExecuting
            && _guidance.LastLineSteerAngle is double lastSteer
            && boundary?.OuterBoundary is { IsHard: true, IsValid: true } hardOuter
            && _toolPositionService.HasPosition
            && hardOuter.IsPointInside(driftedEasting, driftedNorthing))
        {
            double lookAhead = HardFenceGuard.LookAheadSeconds * Math.Abs(pos.Speed);
            if (_uTurnStep.TurnPath is { Count: > 0 } plannedTurn)
                lookAhead = Math.Min(lookAhead, Math.Max(0, HardFenceGuard.AheadOf(plannedTurn[0],
                    driftedEasting, driftedNorthing, headingRad)));
            // The implement's ends: half its width either side of its own centre, the offset (+ = right)
            // across its heading from the tool's point, as the sections are laid. Half the width plus
            // the offset either side put an end of an implement offset to one side as far out on the
            // other, where only the tractor's wheels are: with a pass driven past a tip of the fence on
            // that side (the rig fits there, PassEnds.RigSides), AutoSteer went off at the tip.
            double offset = double.IsFinite(config.Tool.Offset) ? config.Tool.Offset : 0;
            var toolCentre = new Vec3(toolPos.Easting + Math.Cos(toolHeading) * offset,
                toolPos.Northing - Math.Sin(toolHeading) * offset, toolPos.Heading);
            double reach = toolWidth / 2;
            double curvature = HardFenceGuard.Curvature(lastSteer, config.Vehicle.Wheelbase, config.Vehicle.MaxSteerAngle);
            double outBy = HardFenceGuard.HeadingOut(hardOuter, toolCentre, toolHeading, reach, lookAhead,
                new Vec3(driftedEasting, driftedNorthing, headingRad), curvature);
            if (outBy > 0)
            {
                autoSteerEngaged = false;
                autoSteerDisengaged = true;
                disengageReason = "AutoSteer off: the implement is heading across the hard boundary. Steer by hand.";
                lock (_stateLock) _autoSteerEngaged = false;
                _audioService.Play(SoundEffect.UTurnTooClose);
            }
        }

        // (5b'''') The same for a hard obstacle while AutoSteer is bringing the tractor onto a
        // line from the side (engaged off it, a lateral move, another track): on the line the pass
        // keeps the implement out of a hard obstacle (its turn line, or the bend round it); off it
        // by more than the Go around net's distance nothing did, and AutoSteer steers the shortest
        // way over. A point of the implement heading into a hard obstacle within 2 s of travel
        // takes AutoSteer off with the alarm. The line moved a pass over beside a hard obstacle took
        // the end of a 12 m boom, 4.5 m ahead of the pivot, 1.2 m into it: the tractor crossed 50°
        // off the passes and went by the obstacle itself (the beta robot, simulator). Fork only.
        // On the line too for a hard obstacle the pass turns at (chosen as U-turn, or with no room
        // to go round on this pass): it is the turn before it that keeps the implement out, and
        // AutoSteer engaged inside the obstacle's turn line, on a pass that goes by beside it, has
        // no turn there and nothing ahead of the tractor (5b'). A 6 m implement was driven 50 m
        // with its end 2 m inside a hard obstacle a metre beside the pass (the beta robot on Quinta
        // Torta, simulator). There an implement already in the obstacle counts too, and a turn
        // planned ahead keeps the implement out from where it starts, as at the fence. Fork only.
        // Off the line an implement already in a hard obstacle counts whatever was chosen at it (no
        // bend keeps it out of a Go around one there), and a tractor pulling away looks at least
        // HardFenceGuard.MinLookAhead ahead: two seconds of travel at 1 km/h are 0.56 m, under the
        // least the look-ahead looks at, so nothing was. Put by hand beside a hard Go around
        // obstacle 4.5 m off the line and engaged at 0.28 m/s, a 12 m implement was 1.2 m in it
        // with AutoSteer on for 7 s (the beta robot on Casa, simulator). Fork only.
        // An implement already in a hard obstacle counts near the line too: the bend round a Go
        // around obstacle gives the implement the safety margin, and the tractor is "off the line"
        // only GoAroundOffLine from it, so between the two nothing looked. Engaged 0.45 m off the
        // pass at 1 km/h and heading away from it, the tractor got 1.3 m off before it came back,
        // and a 12 m implement was 0.4 m in a hard Go around obstacle (margin 0.5 m) with AutoSteer
        // on (the beta robot on Olival, simulator). On the line the bend keeps it at least the
        // margin out, so this asks nothing new of a tractor that follows it. Fork only.
        if (autoSteerEngaged && !_poseStep.IsReverse && !_uTurnStep.IsExecuting
            && _guidance.LastLineSteerAngle is double steerNow
            && boundary is { InnerBoundaries.Count: > 0 }
            && _toolPositionService.HasPosition)
        {
            bool offLine = Math.Abs(_guidance.LastLineXte) > GoAroundOffLine;
            var noRoom = _goAround.CurrentBlocked;
            double lookAhead = HardFenceGuard.LookAheadSeconds * Math.Abs(pos.Speed);
            double lookOnLine = lookAhead;
            if (_uTurnStep.TurnPath is { Count: > 0 } turnAhead)
                lookOnLine = Math.Min(lookOnLine, Math.Max(0, HardFenceGuard.AheadOf(turnAhead[0],
                    driftedEasting, driftedNorthing, headingRad)));
            double lookOffLine = Math.Abs(pos.Speed) > HardFenceGuard.MovingSpeed
                ? Math.Max(lookAhead, HardFenceGuard.MinLookAhead) : lookAhead;
            double reach = toolWidth / 2 + Math.Abs(config.Tool.Offset);
            double curvature = HardFenceGuard.Curvature(steerNow, config.Vehicle.Wheelbase, config.Vehicle.MaxSteerAngle);
            var pivotNow = new Vec3(driftedEasting, driftedNorthing, headingRad);
            // A low obstacle (a ditch) the implement passes over is not the implement's to keep out of; the
            // tractor's own checks still keep its wheels out (fork only).
            bool implementOverLow = config.Tool.MayPassOverLowObstacles;
            for (int i = 0; i < boundary.InnerBoundaries.Count; i++)
            {
                var inner = boundary.InnerBoundaries[i];
                if (!inner.IsHardForImplement(implementOverLow) || inner.IsDriveThrough || !inner.IsValid) continue;
                bool turnedAt = inner.AtObstacle == ObstacleAction.Turn || noRoom.Contains(i);
                bool inIt = HardFenceGuard.In(inner, toolPos, toolHeading, reach) > HardFenceGuard.ObstacleMargin;
                if (!inIt && !offLine && !turnedAt) continue;
                if (!inIt && HardFenceGuard.HeadingIn(inner, toolPos, toolHeading, reach, offLine ? lookOffLine : lookOnLine,
                        pivotNow, curvature) <= 0) continue;
                autoSteerEngaged = false;
                autoSteerDisengaged = true;
                disengageReason = inIt ? HardObstacleInReason(i) : HardObstacleReason(i);
                lock (_stateLock) _autoSteerEngaged = false;
                _audioService.Play(SoundEffect.UTurnTooClose);
                break;
            }
        }

        // (5b'''') AutoSteer on with the tractor and its implement outside a hard outer boundary
        // (engaged there, or after rolling out of the field): every guard above works inside the
        // fence, so the line steered it on along a pass lying outside the field (the beta robot on
        // Baetas, simulator: engaged just past the fence, it drove up a pass outside the field to
        // 34 m from the fence). AutoSteer off with the alarm unless the line ahead comes into the
        // field within OutsideFenceReach (engaged just outside and steered in, as the farm job
        // harness starts). The implement's centre (its offset to the side too) must be outside as
        // well: a side-shifted implement can work along the inside of the fence with the tractor
        // beyond it. Fork only.
        if (autoSteerEngaged && !_poseStep.IsReverse && hasTickableTrack
            && boundary?.OuterBoundary is { IsHard: true, IsValid: true } fenceAround
            && _toolPositionService.HasPosition
            && HardFenceGuard.OutsideBy(fenceAround, driftedEasting, driftedNorthing) > OutsideFenceMargin
            && HardFenceGuard.OutsideBy(fenceAround,
                toolPos.Easting + Math.Cos(toolHeading) * config.Tool.Offset,
                toolPos.Northing - Math.Sin(toolHeading) * config.Tool.Offset) > OutsideFenceMargin
            && !_youTurnStateMachine.LineComesIntoFieldAhead(in tickCtx, _guidance.Working, YouTurnPathingService.OutsideFenceReach,
                boundary, _guidance.SteeredLineNow(track, config)))
        {
            autoSteerEngaged = false;
            autoSteerDisengaged = true;
            disengageReason = OutsideFenceReason;
            lock (_stateLock) _autoSteerEngaged = false;
            _audioService.Play(SoundEffect.UTurnTooClose);
        }

        // A guard that switched AutoSteer off pauses nothing and drops the turn, as the rules do
        // for theirs; and the way to the start of the pass or the S onto it, driven or offered,
        // is AutoSteer's too. Fork only.
        if (!autoSteerEngaged)
        {
            _autoSteerService.SetSteerPaused(SteerPause.None);
            if (_uTurnStep.HasTurn)
            {
                _uTurnStep.ClearAsAutoSteerGoesOff(_guidance.Working);
                isYouTurnTriggered = false;
                isInYouTurn = false;
                youTurnPath = null;
            }
            _lineEntryPath = null;
            _lineEntryOffer = null;
            _sideStepPath = null;
        }

        // ── Step 10: the contour (#110, AgOpenGPS AddContourPoints + DistanceFromContourLine) ─
        ContourSteer? contourSteer = null;
        Models.Track.Track? contourDisplay = null;
        if (hasActiveField || contourOn)
            contourSteer = _contourStep.ProcessContour(contourOn, hasActiveField, driftedEasting, driftedNorthing,
                headingRad, antennaE, antennaN, pos.Speed * 3.6, autoSteerEngaged, _poseStep.IsReverse, _poseStep.Roll, out contourDisplay);

        // ── (10b) Steering for the implement (fork only, phase 8): this fix and the implement's to its model,
        // before the guidance, which asks it for the wheels on a line. The antenna and the lines without the Offset
        // Fix and the RTK hold (the implement's fixes have neither).
        if (_implementSteer is { } implementSteer)
        {
            var hold = _poseStep.RtkHold;
            var steerData = _autoSteerService.LastSteerData;
            bool wheelFresh = (DateTime.UtcNow - _autoSteerService.LastSteerDataUtc).TotalSeconds < 0.5;
            // the app's simulator's own wheels on its fixes: a steer module answering then reads a parked tractor's
            double wheel = double.IsFinite(data.SimulatorWheelDeg) ? data.SimulatorWheelDeg
                : wheelFresh ? steerData.ActualSteerAngle : double.NaN;
            // the dual antennas' own heading is the body's (the fused one may be held to the antenna's course)
            var con = _configStore.Connections;
            double dual = con.IsDualGps && data.HasDualHeading
                ? _poseStep.SentenceHeading + con.DualHeadingOffset : double.NaN;
            implementSteer.OnFix(data, pos, antennaE, antennaN, driftE + hold.OffsetE, driftN + hold.OffsetN,
                _poseStep.Roll, headingPlane ?? committedLocalPlane, autoSteerEngaged, _poseStep.IsReverse,
                wheel, hold.IsHolding, dual);
        }

        // ── Step 11: the guidance (GuidanceStep): the line shown, the steering, free drive ──
        bool engagedBeforeGuidance = autoSteerEngaged;
        _guidance.Run(pos, track, hasTrack, noPassOffset, driftedEasting, driftedNorthing, headingRad,
            _poseStep.IsReverse, _poseStep.Roll, _cycleCounter,
            ref passNumber, nudgeOffset,
            contourOn, contourSteer, contourDisplay, recordedPath,
            ref autoSteerEngaged, ref autoSteerDisengaged, ref disengageReason, youTurnEnabled,
            isYouTurnTriggered, isInYouTurn, youTurnPath,
            boundary, ref _lineEntryPath, ref _sideStepPath, // fork only
            _uTurnStep, in tickCtx, ref youTurnTickEffects,
            out double steerAngle, out double crossTrackError, out double goalE, out double goalN,
            out bool hasGuidance, out bool hasGoal, out bool youTurnCompleted, out string? statusMessage,
            out Models.Track.Track? displayTrack, out Models.Track.Track? baseTrack,
            out IReadOnlyList<IReadOnlyList<Vec3>>? guideLines, out IReadOnlyList<Vec3>? toolPass, out int? shownLandingPass,
            out int diagPathAnchorA, out int diagPathAnchorB, out int diagTurnPathCount, out bool diagAntiTangentGuardFired);
        // The guidance switched AutoSteer off (past the end of an open curve or a recorded path):
        // the host loop's flag too, as the rules above do. Only then: written again otherwise, an
        // engage on the host loop since the rules' write would be lost.
        if (engagedBeforeGuidance && !autoSteerEngaged) lock (_stateLock) _autoSteerEngaged = false;

        // ── (11b) The implement steering's supervisor (fork only): a stop takes AutoSteer off with the alarm; never a
        // fall back to the line's own guidance. Its toast and its log block go out through the link.
        if (_implementSteer is { } supervised)
        {
            var stop = supervised.StopNow(out string? stopDetail);
            if (stop != Models.ImplementSteer.SteerStop.None && autoSteerEngaged)
            {
                autoSteerEngaged = false;
                autoSteerDisengaged = true;
                disengageReason = Models.ImplementSteer.SteerStops.Text(stop, stopDetail);
                lock (_stateLock) _autoSteerEngaged = false;
                _audioService.Play(SoundEffect.UTurnTooClose);
            }
        }

        // ── Step 12: the sections, the headland and the lift, the machine state ──
        // SectionControlService.Update is now driven by the host control
        // loop at 100 Hz (#313 commit 5c) for sub-frame edge accuracy.
        // The pipeline only reads the latest section states here for its
        // PGN-build step below.
        var sectionStates = _sectionControlService.SectionStates;
        int numSections = _sectionControlService.NumSections;

        // Hydraulic lift state (PGN 239 input).
        // Phase B completion: this used to live on the UI-thread legacy
        // path (MainViewModel.UpdateToolPositionProperties). Moved here so
        // SetMachineState's three fields (section bits, U-turn state,
        // hyd-lift state) are all written by the cycle, before the PGN
        // build in (9) reads them. Between cycles the control loop keeps the
        // section bits current itself (SetSectionBits, #311).
        // The tool in the headland raises the lift and, as in AgOpenGPS, turns the tram lights off.
        bool toolInHeadland = _headlandStep.IsToolInHeadland(toolPos, toolHeading, pos.Speed, headlandLine, headlandOn);
        byte hydLiftState = _headlandStep.HydLiftFor(toolInHeadland, pos.Speed, headlandLine, boundary, headlandOn, _poseStep.IsReverse);
        _autoSteerService.SetMachineState(
            _sectionControlService.GetSectionBits64(),
            isInYouTurn,
            hydLiftState,
            _autoSteerRules.IsOutOfBounds,
            toolInHeadland);

        // ── Step 13: the PGNs ────────────────────────────────────────────
        SendPgns(data, pos, headingPlane, driftedEasting, driftedNorthing, headingRad, hasActiveField);

        // ── Step 14: the headland distance, then the RTK alarm ───────────
        _headlandStep.Proximity(headlandLine, _toolPositionService.ToolPivotPosition, headlandOn,
            out double? headlandDist, out bool headlandWarning);

        // RTK quality sounds.
        if (_autoSteerRules.CheckRtkQualityChange(data.FixQuality) && autoSteerEngaged)
        {
            // "Alarm stops AutoSteer" (#106) — same path as the boundary kickout.
            autoSteerEngaged = false;
            autoSteerDisengaged = true;
            disengageReason = "AutoSteer disengaged - RTK fix lost";
            lock (_stateLock) _autoSteerEngaged = false;
        }

        // ── Step 15: the snapshot. The section arrays first ──────────────
        bool[]? secStatesArr = null;
        int[]? secColorCodes = null;
        if (numSections > 0)
        {
            secStatesArr = new bool[numSections];
            secColorCodes = new int[numSections];
            for (int i = 0; i < numSections; i++)
            {
                secStatesArr[i] = sectionStates[i].IsOn;
                secColorCodes[i] = sectionStates[i].ColorCode;
            }
        }

        // The immutable result: the one way out to the host loop.
        var result = new GpsCycleResult
        {
            // GPS position
            Latitude = pos.Latitude,
            Longitude = pos.Longitude,
            Altitude = pos.Altitude,
            Easting = driftedEasting,
            Northing = driftedNorthing,
            Heading = pos.Heading,
            Speed = pos.Speed,
            RollDegrees = _poseStep.Roll,
            SatelliteCount = data.SatellitesInUse,
            Hdop = data.Hdop,
            DifferentialAge = data.DifferentialAge,
            FixQuality = data.FixQuality,
            GpsValid = data.IsValid,
            SentenceType = data.SentenceType,
            SentenceHeading = _poseStep.SentenceHeading,
            ImuValid = data.ImuValid,
            IsReverse = _poseStep.IsReverse,
            IsDualHeadingMissing = _poseStep.IsDualHeadingMissing,
            IsDualHeadingOffTravel = _poseStep.IsDualHeadingOffTravel,
            DualHeadingOffTravelDeg = _poseStep.DualHeadingOffTravelDeg,

            // Tool position
            ToolEasting = toolPos.Easting,
            ToolNorthing = toolPos.Northing,
            ToolHeadingRadians = toolHeading,
            ToolWidth = toolWidth,
            HitchEasting = hitchPos.Easting,
            HitchNorthing = hitchPos.Northing,
            IsToolPositionReady = isToolReady,

            // Autosteer
            IsAutoSteerEngaged = autoSteerEngaged,
            AutoSteerDisengagedThisCycle = autoSteerDisengaged,
            HydLiftState = hydLiftState,
            IsOutOfBounds = _autoSteerRules.IsOutOfBounds,
            ContourRef = _contourStep.RefShown,
            IsContourLocked = _contourStep.LockedShown,
            HasContoursToSave = _contourStep.HasPending,
            DisengageReason = disengageReason,

            // Per-cycle snapshots for UI-thread mirror via ApplyGpsCycleResult.
            // JustCompleted on the YouTurn snapshot carries the one-cycle turn
            // completion signal previously on the flat YouTurnCompleted field.
            // Guidance snapshot emits every cycle — Phase D D3 made the cycle
            // the sole writer of _guidance.Working.HowManyPathsAway, so the
            // snapshot can no longer fight an opposing UI-thread writer.
            YouTurn = _uTurnStep.Snapshot(
                justCompleted: youTurnCompleted || (youTurnTickEffects?.TurnCompleted ?? false)),
            Guidance = _guidance.Snapshot(shownLandingPass, displayTrack, baseTrack, hasGuidance,
                diagPathAnchorA, diagPathAnchorB, diagTurnPathCount, diagAntiTangentGuardFired, guideLines, toolPass),

            // Sections
            SectionStates = secStatesArr,
            SectionColorCodes = secColorCodes,

            // Headland proximity
            HeadlandProximityDistance = headlandDist,
            HeadlandProximityWarning = headlandWarning,

            // Contour: a stretch ahead that can't be driven as a lap
            ContourAhead = (byte)_contourStep.Ahead.What,
            ContourAheadM = _contourStep.Ahead.AtM,

            // Phase E: first-fix LocalPlane auto-create — non-null only on
            // the single cycle where the cycle bootstrapped the plane.
            FirstFixLocalPlane = firstFixLocalPlane,

            // Origin guard: replacement plane (silent re-anchor when no field
            // is loaded and the GPS source jumped > TempOriginReinitDistanceM)
            // or a far-from-field warning (field loaded, > FieldOriginWarnDistanceM).
            ReplacementLocalPlane = replacementLocalPlane,
            ReplacementDistanceKm = replacementDistanceKm,
            FarFromFieldWarning = farFromFieldWarning,

            // Status
            StatusMessage = jumpNotice ?? statusMessage ?? youTurnTickEffects?.StatusMessage ?? fixRejectionReason,
            ObstacleNotice = _guidance.TakeObstacleNotice(),
            // None once this cycle took AutoSteer off, nor once the operator did while it ran: the cycle's snapshot
            // is from its start, and the warning is sounded here (Sourcery on fork #508; fork only).
            SlowDownNotice = _guidance.TakeSlowDownNotice(autoSteerEngaged && IsAutoSteerEngaged),
            RtkHoldNotice = rtkHoldNotice,
            RtkHoldM = _poseStep.RtkHold.OffsetM,
            FixTimeCentiseconds = data.FixTimeCentiseconds,
            AntennaEasting = antennaE,
            AntennaNorthing = antennaN,
            RollValid = data.ImuValid || data.HasDualHeading,
            PitchDegrees = data.ImuValid ? data.ImuPitch : double.NaN,
            DriftEasting = driftE,
            DriftNorthing = driftN,
            YouTurnNotice = YouTurnNoticeOf(youTurnTickEffects, _uTurnStep.TurnPath),
            LineEntryPath = _lineEntryPath ?? _lineEntryOffer ?? _sideStepPath ?? _headlandWay.OfferDrawn,
            LineEntryOfferPass = _lineEntryPath == null && _lineEntryOffer != null ? PassName(_lineEntryOfferPass)
                : _lineEntryPath == null && _lineEntryOffer == null && _sideStepPath == null && _headlandWay.Offer is { } deadEnd
                    ? DeadEndOffer(deadEnd) : null,
            LineEntryNotice = TakeLineEntryNotice() ?? _headlandWay.TakeNotice(),
            PassNotice = _guidance.TakePassNotice(),
        };

        CycleCompleted?.Invoke(result);

        if (perfGps)
        {
            _perfGpsCycleTicks += System.Diagnostics.Stopwatch.GetTimestamp() - perfT0;
            _perfGpsCycleAllocs += GC.GetAllocatedBytesForCurrentThread() - perfA0;
            _perfGpsCycleCount++;
            var elapsed = (DateTime.UtcNow - _perfGpsWindowStart).TotalSeconds;
            if (elapsed >= 1.0 && _perfGpsCycleCount > 0)
            {
                double ticksPerUs = System.Diagnostics.Stopwatch.Frequency / 1_000_000.0;
                Console.WriteLine(
                    $"[GpsPipeline-PERF] cycles={_perfGpsCycleCount}"
                    + $" us/cycle={(_perfGpsCycleTicks / ticksPerUs / _perfGpsCycleCount):F1}"
                    + $" alloc/cycle={(_perfGpsCycleAllocs / _perfGpsCycleCount)}B"
                    + $" total_us={(long)(_perfGpsCycleTicks / ticksPerUs)}"
                    + $" total_alloc={_perfGpsCycleAllocs}B"
                    + $" window={elapsed:F2}s");
                _perfGpsCycleTicks = 0;
                _perfGpsCycleAllocs = 0;
                _perfGpsCycleCount = 0;
                _perfGpsWindowStart = DateTime.UtcNow;
            }
        }
    }

    /// <summary>
    /// Step 4, the lines the cycle turns and works at: the operator's headland (or, with none,
    /// the turn line in its place), the turn line the U-turn turns at, and the headland the
    /// sections work to; and a boundary-follow curve's fixed pass.
    /// </summary>
    private void TurnLines(Models.Track.Track? track, Boundary? boundary, bool headlandOn,
        ref List<Vec3>? headlandLine, ref double headlandCalculatedWidth,
        out bool noPassOffset, out List<Vec3>? turnLine, out List<Vec3>? workHeadland)
    {
        // Boundary-follow curve (NoPassOffset): only SUPPRESS the free-drive nearest-pass snap
        // (below) so it stays where you put it — it starts on the boundary (pass 0, seeded from
        // NudgeDistance) instead of jumping to the pass nearest a parked tractor. Laterals,
        // nudges and U-turns still change the pass normally; we don't pin it here.
        noPassOffset = track != null && track.NoPassOffset;

        // No-headland workflow: substitute the outer-boundary TURN LINE for the
        // missing headland line — the AgOpen model (CTurn.BuildTurnLines): the
        // fence offset inward by just UTurnDistanceFromBoundary. This line is the
        // "in-turn-bounds" polygon the state machine gates arming on and raycasts
        // distance to; a fence-hugging boundary-follow pass (offset ~half a tool
        // inside the fence) sits INSIDE it, so it arms via the normal cultivated-
        // zone path. The turn's actual geometry is anchored on the turn boundary
        // built inside BuildCreationInput (also offset by UTurnDistanceFromBoundary)
        // and fitted by MoveTurnInsideTurnLine, so this line does not shape the arc.
        if (headlandLine == null && boundary?.OuterBoundary != null && boundary.OuterBoundary.IsValid)
        {
            var synth = _uTurnStep.GetOrComputeSyntheticHeadland(boundary);
            if (synth.Line != null && synth.Line.Count >= 3)
            {
                headlandLine = synth.Line;
                headlandCalculatedWidth = synth.Inset;
            }
        }

        // The U-turn turns at the turn line, as AgOpenGPS (CYouTurn uses bndList[].turnLine only,
        // CTurn.BuildTurnLines: the fence moved in by the U-turn distance from boundary): with a
        // headland too. The headland is for the sections, the hydraulic lift and the drawing; a
        // pass inside the headland band (a boundary curve's outer passes) turns at the turn line
        // like any other (#694, Graeme: "if I delete the headland I can make U-turns on the outer
        // passes"). The operator's headland is kept for the warning that a turn leaves its pass
        // before the headland line.
        turnLine = headlandLine;
        if (boundary?.OuterBoundary != null && boundary.OuterBoundary.IsValid)
        {
            var tl = _uTurnStep.GetOrComputeSyntheticHeadland(boundary);
            if (tl.Line != null && tl.Line.Count >= 3) turnLine = tl.Line;
        }
        workHeadland = headlandOn && _headlandLine != null && _headlandLine.Count >= 3 ? _headlandLine : null;

    }

    /// <summary>Step 6, this fix's pose to the estimator the control tick and the render pull read.</summary>
    private void PublishPose(GpsData data, Position pos, double driftedEasting, double driftedNorthing, double headingRad)
    {
        // ── (2b) Publish canonical pose to the position estimator ───────
        // The estimator is the bridge between GPS arrivals (10 Hz) and
        // the host control loop (100 Hz). Readers — control loop,
        // renderer — pull dead-reckoned pose between GPS samples.
        if (_positionEstimator is not null)
        {
            // ImuValid only says the IMU *heading* is usable; a $PAOGI fix leaves it
            // false (the antenna heading needs no fusion) but still carries the dual roll.
            bool hasAttitude = data.ImuValid || data.HasDualHeading;
            // The sentence's yaw rate field is not used: the estimator derives the rate
            // from the heading change (a zero here asks for that). What the field holds
            // depends on the firmware, a $PAOGI has no "no IMU" marker for it, and
            // AgOpenGPS only displays it. A board sending -103.8 deg/s while parked swung
            // the predicted heading 10 degrees and back at every fix.
            const double yawRateRadPerSec = 0.0;
            double rollRad = hasAttitude
                ? _poseStep.Roll * Math.PI / 180.0
                : 0.0;
            // The motion clock (real time, or the simulator's time-lapse); a fix that knows
            // the instant it stands for (the time-lapse's) brings it along (fork only).
            long ts = data.MotionTimestamp != 0 ? data.MotionTimestamp : MotionClock.GetTimestamp();
            _positionEstimator.UpdateFromGps(new PoseSnapshot(
                new Vec2(driftedEasting, driftedNorthing),
                headingRad,
                pos.Speed,
                yawRateRadPerSec,
                rollRad,
                ts,
                data.FixTimeCentiseconds));
            // Test hook: fire so a synchronous control-loop tick can advance
            // the section state machine before this cycle's GpsCycleResult
            // captures section bits. No-op in production (loop runs on its
            // own thread).
            PoseEstimatorUpdated?.Invoke(ts);
        }

    }

    /// <summary>
    /// Step 9, the rules that switch AutoSteer off or pause the steering, and the turn dropped
    /// when AutoSteer is off. Before the guidance, so a disengage steers nothing this fix; each
    /// writes the host loop's flag under the state lock.
    /// </summary>
    private void ApplyAutoSteerRules(Position pos, Boundary? boundary, List<Vec3>? turnLine, bool youTurnEnabled,
        bool hasValidHeadlandLine, bool simulatorEnabled, double driftedEasting, double driftedNorthing,
        ref bool autoSteerEngaged, out bool autoSteerDisengaged, out string? disengageReason,
        ref bool isYouTurnTriggered, ref bool isInYouTurn, ref List<Vec3>? youTurnPath)
    {
        // ── (5) Out of bounds (#494) ────────────────────────────────────
        // Leaving the field never switches autosteer off. As AgOpenGPS (Position.designer.cs,
        // "Youturn"): the boundary shows it and PGN 239 carries geoStop for the machine module.
        autoSteerDisengaged = false;
        disengageReason = null;
        _autoSteerRules.UpdateOutOfBounds(boundary, turnLine, youTurnEnabled && hasValidHeadlandLine,
            _uTurnStep.IsTriggered || _uTurnStep.IsExecuting,
            driftedEasting, driftedNorthing);

        // (5a) A dual heading across the direction of travel: its offset doesn't match how
        // the antennas are mounted (front to back set up as side by side). Guidance would
        // steer for a tractor driving across its line, and the tractor leaves the pass.
        // Also on the simulator, which takes the offset too.
        if (autoSteerEngaged && _poseStep.IsDualHeadingOffTravel)
        {
            autoSteerEngaged = false;
            autoSteerDisengaged = true;
            disengageReason = "AutoSteer disengaged - " + DualHeadingOffTravelText(_poseStep.DualHeadingOffTravelDeg);
            lock (_stateLock) _autoSteerEngaged = false;
        }

        // (5b) Steering speed limits (#106) — like AgOpenGPS, and like it not on the simulator.
        if (autoSteerEngaged && !simulatorEnabled)
        {
            var speedReason = _autoSteerRules.CheckSteerSpeedLimits(pos.Speed * 3.6);
            if (speedReason != null)
            {
                autoSteerEngaged = false;
                autoSteerDisengaged = true;
                disengageReason = speedReason;
                lock (_stateLock) _autoSteerEngaged = false;
            }
        }
        else
        {
            _autoSteerRules.NotSteering();
        }

        // (5c) Reverse (#125), like AgOpenGPS: with Steer in reverse off, steering
        // stops while reversing but AutoSteer stays engaged; it also stops while a
        // single antenna with no IMU can't yet tell a direction change. PGN 254
        // status goes to 0 for those cycles. The cause is kept, so a steer module that stops
        // steering in answer is named so (ModuleSteeringStop; fork only).
        _autoSteerService.SetSteerPaused(!autoSteerEngaged ? SteerPause.None
            : _poseStep.IsReverse && !_configStore.AutoSteer.SteerInReverse ? SteerPause.Reverse
            : _poseStep.IsChangingDirection ? SteerPause.DirectionUnsettled
            : SteerPause.None);

        // U-turn lifecycle is bound to autosteer: when autosteer is not
        // engaged (user toggled off, boundary kickout, far-from-field guard,
        // or any other disengage path), the rendered turn path must clear so
        // the operator doesn't see a stale arc on the map. The state machine
        // tick is also gated on autoSteerEngaged, so without this clear the
        // working state would freeze with IsTriggered/IsExecuting=true and
        // the snapshot would keep emitting the old TurnPath every cycle —
        // ApplyGpsCycleResult would then keep pushing it back to the map.
        // Re-engaging autosteer rebuilds the turn from scratch via the auto
        // tick or a manual trigger.
        if (!autoSteerEngaged
            && _uTurnStep.HasTurn)
        {
            _uTurnStep.ClearAsAutoSteerGoesOff(_guidance.Working);
            isYouTurnTriggered = false;
            isInYouTurn = false;
            youTurnPath = null;
        }

    }

    /// <summary>Step 13, the fix's PGNs: AutoSteer's (254), the GPS data (214), the corrected position (100) and the loopback copies.</summary>
    private void SendPgns(GpsData data, Position pos, LocalPlane? headingPlane,
        double driftedEasting, double driftedNorthing, double headingRad, bool hasActiveField)
    {
        // ── (9) AutoSteer pipeline (PGN/latency) ────────────────────────
        _autoSteerService.ProcessSimulatedPosition(
            pos.Latitude, pos.Longitude, pos.Altitude,
            pos.Heading, pos.Speed, data.FixQuality,
            data.SatellitesInUse, data.Hdop,
            driftedEasting, driftedNorthing);

        // ── (9b) PGN 100 corrected position, PGN 214 GPS data ───────────
        // AgOpenGPS sends pn.fix: the antenna with antenna offset, roll and drift applied
        // but not moved back to the pivot. Undo the fore/aft step of the transform above.
        // PGN 214 is the fix as it came in, which AgIO sends after parsing each sentence;
        // GPS_Out takes speed, heading and fix quality from it (#364). AgIO only has real
        // receivers; it goes out for the simulator too, so GPS_Out works in sim.
        // Both off unless ticked on the Network IO card. PGN 214 also goes to an ISOBUS task
        // controller while one is heard, ticked or not: it tells the implements the fix
        // quality from it (DDI 514), and without it says plain GPS whatever the receiver has.
        _autoSteerService.SendGpsData(data, toLoopback: _configStore.Connections.SendCorrectedPosition);
        if (_configStore.Connections.SendCorrectedPosition && headingPlane != null && data.FixQuality > 0)
        {
            double fixE = driftedEasting + Math.Sin(headingRad) * _configStore.Vehicle.AntennaPivot;
            double fixN = driftedNorthing + Math.Cos(headingRad) * _configStore.Vehicle.AntennaPivot;
            var fix = headingPlane.ConvertGeoCoordToWgs84(new GeoCoord(fixN, fixE));
            _autoSteerService.SendCorrectedPosition(fix.Latitude, fix.Longitude,
                CorrectedPositionHeading(pos.Heading, _poseStep.IsReverse));
        }

        // ── (9c) Loopback copies of PGN 254, 239, 229 ───────────────────
        // AgOpenGPS sends every module PGN to AgIO's loopback port, where rate controllers
        // read speed and section states; once per fix, 239 and 229 only with a field open.
        _autoSteerService.SendLoopbackPgns(hasActiveField);

    }

    /// <summary>
    /// The heading PGN 100 carries: the fused heading, turned 180° while reversing. The fused
    /// heading keeps facing the tractor's nose in reverse, but GPS_Out puts it in $GPRMC and
    /// $GPVTG as the track angle, which a display reading NMEA (a John Deere 2630, with no
    /// reverse signal) takes as the way the position moves: 180° against it while backing, and
    /// the trailed implement it draws flicked to one side as the tractor drove forward again.
    /// Fork only (AgOpenGPS 6.8.6 as a tester runs it).
    /// </summary>
    internal static double CorrectedPositionHeading(double headingDegrees, bool isReverse)
    {
        if (!isReverse) return headingDegrees;
        double h = (headingDegrees + 180.0) % 360.0;
        return h < 0 ? h + 360.0 : h;
    }

    // PERF-05 #3: GPS pipeline accumulators. Gated by DiagFlags.PerfGpsPipeline.
    private long _perfGpsCycleTicks;
    private long _perfGpsCycleAllocs;
    private int _perfGpsCycleCount;
    private DateTime _perfGpsWindowStart = DateTime.UtcNow;

    /// <summary>
    /// The U-turn toast of a cycle: what the state machine must tell the operator, and the note
    /// that a turn seated back for an obstacle leaves the end of the pass to do, while that turn
    /// is still the one planned; both when a cycle has both, so neither hides the other. Fork only.
    /// </summary>
    internal static string? YouTurnNoticeOf(YouTurnEffects? effects, List<Vec3>? plannedTurn)
    {
        if (effects == null) return null;
        string? told = effects.TellOperator ? effects.StatusMessage : null;
        string? passEnd = effects.PassEndNoticeFor is { } noticeFor && ReferenceEquals(noticeFor, plannedTurn)
            ? effects.PassEndNotice : null;
        if (string.IsNullOrEmpty(told)) return passEnd;
        if (string.IsNullOrEmpty(passEnd)) return told;
        return told + ". " + passEnd;
    }


    private static string PassName(int pass) => GuidanceStep.PassName(pass); // fork only

    /// <summary>Why AutoSteer went off at the end of an open curve (AgOpenGPS gsGuidanceStopped, gsPastEndOfCurve).</summary>
    public const string PastEndOfCurveReason = "AutoSteer disengaged - past end of curve";
    public const string RecordedPathEndReason = "AutoSteer disengaged - end of the recorded path";
    /// <summary>Why AutoSteer went off before a stretch of a closed track's pass that does not fit
    /// (<see cref="CurveProcessing.PassUnfit"/>). Fork only.</summary>
    public const string PassDoesNotFitReason = "AutoSteer off: the field ahead is too narrow for this pass. Take another pass or steer by hand.";
    /// <summary>Why AutoSteer went off on a pass with no line (the offset left nothing of it). Fork only.</summary>
    public const string NoLineReason = "AutoSteer off: this pass has no line to steer on. Take another pass or steer by hand.";

    /// <summary>AutoSteer joining a line from the side with a point of the implement heading into the
    /// hard obstacle <paramref name="inner"/> (0-based): <see cref="HardFenceGuard.HeadingIn"/>.</summary>
    public static string HardObstacleReason(int inner) =>
        $"AutoSteer off: the implement is heading into Inner {inner + 1}. Steer by hand.";

    /// <summary>What AutoSteer says when it goes off with the implement in a hard obstacle, whatever
    /// was chosen at it and wherever the tractor is from the line.</summary>
    public static string HardObstacleInReason(int inner) =>
        $"AutoSteer off: the implement is in Inner {inner + 1}. Steer by hand.";

    // ══════════════════════════════════════════════════════════════════════
    // Joining a new line at the start of the pass (fork only)
    // ══════════════════════════════════════════════════════════════════════

    /// <summary>Nearer the line than this (or half a pass, if more), heading along it, the tractor
    /// is on it already: nothing is planned, m.</summary>
    private const double LineEntryOnLineMin = 1.0;

    /// <summary>The pass is run on past both its ends this far to find where it meets the headland
    /// line, m.</summary>
    private const double LineEntryExtension = 500.0;

    /// <summary>
    /// Plans the way to the start of the pass when AutoSteer joins a new line (engaged, the line
    /// moved a pass, another track chosen) and drops a way or an offer the line no longer matches.
    /// GuidanceConfig.LineEntryMode: <see cref="LineEntryMode.PassStart"/> drives the way when it
    /// fits; <see cref="LineEntryMode.Ask"/> offers it with the approach sound and keeps steering to
    /// the nearest point until the operator takes it (planned again from where the tractor is
    /// then); no way through the headland says so once and joins at the nearest point. Only with
    /// the tractor in the headland, going forward, on an open track with a headland line. True on
    /// the cycle AutoSteer joins a new line, whatever the mode (<see cref="_lineEntryPath"/> is the
    /// way, if one is driven). With the U-turn skip mode "Ignore worked tracks"
    /// (<paramref name="skipWorked"/>), AutoSteer engaged in the headland joins the nearest pass
    /// still to do that it can drive onto straight, whatever the mode (<see cref="NearestOpenPassEntry"/>).
    /// </summary>
    private bool UpdateLineEntry(in PipelineIntentBatch intents, ConfigurationStore config, bool autoSteerEngaged,
        Models.Track.Track? track, int passNumber, double nudgeOffset, List<Vec3>? headlandLine, Boundary? boundary,
        bool otherGuidance, bool skipWorked, double e, double n, double headingRad,
        IReadOnlyList<Vec3>? turnLine = null, IReadOnlyList<Vec3>? workHeadland = null)
    {
        // Fork Extras › The U-turn tab's extras, off: the nearest point of the line, as official
        // (and no nearest pass still to do joined from the headland, below).
        bool forkWays = config.ForkExtras.IsOn(ForkExtra.UTurnExtras);
        var mode = forkWays ? config.Guidance.LineEntryMode : LineEntryMode.Nearest;
        // Another track, or this one edited (Reference Line Nudge, an end trimmed: an edit replaces
        // the track's list of points): a way planned to the old line ends beside the new one.
        bool trackSwitched = !ReferenceEquals(track, _lineEntryTrack) || !ReferenceEquals(track?.Points, _lineEntryTrackPoints);
        _lineEntryTrack = track;
        _lineEntryTrackPoints = track?.Points;
        bool engagedNow = autoSteerEngaged && !_lineEntryWasEngaged;
        _lineEntryWasEngaged = autoSteerEngaged;

        bool canPlan = autoSteerEngaged && !otherGuidance
            && track != null && track.Points.Count >= 2 && !track.IsClosed
            && headlandLine is { Count: >= 3 } && boundary?.OuterBoundary is { IsValid: true }
            && !_poseStep.IsReverse && !_uTurnStep.IsExecuting;
        bool possible = mode != LineEntryMode.Nearest && canPlan;

        // A way being driven belongs to its pass: dropped when the line or the mode changes or a
        // manual U-turn is asked for (AutoSteer then steers to the nearest point). A way to a pass
        // AutoSteer chose itself does not depend on the mode.
        if (_lineEntryPath != null && (!(_lineEntryChosen ? canPlan : possible) || trackSwitched || passNumber != _lineEntryPass
                || Math.Abs(nudgeOffset - _lineEntryNudge) > 1e-6 || intents.ManualYouTurn.HasValue))
            _lineEntryPath = null;

        // An offer runs out with its time, when the line or the mode changes, when a manual U-turn
        // is asked for (the operator's own move, made or refused), and when the tractor has left the
        // headland (it is on its way to the nearest point).
        // One left unanswered on its line, or answered with "keep" (below), leaves AutoSteer on the
        // nearest point: where that leads is looked at as when the line was joined
        // (_lineEntryOfferUntaken, step 5b'''').
        _lineEntryOfferUntaken = false;
        if (_lineEntryOffer != null)
        {
            bool gone = !possible || mode != LineEntryMode.Ask || trackSwitched
                || passNumber != _lineEntryOfferPass || Math.Abs(nudgeOffset - _lineEntryOfferNudge) > 1e-6
                || intents.ManualYouTurn.HasValue
                || !InHeadland(boundary!, headlandLine!, e, n);
            if (gone)
                _lineEntryOffer = null;
            else if (NowMs() > _lineEntryOfferUntilMs)
            {
                _lineEntryOffer = null;
                _lineEntryOfferUntaken = true;
            }
        }
        // The offer the operator saw: an answer is for this one, not for one made in this cycle
        // (the line moved a pass in the cycle of the answer makes a new offer below).
        var offerSeen = _lineEntryOffer;

        // A new line: AutoSteer engaged, the line moved a pass (the snap applied above), another track.
        bool snapped = intents.GuidanceSnap.HasValue && !_uTurnStep.IsExecuting;
        bool joined = autoSteerEngaged && (engagedNow || snapped || trackSwitched);

        // Engaged in the headland with "Ignore worked tracks": the nearest pass still to do that the
        // way through the headland reaches straight, not the pass under the tractor. Renato on Tapada
        // da Casa: "go to the nearest clean pass you can get onto the line well; if it means going in
        // very crooked, avoid that one". A lateral move or another track is the operator's own
        // choice of pass and is left alone. Fork only.
        if (forkWays && engagedNow && !snapped && skipWorked && canPlan && InHeadland(boundary!, headlandLine!, e, n))
        {
            // The snake's view of the field (its tests, on the turn line and the crop as a turn has them).
            var snakeView = new YouTurnStateMachine.TickContext(
                new Position { Easting = e, Northing = n, Heading = headingRad * 180.0 / Math.PI },
                track, boundary, turnLine ?? headlandLine, 0, IsSkipWorkedMode: true, 0, 0,
                IsPointCovered: _isPointCovered, WorkHeadlandLine: workHeadland, PassEndLine: headlandLine);
            var chosen = NearestOpenPassEntry(config, track!, passNumber, nudgeOffset, headlandLine!, boundary!,
                e, n, headingRad, in snakeView, out bool onWorkedPass);
            if (chosen is { } c)
            {
                _lineEntryOffer = null;
                if (c.Pass != passNumber)
                {
                    _guidance.Working.HowManyPathsAway = c.Pass;
                    _guidance.ForgetSteering();
                    _uTurnStep.DiscardPlanned();
                    _guidance.TellPass($"AutoSteer joins pass {PassName(c.Pass)}, the nearest one still to do");
                    _logger.LogInformation("[LineEntry] Engaged in the headland by pass {From}: joining pass {To}, the nearest still to do with a straight way in",
                        PassName(passNumber), PassName(c.Pass));
                }
                // Driven, or offered with Ask (the operator who wants to be asked is asked).
                if (c.Plan.Outcome == LineEntryOutcome.Planned)
                {
                    if (mode == LineEntryMode.Ask)
                        OfferLineEntry(c.Plan, c.Pass, nudgeOffset);
                    else
                        StartLineEntry(c.Plan, c.Pass, nudgeOffset, chosen: true);
                }
                return joined;
            }
            if (onWorkedPass)
            {
                _lineEntryNotice = $"No pass still to do near here that AutoSteer can drive onto straight - joining pass {PassName(passNumber)}";
                _logger.LogInformation("[LineEntry] Engaged in the headland on worked pass {Pass}: no pass still to do nearby with a straight way in",
                    PassName(passNumber));
            }
        }

        if (possible && joined)
        {
            _lineEntryOffer = null;
            var plan = PlanLineEntry(config, track!, passNumber, nudgeOffset, headlandLine!, boundary!, e, n, headingRad);
            if (plan.Outcome == LineEntryOutcome.Planned)
            {
                if (mode == LineEntryMode.PassStart)
                {
                    StartLineEntry(plan, passNumber, nudgeOffset);
                }
                else
                {
                    OfferLineEntry(plan, passNumber, nudgeOffset);
                }
            }
            else if (plan.Outcome == LineEntryOutcome.NoRoom)
            {
                _lineEntryNotice = $"No way through the headland to the start of pass {PassName(passNumber)} - joining it at the nearest point";
            }
        }

        // The operator's answer to the offer. The tractor has moved on towards the nearest point
        // since: the way is planned again from where it is now.
        if (intents.LineEntryAnswer is { } take && offerSeen != null && ReferenceEquals(_lineEntryOffer, offerSeen))
        {
            _lineEntryOfferUntaken = true;
            if (take && possible)
            {
                var plan = PlanLineEntry(config, track!, passNumber, nudgeOffset, headlandLine!, boundary!, e, n, headingRad);
                if (plan.Outcome == LineEntryOutcome.Planned)
                {
                    StartLineEntry(plan, passNumber, nudgeOffset);
                    _lineEntryOfferUntaken = false;
                }
                else
                    _lineEntryNotice = $"No way through the headland to the start of pass {PassName(passNumber)} from here any more - staying on the nearest point";
            }
            _lineEntryOffer = null;
        }
        return joined;
    }

    /// <summary>Passes looked at either side of the one under the tractor for one still to do.</summary>
    internal const int NearestOpenPassReach = 8;

    /// <summary>At most this many ways through the headland are planned in one look (each is a few
    /// Dubins paths with their checks, all in the cycle AutoSteer is engaged).</summary>
    private const int NearestOpenPassMaxPlans = 8;

    /// <summary>
    /// The pass AutoSteer joins when engaged in the headland with "Ignore worked tracks" (fork only):
    /// the nearest pass to <paramref name="passNumber"/> (that one first, then one either side, two
    /// either side, up to <see cref="NearestOpenPassReach"/>) that is still to do (not worked: the
    /// snake's tests, <see cref="YouTurnStateMachine.IsPassToJoin"/>: worked on the whole, or its piece
    /// from the end it is entered at done, a bay cutting it), not wholly outside a hard fence,
    /// and that the way to the start of the pass reaches straight (<see cref="PlanLineEntry"/>: on the
    /// pass before the crop, at the U-turn radius, in the headland, the implement off a hard fence),
    /// or that the tractor is on already. Of two at the same distance the shorter way. A pass the way
    /// cannot reach (it would have to go in crooked) is passed over for the next. Null when none is
    /// found; <paramref name="onWorkedPass"/> says whether the pass under the tractor is worked.
    /// </summary>
    private (int Pass, LineEntryPlan Plan)? NearestOpenPassEntry(ConfigurationStore config, Models.Track.Track track,
        int passNumber, double nudgeOffset, List<Vec3> headlandLine, Boundary boundary, double e, double n,
        double headingRad, in YouTurnStateMachine.TickContext snakeView, out bool onWorkedPass)
    {
        onWorkedPass = false;
        int planned = 0;
        for (int k = 0; k <= NearestOpenPassReach; k++)
        {
            (int Pass, LineEntryPlan Plan, double Length)? best = null;
            foreach (int pass in k == 0 ? new[] { passNumber } : new[] { passNumber - k, passNumber + k })
            {
                if (_guidance.PassOutsideHardFence(track, pass, nudgeOffset, boundary)) continue;
                if (!_youTurnStateMachine.IsPassToJoin(in snakeView, track, pass, nudgeOffset))
                {
                    if (k == 0) onWorkedPass = true;
                    continue;
                }
                if (planned++ >= NearestOpenPassMaxPlans) return null;
                var plan = PlanLineEntry(config, track, pass, nudgeOffset, headlandLine, boundary, e, n, headingRad);
                double length = plan.Outcome switch
                {
                    LineEntryOutcome.NotNeeded => 0.0,
                    LineEntryOutcome.Planned => PolylineLength(plan.Path!),
                    _ => double.NaN,
                };
                _logger.LogDebug("[LineEntry] Pass {Pass} is still to do: {Outcome}{Length}", PassName(pass), plan.Outcome,
                    double.IsNaN(length) ? "" : string.Create(CultureInfo.InvariantCulture, $", way {length:F0} m"));
                if (double.IsNaN(length)) continue;
                // Still to do on the whole, but its piece from the end the way enters it at is done (a
                // bay cuts the pass): the snake's turns call it worked there too.
                var entry = plan.Outcome == LineEntryOutcome.Planned ? EntryPose(plan.Path!) : new Vec3(e, n, headingRad);
                if (!_youTurnStateMachine.IsPassToJoin(in snakeView, track, pass, nudgeOffset, entry))
                {
                    _logger.LogDebug("[LineEntry] Pass {Pass}: its piece from this end is done", PassName(pass));
                    if (k == 0) onWorkedPass = true;
                    continue;
                }
                if (best == null || length < best.Value.Length) best = (pass, plan, length);
            }
            if (best is { } b) return (b.Pass, b.Plan);
        }
        return null;
    }

    /// <summary>The last point of a way and the heading (radians) it arrives at.</summary>
    private static Vec3 EntryPose(IReadOnlyList<Vec3> path)
    {
        var last = path[^1];
        int k = path.Count - 2;
        while (k > 0 && GeometryMath.Distance(path[k], last) < 0.5) k--;
        var before = path[Math.Max(k, 0)];
        return new Vec3(last.Easting, last.Northing,
            Math.Atan2(last.Easting - before.Easting, last.Northing - before.Northing));
    }

    private static double PolylineLength(IReadOnlyList<Vec3> path)
    {
        double len = 0;
        for (int i = 1; i < path.Count; i++)
            len += GeometryMath.Distance(path[i - 1], path[i]);
        return len;
    }

    private LineEntryPlan PlanLineEntry(ConfigurationStore config, Models.Track.Track track, int passNumber, double nudgeOffset,
        List<Vec3> headlandLine, Boundary boundary, double e, double n, double headingRad)
    {
        double width = config.ActualToolWidth - config.Tool.Overlap;
        return _youTurnStateMachine.PlanLineEntry(new Vec3(e, n, headingRad),
            sameWay => EntryPassLine(config, track, passNumber, nudgeOffset, sameWay),
            headlandLine, boundary, Math.Max(LineEntryOnLineMin, width / 2));
    }

    /// <summary>The pass steered for driving along the track's direction (or against it), run on
    /// past both ends along their end directions.</summary>
    private IReadOnlyList<Vec3>? EntryPassLine(ConfigurationStore config, Models.Track.Track track, int passNumber,
        double nudgeOffset, bool sameWay)
    {
        double width = config.ActualToolWidth - config.Tool.Overlap;
        double distAway = Models.Track.PassGeometry.Offset(track, passNumber, width, nudgeOffset,
            Models.Track.PassGeometry.ToolShift(config.Tool.Offset, sameWay));
        IReadOnlyList<Vec3> pts = Math.Abs(distAway) < 0.01
            ? track.Points
            : _guidance.OffsetPasses.Get(track, distAway, config.Guidance.UTurnRadius).Points;
        if (pts.Count < 2) return null;
        var line = new List<Vec3>(pts.Count + 2) { RunOn(pts[0], pts[1]) };
        line.AddRange(pts);
        line.Add(RunOn(pts[^1], pts[^2]));
        return line;

        static Vec3 RunOn(Vec3 end, Vec3 inside)
        {
            double dE = end.Easting - inside.Easting, dN = end.Northing - inside.Northing;
            double len = Math.Sqrt(dE * dE + dN * dN);
            return len < 1e-9 ? end
                : new Vec3(end.Easting + dE / len * LineEntryExtension, end.Northing + dN / len * LineEntryExtension, end.Heading);
        }
    }

    private void OfferLineEntry(LineEntryPlan plan, int passNumber, double nudgeOffset)
    {
        _lineEntryOffer = plan.Path;
        _lineEntryOfferPass = passNumber;
        _lineEntryOfferNudge = nudgeOffset;
        _lineEntryOfferUntilMs = NowMs() + LineEntryOfferMs;
        _audioService.Play(SoundEffect.YouTurnApproach);
    }

    private void StartLineEntry(LineEntryPlan plan, int passNumber, double nudgeOffset, bool chosen = false)
    {
        _lineEntryPath = plan.Path;
        _lineEntryChosen = chosen;
        _lineEntryPass = passNumber;
        _lineEntryNudge = nudgeOffset;
        _lineEntryOffer = null;
        // The pass is driven the way the path joins it: its side of the tool offset, its label.
        _guidance.Working.IsHeadingSameWay = plan.HeadingSameWay;
        _guidance.ForgetSteering();
        _uTurnStep.DiscardPlanned();
    }

    /// <summary>The offered pass's name starts with this for the way through the headland at a dead
    /// end: the web client words its offer box for it (<c>renderEntryOffer</c> in js/bars.js). Fork only.</summary>
    internal const string DeadEndOfferPrefix = "deadend|";

    /// <summary>After the pass's name when the way offered also crosses passes already worked (phase 2):
    /// the offer box says so.</summary>
    internal const string DeadEndOverWorked = "|worked";

    /// <summary>Between the pass's name and the next one's when the way offered leads onto a pass already
    /// worked, to drive back along it and turn at its far end onto the next one (phase 2b): the offer box
    /// names both.</summary>
    internal const string DeadEndBackAlong = "|then|";

    /// <summary>The offer's pass, as the web client reads it: the pass, and how the way gets there.</summary>
    internal static string DeadEndOffer(HeadlandWayFound way) => DeadEndOfferPrefix + PassName(way.Pass)
        + (way.Then is { } then ? DeadEndBackAlong + PassName(then) : way.WorkedLength > 0 ? DeadEndOverWorked : "");

    /// <summary>What a search for the way through the headland is made from, set by each cycle
    /// (<see cref="UpdateHeadlandWay"/>) and read only when a search starts (<see cref="PrepareHeadlandWay"/>).</summary>
    private readonly record struct HeadlandWayPrep(ConfigurationStore Config, Models.Track.Track? Track, int Pass,
        double Nudge, bool SameWay, Vec3 Pivot, List<Vec3>? HeadlandLine, Boundary? Boundary,
        YouTurnStateMachine.TickContext TickCtx);

    private HeadlandWayPrep _headlandWayPrep;

    /// <summary>
    /// The search's input for the end ahead (<see cref="HeadlandWayStep"/> asks for it only when a search
    /// starts, with the track, the headland line and the field there): the passes still to do, as the
    /// snake's tests and AutoSteer engaged in the headland judge them.
    /// </summary>
    private HeadlandWayInput? PrepareHeadlandWay()
    {
        var a = _headlandWayPrep;
        var snakeView = a.TickCtx with { IsSkipWorkedMode = true };
        var input = _youTurnStateMachine.PrepareHeadlandWay(a.Pivot, a.Pass, a.SameWay,
            (p, same) => EntryPassLine(a.Config, a.Track!, p, a.Nudge, same),
            (p, at) => _youTurnStateMachine.IsPassToJoin(in snakeView, a.Track!, p, a.Nudge, at),
            a.HeadlandLine!, a.Boundary!, HeadlandWayStep.SearchBudgetMs, out string why,
            _coverageMapService.DetectionBits(), // phase 2: the passes already worked, read by the search
            backAlong: !_youTurnStateMachine.OnPassDrivenBackAlong(a.Track, a.Pass)); // phase 2b, once
        if (input == null && why != YouTurnCreationService.HeadlandWayEndNotNear)
            _logger.LogDebug("[HeadlandWay] Nothing to look for at the end of pass {Pass}: {Why}", PassName(a.Pass), why);
        return input;
    }

    /// <summary>
    /// The way through the headland at a dead end (fork only, <see cref="HeadlandWayStep"/>): what the
    /// step sees this cycle, and what it does, taken on here. The way driven is the way onto a line
    /// (<see cref="_lineEntryPath"/>), for the tractor's own pass until it leaves it and then for the
    /// pass it leads to, driven the way the way enters it. Looked for only with AutoSteer on an open
    /// track with automatic U-turns, going forward, and no U-turn or other way onto a line planned,
    /// driven or offered.
    /// </summary>
    private HeadlandWayStep.Outcome UpdateHeadlandWay(in PipelineIntentBatch intents, ConfigurationStore config,
        bool autoSteerEngaged, bool youTurnEnabled, Models.Track.Track? track, ref int passNumber, double nudgeOffset,
        List<Vec3>? headlandLine, Boundary? boundary, bool otherGuidance, in YouTurnStateMachine.TickContext tickCtx,
        double e, double n, double headingRad, double speed)
    {
        var g = config.Guidance;
        // Fork Extras › The U-turn tab's extras, off: AutoSteer off at a dead end, as official.
        var mode = config.ForkExtras.IsOn(ForkExtra.UTurnExtras) ? g.DeadEndWay : DeadEndWayMode.Off;
        bool wanted = mode != DeadEndWayMode.Off && autoSteerEngaged && youTurnEnabled && !otherGuidance
            && track is { IsClosed: false } && track.Points.Count >= 2
            && headlandLine is { Count: >= 3 } && boundary?.OuterBoundary is { IsValid: true }
            && !_poseStep.IsReverse && _uTurnStep.TurnPath == null && !_uTurnStep.IsExecuting
            && _lineEntryPath == null && _lineEntryOffer == null && _sideStepPath == null;
        // What the way was found for: the rig, the turn's settings and the passes' spacing. The implement's whole
        // width too, which its ends are kept off the crop and the fence by: with the spacing alone, a width and
        // an overlap grown together left a way checked for a narrower implement driven on (Sourcery on fork #486).
        int settings = HashCode.Combine(
            Models.Tool.RigGeometry.Stamp(config.Vehicle, config.Tool), g.UTurnRadius, g.UTurnDistanceFromBoundary,
            HashCode.Combine(config.ActualToolWidth - config.Tool.Overlap, config.ActualToolWidth), g.LineEntryStraight,
            HashCode.Combine(g.GoAroundRadius, g.GoAroundMargin, config.Tool.MayPassOverLowObstacles,
                config.Vehicle.TrackWidth, config.Vehicle.Wheelbase, config.Vehicle.MinTurningRadius));
        bool sameWay = _guidance.Working.IsHeadingSameWay;
        var pivot = new Vec3(e, n, headingRad);
        var view = new HeadlandWayStep.View(mode, wanted, HeadlandWayInline, track, passNumber, nudgeOffset, sameWay,
            pivot, speed, headlandLine, boundary, settings, _lineEntryPath,
            _youTurnStateMachine.NoTurnAtThisEnd, _goAround.CurrentBlocked, _isPointCovered, _coverageMapService.WorkedGeneration);

        // What the search's input is made from, if one starts (PrepareHeadlandWay): kept in a field and read
        // by a delegate made once, so the cycle allocates no closure (Sourcery on fork #412).
        _headlandWayPrep = new HeadlandWayPrep(config, track, passNumber, nudgeOffset, sameWay, pivot, headlandLine,
            boundary, tickCtx);

        // An answer counts for the offer that was on the screen (the line-entry offer is never shown with it),
        // and not with a manual U-turn asked for in the same cycle: the operator's move, as for the S onto a
        // line (Sourcery on fork #412: a manual turn refused for want of room left the answer to start the way).
        bool? answer = _headlandWay.Offer != null && !intents.ManualYouTurn.HasValue ? intents.LineEntryAnswer : null;
        var outcome = _headlandWay.Tick(in view, _prepareHeadlandWay, answer);
        switch (outcome.Action)
        {
            case HeadlandWayStep.Action.Offered:
                _audioService.Play(SoundEffect.YouTurnApproach);
                break;
            case HeadlandWayStep.Action.Start:
            {
                var way = outcome.Way!;
                _lineEntryPath = way.Path;
                _lineEntryChosen = true; // whatever the line-entry mode: the way is the dead end's
                _lineEntryPass = passNumber;
                _lineEntryNudge = nudgeOffset;
                _lineEntryOffer = null;
                _guidance.ForgetSteering();
                _uTurnStep.DiscardPlanned();
                if (mode == DeadEndWayMode.Drive)
                {
                    _audioService.Play(SoundEffect.YouTurnApproach);
                    _guidance.TellPass(way.Then is { } then
                        ? $"No U-turn at this end: AutoSteer drives through the headland and back along pass {PassName(way.Pass)}, already worked, to turn onto pass {PassName(then)} at its far end"
                        : way.WorkedLength > 0
                        ? $"No U-turn at this end: AutoSteer drives through the headland and over passes already worked to pass {PassName(way.Pass)}"
                        : $"No U-turn at this end: AutoSteer drives through the headland to pass {PassName(way.Pass)}");
                }
                break;
            }
            case HeadlandWayStep.Action.SwitchPass:
            {
                // Off the tractor's pass: the way is the next pass's way in from here, as the way to
                // the start of a pass is (its pass, the side of the tool offset, its label).
                var way = outcome.Way!;
                _lineEntryPath = way.Path; // cut behind the tractor (HeadlandWayStep.CutBehind)
                _guidance.Working.HowManyPathsAway = way.Pass;
                _guidance.Working.IsHeadingSameWay = way.SameWay;
                passNumber = way.Pass;
                _lineEntryPass = way.Pass;
                _guidance.ForgetSteering();
                _uTurnStep.DiscardPlanned();
                // Back along a pass already worked (phase 2b): the U-turn at its far end goes onto the
                // pass still to do the way was found for.
                if (way.Then is { } then) _youTurnStateMachine.DriveBackAlong(track!, way.Pass, way.SameWay, then);
                break;
            }
            case HeadlandWayStep.Action.Trim:
                _lineEntryPath = outcome.Way!.Path; // the way cut behind the tractor, as it is driven
                break;
        }
        return outcome;
    }

    /// <summary>
    /// Plans the S onto the line when AutoSteer joins one sideways beside a hard fence (fork only:
    /// <see cref="SideStep"/>) and drops an S the line no longer matches. Not while the way to the
    /// start of the pass is driven or offered, in a U-turn, reversing or on contour. True when the
    /// tractor joined a line beside the fence and no S keeps the implement inside. Switched off on the
    /// Fork Extras page (only with AutoSteer off): no S, the line is joined as anywhere else, as official.
    /// </summary>
    private bool UpdateSideStep(in PipelineIntentBatch intents, ConfigurationStore config, bool autoSteerEngaged,
        bool joined, Models.Track.Track? track, int passNumber, double nudgeOffset, Boundary? boundary,
        List<Vec3>? headlandLine, bool youTurnEnabled, bool otherGuidance, double e, double n, double headingRad,
        double speed)
    {
        bool possible = autoSteerEngaged && !otherGuidance && track != null && track.Points.Count >= 2
            && !_poseStep.IsReverse && !_uTurnStep.IsExecuting && _lineEntryPath == null && _lineEntryOffer == null
            && boundary?.OuterBoundary is { IsHard: true, IsValid: true }
            && config.ForkExtras.IsOn(ForkExtra.SideStepBesideHardFence);

        // An S belongs to its line: dropped when the line changes or a manual U-turn is asked for.
        if (_sideStepPath != null && (!possible || !ReferenceEquals(track, _sideStepTrack)
                || passNumber != _sideStepPass || Math.Abs(nudgeOffset - _sideStepNudge) > 1e-6
                || intents.ManualYouTurn.HasValue))
            _sideStepPath = null;
        // A manual U-turn asked for in the same cycle as the join is the operator's move: no S.
        if (!possible || !joined || intents.ManualYouTurn.HasValue) return false;

        _sideStepPath = null;
        var plan = PlanSideStep(config, track!, passNumber, nudgeOffset, boundary!, headlandLine, youTurnEnabled,
            e, n, headingRad, speed);
        if (plan.Outcome == SideStepOutcome.Planned)
        {
            _sideStepPath = plan.Path;
            _sideStepPass = passNumber;
            _sideStepNudge = nudgeOffset;
            _sideStepTrack = track;
            _guidance.ForgetSteering();
            _uTurnStep.DiscardPlanned();
        }
        return plan.Outcome == SideStepOutcome.NoRoom;
    }

    private SideStepPlan PlanSideStep(ConfigurationStore config, Models.Track.Track track, int passNumber,
        double nudgeOffset, Boundary boundary, List<Vec3>? headlandLine, bool youTurnEnabled,
        double e, double n, double headingRad, double speed)
    {
        bool sameWay = GuidanceStep.IsHeadingSameWayOn(track, e, n, headingRad);
        IReadOnlyList<Vec3>? pass;
        if (track.IsClosed)
        {
            double width = config.ActualToolWidth - config.Tool.Overlap;
            double distAway = Models.Track.PassGeometry.Offset(track, passNumber, width, nudgeOffset,
                Models.Track.PassGeometry.ToolShift(config.Tool.Offset, sameWay));
            pass = Math.Abs(distAway) < 0.01
                ? CurveProcessing.ReferencePass(track.Points, closed: true).Points
                : _guidance.OffsetPasses.Get(track, distAway, config.Guidance.UTurnRadius).Points;
        }
        else
        {
            pass = EntryPassLine(config, track, passNumber, nudgeOffset, sameWay);
        }
        if (pass == null || pass.Count < 2) return SideStepPlan.NotNeeded;
        IReadOnlyList<Vec3> line = sameWay ? pass : Reversed(pass);

        var tool = config.Tool;
        // Along the tractor from the rear axle (+ ahead): a fixed implement's working point, a trailed
        // implement at the drawbar pin (RigGeometry, #547).
        double along = Models.Tool.RigGeometry.AttachX(config.Vehicle, tool);
        double reach = config.ActualToolWidth / 2 + Math.Abs(tool.Offset); // as the fence guard
        var obstacles = boundary.InnerBoundaries.Where(o => o is { IsValid: true, IsDriveThrough: false }).ToList();
        // On an open pass with U-turns the turn is planned only after the S: it must end in the
        // cultivated area with room before the headland.
        var cultivated = !track.IsClosed && youTurnEnabled && headlandLine is { Count: >= 3 } ? headlandLine : null;
        double minRadius = Math.Max(config.Guidance.UTurnRadius, config.Vehicle.MinTurningRadius);

        return SideStep.Plan(new Vec3(e, n, headingRad), speed, line, track.IsClosed, boundary.OuterBoundary!,
            obstacles, new SideStepTool(along, reach), minRadius, cultivated);

        static List<Vec3> Reversed(IReadOnlyList<Vec3> pts)
        {
            var r = new List<Vec3>(pts.Count);
            for (int i = pts.Count - 1; i >= 0; i--) r.Add(pts[i]);
            return r;
        }
    }

    /// <summary>Why AutoSteer went off before the fence on a line joined along the headland.</summary>
    internal const string HeadlandPassEndReason = "AutoSteer off: the fence is near ahead on this line. Turn by hand.";

    private static bool InHeadland(Boundary boundary, List<Vec3> headlandLine, double e, double n) =>
        boundary.OuterBoundary is { IsValid: true } outer && outer.IsPointInside(e, n)
        && !GeometryMath.IsPointInPolygon(headlandLine, e, n);

    private string? TakeLineEntryNotice()
    {
        var notice = _lineEntryNotice;
        _lineEntryNotice = null;
        return notice;
    }

    /// <summary>The lift byte for a tool at this pose (HeadlandStep), reversing as the cycle last saw it.</summary>
    private byte ComputeHydLiftState(Vec3 toolPosition, double toolHeading, double speed, List<Vec3>? headlandLine,
        Boundary? boundary, bool headlandOn)
        => _headlandStep.ComputeHydLiftState(toolPosition, toolHeading, speed, headlandLine, boundary, headlandOn, _poseStep.IsReverse);

    // Monotonic ms clock of the steering speed limits; tests substitute it (AutoSteerRules.NowMs).
    internal Func<long> NowMs { get => _autoSteerRules.NowMs; set => _autoSteerRules.NowMs = value; }
    /// <summary>Why AutoSteer won't steer with a dual heading that runs across the direction of
    /// travel (<see cref="IGpsHeadingFusionService.IsDualHeadingOffTravel"/>), for the toast.</summary>
    public static string DualHeadingOffTravelText(double offDeg) =>
        string.Format(System.Globalization.CultureInfo.InvariantCulture,
            "the dual antenna heading is {0:F0}° off the direction of travel: check its Heading offset (GPS tab)",
            double.IsFinite(offDeg) ? offDeg : 90);

    /// <summary>What the operator is told when the RTK hold starts, ends at its limit, or lets go
    /// (fork only); null when there is nothing worth a message.</summary>
    internal static string? RtkHoldNotice(RtkLossHold.Step held, double offsetM)
    {
        var inv = System.Globalization.CultureInfo.InvariantCulture;
        int limitMin = (int)Math.Round(RtkLossHold.HoldLimitS / 60);
        return held.What switch
        {
            RtkLossHold.Change.Held when held.StepM >= 0.05 => string.Format(inv,
                "RTK lost: the {0:0.0} m jump of the position is taken out and the line held for up to {1} min", held.StepM, limitMin),
            RtkLossHold.Change.LimitReached => string.Format(inv,
                "RTK lost for {0} min: the line now goes over to the receiver's position, slowly", limitMin),
            RtkLossHold.Change.Back when offsetM >= 0.05 => string.Format(inv,
                "RTK back: the line moves the {0:0.0} m it was held to the true position, slowly", offsetM),
            _ => null,
        };
    }

}
