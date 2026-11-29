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

    // Re-anchor the temporary first-fix LocalPlane when the live GPS jumps
    // farther than this from the existing origin (no field loaded). The
    // flat-earth approximation gets noisy at very large local-plane offsets
    // and the camera/render math goes weird, so silently re-anchor.
    private const double TempOriginReinitDistanceM = 50_000.0;

    // An obstacle chosen as U-turn this far ahead (plus ObstacleStopSeconds of travel) with no
    // turn planned before it takes AutoSteer off.
    private const double ObstacleStopDistance = 10.0;
    private const double ObstacleStopSeconds = 2.0;
    // Heading into a Go around obstacle counts only this far off the steered line (5b'').
    private const double GoAroundOffLine = 1.5;

    // Surface a "GPS far from field" warning when the live GPS reports a
    // position farther than this from the loaded field's origin. Autosteer
    // is dropped immediately as a safety measure on the UI thread.
    private const double FieldOriginWarnDistanceM = 10_000.0;

    // ── Dependencies ────────────────────────────────────────────────────
    private readonly IGpsService _gpsService;
    private readonly IToolPositionService _toolPositionService;
    private readonly ITrackGuidanceService _trackGuidanceService;
    private readonly ISectionControlService _sectionControlService;
    private readonly ICoverageMapService _coverageMapService;
    // The coverage test the U-turn planner reads worked passes from; one delegate, not one per cycle.
    private readonly Func<double, double, bool> _isPointCovered;
    private readonly IAutoSteerService _autoSteerService;
    private readonly YouTurnGuidanceService _youTurnGuidanceService;
    private readonly YouTurnStateMachine _youTurnStateMachine;
    private readonly IAudioService _audioService;
    private readonly IPipelineIntents _intents;
    private readonly IGpsHeadingFusionService _headingFusion;
    private LocalPlane? _headingPlane; // plane the heading's stored fixes are in
    private bool _isReverse;           // this cycle's reverse detection (#125)
    private double _sentenceHeading;   // heading field of this cycle's sentence, before fusion
    private double _roll;              // filtered roll, degrees (#110)
    private double _lastCrossTrackError; // last cycle's XTE, for the look-ahead (#110)
    // Contour (#110): owned by the cycle, guarded by _contourLock (the UI thread
    // toggles/locks/loads/resets).
    private readonly ContourGuidance _contour = new();
    private readonly object _contourLock = new();
    private bool _contourOn;
    private Vec2? _lastContourPos; // AgOpenGPS prevContourPos
    private int _contourLineVersion = -1;           // display track cache
    private Models.Track.Track? _contourDisplayTrack;
    private (int strip, int count) _contourRefKey = (-1, 0);
    private IReadOnlyList<Vec3>? _contourRefShown;
    private bool _contourLockedShown, _contourHasPending;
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

    // Cached offset-display-track. UpdateDisplayTrack used to allocate a fresh
    // Models.Track.Track every GPS cycle while shifted off pass 0; the
    // ReferenceEquals gate in MainViewModel.ApplyResults then fired on every
    // cycle, defeating the VBO-rebuild gate downstream and re-uploading
    // boundary/track buffers at GPS rate. PERF-05 #403 sub-finding #5.
    // Cache key: (source track ref, its points list and count, distAway, turn radius). All must
    // match to reuse: a track whose points were replaced (extend A/B, Ref Nudge) keeps its object.
    private Models.Track.Track? _cachedOffsetTrack;
    private Models.Track.Track? _cachedOffsetSourceTrack;
    private List<Vec3>? _cachedOffsetSourcePoints;
    private int _cachedOffsetSourceCount;
    private double _cachedOffsetDistAway;
    private double _cachedOffsetTurnRadius;
    private readonly OffsetPassCache _offsetPasses = new();

    // Going round obstacles chosen as Go around: the pass bent round them (GoAroundPasses, shared
    // with the U-turn planner), for the line steered and the line shown. The bend steered last
    // cycle (a new one re-finds the nearest point), the bend shown with its track (kept so the
    // display gate sees the same object), and the obstacles last reported as having no room.
    private readonly Track.GoAroundPasses _goAround;
    /// <summary>The bent passes and pins steered by: the U-turn planner's own object (for tests).</summary>
    internal Track.GoAroundPasses GoAround => _goAround;
    private List<Vec3>? _lastSteerBend;

    // The line AutoSteer steered last cycle when it was not the plain pass (bent round Go around
    // obstacles, moved for a front implement), with the pass it was made for: the guards that walk
    // the line ahead run before this cycle's guidance, and walk it only for the same pass
    // (SteeredLineNow). Cycle-owned. Fork only.
    private (Models.Track.Track? Track, List<Vec3>? TrackPoints, double DistAway, List<Vec3>? Points) _lastSteered;
    private List<Vec3>? _shownBendPoints;
    private Models.Track.Track? _shownBendTrack;
    private bool _shownBendWholeLap;
    private string? _blockedNoticeKey;
    private string? _obstacleNotice;
    // The warning to slow down before a Go around bend (fork only), and what it said this cycle.
    private readonly GoAroundSpeedWarning _goAroundSpeed = new();
    private string? _goAroundSpeedNotice;
    // The pivot's distance from the line last cycle: the line steered with AutoSteer on, else the line shown.
    private double _lastLineXte;
    // Phase D D3: passNumber / nudgeOffset live on _guidanceWorking as the single
    // source of truth. The separate _passNumber / _nudgeOffset fields used to be
    // pushed here by SetActiveTrack; that path now writes directly to the
    // working state (still UI-thread under lock — retires fully in D4/D5/D6
    // when snap / nudge / set-active-track all become intents).

    private bool _youTurnEnabled;
    // Cycle-thread copy of the toggle from the previous cycle, to clear a turn
    // only on the on→off edge.
    private bool _youTurnWasEnabled;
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

    // Synthetic headland for the no-headland-but-has-boundary workflow.
    // Computed once per (boundary, UTurnRadius, UTurnDistanceFromBoundary)
    // tuple by insetting the outer boundary so an auto-uturn arc's apex
    // sits inside the outer boundary. Only consulted by ProcessCycle (worker
    // thread) so no lock is needed on the cache itself.
    private readonly PolygonOffsetService _syntheticHeadlandOffset = new();
    private List<Vec3>? _syntheticHeadlandLine;
    private Boundary? _syntheticHeadlandSourceBoundary;
    private double _syntheticHeadlandConfigKey;
    private double _syntheticHeadlandInsetUsed;

    // One-shot latch so the field-far warning fires once per loaded field.
    // SetHasActiveField clears it on the false->true transition (new field
    // opened) so the next field gets a fresh chance to warn.
    private bool _farFromFieldWarned;

    // ── Pipeline-owned guidance state (only touched on background thread) ─
    private Models.Track.TrackGuidanceState? _trackGuidanceState;
    // Previous along-track travel direction; a change forces a global nearest
    // re-acquire so a stranded local index can recover (#422).
    private bool _lastHeadingSameWay = true;
    private double _simulatorSteerAngle;

    // Phase E: cycle-local cache of a LocalPlane auto-created from the first
    // GPS fix. The cycle uses this for coord conversion in the same tick it
    // emits it on GpsCycleResult.FirstFixLocalPlane; ApplyGpsCycleResult then
    // commits it to State.Field.LocalPlane on the UI thread, which pushes it back
    // here through SetLocalPlane. Once the UI commit catches up (next cycle we see
    // _committedLocalPlane match _cycleLocalPlane), we drop our reference.
    private LocalPlane? _cycleLocalPlane;

    // ── YouTurn + Guidance working state (Phase C) ──────────────────────
    // POCOs mirroring State.YouTurn and the subset of State.Guidance that
    // the YouTurn state machine reads/writes. Single-writer contract —
    // only mutated on the cycle worker thread, via state-machine Tick /
    // TriggerManual / ClearState. ApplyGpsCycleResult mirrors back to the
    // observable State.* on the UI thread.
    private readonly YouTurnWorkingState _youTurn = new();
    private Models.Track.Track? _youTurnTrack; // the track _youTurn was planned on
    private List<Vec3>? _youTurnTrackPoints; // its points then: a moved line is a new set of passes
    private double _youTurnPassSpacing;      // width less overlap then: another spacing is a new set too
    private double _youTurnToolReach;        // the implement's reach to the side then (YouTurnCreationService.HardReach)
    private double _youTurnFrontReach;       // what turns were planned for then: a front implement's reach, 0 the pivot (FrontToolPlanFor)
    private int _youTurnTrailedSwing;        // and whether their exit was swung wide for a trailed implement, and for which (TrailedSwingStamp)
    private readonly GuidanceWorkingState _guidanceWorking = new();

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

    /// <summary>AutoSteer off when it joins a line beside a hard fence and no S onto it keeps the implement inside.</summary>
    public const string SideStepNoRoomReason =
        "AutoSteer off: no room to move onto this line here without the implement crossing the fence. Move over by hand.";

    /// <summary>Why AutoSteer went off with the tractor outside a hard fence on a line that stays outside.</summary>
    internal const string OutsideFenceReason =
        "AutoSteer off: the tractor is outside the field and the line does not lead into it. Drive into the field by hand.";

    /// <summary>How far outside a hard fence the pivot and the implement must both be before
    /// <see cref="OutsideFenceReason"/> is looked at: driving along the fence a little over it is not outside.</summary>
    internal const double OutsideFenceMargin = 1.0;

    // ── Headland proximity ──────────────────────────────────────────────
    private readonly HeadlandDetectionService _headlandDetector = new();
    private readonly PolygonIndexCache _headlandIndex = new(); // the hydraulic lift's test
    private readonly PolygonIndexCache _turnLineIndex = new(); // the out-of-bounds test's turn area

    // Out of bounds (#494): the pivot outside the field. Kept between cycles: during a U-turn
    // outside the turn area it holds its last value, as AgOpenGPS's mc.isOutOfBounds does.
    private bool _isOutOfBounds;

    // End of a pass with no U-turn at a hard boundary (fork only): armed while the pivot is in the
    // cultivated area, looked at once as it gets HeadlandEntryCheckAfter metres into the headland.
    private bool _headlandEntryArmed;
    private Vec2? _headlandEntryAt;
    // A turn was planned or driven since the entry: the end is looked at when that turn is gone
    // and no other has taken its place for HeadlandEntryTurnWait cycles.
    private bool _headlandEntryTurnSeen;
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

    // ── RTK quality tracking ────────────────────────────────────────────
    private int _previousFixQuality;

    // Hold the line when RTK is lost (fork only): the receiver's step taken out, cycle-owned.
    private readonly RtkLossHold _rtkHold = new();
    private bool _rtkHoldSimulator;

    // ── Curve limit warning throttling ──────────────────────────────────
    private DateTime _lastCurveLimitWarning = DateTime.MinValue;
    private double? _lastHeadlandDistance;
    private bool _lastHeadlandWarning;
    private int _lastWarnedPathsAway = int.MinValue;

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
        _trackGuidanceService = trackGuidanceService;
        _sectionControlService = sectionControlService;
        _coverageMapService = coverageMapService;
        _isPointCovered = coverageMapService.IsPointCovered;
        _autoSteerService = autoSteerService;
        _youTurnGuidanceService = youTurnGuidanceService;
        _youTurnStateMachine = youTurnStateMachine;
        _audioService = audioService;
        _intents = intents;
        _headingFusion = headingFusion;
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
            _activeTrack = track;
            // The pass, the nudge and the guidance's memory are the cycle's: it takes them at its
            // next start (TakeHostChanges), so a cycle under way finishes on the track it began.
            _pendingTrack = (passNumber, nudgeOffset);
        }
    }

    // What the host loop changed in the cycle's own state, taken by the next cycle at its start.
    // Under _stateLock.
    private (int PassNumber, double NudgeOffset)? _pendingTrack;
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
            _guidanceWorking.HowManyPathsAway = t.PassNumber;
            _guidanceWorking.NudgeOffset = t.NudgeOffset;
            // Reset guidance state when track changes so we do a global search
            _trackGuidanceState = null;
            _lastCrossTrackError = 0; // a new line has no previous XTE for the look-ahead (#110)
            _pendingTrack = null;
        }
        if (_steeringResetPending)
        {
            _trackGuidanceState = null;
            _steeringResetPending = false;
        }
        if (_fieldOpenedPending)
        {
            _farFromFieldWarned = false;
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

    public void SetContourMode(bool on)
    {
        lock (_contourLock)
        {
            _contourOn = on;
            _contour.ClearReference(); // also unlocks
        }
    }

    public bool ToggleContourLock()
    {
        lock (_contourLock) return _contourOn && _contour.SetLockToLine();
    }

    public void LoadContours(IEnumerable<List<Vec3>> strips)
    {
        lock (_contourLock) { _contour.Load(strips); _lastContourPos = null; }
    }

    public void ResetContours()
    {
        lock (_contourLock) { _contour.Reset(); _lastContourPos = null; }
    }

    public List<List<Vec3>> TakeContoursToSave()
    {
        lock (_contourLock)
        {
            var list = new List<List<Vec3>>(_contour.PendingSave);
            _contour.PendingSave.Clear();
            return list;
        }
    }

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

    // A tuning run's gains (Steer Response, Stanley); null = the settings'. One reference,
    // swapped whole, read once per use: no lock on the cycle.
    private volatile Models.Pipeline.GuidanceGainsOverride? _gainsOverride;

    /// <inheritdoc />
    public void SetGuidanceGainsOverride(Models.Pipeline.GuidanceGainsOverride? gains) => _gainsOverride = gains;

    // Read by the line's guidance only. A turn, the way onto a pass and contour steer with the
    // operator's own values: the run ends when one starts, but it hears of it a cycle later.
    private double LookAheadHold => _gainsOverride?.LookAheadHold ?? _configStore.Guidance.GoalPointLookAheadHold;
    private double StanleyDistanceGain => _gainsOverride?.StanleyDistanceGain ?? _configStore.Guidance.StanleyDistanceErrorGain;
    private double StanleyHeadingGain => _gainsOverride?.StanleyHeadingGain ?? _configStore.Guidance.StanleyHeadingErrorGain;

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
    public double SimulatorSteerAngle => Volatile.Read(ref _simulatorSteerAngle);

    // ══════════════════════════════════════════════════════════════════════
    // GPS event handler
    // ══════════════════════════════════════════════════════════════════════

    /// <summary>
    /// When true, ProcessCycle runs synchronously on the calling thread instead
    /// of Task.Run. Eliminates async timing issues in tests: every GPS frame
    /// produces its result before the next frame is sent.
    /// </summary>
    public bool SynchronousMode { get; set; }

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

    private void ProcessCycle(GpsData data, bool live = false)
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
        lock (_stateLock) TakeHostChanges();

        // Stage 1: Drain intents — see Plans/threading_model.svg cycle worker lane.
        // Phase C consumes ManualYouTurn + ClearYouTurn here; Phase D extends
        // with Guidance writers (snap in D4, nudge in D5). Clear runs before
        // any state-machine call this cycle so a clear + manual pair resolves
        // cleanly (clear first, then manual triggers a fresh turn from the
        // empty state). Snap applies to HowManyPathsAway before the display-
        // track computation so this cycle's visuals reflect the new pass.
        var intents = _intents.Drain();
        if (intents.ClearYouTurn)
            YouTurnStateMachine.ClearState(_youTurn);
        // #50. A snap mid-turn is IGNORED entirely: applying it would shift the
        // displayed track (HowManyPathsAway) while the tractor is committed to the
        // executing arc's already-computed target — so it lands on the OLD pass and
        // then laterally seeks across to the just-snapped one (operator-confirmed as
        // the confusing behavior). The arc can't be safely re-planned mid-swing, so
        // we drop the snap outright; the client also hints "finish the turn first".
        // The armed-but-not-executing case still re-plans cleanly below (#408).
        if (intents.GuidanceSnap.HasValue && !_youTurn.IsExecuting)
        {
            // Phase D D4. IsHeadingSameWay is the cycle's view of whether the
            // tractor is aligned with the track direction. Snap "left" from
            // the driver's perspective means "decrement pass number when
            // aligned, increment when reversed" — matches AgOpenGPS.
            int delta = intents.GuidanceSnap.Value
                ? (_guidanceWorking.IsHeadingSameWay ? -1 : 1)
                : (_guidanceWorking.IsHeadingSameWay ? 1 : -1);
            // Not onto a pass wholly outside a hard outer boundary (HardFencePasses; fork only).
            Models.Track.Track? snapTrack;
            Boundary? snapBoundary;
            lock (_stateLock) { snapTrack = _activeTrack; snapBoundary = _boundary; }
            int from = _guidanceWorking.HowManyPathsAway, to = from + delta;
            string side = intents.GuidanceSnap.Value ? "left" : "right";
            if (snapTrack != null && PassOutsideHardFence(snapTrack, to, _guidanceWorking.NudgeOffset, snapBoundary))
            {
                _passNotice = $"Pass {PassName(to)} is outside the hard boundary: the line stays on pass {PassName(from)}";
                _logger.LogInformation("[Guidance] Lateral move {Side} refused: pass {To} is outside the hard boundary, staying on pass {From}",
                    side, PassName(to), PassName(from));
            }
            else
            {
                _guidanceWorking.HowManyPathsAway = to;
                // Told and logged (fork only): the line moves a whole pass with no turn, and a tap on
                // the lateral button is easy to miss. A report of the line jumping to the next pass
                // with the tractor standing still had nothing in its log to show what moved it.
                _passNotice = $"Line moved one pass {side}: now on pass {PassName(to)}";
                _logger.LogInformation("[Guidance] Lateral move {Side}: pass {From} -> {To}", side, PassName(from), PassName(to));
            }
            // The nudge stays: a lateral move is a pass, not a reset (AgOpenGPS BuildManualYouLateral).
            _trackGuidanceState = null;

            // #408. If a u-turn is plotted but not yet executing, drop it
            // so the state machine re-arms for the new pass direction on
            // the next tick. Without this the tractor enters the already-
            // armed arc and lands on the *old* NextTrack (the original
            // exit pass) instead of replanning for the just-snapped pass.
            // Mirrors the direction-override re-arm in YouTurnStateMachine.
            YouTurnStateMachine.DiscardPlannedTurn(_youTurn);
        }
        else if (intents.GuidanceSnap.HasValue)
        {
            _passNotice = "Finish the U-turn first: the line does not move a pass during a turn";
            _logger.LogInformation("[Guidance] Lateral move {Side} ignored: a U-turn is being driven",
                intents.GuidanceSnap.Value ? "left" : "right");
        }
        // Phase D D5. Nudge accumulates (multiple clicks between drains sum).
        // Heading-same-way flips the sign so "left" always means left from the
        // driver's seat regardless of track direction. Reset wins if both
        // arrive in the same tick. A planned turn was built for the old line, so it is
        // dropped and re-planned (AgOpenGPS RebuildAfterNudge, #1173); like a snap (#50),
        // a turn already being driven is left alone.
        if (intents.GuidanceNudgeMeters != 0)
        {
            double adjusted = _guidanceWorking.IsHeadingSameWay
                ? intents.GuidanceNudgeMeters
                : -intents.GuidanceNudgeMeters;
            _guidanceWorking.NudgeOffset += adjusted;
            _trackGuidanceState = null;
            if (!_youTurn.IsExecuting) YouTurnStateMachine.DiscardPlannedTurn(_youTurn);
        }
        if (intents.GuidanceResetNudge)
        {
            _guidanceWorking.NudgeOffset = 0;
            _trackGuidanceState = null;
            if (!_youTurn.IsExecuting) YouTurnStateMachine.DiscardPlannedTurn(_youTurn);
        }

        // Stage 2: Fix-quality status. The validator labels the fix; it does not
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

        // ── Snapshot operational state under lock ────────────────────────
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
            _guidanceWorking.ActiveTrack = track;
            // Phase D D3: pass number / nudge offset live on _guidanceWorking as
            // the single source of truth. Still read under lock here because
            // SetActiveTrack (UI-thread) writes them under the same lock.
            passNumber = _guidanceWorking.HowManyPathsAway;
            nudgeOffset = _guidanceWorking.NudgeOffset;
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

        // Another track (or none: the field closed). The turn, the pass it lands on and the snake
        // order were the old track's; kept, they started a turn mid-field on the new one and
        // landed on the old pass number. AgOpenGPS resets the U-turn on a track change
        // (FormBuildTracks: yt.ResetYouTurn).
        double passSpacing = _configStore.ActualToolWidth - _configStore.Tool.Overlap;
        double toolReach = YouTurnCreationService.HardReach(_configStore);
        double frontReach = YouTurnCreationService.FrontToolPlanFor(_configStore).Reach;
        int trailedSwing = YouTurnCreationService.TrailedSwingStamp(_configStore);
        if (!ReferenceEquals(track, _youTurnTrack))
        {
            _youTurnTrack = track;
            _youTurnTrackPoints = track?.Points;
            _youTurnPassSpacing = passSpacing;
            _youTurnToolReach = toolReach;
            _youTurnFrontReach = frontReach;
            _youTurnTrailedSwing = trailedSwing;
            _youTurnStateMachine.ForgetTrack(_youTurn);
        }
        else if (track != null
            && (!ReferenceEquals(track.Points, _youTurnTrackPoints) || Math.Abs(passSpacing - _youTurnPassSpacing) > 1e-6))
        {
            // (With no track there are no passes to forget: the spacing is first noted with a track.)
            // The same track with its line moved (Reference Line Nudge, a trimmed end), or with
            // its passes laid at another spacing (the implement's width or the overlap changed):
            // pass N is another strip of ground now, so what was found out about each pass (worked,
            // open at this end, an end with no turn) and the snake order go, and a turn planned but
            // not yet driven is planned again. Kept, the snake turned past the clean passes of the
            // moved line (Tapada da Casa). Fork only.
            _youTurnTrackPoints = track?.Points;
            _youTurnPassSpacing = passSpacing;
            _youTurnToolReach = toolReach;
            _youTurnFrontReach = frontReach;
            _youTurnTrailedSwing = trailedSwing;
            _youTurnStateMachine.ForgetPassStatus(_youTurn);
        }
        else if (track != null && (Math.Abs(toolReach - _youTurnToolReach) > 1e-6 || Math.Abs(frontReach - _youTurnFrontReach) > 1e-6
            || trailedSwing != _youTurnTrailedSwing))
        {
            // The passes are where they were (the same spacing), but the implement reaches
            // further to one side or less far: its offset changed, or its width and the overlap
            // by the same amount. A turn planned but not yet driven was kept clear of a hard
            // fence or a hard obstacle by the old reach, so it is planned again; the order and
            // what was found about each pass still hold. The same when turns are planned for
            // another point of the rig: the pivot, or a front implement's centre (its reach ahead
            // changed, or the operator's choice), and when their exit is swung wide for a trailed
            // implement or no longer, or for one of other lengths. Fork only.
            _youTurnToolReach = toolReach;
            _youTurnFrontReach = frontReach;
            _youTurnTrailedSwing = trailedSwing;
            if (!_youTurn.IsExecuting) YouTurnStateMachine.DiscardPlannedTurn(_youTurn);
        }

        if (resetSnake)
        {
            // Rebuilt by the state machine on the next turn (HandleSnakeCreation).
            _youTurn.SnakeSequence = null;
            _youTurn.SnakeIndex = -1;
            // A planned turn aims at the pass the old skip chose: drop it so the next tick
            // plans for the new one (AgOpenGPS cboxpRowWidth: ResetCreatedYouTurn unless
            // triggered, #410). A turn already being driven is left alone.
            if (!_youTurn.IsExecuting) YouTurnStateMachine.DiscardPlannedTurn(_youTurn);
        }

        // Boundary-follow curve (NoPassOffset): only SUPPRESS the free-drive nearest-pass snap
        // (below) so it stays where you put it — it starts on the boundary (pass 0, seeded from
        // NudgeDistance) instead of jumping to the pass nearest a parked tractor. Laterals,
        // nudges and U-turns still change the pass normally; we don't pin it here.
        bool noPassOffset = track != null && track.NoPassOffset;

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
            var synth = GetOrComputeSyntheticHeadland(boundary);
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
        List<Vec3>? turnLine = headlandLine;
        if (boundary?.OuterBoundary != null && boundary.OuterBoundary.IsValid)
        {
            var tl = GetOrComputeSyntheticHeadland(boundary);
            if (tl.Line != null && tl.Line.Count >= 3) turnLine = tl.Line;
        }
        var workHeadland = headlandOn && _headlandLine != null && _headlandLine.Count >= 3 ? _headlandLine : null;

        // YouTurn working state is cycle-owned — no cross-thread writers.
        // TriggerManual (manual U-turn) and ClearState (field close / track
        // deselect) run on the cycle thread via intents drained above.
        // Mirror the user's YouTurn-enabled toggle into the cycle-owned working
        // state so the YouTurnSnapshot.IsEnabled flag (and therefore
        // State.YouTurn.IsEnabled, used by the distance-to-trigger widget's
        // visibility predicate) tracks the toggle. Without this the snapshot
        // always reports IsEnabled=false because nothing else writes the
        // working-state flag, hiding the distance widget on every cycle.
        _youTurn.IsEnabled = youTurnEnabled;

        // Mirror the UI's direction override (one-shot) into the cycle's
        // working state. Only overwrite when the UI posted a new value —
        // otherwise an unconsumed override (set on a prior cycle, not yet
        // consumed because the tractor isn't in turn-creation range) survives.
        if (nextUTurnDirectionOverride.HasValue)
            _youTurn.NextUTurnDirectionLeftOverride = nextUTurnDirectionOverride;
        bool isYouTurnTriggered = _youTurn.IsTriggered;
        bool isInYouTurn = _youTurn.IsExecuting;
        List<Vec3>? youTurnPath = _youTurn.TurnPath;
        bool contourOn;
        lock (_contourLock) contourOn = _contourOn;
        _guidanceWorking.IsContourMode = contourOn;
        var recordedPath = contourOn ? null : Volatile.Read(ref _recordedPath);

        var pos = data.CurrentPosition;
        bool hasTrack = track != null && track.Points.Count >= 2;

        // ── (1) Coordinate conversion for real GPS path ─────────────────
        double posEasting = pos.Easting;
        double posNorthing = pos.Northing;

        // Phase E: if a UI-committed LocalPlane already exists (user opened a
        // field, or we auto-created one on a previous cycle and ApplyGpsCycleResult
        // has since committed it and pushed it back through SetLocalPlane), drop our
        // cycle-local cache — the committed instance is now the authoritative one.
        if (_cycleLocalPlane != null && ReferenceEquals(committedLocalPlane, _cycleLocalPlane))
            _cycleLocalPlane = null;

        LocalPlane? firstFixLocalPlane = null;
        if (Math.Abs(posEasting) < 0.001 && Math.Abs(posNorthing) < 0.001
            && data.FixQuality > 0)
        {
            // Auto-create local plane from first GPS fix if none exists.
            // Cycle-local cache so we don't cross-thread-write an ObservableObject;
            // the UI thread commits it via ApplyGpsCycleResult.
            var localPlane = committedLocalPlane ?? _cycleLocalPlane;
            if (localPlane == null)
            {
                localPlane = new LocalPlane(
                    new Wgs84(pos.Latitude, pos.Longitude),
                    new SharedFieldProperties());
                _cycleLocalPlane = localPlane;
                firstFixLocalPlane = localPlane; // emit to UI this cycle
            }

            var geoCoord = localPlane.ConvertWgs84ToGeoCoord(
                new Wgs84(pos.Latitude, pos.Longitude));
            posEasting = geoCoord.Easting;
            posNorthing = geoCoord.Northing;
        }

        // Origin guard: if the live GPS source has drifted very far from the
        // current LocalPlane origin, either silently re-anchor (no field) or
        // surface a warning (field loaded). Skip when only the cycle-local
        // cache exists — that means we just bootstrapped the plane this tick.
        LocalPlane? replacementLocalPlane = null;
        double replacementDistanceKm = 0.0;
        FarFromFieldWarning? farFromFieldWarning = null;
        if (committedLocalPlane != null && data.FixQuality > 0)
        {
            var converted = committedLocalPlane.ConvertWgs84ToGeoCoord(
                new Wgs84(pos.Latitude, pos.Longitude));
            double distFromOrigin = Math.Sqrt(
                converted.Easting * converted.Easting +
                converted.Northing * converted.Northing);

            if (!hasActiveField && distFromOrigin > TempOriginReinitDistanceM)
            {
                var newPlane = new LocalPlane(
                    new Wgs84(pos.Latitude, pos.Longitude),
                    new SharedFieldProperties());
                _cycleLocalPlane = newPlane;
                replacementLocalPlane = newPlane;
                replacementDistanceKm = distFromOrigin / 1000.0;
                posEasting = 0;
                posNorthing = 0;
            }
            else if (hasActiveField
                     && distFromOrigin > FieldOriginWarnDistanceM
                     && !_farFromFieldWarned)
            {
                farFromFieldWarning = new FarFromFieldWarning(
                    distFromOrigin, pos.Latitude, pos.Longitude);
                _farFromFieldWarned = true;
            }
        }

        // Stored fixes are in local-plane metres: when the plane changes (field
        // opened/closed, re-anchor) the old ones are in another frame (#112).
        var headingPlane = replacementLocalPlane ?? committedLocalPlane ?? _cycleLocalPlane;
        if (!ReferenceEquals(headingPlane, _headingPlane))
        {
            _headingFusion.Reset();
            _rtkHold.Reset();
            _headingPlane = headingPlane;
        }

        // ── Hold the line when RTK is lost (fork only) ──────────────────
        // The step the receiver's position makes when it leaves RTK fixed (no corrections in a
        // valley) is taken out here, before the heading and everything after it, so neither the
        // heading nor AutoSteer sees a jump; it goes out gently when RTK fixed is back.
        if (simulatorEnabled != _rtkHoldSimulator)
        {
            _rtkHold.Reset(); // another position source
            _rtkHoldSimulator = simulatorEnabled;
        }
        string? rtkHoldNotice = null;
        if (data.FixQuality > 0)
        {
            var clock = Clock.Current;
            var held = _rtkHold.Update(data.FixQuality, posEasting, posNorthing,
                clock.GetTimestamp() / (double)clock.Frequency,
                _configStore.Connections.RtkHold && !simulatorEnabled);
            rtkHoldNotice = RtkHoldNotice(held, _rtkHold.OffsetM);
            if (held.What == RtkLossHold.Change.LimitReached && _configStore.Connections.RtkLostAlarm)
                _audioService.Play(SoundEffect.RtkLost);
            posEasting += _rtkHold.OffsetE;
            posNorthing += _rtkHold.OffsetN;
        }

        // Stage 3 (Phase B C2): Heading fusion. Replaces the raw NMEA heading
        // with the dual-antenna-aware / fix-to-fix / IMU-blended value.
        // Receives real local easting/northing — see TMP-009 in the parking lot.
        _sentenceHeading = pos.Heading;
        double fusedHeading = _headingFusion.FuseHeading(
            pos.Heading, data.ImuHeading, data.ImuValid,
            pos.Speed, posEasting, posNorthing, data.HasDualHeading);
        _headingFusion.UpdateDualHeadingWarning(data.FixQuality);
        pos = pos with { Heading = fusedHeading };
        // A sideways position jump (the receiver changed its solution): the heading was kept
        // across it; say so, since AutoSteer now follows a position that moved.
        string? jumpNotice = null;
        if (_headingFusion.JumpCount != _lastJumpCount)
        {
            _lastJumpCount = _headingFusion.JumpCount;
            jumpNotice = string.Format(System.Globalization.CultureInfo.InvariantCulture,
                "GPS position jumped {0:F1} m sideways (the receiver changed its solution): heading kept, AutoSteer follows the new position",
                _headingFusion.LastJumpM);
        }
        // Reverse (#125): guidance, U-turn and hydraulic lift need to know, and the
        // heading above already faces the way the vehicle points.
        _isReverse = _headingFusion.IsReverse;
        _guidanceWorking.IsReverse = _isReverse;
        _autoSteerService.SetReverse(_isReverse); // deadzone is off in reverse (#110)
        _sectionControlService.IsReversing = _isReverse; // Auto sections off in reverse (#173)

        // Roll filter (AgOpenGPS ahrs.rollFilter: roll = roll × f + new × (1 − f)). AgOpenGPS
        // smooths the steer module's IMU roll; AgOpenWeb's roll comes with the GPS
        // sentence, so it's filtered here (#110). 0 = no filtering (the default).
        double rollFilter = Math.Clamp(_configStore.Ahrs.RollFilter, 0, 0.99);
        _roll = _roll * rollFilter + data.ImuRoll * (1 - rollFilter);

        // Antenna in local metres (AgOpenGPS pn.fix): contour Pure Pursuit measures its
        // distance from the line here (#110).
        double antennaE = posEasting + driftE, antennaN = posNorthing + driftN;

        // ── (1b) Antenna-to-pivot transform in local coordinates ────────
        // Single source of truth for the antenna-to-pivot transform. Runs
        // here on local-plane (E, N) so the math is consistent regardless
        // of how the GPS data arrived (real NMEA, simulator, replay).
        AntennaToPivotTransform.Apply(
            ref posEasting,
            ref posNorthing,
            pos.Heading * Math.PI / 180.0,
            _configStore.Vehicle,
            _roll);

        // ── (2) Apply drift compensation ────────────────────────────────
        double driftedEasting = posEasting + driftE;
        double driftedNorthing = posNorthing + driftN;
        double headingRad = pos.Heading * Math.PI / 180.0;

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
                ? _roll * Math.PI / 180.0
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

        // ── (2c) Joining a new line at the start of the pass (fork only) ──
        // AutoSteer engaged, the line moved a pass, or another track chosen, with the tractor in the
        // headland: by GuidanceConfig.LineEntryMode the way through the headland to the start of
        // the pass is driven, or offered with a sound (the nearest point is steered meanwhile).
        bool joinedNewLine = UpdateLineEntry(in intents, config, autoSteerEngaged, track, passNumber, nudgeOffset,
            headlandLine, boundary, contourOn || recordedPath != null, isSkipWorkedMode,
            driftedEasting, driftedNorthing, headingRad, turnLine, workHeadland);
        // AutoSteer may have chosen the pass to join (the nearest one still to do).
        passNumber = _guidanceWorking.HowManyPathsAway;

        // ── (2d) Stepping onto a line beside a hard fence (fork only) ──
        // AutoSteer joining a line sideways with the implement near a hard fence: the way onto it
        // is an S that keeps the implement inside (SideStep). No S fits: AutoSteer off below (5b'''').
        bool sideStepNoRoom = UpdateSideStep(in intents, config, autoSteerEngaged, joinedNewLine, track, passNumber,
            nudgeOffset, boundary, headlandLine, youTurnEnabled, contourOn || recordedPath != null,
            driftedEasting, driftedNorthing, headingRad, pos.Speed);

        // ── Phase C C4/C6: YouTurn state machine on the cycle worker ───
        // Two entry points, both running here on the background thread
        // against the cycle-owned _youTurn / _guidanceWorking POCOs:
        //   • Manual trigger via intent (C6 — drained above).
        //   • Auto tick, gated on autosteer + track + youturn-enabled +
        //     valid headland (matches pre-C4 MVM guards).
        // Snapshots built later in the cycle; the VM mirrors them back
        // via ApplyGpsCycleResult on the UI thread.
        YouTurnEffects? youTurnTickEffects = null;
        bool hasValidHeadlandLine = turnLine != null && turnLine.Count >= 3;
        // No U-turns in contour mode (AgOpenGPS DisableYouTurnButtons).
        bool hasTickableTrack = track != null && track.Points.Count >= 2 && !contourOn && recordedPath == null;

        var tickPosition = pos with { Easting = driftedEasting, Northing = driftedNorthing };
        // An open curve whose ends face each other turns at the opening between them as at a
        // headland: the U-turn gets the field with that opening as a virtual boundary (#694).
        var turnField = hasTickableTrack && hasValidHeadlandLine
            ? CurveEndTurnField(track!, boundary, turnLine, OpeningTurnRoom())
            : null;
        var tickCtx = new YouTurnStateMachine.TickContext(
            tickPosition,
            track,
            turnField?.Boundary ?? boundary,
            turnField?.HeadlandLine ?? turnLine,
            uTurnSkipRows,
            isSkipWorkedMode,
            headlandCalculatedWidth,
            headlandDistanceConfig,
            isAlternateSkipMode,
            _isPointCovered,
            workHeadland,
            // Fork only: the fork's end-of-pass checks measure from where the crop ends.
            turnField?.HeadlandLine ?? headlandLine,
            PlanningBudget: _planningBudget,
            // Fork only: the time-lapse's cycles come ten times as fast; an end with no turn is not
            // tried again ten times as often.
            TimeLapse: _simulatorTimeLapse ? SimulatorTimeLapse.Scale : 1.0);

        // Manual trigger — runs even when the auto gate would fail (e.g., YouTurn
        // toggle off). TriggerManual enforces its own preconditions (autosteer +
        // track + no turn already in progress) and sets a status message otherwise.
        if (intents.ManualYouTurn.HasValue && hasTickableTrack)
        {
            // IsHeadingSameWay is computed fresh by the state machine each tick;
            // HowManyPathsAway and NudgeOffset are already authoritative on
            // _guidanceWorking (D3 — SetActiveTrack writes directly).
            youTurnTickEffects = _youTurnStateMachine.TriggerManual(
                intents.ManualYouTurn.Value, autoSteerEngaged,
                in tickCtx, _guidanceWorking, _youTurn);
        }
        else if (intents.ManualYouTurn.HasValue)
        {
            // No line to turn on (no track, contour, a recorded path): the press is answered too.
            youTurnTickEffects = new YouTurnEffects { StatusMessage = YouTurnEffects.NoLineForManualTurn, TellOperator = true };
        }

        // Not while the way to the start of the pass is driven: the tractor crosses the headland
        // along it, and a turn would be planned for where it heads now.
        if (autoSteerEngaged && hasTickableTrack
            && youTurnEnabled && hasValidHeadlandLine && _lineEntryPath == null && _sideStepPath == null)
        {
            _youTurn.YouTurnCounter++;

            var autoEffects = _youTurnStateMachine.Tick(in tickCtx, _guidanceWorking, _youTurn);
            // If a manual trigger already set effects this cycle, keep those —
            // state-machine branches make the auto tick a no-op mid-turn anyway.
            youTurnTickEffects ??= autoEffects;
        }
        else if (autoSteerEngaged && hasTickableTrack && _youTurn.IsExecuting)
        {
            // A manual turn is executing but the auto tick is gated off (no headland —
            // manual turns don't need one — or the YouTurn toggle off). Still run the
            // completion checks, or the turn never completes and the tractor is left
            // without steering (#163).
            youTurnTickEffects ??= _youTurnStateMachine.TickExecutingTurn(in tickCtx, _guidanceWorking, _youTurn);
        }

        // U-turn sounds (#110); the audio service gates them on the U-turn sound setting.
        if (youTurnTickEffects?.TurnCreationFailedSound == true) _audioService.Play(SoundEffect.UTurnTooClose);
        if (youTurnTickEffects?.ApproachAlarmSound == true) _audioService.Play(SoundEffect.YouTurnApproach);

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
        isYouTurnTriggered = _youTurn.IsTriggered;
        isInYouTurn = _youTurn.IsExecuting;
        youTurnPath = _youTurn.TurnPath;
        passNumber = _guidanceWorking.HowManyPathsAway;
        nudgeOffset = _guidanceWorking.NudgeOffset;

        // Switching the YouTurn toggle OFF drops any turn in progress so a stale
        // arc doesn't linger on the map (the auto tick that would otherwise
        // advance or reset it is gated on youTurnEnabled). Only on the on→off
        // edge, like AgOpenGPS btnAutoYouTurn (ResetYouTurn when switched off):
        // manual turns stay available with the toggle off while autosteer is
        // engaged (AgOpenGPS draws/accepts them on isBtnAutoSteerOn ||
        // isYouTurnBtnOn), and a manual turn started then completes through
        // TickExecutingTurn above. Clearing every cycle while off used to kill
        // manual turns the moment they were created.
        if (!youTurnEnabled && _youTurnWasEnabled) _youTurnStateMachine.OnYouTurnSwitchedOff();
        if (!youTurnEnabled && _youTurnWasEnabled
            && (_youTurn.IsTriggered || _youTurn.IsExecuting || _youTurn.TurnPath != null))
        {
            _logger.LogInformation("[YouTurn] Automatic U-turns switched off: the turn {What} is dropped",
                _youTurn.IsExecuting ? "being driven" : "planned");
            YouTurnStateMachine.ClearState(_youTurn);
            isYouTurnTriggered = false;
            isInYouTurn = false;
            youTurnPath = null;
        }
        _youTurnWasEnabled = youTurnEnabled;

        // ── (3) Tool position ───────────────────────────────────────────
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

        // ── (5) Out of bounds (#494) ────────────────────────────────────
        // Leaving the field never switches autosteer off. As AgOpenGPS (Position.designer.cs,
        // "Youturn"): the boundary shows it and PGN 239 carries geoStop for the machine module.
        bool autoSteerDisengaged = false;
        string? disengageReason = null;
        _isOutOfBounds = OutOfBounds(boundary, turnLine, youTurnEnabled && hasValidHeadlandLine,
            driftedEasting, driftedNorthing);

        // (5a) A dual heading across the direction of travel: its offset doesn't match how
        // the antennas are mounted (front to back set up as side by side). Guidance would
        // steer for a tractor driving across its line, and the tractor leaves the pass.
        // Also on the simulator, which takes the offset too.
        if (autoSteerEngaged && _headingFusion.IsDualHeadingOffTravel)
        {
            autoSteerEngaged = false;
            autoSteerDisengaged = true;
            disengageReason = "AutoSteer disengaged - " + DualHeadingOffTravelText(_headingFusion.DualHeadingOffTravelDeg);
            lock (_stateLock) _autoSteerEngaged = false;
        }

        // (5b) Steering speed limits (#106) — like AgOpenGPS, and like it not on the simulator.
        if (autoSteerEngaged && !simulatorEnabled)
        {
            var speedReason = CheckSteerSpeedLimits(pos.Speed * 3.6);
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
            _belowMinSteerSpeedSinceMs = null;
        }

        // (5b') An obstacle chosen as U-turn ahead and no turn to take before it (lost, missed,
        // aborted, no room, or U-turn switched off): AutoSteer off with the alarm while there is
        // room to stop or steer round it by hand, 10 m plus 2 s of travel ahead of the pivot.
        // A turn planned counts as before it only with the tractor outside the obstacle's turn line.
        if (autoSteerEngaged && hasTickableTrack && boundary != null && boundary.InnerBoundaries.Count > 0)
        {
            double reach = ObstacleStopDistance + ObstacleStopSeconds * Math.Abs(pos.Speed);
            int inner = _youTurnStateMachine.ObstacleAheadWithoutTurn(in tickCtx, _youTurn, reach, _goAround.CurrentBlocked);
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
            else if ((inner = _youTurnStateMachine.ObstacleChangedUnderTurn(in tickCtx, _youTurn, _goAround.CurrentBlocked)) >= 0)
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
            else if (!_youTurn.IsExecuting && Math.Abs(_lastLineXte) > GoAroundOffLine)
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
            if (_headlandIndex.Contains(headlandLine!, driftedEasting, driftedNorthing))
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
                bool turnHere = _youTurn.TurnPath != null || _youTurn.IsExecuting;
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
                    atLook = !_turnLineIndex.Contains(turnLine, driftedEasting, driftedNorthing)
                        || (_toolPositionService.HasPosition && !_turnLineIndex.Contains(turnLine, toolPos.Easting, toolPos.Northing));
                if (atLook && !turnHere
                    && (!_headlandEntryTurnSeen || _headlandEntryNoTurnCycles > HeadlandEntryTurnWait))
                {
                    _headlandEntryArmed = false;
                    // A line joined in the headland along it (_headlandPassWatch) crosses a sliver of
                    // crop: its end is the fence ahead, watched below, not the sliver's edge.
                    if (autoSteerEngaged && !_isReverse && !_headlandPassWatch && fence.IsPointInside(driftedEasting, driftedNorthing)
                        && _youTurnStateMachine.EndOfPassWithoutTurn(in tickCtx, _guidanceWorking, _youTurn,
                            SteeredLineNow(track, config)))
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
        if ((joinedNewLine || _lineEntryOfferUntaken) && autoSteerEngaged && !_isReverse && !_youTurn.IsExecuting
            && _lineEntryPath == null && _lineEntryOffer == null
            && boundary?.OuterBoundary is { IsHard: true, IsValid: true } && hasValidHeadlandLine && hasTickableTrack
            && InHeadland(boundary, headlandLine!, driftedEasting, driftedNorthing))
        {
            var steeredNow = SteeredLineNow(track, config);
            _headlandPassWatch = false;
            if (_youTurnStateMachine.LineAheadLeavesField(in tickCtx, _guidanceWorking, steeredNow,
                    YouTurnPathingService.FaceFieldReach))
            {
                autoSteerEngaged = false;
                autoSteerDisengaged = true;
                disengageReason = "AutoSteer off: the line ahead runs out of the field. Turn the tractor to face the field.";
                lock (_stateLock) _autoSteerEngaged = false;
                _lineEntryNotice = null; // "joining it at the nearest point" is not what happens
                _audioService.Play(SoundEffect.UTurnTooClose);
            }
            else if (_youTurnStateMachine.LineAheadLeavesField(in tickCtx, _guidanceWorking, steeredNow))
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
                if (!_isReverse && !_youTurn.IsExecuting && _youTurn.TurnPath == null
                    && _lineEntryPath == null && _lineEntryOffer == null && _sideStepPath == null
                    && _youTurnStateMachine.LineAheadLeavesField(in tickCtx, _guidanceWorking, SteeredLineNow(track, config),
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
        if (autoSteerEngaged && !_isReverse && !_youTurn.IsExecuting
            && _lastLineSteerAngle is double lastSteer
            && boundary?.OuterBoundary is { IsHard: true, IsValid: true } hardOuter
            && _toolPositionService.HasPosition
            && hardOuter.IsPointInside(driftedEasting, driftedNorthing))
        {
            double lookAhead = HardFenceGuard.LookAheadSeconds * Math.Abs(pos.Speed);
            if (_youTurn.TurnPath is { Count: > 0 } plannedTurn)
                lookAhead = Math.Min(lookAhead, Math.Max(0, HardFenceGuard.AheadOf(plannedTurn[0],
                    driftedEasting, driftedNorthing, headingRad)));
            double reach = toolWidth / 2 + Math.Abs(config.Tool.Offset);
            double curvature = HardFenceGuard.Curvature(lastSteer, config.Vehicle.Wheelbase, config.Vehicle.MaxSteerAngle);
            double outBy = HardFenceGuard.HeadingOut(hardOuter, toolPos, toolHeading, reach, lookAhead,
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
        if (autoSteerEngaged && !_isReverse && !_youTurn.IsExecuting
            && _lastLineSteerAngle is double steerNow
            && boundary is { InnerBoundaries.Count: > 0 }
            && _toolPositionService.HasPosition)
        {
            bool offLine = Math.Abs(_lastLineXte) > GoAroundOffLine;
            var noRoom = _goAround.CurrentBlocked;
            double lookAhead = HardFenceGuard.LookAheadSeconds * Math.Abs(pos.Speed);
            double lookOnLine = lookAhead;
            if (_youTurn.TurnPath is { Count: > 0 } turnAhead)
                lookOnLine = Math.Min(lookOnLine, Math.Max(0, HardFenceGuard.AheadOf(turnAhead[0],
                    driftedEasting, driftedNorthing, headingRad)));
            double lookOffLine = Math.Abs(pos.Speed) > HardFenceGuard.MovingSpeed
                ? Math.Max(lookAhead, HardFenceGuard.MinLookAhead) : lookAhead;
            double reach = toolWidth / 2 + Math.Abs(config.Tool.Offset);
            double curvature = HardFenceGuard.Curvature(steerNow, config.Vehicle.Wheelbase, config.Vehicle.MaxSteerAngle);
            var pivotNow = new Vec3(driftedEasting, driftedNorthing, headingRad);
            for (int i = 0; i < boundary.InnerBoundaries.Count; i++)
            {
                var inner = boundary.InnerBoundaries[i];
                if (!inner.IsHard || inner.IsDriveThrough || !inner.IsValid) continue;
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
        if (autoSteerEngaged && !_isReverse && hasTickableTrack
            && boundary?.OuterBoundary is { IsHard: true, IsValid: true } fenceAround
            && _toolPositionService.HasPosition
            && HardFenceGuard.OutsideBy(fenceAround, driftedEasting, driftedNorthing) > OutsideFenceMargin
            && HardFenceGuard.OutsideBy(fenceAround,
                toolPos.Easting + Math.Cos(toolHeading) * config.Tool.Offset,
                toolPos.Northing - Math.Sin(toolHeading) * config.Tool.Offset) > OutsideFenceMargin
            && !_youTurnStateMachine.LineComesIntoFieldAhead(in tickCtx, _guidanceWorking, YouTurnPathingService.OutsideFenceReach,
                boundary, SteeredLineNow(track, config)))
        {
            autoSteerEngaged = false;
            autoSteerDisengaged = true;
            disengageReason = OutsideFenceReason;
            lock (_stateLock) _autoSteerEngaged = false;
            _audioService.Play(SoundEffect.UTurnTooClose);
        }

        // (5c) Reverse (#125), like AgOpenGPS: with Steer in reverse off, steering
        // stops while reversing but AutoSteer stays engaged; it also stops while a
        // single antenna with no IMU can't yet tell a direction change. PGN 254
        // status goes to 0 for those cycles.
        bool steerPaused = autoSteerEngaged
            && ((_isReverse && !_configStore.AutoSteer.SteerInReverse) || _headingFusion.IsChangingDirection);
        _autoSteerService.SetSteerPaused(steerPaused);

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
            && (_youTurn.IsTriggered || _youTurn.IsExecuting || _youTurn.TurnPath != null))
        {
            YouTurnStateMachine.ClearState(_youTurn);
            isYouTurnTriggered = false;
            isInYouTurn = false;
            youTurnPath = null;
        }
        // The way to the start of the pass, driven or offered, is AutoSteer's too.
        if (!autoSteerEngaged)
        {
            _lineEntryPath = null;
            _lineEntryOffer = null;
            _sideStepPath = null;
        }

        // ── (5d) Contour (#110, AgOpenGPS AddContourPoints + DistanceFromContourLine) ─
        ContourSteer? contourSteer = null;
        Models.Track.Track? contourDisplay = null;
        if (hasActiveField || contourOn)
            contourSteer = ProcessContour(contourOn, hasActiveField, driftedEasting, driftedNorthing,
                headingRad, antennaE, antennaN, pos.Speed * 3.6, autoSteerEngaged, out contourDisplay);

        // ── (6) Guidance calculation ────────────────────────────────────
        double steerAngle = 0;
        double crossTrackError = 0;
        double goalE = 0, goalN = 0;
        bool hasGuidance = false;
        bool hasDisplaySteer = false; // AutoSteer off: the steer angle the line would ask for
        bool hasGoal = false;
        bool youTurnCompleted = false;
        string? statusMessage = null;
        Models.Track.Track? displayTrack = null;
        Models.Track.Track? baseTrack = null;
        IReadOnlyList<IReadOnlyList<Vec3>>? guideLines = null;
        (double Width, double Shift, bool Extend, int Count)? guideArgs = null;
        IReadOnlyList<Vec3>? toolPass = null;
        (double Width, bool Extend)? toolPassArgs = null;
        int? shownLandingPass = null; // the pass a U-turn being driven lands on, while it is the one shown

        // Always compute the display track when we have a track (for map visualization)
        if (hasTrack)
        {
            var config2 = _configStore;
            // Which way along the track we drive decides which side of the pass the tractor
            // steers with a tool offset (#446), so it is known before any line is placed. Held
            // through a U-turn: the turn was planned for the old direction, and the next cycle
            // after it completes takes the new one.
            // Held on the way to the start of the pass too: it was planned for the way the pass is
            // driven from there, and the tractor crosses the headland on it.
            if (!isInYouTurn && _lineEntryPath == null)
                _guidanceWorking.IsHeadingSameWay = IsHeadingSameWayOn(track!, driftedEasting, driftedNorthing, headingRad);
            double toolShift = Models.Track.PassGeometry.ToolShift(config2.Tool.Offset, _guidanceWorking.IsHeadingSameWay);
            double widthMinusOverlap = config2.ActualToolWidth - config2.Tool.Overlap;
            // While a U-turn is driven, the pass shown is the one it lands on, as AgOpenGPS, which
            // moves to the next pass when the turn starts (CYouTurn.YouTurnTrigger): the line, the
            // tool's band, the guidelines and the pass label. The pass worked (HowManyPathsAway)
            // moves on when the turn completes, so a turn backed out of keeps its pass (#588).
            // The landing pass is driven the other way: its tool shift has the other sign (#446).
            int shownPass = passNumber;
            double shownShift = toolShift;
            if (isInYouTurn && TurnTargetPass() is { } landing)
            {
                shownPass = landing;
                shownShift = -toolShift;
                shownLandingPass = landing;
            }
            double distAway = Models.Track.PassGeometry.Offset(track, shownPass, widthMinusOverlap, nudgeOffset, shownShift);

            // Curve tracks: extend the displayed (magenta) line straight to the U-turn so
            // there's no visible gap between the guidance line and the turn (the line the
            // tractor follows, CalculateTrackGuidance, is extended the same way). No-op for
            // closed loops.
            bool extendDisp = track!.Points.Count > 2 && !track.IsClosed;

            if (Math.Abs(distAway) < 0.01)
            {
                if (extendDisp)
                {
                    // Pass 0: extended curve IS the reference line — leave baseTrack null so
                    // it isn't drawn twice at the same position.
                    displayTrack = new Models.Track.Track
                    {
                        Name = $"{track.Name} (path {shownPass})",
                        Points = CurveProcessing.ExtendCurveEnds(track.Points),
                        Type = track.Type, IsVisible = true, IsActive = true, IsClosed = track.IsClosed
                    };
                }
                else
                {
                    displayTrack = track;
                }
            }
            else
            {
                // A pass the offset removed altogether has no points: nothing is drawn (#694).
                var pass = _offsetPasses.Get(track, distAway, _configStore.Guidance.UTurnRadius);
                var offsetPoints = extendDisp ? CurveProcessing.ExtendPass(pass) : new List<Vec3>(pass.Points);
                displayTrack = new Models.Track.Track
                {
                    Name = $"{track.Name} (path {shownPass})",
                    Points = offsetPoints,
                    Type = track.Type,
                    IsVisible = true,
                    IsActive = true
                };
                // A closed track's pass is shown only where it fits (CurveProcessing.PassUnfit).
                if (track.IsClosed)
                    displayTrack = FitPieceShown(track, distAway, displayTrack, driftedEasting, driftedNorthing);
                baseTrack = track;
            }

            // The line shown is the line steered: bent round the Go around obstacles. A lap shown
            // whole is bent as the lap steered; the piece of one that fits, as an open line.
            var lapShown = LapShown(track, distAway, displayTrack);
            if (GoRoundLine(track, distAway, displayTrack.Points, boundary, lapShown) is { } bentShown)
            {
                displayTrack = BendTrack(bentShown, displayTrack.Name, track, lapShown == Track.GoAroundPasses.Lap.Whole);
                baseTrack = track;
            }

            toolPassArgs = (widthMinusOverlap, extendDisp);
            toolPass = ToolPass(track, shownPass, widthMinusOverlap, nudgeOffset, extendDisp, driftedEasting, driftedNorthing);

            if (config2.Display.ExtraGuidelines)
            {
                guideArgs = (widthMinusOverlap, toolShift, extendDisp, config2.Display.ExtraGuidelinesCount);
                guideLines = GuideLines(track, shownPass, widthMinusOverlap, nudgeOffset, toolShift, extendDisp,
                    config2.Display.ExtraGuidelinesCount, TurnTargetPass());
            }
        }

        int diagPathAnchorA = 0;
        int diagPathAnchorB = 0;
        int diagTurnPathCount = 0;
        bool diagAntiTangentGuardFired = false;

        if (contourOn)
        {
            // Contour replaces the track: its line is the one shown and followed.
            displayTrack = contourDisplay;
            baseTrack = null;
            if (contourSteer is { } cs)
            {
                crossTrackError = cs.CrossTrackError;
                goalE = cs.GoalPoint.Easting;
                goalN = cs.GoalPoint.Northing;
                hasGoal = !_configStore.Guidance.IsStanley;
                if (autoSteerEngaged)
                {
                    steerAngle = cs.SteerAngle;
                    hasGuidance = true;
                    Volatile.Write(ref _simulatorSteerAngle, steerAngle);
                    _autoSteerService.UpdateGuidanceResults(steerAngle, crossTrackError);
                }
            }
        }
        else if (recordedPath != null)
        {
            // A recorded route playing replaces the track, as contour does: AutoSteer steers
            // along it (AgOpenGPS steers the module along it; here the operator engages AutoSteer).
            var cfgRp = _configStore.Vehicle;
            if (recordedPath.Follow(driftedEasting, driftedNorthing, headingRad, cfgRp.Wheelbase, cfgRp.MaxSteerAngle) is { } rp)
            {
                crossTrackError = rp.CrossTrackError;
                goalE = rp.GoalE;
                goalN = rp.GoalN;
                hasGoal = !_configStore.Guidance.IsStanley;
                if (autoSteerEngaged)
                {
                    steerAngle = rp.SteerAngleDegrees;
                    hasGuidance = true;
                    Volatile.Write(ref _simulatorSteerAngle, steerAngle);
                    _autoSteerService.UpdateGuidanceResults(steerAngle, crossTrackError);
                }
            }
            else if (autoSteerEngaged)
            {
                // The end of the route: nothing left ahead to steer to. AutoSteer off with the
                // reason, as past the end of an open curve (AgOpenGPS stops playback there).
                autoSteerEngaged = false;
                autoSteerDisengaged = true;
                disengageReason = RecordedPathEndReason;
                lock (_stateLock) _autoSteerEngaged = false;
                _autoSteerService.UpdateGuidanceResults(0, NoLineDistance);
            }
        }
        else if (autoSteerEngaged && hasTrack)
        {
            if (_lineEntryPath != null && FollowLineEntry(pos with { Easting = driftedEasting, Northing = driftedNorthing },
                    out var entrySteer))
            {
                // On the way to the start of the pass (fork only); the line takes over at its end.
                steerAngle = entrySteer.steerAngle;
                crossTrackError = entrySteer.xte;
                goalE = entrySteer.goalE;
                goalN = entrySteer.goalN;
                hasGuidance = true;
            }
            else if (_sideStepPath != null && FollowSideStep(pos with { Easting = driftedEasting, Northing = driftedNorthing },
                    out var stepSteer))
            {
                // On the S onto a line beside a hard fence (fork only); the line takes over at its end.
                steerAngle = stepSteer.steerAngle;
                crossTrackError = stepSteer.xte;
                goalE = stepSteer.goalE;
                goalN = stepSteer.goalN;
                hasGuidance = true;
            }
            else if (isYouTurnTriggered && youTurnPath != null && youTurnPath.Count > 0)
            {
                // YouTurn guidance — steer along turn path
                // Use drifted local coordinates (not pos which has raw E=0,N=0)
                var ytPos = pos with { Easting = driftedEasting, Northing = driftedNorthing };
                var ytResult = CalculateYouTurnGuidance(ytPos, youTurnPath);
                if (ytResult != null)
                {
                    steerAngle = ytResult.Value.steerAngle;
                    crossTrackError = ytResult.Value.xte;
                    goalE = ytResult.Value.goalE;
                    goalN = ytResult.Value.goalN;
                    youTurnCompleted = ytResult.Value.turnComplete;
                    hasGuidance = !youTurnCompleted;
                    if (youTurnCompleted && _youTurn.IsExecuting)
                    {
                        // Guidance ran off the end of the path before the state machine's
                        // own checks fired. Complete the turn here (AgOpenGPS does the same
                        // from its U-turn guidance) so the next cycle follows the new pass
                        // instead of sitting in a turn with no steering (#163).
                        var completion = _youTurnStateMachine.CompleteFromGuidance(in tickCtx, _guidanceWorking, _youTurn);
                        if (youTurnTickEffects == null) youTurnTickEffects = completion;
                        else youTurnTickEffects.TurnCompleted |= completion.TurnCompleted;
                    }
                    diagPathAnchorA = ytResult.Value.pointA;
                    diagPathAnchorB = ytResult.Value.pointB;
                    diagTurnPathCount = ytResult.Value.pathPointCount;
                    diagAntiTangentGuardFired = ytResult.Value.antiTangentGuardFired;
                }
            }
            else
            {
                // Normal track guidance
                var guidanceResult = CalculateTrackGuidance(
                    pos, track!, passNumber, nudgeOffset, driftedEasting, driftedNorthing, headingRad,
                    isYouTurnTriggered, boundary);
                if (guidanceResult is { hasLine: false } noLine)
                {
                    // No pass where the tractor is (#694): tell the module there is no line (PGN
                    // 254's no-line distance), as AgOpenGPS does. With AutoSteer on, it goes off
                    // with the alarm: left on, it held the wheels straight with nothing said, and
                    // the fence guard, which needs a line, never fired (the beta robot on Couto da
                    // Ribeira: an AB line from AgOpenGPS with no passes, the tractor driven
                    // straight through the hard fence, 24 times). Fork only.
                    statusMessage = noLine.statusMessage;
                    if (autoSteerEngaged)
                    {
                        autoSteerEngaged = false;
                        autoSteerDisengaged = true;
                        disengageReason = NoLineReason;
                        // As SetAutoSteerEngaged(false): the next engage searches the line afresh
                        // (a setting that gives the pass a line again keeps the pass and nudge).
                        lock (_stateLock) { _autoSteerEngaged = false; _trackGuidanceState = null; }
                        _audioService.Play(SoundEffect.UTurnTooClose);
                    }
                    _autoSteerService.UpdateGuidanceResults(0, NoLineDistance);
                }
                else if (guidanceResult is { atEnd: true } && !(youTurnEnabled && youTurnPath is { Count: > 0 }))
                {
                    // Past the end of an open curve, and no U-turn there to take over: AutoSteer
                    // off, as AgOpenGPS ("Guidance Stopped" / "Past end of curve"), rather than
                    // steering on into what the line leaves out (#694).
                    autoSteerEngaged = false;
                    autoSteerDisengaged = true;
                    disengageReason = PastEndOfCurveReason;
                    lock (_stateLock) _autoSteerEngaged = false;
                    _autoSteerService.UpdateGuidanceResults(0, NoLineDistance);
                }
                else if (guidanceResult is { unfitAhead: true })
                {
                    // A closed track's pass that does not fit ahead: AutoSteer off with the alarm
                    // before it, so the operator takes another pass or steers by hand. Fork only.
                    autoSteerEngaged = false;
                    autoSteerDisengaged = true;
                    disengageReason = PassDoesNotFitReason;
                    lock (_stateLock) _autoSteerEngaged = false;
                    _autoSteerService.UpdateGuidanceResults(0, NoLineDistance);
                    _audioService.Play(SoundEffect.UTurnTooClose);
                }
                else if (guidanceResult != null)
                {
                    steerAngle = guidanceResult.Value.steerAngle;
                    crossTrackError = guidanceResult.Value.xte;
                    goalE = guidanceResult.Value.goalE;
                    goalN = guidanceResult.Value.goalN;
                    hasGuidance = true;
                    statusMessage = guidanceResult.Value.statusMessage;
                }
            }

            if (hasGuidance)
            {
                Volatile.Write(ref _simulatorSteerAngle, steerAngle);
                _autoSteerService.UpdateGuidanceResults(steerAngle, crossTrackError);
                _lastCrossTrackError = crossTrackError;
            }
            // Stanley has no look-ahead target, so no goal marker (#99).
            hasGoal = hasGuidance && !_configStore.Guidance.IsStanley;
        }
        if (!contourOn && !autoSteerEngaged && hasTrack && !noPassOffset)
        {
            // Display-only: auto-detect nearest pass and update visualization.
            // Phase D D3: write the detected pass directly into the cycle's
            // working state. Previously this was emitted as
            // GpsCycleResult.NearestPassNumber and the UI thread wrote it back
            // through SyncGuidanceStateToPipeline — two writers fighting each
            // other and causing a per-cycle oscillation (see commit 57920e0).
            // One writer now — the cycle.
            //
            // #261: match AgOpen — project a *lookahead* point (pivot + heading * lookDist)
            // onto the reference line instead of the raw pivot. Produces the "track jumps
            // ahead of the tractor" behavior operators expect in free-drive.
            double lookDist = Math.Max(
                _configStore.ActualToolWidth * 0.5,
                pos.Speed * _configStore.AutoSteer.NextGuidanceTime); // AgOpenGPS guidanceLookAheadTime (#110)
            double hRad = pos.Heading * Math.PI / 180.0;
            double lookE = driftedEasting + Math.Sin(hRad) * lookDist;
            double lookN = driftedNorthing + Math.Cos(hRad) * lookDist;
            var (nearestPass, nearestDisplayTrack, displayXte, onReference) = UpdateDisplayTrack(
                pos, track!, passNumber, nudgeOffset,
                driftedEasting, driftedNorthing,
                lookE, lookN, boundary);
            // The light bar shows the distance to the line in free-drive too, as AgOpenGPS
            // does (it computes the line's distance whether or not AutoSteer is on).
            crossTrackError = displayXte;
            if (nearestDisplayTrack != null)
            {
                displayTrack = nearestDisplayTrack;
                // Explicitly clear baseTrack when returning to pass 0 — otherwise a
                // stale baseTrack set by the earlier block (when incoming passNumber
                // was non-zero) stays pointing at the reference track, and the UI
                // renders baseTrack + displayTrack at the same position (overlap).
                baseTrack = onReference ? null : track;
                // The guidelines go either side of the pass shown.
                if (guideArgs is { } ga)
                    guideLines = GuideLines(track!, nearestPass, ga.Width, nudgeOffset, ga.Shift, ga.Extend, ga.Count, TurnTargetPass());
                if (toolPassArgs is { } ta)
                    toolPass = ToolPass(track!, nearestPass, ta.Width, nudgeOffset, ta.Extend, driftedEasting, driftedNorthing);

                // #95: show where Pure Pursuit would aim if engaged now, so the operator
                // can see the target (field vs. ditch) before engaging. The steer angle it
                // would command feeds the steer bar, as AgOpenGPS computes it whether or not
                // AutoSteer is on (#479); nothing steers from it here.
                var display = CalculateDisplayGuidance(
                    pos, nearestDisplayTrack, driftedEasting, driftedNorthing, headingRad);
                if (display is { } dg)
                {
                    steerAngle = dg.SteerAngle;
                    hasDisplaySteer = true;
                    if (dg.Goal is { } goal)
                    {
                        goalE = goal.Easting;
                        goalN = goal.Northing;
                        hasGoal = true;
                    }
                }
            }
            _guidanceWorking.HowManyPathsAway = nearestPass;
            passNumber = nearestPass;
        }

        // Phase D D2: write cycle-local guidance outputs into _guidanceWorking
        // so BuildGuidanceSnapshot can read them uniformly. D3 will make the
        // working state the authoritative source (today the flat GpsCycleResult
        // fields are still populated from locals and consumed by ApplyResults).
        _guidanceWorking.SteerAngle = steerAngle;
        _lastLineSteerAngle = hasGuidance || hasDisplaySteer ? steerAngle : null;
        _guidanceWorking.CrossTrackError = crossTrackError;
        _guidanceWorking.GoalPoint = new Vec2(goalE, goalN);
        _guidanceWorking.HasGoalPoint = hasGoal;

        // ── (7) Section control + coverage painting ─────────────────────
        // SectionControlService.Update is now driven by the host control
        // loop at 100 Hz (#313 commit 5c) for sub-frame edge accuracy.
        // The pipeline only reads the latest section states here for its
        // PGN-build step below.
        var sectionStates = _sectionControlService.SectionStates;
        int numSections = _sectionControlService.NumSections;

        // ── (8b) Hydraulic lift state (PGN 239 input) ───────────────────
        // Phase B completion: this used to live on the UI-thread legacy
        // path (MainViewModel.UpdateToolPositionProperties). Moved here so
        // SetMachineState's three fields (section bits, U-turn state,
        // hyd-lift state) are all written by the cycle, before the PGN
        // build in (9) reads them. Between cycles the control loop keeps the
        // section bits current itself (SetSectionBits, #311).
        // The tool in the headland raises the lift and, as in AgOpenGPS, turns the tram lights off.
        bool toolInHeadland = IsToolInHeadland(toolPos, toolHeading, pos.Speed, headlandLine, headlandOn);
        byte hydLiftState = HydLiftFor(toolInHeadland, pos.Speed, headlandLine, boundary, headlandOn);
        _autoSteerService.SetMachineState(
            _sectionControlService.GetSectionBits64(),
            isInYouTurn,
            hydLiftState,
            _isOutOfBounds,
            toolInHeadland);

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
            _autoSteerService.SendCorrectedPosition(fix.Latitude, fix.Longitude, pos.Heading);
        }

        // ── (9c) Loopback copies of PGN 254, 239, 229 ───────────────────
        // AgOpenGPS sends every module PGN to AgIO's loopback port, where rate controllers
        // read speed and section states; once per fix, 239 and 229 only with a field open.
        _autoSteerService.SendLoopbackPgns(hasActiveField);

        // ── (10) Headland proximity ─────────────────────────────────────
        double? headlandDist = null;
        bool headlandWarning = false;
        ComputeHeadlandProximity(headlandLine, _toolPositionService.ToolPivotPosition, headlandOn,
            out headlandDist, out headlandWarning);

        // Hold last valid distance so the HUD doesn't disappear in gaps
        // (e.g., between crossing the headland line and entering the U-turn arc).
        // Only with the headland on: off, there is no distance (AgOpenGPS draws none), and the
        // held one stayed on the screen, frozen while the tractor drove on, until the headland
        // was turned on again (a tester's box stood at 173 m for 55 s, Tapada da Casa).
        if (headlandDist != null)
        {
            _lastHeadlandDistance = headlandDist;
            _lastHeadlandWarning = headlandWarning;
        }
        else if (headlandOn && _lastHeadlandDistance != null && headlandLine != null)
        {
            headlandDist = _lastHeadlandDistance;
            headlandWarning = _lastHeadlandWarning;
        }
        else
        {
            _lastHeadlandDistance = null;
            _lastHeadlandWarning = false;
        }

        // ── (11) RTK quality sounds ─────────────────────────────────────
        if (CheckRtkQualityChange(data.FixQuality) && autoSteerEngaged)
        {
            // "Alarm stops AutoSteer" (#106) — same path as the boundary kickout.
            autoSteerEngaged = false;
            autoSteerDisengaged = true;
            disengageReason = "AutoSteer disengaged - RTK fix lost";
            lock (_stateLock) _autoSteerEngaged = false;
        }

        // ── (12) Build section state arrays for result ──────────────────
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

        // ── (13) Build immutable result ─────────────────────────────────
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
            RollDegrees = _roll,
            SatelliteCount = data.SatellitesInUse,
            Hdop = data.Hdop,
            DifferentialAge = data.DifferentialAge,
            FixQuality = data.FixQuality,
            GpsValid = data.IsValid,
            SentenceType = data.SentenceType,
            SentenceHeading = _sentenceHeading,
            ImuValid = data.ImuValid,
            IsReverse = _isReverse,
            IsDualHeadingMissing = _headingFusion.IsDualHeadingMissing,
            IsDualHeadingOffTravel = _headingFusion.IsDualHeadingOffTravel,
            DualHeadingOffTravelDeg = _headingFusion.DualHeadingOffTravelDeg,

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
            IsOutOfBounds = _isOutOfBounds,
            ContourRef = _contourRefShown,
            IsContourLocked = _contourLockedShown,
            HasContoursToSave = _contourHasPending,
            DisengageReason = disengageReason,

            // Per-cycle snapshots for UI-thread mirror via ApplyGpsCycleResult.
            // JustCompleted on the YouTurn snapshot carries the one-cycle turn
            // completion signal previously on the flat YouTurnCompleted field.
            // Guidance snapshot emits every cycle — Phase D D3 made the cycle
            // the sole writer of _guidanceWorking.HowManyPathsAway, so the
            // snapshot can no longer fight an opposing UI-thread writer.
            YouTurn = BuildYouTurnSnapshot(
                _youTurn,
                justCompleted: youTurnCompleted || (youTurnTickEffects?.TurnCompleted ?? false)),
            Guidance = BuildGuidanceSnapshot(
                WithLineLabel(_guidanceWorking, shownLandingPass), displayTrack, baseTrack, hasGuidance,
                diagPathAnchorA, diagPathAnchorB, diagTurnPathCount, diagAntiTangentGuardFired) with { GuideLines = guideLines, ToolPass = toolPass },

            // Sections
            SectionStates = secStatesArr,
            SectionColorCodes = secColorCodes,

            // Headland proximity
            HeadlandProximityDistance = headlandDist,
            HeadlandProximityWarning = headlandWarning,

            // Contour: a stretch ahead that can't be driven as a lap
            ContourAhead = (byte)_contourAhead.What,
            ContourAheadM = _contourAhead.AtM,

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
            ObstacleNotice = Interlocked.Exchange(ref _obstacleNotice, null),
            GoAroundSpeedNotice = Interlocked.Exchange(ref _goAroundSpeedNotice, null),
            RtkHoldNotice = rtkHoldNotice,
            RtkHoldM = _rtkHold.OffsetM,
            FixTimeCentiseconds = data.FixTimeCentiseconds,
            DriftEasting = driftE,
            DriftNorthing = driftN,
            YouTurnNotice = YouTurnNoticeOf(youTurnTickEffects, _youTurn.TurnPath),
            LineEntryPath = _lineEntryPath ?? _lineEntryOffer ?? _sideStepPath,
            LineEntryOfferPass = _lineEntryPath == null && _lineEntryOffer != null ? PassName(_lineEntryOfferPass) : null,
            LineEntryNotice = TakeLineEntryNotice(),
            PassNotice = TakePassNotice(),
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

    // PERF-05 #3: GPS pipeline accumulators. Gated by DiagFlags.PerfGpsPipeline.
    private long _perfGpsCycleTicks;
    private long _perfGpsCycleAllocs;
    private int _perfGpsCycleCount;
    private DateTime _perfGpsWindowStart = DateTime.UtcNow;

    private static YouTurnSnapshot BuildYouTurnSnapshot(YouTurnWorkingState src, bool justCompleted) => new()
    {
        IsEnabled = src.IsEnabled,
        IsTriggered = src.IsTriggered,
        IsExecuting = src.IsExecuting,
        TurnPath = src.TurnPath,
        PathIndex = src.PathIndex,
        ArcStart = src.ArcStart,
        TurnAtObstacle = src.TurnAtObstacle,
        TurnAtObstacleIndex = src.TurnAtObstacleIndex,
        IsTurnLeft = src.IsTurnLeft,
        LastTurnWasLeft = src.LastTurnWasLeft,
        DistanceToHeadland = src.DistanceToHeadland,
        DistanceToTrigger = src.DistanceToTrigger,
        NextTrack = src.NextTrack,
        LastCompletionPosition = src.LastCompletionPosition,
        HasCompletedFirstTurn = src.HasCompletedFirstTurn,
        YouTurnCounter = src.YouTurnCounter,
        WasHeadingSameWayAtTurnStart = src.WasHeadingSameWayAtTurnStart,
        NextTrackTurnOffset = src.NextTrackTurnOffset,
        ReturnPassTargetPath = src.ReturnPassTargetPath,
        SnakeSequence = src.SnakeSequence,
        SnakeIndex = src.SnakeIndex,
        AltSign = src.AltSign,
        AltBaseWidth = src.AltBaseWidth,
        AltWidth = src.AltWidth,
        AltTurnSkips = src.AltTurnSkips,
        AltPrevBig = src.AltPrevBig,
        CurrentZone = src.CurrentZone,
        NextUTurnDirectionLeftOverride = src.NextUTurnDirectionLeftOverride,
        JustCompleted = justCompleted,
    };

    // The pass label, as AgOpenGPS's DrawTrackInfo: an arrow for the way you drive (up = A→B, its
    // font's '{'; down = B→A, its '}') and the pass counted from the reference line, which is the
    // edge between passes: pass 0 is 1R, pass −1 is 1L. The map adds the nudge in its own units.
    // The label names the pass shown: during a U-turn the pass it lands on, driven the other way.
    private static GuidanceWorkingState WithLineLabel(GuidanceWorkingState g, int? landingPass = null)
    {
        int pass = landingPass ?? g.HowManyPathsAway;
        bool sameWay = landingPass.HasValue ? !g.IsHeadingSameWay : g.IsHeadingSameWay;
        g.CurrentLineLabel = (sameWay ? "↑" : "↓") + PassName(pass);
        return g;
    }

    /// <summary>The pass as its label names it: pass 0 is 1R, pass −1 is 1L.</summary>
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

    private static string PassName(int pass) => pass >= 0 ? $"{pass + 1}R" : $"{-pass}L";

    private static GuidanceSnapshot BuildGuidanceSnapshot(
        GuidanceWorkingState src,
        Models.Track.Track? displayTrack,
        Models.Track.Track? baseTrack,
        bool hasGuidance,
        int pathAnchorA,
        int pathAnchorB,
        int turnPathPointCount,
        bool antiTangentGuardFired) => new()
    {
        // GuidanceState-mirrored fields (all populated from the cycle's
        // working state — Phase D D2 writes them there at end-of-branch).
        ActiveTrack = src.ActiveTrack,
        IsGuidanceActive = src.IsGuidanceActive,
        CrossTrackError = src.CrossTrackError,
        HeadingError = src.HeadingError,
        SteerAngle = src.SteerAngle,
        SteerAngleRaw = src.SteerAngleRaw,
        DistanceOffRaw = src.DistanceOffRaw,
        PpIntegral = src.PpIntegral,
        PpPivotDistanceError = src.PpPivotDistanceError,
        PpPivotDistanceErrorLast = src.PpPivotDistanceErrorLast,
        PpCounter = src.PpCounter,
        GoalPoint = src.GoalPoint,
        HasGoalPoint = src.HasGoalPoint,
        RadiusPoint = src.RadiusPoint,
        PurePursuitRadius = src.PurePursuitRadius,
        IsHeadingSameWay = src.IsHeadingSameWay,
        IsReverse = src.IsReverse,
        HowManyPathsAway = src.HowManyPathsAway,
        NudgeOffset = src.NudgeOffset,
        CurrentLineLabel = src.CurrentLineLabel,
        IsContourMode = src.IsContourMode,

        // Cycle-only fields (not mirrored on GuidanceState) — passed in
        // from ProcessCycle's local computations.
        HasGuidance = hasGuidance,
        DisplayTrack = displayTrack,
        BaseTrack = baseTrack,
        PathAnchorA = pathAnchorA,
        PathAnchorB = pathAnchorB,
        TurnPathPointCount = turnPathPointCount,
        AntiTangentGuardFired = antiTangentGuardFired,
    };

    // ══════════════════════════════════════════════════════════════════════
    // Guidance helpers (run on background thread, no Avalonia types)
    // ══════════════════════════════════════════════════════════════════════

    // The cross-track error that tells the steer module there is no line (TrackGuidanceService's,
    // AgOpenGPS's 32000; PgnBuilder sends it as such).
    private const double NoLineDistance = 32000;

    // How deep a strip past A and B the U-turn has in a curve's opening (CurveEndOpening): room for
    // the turn itself, twice its radius, and the distance from boundary it keeps from that virtual
    // fence; not the headland's width, since the turn is made at the turn line whatever the headland
    // (with none, the strip was the 4 m U-turn distance and no turn fitted there).
    private double OpeningTurnRoom()
    {
        var g = _configStore.Guidance;
        return 2 * YouTurnCreationService.PlannedTurnRadius(_configStore) + Math.Max(0, g.UTurnDistanceFromBoundary);
    }

    // The U-turn's field for a curve whose ends face each other, kept until the track, its
    // points, the boundary, the headland or its width change (CurveEndOpening, #694).
    private (Models.Track.Track? Track, List<Vec3>? Points, int Count, Boundary? Boundary, List<Vec3>? Headland, double Width) _turnFieldKey;
    private CurveEndOpening.TurnField? _turnField;

    private CurveEndOpening.TurnField? CurveEndTurnField(Models.Track.Track track, Boundary? boundary,
        List<Vec3>? headlandLine, double headlandWidth)
    {
        var key = (track, track.Points, track.Points.Count, boundary, headlandLine, headlandWidth);
        if (!ReferenceEquals(key.track, _turnFieldKey.Track) || !ReferenceEquals(key.Points, _turnFieldKey.Points)
            || key.Count != _turnFieldKey.Count || !ReferenceEquals(boundary, _turnFieldKey.Boundary)
            || !ReferenceEquals(headlandLine, _turnFieldKey.Headland) || headlandWidth != _turnFieldKey.Width)
        {
            _turnFieldKey = key;
            _turnField = track.Points.Count > 2 && !track.IsClosed && !track.IsPivot
                ? CurveEndOpening.Build(track.Points, boundary, headlandLine, headlandWidth)
                : null;
        }
        return _turnField;
    }

    /// <summary>
    /// The line AutoSteer steers on the pass it is on now, when that is not the plain pass (bent
    /// round Go around obstacles, moved for a front implement): last cycle's, and only when it was
    /// made for this track, its points and this pass (the nudge and the implement's side shift
    /// with it). Null otherwise, and the guards walk the pass. A bend kept for another pass let the
    /// outside-fence guard walk a line the tractor was no longer on. Fork only.
    /// </summary>
    private List<Vec3>? SteeredLineNow(Models.Track.Track? track, ConfigurationStore config)
    {
        var last = _lastSteered;
        if (track == null || last.Points == null || !ReferenceEquals(track, last.Track)
            || !ReferenceEquals(track.Points, last.TrackPoints))
            return null;
        double distAway = Models.Track.PassGeometry.Offset(track, _guidanceWorking.HowManyPathsAway,
            config.ActualToolWidth - config.Tool.Overlap, _guidanceWorking.NudgeOffset,
            Models.Track.PassGeometry.ToolShift(config.Tool.Offset, _guidanceWorking.IsHeadingSameWay));
        return Math.Abs(distAway - last.DistAway) < 1e-6 ? last.Points : null;
    }

    // The line a front-mounted implement's pivot steers (FrontToolLine), for the pass, bend and
    // implement it was made for. Cycle-owned. Fork only.
    private (Models.Track.Track? Track, List<Vec3>? TrackPoints, double DistAway, List<Vec3>? Bent, int Count,
        bool Closed, double Reach, double MinRadius, double PassRadius, bool Forward) _frontLineKey;
    private List<Vec3>? _frontLine;

    /// <summary>A front implement's line is followed by <see cref="Track.FrontToolFollower"/> near it
    /// (true, the default); false leaves it to Pure Pursuit, as before, for tests that compare the two.
    /// Fork only.</summary>
    public bool FrontToolFollowerEnabled { get; set; } = true;

    private List<Vec3>? FrontToolSteered(Models.Track.Track track, double distAway, List<Vec3>? bent,
        Models.Track.Track steered, bool forward)
    {
        var config = _configStore;
        // The working point ahead of the rear axle: the vehicle's front hitch plus the tool's distance from it (#547).
        double reach = Math.Abs(Models.Tool.RigGeometry.AttachX(config.Vehicle, config.Tool));
        double minRadius = config.Vehicle.MinTurningRadius;
        double passRadius = config.Guidance.UTurnRadius; // the passes' bends are opened to it
        // An open pass's line depends on the way it is driven (FrontToolLine.TowedShifts), and so
        // does a lap bent round Go around obstacles, moved by the pull as a loop (fork only).
        bool towedLap = steered.IsClosed && bent != null;
        if (steered.IsClosed && !towedLap) forward = true;
        var key = (track, track.Points, distAway, bent, steered.Points.Count, steered.IsClosed, reach, minRadius, passRadius, forward);
        if (!ReferenceEquals(key.track, _frontLineKey.Track) || !ReferenceEquals(key.Points, _frontLineKey.TrackPoints)
            || key.distAway != _frontLineKey.DistAway || !ReferenceEquals(bent, _frontLineKey.Bent)
            || key.Count != _frontLineKey.Count || key.IsClosed != _frontLineKey.Closed
            || reach != _frontLineKey.Reach || minRadius != _frontLineKey.MinRadius
            || passRadius != _frontLineKey.PassRadius || forward != _frontLineKey.Forward)
        {
            // The line first, then the key with it: a line that failed is not taken for this pass's.
            var line = Track.FrontToolLine.Steered(steered.Points, steered.IsClosed, reach, minRadius, forward, towedLap);
            _frontLine = line;
            _frontLineKey = key;
        }
        return _frontLine;
    }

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

    private (double steerAngle, double xte, double goalE, double goalN, string? statusMessage, bool hasLine, bool atEnd, bool unfitAhead)?
        CalculateTrackGuidance(
            Position currentPosition, Models.Track.Track track, int passNumber, double nudgeOffset,
            double driftedEasting, double driftedNorthing, double headingRad,
            bool isYouTurnTriggered, Boundary? boundary)
    {
        var config = _configStore;

        double speedKmh = currentPosition.Speed * 3.6;
        double lookAhead = GoalLookAhead(speedKmh);

        // Steer axle position
        double steerE = driftedEasting + Math.Sin(headingRad) * config.Vehicle.Wheelbase;
        double steerN = driftedNorthing + Math.Cos(headingRad) * config.Vehicle.Wheelbase;

        // Calculate parallel offset: the line that puts the tool on the pass (#446)
        bool isHeadingSameWay = _guidanceWorking.IsHeadingSameWay;
        double widthMinusOverlap = config.ActualToolWidth - config.Tool.Overlap;
        double distAway = Models.Track.PassGeometry.Offset(track, passNumber, widthMinusOverlap, nudgeOffset,
            Models.Track.PassGeometry.ToolShift(config.Tool.Offset, isHeadingSameWay));

        if (_cycleCounter % 50 == 0)
        {
            Console.WriteLine($"[Guidance] pass={passNumber} distAway={distAway:F1} pivot=({driftedEasting:F1},{driftedNorthing:F1}) h={headingRad*180/Math.PI:F1}");
        }

        Models.Track.Track currentTrack;
        string? statusMessage = null;

        // Curve tracks are extended along their (smoothed) end tangents so the STEERING
        // line is the SAME extended curve the U-turn is built from. Otherwise the offset
        // guidance line stops at the recorded curve's end and the tractor approaches at the
        // curve's local heading, while the U-turn entry leg sits on the straight tangent
        // extension — a heading step at the algorithm handoff (the entry "hunt"). Extending
        // the steering line lets the tractor commit to the extension direction during the
        // (smooth) approach instead. No-op for closed loops.
        bool extendCurve = track.Points.Count > 2 && !track.IsClosed;

        if (Math.Abs(distAway) < 0.01)
        {
            currentTrack = extendCurve
                ? new Models.Track.Track
                {
                    Name = $"{track.Name} (path {passNumber})",
                    Points = CurveProcessing.ExtendCurveEnds(track.Points),
                    Type = track.Type, IsVisible = true, IsActive = true, IsClosed = track.IsClosed
                }
                : track;
        }
        else
        {
            var cached = _offsetPasses.Get(track, distAway, _configStore.Guidance.UTurnRadius);
            double percentRemoved = cached.PercentRemoved;
            var offsetPoints = extendCurve ? CurveProcessing.ExtendPass(cached) : new List<Vec3>(cached.Points);

            // Warn on tight curves
            if (percentRemoved > 10 && passNumber != _lastWarnedPathsAway)
            {
                if ((DateTime.Now - _lastCurveLimitWarning).TotalSeconds > 10)
                {
                    _lastCurveLimitWarning = DateTime.Now;
                    _lastWarnedPathsAway = passNumber;

                    double minRadius = CurveProcessing.CalculateMinRadiusOfCurvature(track.Points);
                    int maxPasses = CurveProcessing.CalculateMaxInwardPasses(track.Points, widthMinusOverlap);
                    statusMessage = $"Curve too tight! {percentRemoved:F0}% removed. Max ~{maxPasses} inward passes (min radius: {minRadius:F1}m)";
                }
            }

            currentTrack = new Models.Track.Track
            {
                Name = $"{track.Name} (path {passNumber})",
                Points = offsetPoints,
                Type = track.Type,
                IsVisible = true,
                IsActive = true,
                // Preserve closed-loop flag so guidance wraps at the seam rather
                // than treating an offset boundary loop as an open polyline (#422).
                IsClosed = track.IsClosed
            };

            // No pass here: the offset removed all of it (#694). Nothing to steer to, as in
            // AgOpenGPS, whose empty pass sends the module its no-line distance (32000).
            if (offsetPoints.Count < 2)
                return (0, 0, 0, 0, statusMessage, false, false, false);
        }

        // Round the Go around obstacles on this pass, tractor and implement kept out of them. The
        // bend steered is the one the planner and the display use (GoAroundPasses.Current), and
        // it pins the side of each obstacle the tractor is beside. A closed track's lap is bent as
        // a loop and steered as one (fork only).
        var lapPoints = currentTrack.Points; // the pass before the bend: a lap's neck test reads it
        // The pins of obstacles left behind are let go before the bend is asked for: the first bend
        // on another pass is made without them, as the planner's is.
        // Backing up nothing is passed: what trails then is the tractor's front and a front implement.
        double? travelHeading = _isReverse ? null : headingRad;
        _goAround.LetGo(track, distAway, driftedEasting, driftedNorthing, travelHeading);
        var bend = GoRoundBend(track, distAway, currentTrack.Points, boundary, report: true, Track.GoAroundPasses.Lap.Whole);
        var bent = bend != null && bend.GoneRound.Count > 0 ? bend.Points : null;
        if (bent != null)
            currentTrack = new Models.Track.Track
            {
                Name = currentTrack.Name, Points = bent, Type = track.Type, IsVisible = true, IsActive = true,
                IsClosed = track.IsClosed
            };
        _goAround.Steered(track, distAway, bend, driftedEasting, driftedNorthing, travelHeading);
        // A line bent or straightened has other points: find the nearest one afresh.
        bool lineChanged = !ReferenceEquals(bent, _lastSteerBend);
        _lastSteerBend = bent;

        // A front-mounted implement runs outside the pivot's line round a bend: the pivot steers
        // inside it, so the implement runs on the pass (FrontToolLine). The same points, moved.
        // Fork only.
        bool frontMoved = false;
        if (Models.Tool.RigGeometry.Mount(config.Tool) == Models.Tool.ToolMount.FrontFixed && currentTrack.Points.Count > 2
            && FrontToolSteered(track, distAway, bent, currentTrack, isHeadingSameWay) is { } frontLine)
        {
            currentTrack = new Models.Track.Track
            {
                Name = currentTrack.Name, Points = frontLine, Type = currentTrack.Type,
                IsVisible = true, IsActive = true, IsClosed = currentTrack.IsClosed
            };
            frontMoved = true;
        }
        _lastSteered = (track, track.Points, distAway, bent != null || frontMoved ? currentTrack.Points : null);

        if (_cycleCounter % 50 == 0 && currentTrack.Points.Count >= 2)
        {
            var p0 = currentTrack.Points[0];
            var pN = currentTrack.Points[^1];
            Console.WriteLine($"[Guidance] track: ({p0.Easting:F1},{p0.Northing:F1})->({pN.Easting:F1},{pN.Northing:F1})");
        }


        // Build guidance input
        var input = new Models.Track.TrackGuidanceInput
        {
            Track = currentTrack,
            PivotPosition = new Vec3(driftedEasting, driftedNorthing, headingRad),
            SteerPosition = new Vec3(steerE, steerN, headingRad),
            UseStanley = config.Guidance.IsStanley,
            StanleyHeadingErrorGain = StanleyHeadingGain,
            StanleyDistanceErrorGain = StanleyDistanceGain,
            StanleyIntegralGain = config.Guidance.StanleyIntegralGainAB,
            IsHeadingSameWay = isHeadingSameWay,
            Wheelbase = config.Vehicle.Wheelbase,
            MaxSteerAngle = config.Vehicle.MaxSteerAngle,
            GoalPointDistance = lookAhead,
            // Side-hill compensation (AgOpenGPS gyd.sideHillCompFactor): steer += roll × −factor.
            SideHillCompFactor = config.AutoSteer.SideHillCompensation,
            PurePursuitIntegralGain = config.Guidance.PurePursuitIntegralGain,
            FixHeading = headingRad,
            AvgSpeed = speedKmh,
            IsReverse = _isReverse,
            IsAutoSteerOn = true,
            IsYouTurnTriggered = isYouTurnTriggered,
            ImuRoll = _roll, // 0 with no roll source → no side-hill term (#110)
            PreviousState = _trackGuidanceState,
            // Re-acquire the nearest segment globally on engage AND whenever the
            // travel direction along the track flips — otherwise a stranded local
            // index can't recover and the vehicle keeps steering off the wrong
            // part of the loop (#422). Steady-state stays local.
            FindGlobalNearest = _trackGuidanceState == null || isHeadingSameWay != _lastHeadingSameWay || lineChanged,
            CurrentLocationIndex = _trackGuidanceState?.CurrentLocationIndex ?? 0
        };
        _lastHeadingSameWay = isHeadingSameWay;

        var output = _trackGuidanceService.CalculateGuidance(input);

        // On a front implement's line, near it, Pure Pursuit's early turn into a bend and out of it
        // is swung out by the implement's reach: the wheels follow the line's own bend there instead
        // (FrontToolFollower), blended in from Pure Pursuit as the tractor comes onto the line. Not
        // with Stanley, reversing or in a U-turn. Fork only.
        if (frontMoved && FrontToolFollowerEnabled && !config.Guidance.IsStanley && !_isReverse && !isYouTurnTriggered
            && output.State != null
            && Track.FrontToolFollower.Steer(currentTrack.Points, currentTrack.IsClosed, output.CurrentLocationIndex,
                output.State.IsHeadingSameWay, driftedEasting, driftedNorthing, headingRad,
                GoalLookAheadFor(speedKmh, 0), Math.Abs(currentPosition.Speed), config.Vehicle.Wheelbase) is { Weight: > 0 } follow)
        {
            double sideHill = _roll != 88888 ? _roll * -config.AutoSteer.SideHillCompensation : 0;
            double steer = follow.Weight * (follow.SteerDeg + sideHill) + (1 - follow.Weight) * output.SteerAngle;
            output.SteerAngle = Math.Clamp(steer, -config.Vehicle.MaxSteerAngle, config.Vehicle.MaxSteerAngle);
            output.GuidanceLineSteerAngle = (short)(output.SteerAngle * 100);
        }

        // Store state for next iteration
        _trackGuidanceState = output.State;
        if (_trackGuidanceState != null)
            _trackGuidanceState.CurrentLocationIndex = output.CurrentLocationIndex;

        _lastLineXte = output.CrossTrackError; // from the bent line: the Go around net (5b'') reads it

        // A bend round a Go around obstacle a few seconds ahead and the tractor too fast for it: the
        // speed to slow down to, with a sound (only a warning: nothing steers or slows). Pure Pursuit
        // only: the cut is worked out with its look-ahead. Fork only.
        if (bent != null && bend != null && !_isReverse && !config.Guidance.IsStanley)
        {
            var follower = new Track.GoAroundSpeed.Follower(config.Vehicle.Wheelbase, config.Vehicle.MaxSteerAngle,
                LookAheadHold, config.Guidance.GoalPointLookAheadMult, config.Guidance.MinLookAheadDistance);
            if (_goAroundSpeed.Check(track, distAway, bend, currentTrack.Points, driftedEasting, driftedNorthing, headingRad,
                    speedKmh, follower, _goAround.SafetyMargin) is { } slow)
            {
                _goAroundSpeedNotice = slow.Notice;
                _audioService.Play(SoundEffect.GoAroundSlowDown);
                _logger.LogInformation("[Go around] {Line}", slow.LogLine);
            }
        }
        else if (bent == null)
            _goAroundSpeed.Reset();

        // A closed track's pass that does not fit ahead (a neck of the field narrower than twice
        // the pass's offset, where the offset joins across it along the fence): AutoSteer goes off
        // 10 m plus 2 s of travel before it, as before a U-turn obstacle with no turn. Only passes
        // with such a stretch get a look, and the stretch is found once per pass. Fork only.
        // A lap bent round Go around obstacles is looked at on the lap as offset, which the marks
        // are for: the bend only moves the line away from the obstacles.
        bool unfitAhead = false;
        if (track.IsClosed && Math.Abs(distAway) >= 0.01
            && PassUnfit(track, distAway) is { } unfit
            && unfit.Length == lapPoints.Count)
        {
            int at = bent == null && output.CurrentLocationIndex >= 0 && output.CurrentLocationIndex < unfit.Length
                ? output.CurrentLocationIndex
                : CurveProcessing.NearestIndex(lapPoints, driftedEasting, driftedNorthing);
            double travel = _isReverse ? headingRad + Math.PI : headingRad;
            double reach = ObstacleStopDistance + ObstacleStopSeconds * Math.Abs(currentPosition.Speed);
            unfitAhead = CurveProcessing.UnfitAhead(lapPoints, unfit, at, travel, reach);
        }
        // An implement shifted to one side runs on the pass's centre, the tool offset beside the
        // line steered: across a neck the tractor's line can fit where the implement's does not
        // (shifted away from the fence the laps follow, it is that much nearer the fence across
        // the neck). Where the implement's own line does not fit ahead counts too.
        if (!unfitAhead && track.IsClosed && Math.Abs(config.Tool.Offset) >= 0.01)
        {
            double toolDist = Models.Track.PassGeometry.Offset(track, passNumber, widthMinusOverlap, nudgeOffset);
            if (Math.Abs(toolDist) >= 0.01 && PassUnfit(track, toolDist) is { } toolUnfit)
            {
                var toolPass = _offsetPasses.Get(track, toolDist, config.Guidance.UTurnRadius).Points;
                if (toolUnfit.Length == toolPass.Count)
                {
                    double travel = _isReverse ? headingRad + Math.PI : headingRad;
                    double reach = ObstacleStopDistance + ObstacleStopSeconds * Math.Abs(currentPosition.Speed);
                    unfitAhead = CurveProcessing.UnfitAhead(toolPass, toolUnfit,
                        CurveProcessing.NearestIndex(toolPass, driftedEasting, driftedNorthing), travel, reach);
                }
            }
        }

        return (output.SteerAngle, output.CrossTrackError, output.GoalPoint.Easting, output.GoalPoint.Northing,
                statusMessage, true, output.IsAtEndOfTrack, unfitAhead);
    }

    /// <summary>
    /// Contour for one cycle (#110), like AgOpenGPS: record the pivot (+ tool offset) as a
    /// strip while any section paints, each time it has moved a third of a width (or 1 m);
    /// with the contour button on, rebuild the guidance line and compute steering against
    /// it (also when not engaged, for the XTE display). Returns null with no usable line.
    /// </summary>
    private ContourSteer? ProcessContour(bool contourOn, bool hasActiveField,
        double pivotE, double pivotN, double headingRad, double antennaE, double antennaN,
        double speedKmh, bool autoSteerEngaged, out Models.Track.Track? displayTrack)
    {
        var config = _configStore;
        var pivot = new Vec3(pivotE, pivotN, headingRad);
        ContourSteer? steer = null;
        lock (_contourLock)
        {
            _contour.FollowAutoSteer(autoSteerEngaged); // before the rebuild: lock the current line
            if (hasActiveField)
            {
                double contourWidth = (config.ActualToolWidth - config.Tool.Overlap) / 3.0;
                double moved = _lastContourPos is { } lp
                    ? Math.Sqrt((pivotE - lp.Easting) * (pivotE - lp.Easting) + (pivotN - lp.Northing) * (pivotN - lp.Northing))
                    : double.MaxValue;
                if (moved > Math.Min(contourWidth, 1.0))
                {
                    bool painting = false;
                    var states = _sectionControlService.SectionStates;
                    for (int i = 0; i < states.Count && !painting; i++) painting = states[i].IsMappingOn;
                    _contour.Record(painting, pivot, config.Tool.Offset);

                    var p = ContourParamsFor(speedKmh);
                    if (contourOn)
                        _contour.BuildContourGuidanceLine(pivot, headingRad, p,
                            Clock.Current.GetTimestamp() / (double)Clock.Current.Frequency, autoSteerEngaged);
                    _lastContourPos = new Vec2(pivotE, pivotN);
                }
            }

            if (contourOn)
            {
                var p = ContourParamsFor(speedKmh);
                double wb = config.Vehicle.Wheelbase;
                var steerPos = new Vec3(pivotE + Math.Sin(headingRad) * wb, pivotN + Math.Cos(headingRad) * wb, headingRad);
                steer = _contour.DistanceFromContourLine(pivot, steerPos, new Vec2(antennaE, antennaN), headingRad,
                    p, speedKmh, _isReverse, autoSteerEngaged, _roll);
            }

            // Display: the line as a track (rebuilt only when it changes) and the reference strip.
            if (_contour.LineVersion != _contourLineVersion)
            {
                _contourLineVersion = _contour.LineVersion;
                _contourDisplayTrack = _contour.Line.Count >= 2
                    ? new Models.Track.Track
                    {
                        Name = "Contour", Points = new List<Vec3>(_contour.Line),
                        Type = Models.Track.TrackType.Contour, IsVisible = true, IsActive = true,
                    }
                    : null;
            }
            displayTrack = contourOn ? _contourDisplayTrack : null;

            int sn = contourOn && _contour.Line.Count >= 2 ? _contour.StripNum : -1;
            var key = (sn, sn >= 0 ? _contour.Strips[sn].Count : 0);
            if (key != _contourRefKey)
            {
                _contourRefKey = key;
                _contourRefShown = sn >= 0 ? new List<Vec3>(_contour.Strips[sn]) : null;
            }
            _contourLockedShown = contourOn && _contour.IsLocked;
            _contourHasPending = _contour.PendingSave.Count > 0;

            // Look along the line ahead for a stretch that can't be driven as a lap, early enough
            // for the operator to take over; the alarm sounds once as it appears.
            // Checked again when the line changes or the tractor has moved a metre.
            if (!contourOn || _contour.Line.Count < 3)
            {
                _contourAhead = (ContourAhead.Clear, 0);
                _contourAheadVersion = -1;
            }
            else if (_contour.LineVersion != _contourAheadVersion
                || Math.Abs(pivotE - _contourAheadPos.Easting) + Math.Abs(pivotN - _contourAheadPos.Northing) > 1)
            {
                _contourAheadVersion = _contour.LineVersion;
                _contourAheadPos = new Vec2(pivotE, pivotN);
                var ahead = ContourAheadCheck.Check(_contour.Line, _contourAheadPos, headingRad,
                    ContourAheadCheck.Reach(speedKmh), _isPointCovered, config.Guidance.UTurnRadius);
                if (ahead.What != ContourAhead.Clear && _contourAhead.What != ahead.What && autoSteerEngaged)
                    _audioService.Play(SoundEffect.BoundaryAlarm);
                _contourAhead = ahead;
            }
        }
        return steer;
    }

    /// <summary>What the contour line ahead holds (<see cref="ContourAheadCheck"/>), and how far ahead.</summary>
    private (ContourAhead What, double AtM) _contourAhead;
    private int _contourAheadVersion = -1;
    private Vec2 _contourAheadPos;

    private ContourParams ContourParamsFor(double speedKmh)
    {
        var c = _configStore;
        return new ContourParams(
            c.ActualToolWidth, c.Tool.Overlap, c.Tool.Offset,
            c.Guidance.IsStanley, c.Guidance.StanleyHeadingErrorGain, c.Guidance.StanleyDistanceErrorGain,
            c.Vehicle.Wheelbase, c.Vehicle.MaxSteerAngle, c.Guidance.PurePursuitIntegralGain,
            c.AutoSteer.SideHillCompensation, GoalLookAheadFor(speedKmh, _contour.LastCrossTrackError, tuned: false));
    }

    /// <summary>
    /// Pure Pursuit look-ahead distance (m), AgOpenGPS CVehicle.UpdateGoalPointDistance:
    /// speed × 0.05 × mult × H + H, where H is the hold look-ahead on the line
    /// (|XTE| ≤ 0.1 m), hold × acquire factor off it (≥ 0.4 m), blended in between;
    /// at least the min look-ahead (AgOpenGPS 2 m). XTE is last cycle's (#110).
    /// </summary>
    private double GoalLookAhead(double speedKmh) => GoalLookAheadFor(speedKmh, _lastCrossTrackError);

    private double GoalLookAheadFor(double speedKmh, double lastXte, bool tuned = true)
    {
        var g = _configStore.Guidance;
        double hold = tuned ? LookAheadHold : g.GoalPointLookAheadHold;
        double acquire = hold * g.GoalPointAcquireFactor;
        double xte = Math.Abs(lastXte);
        double h = xte <= 0.1 ? hold
                 : xte >= 0.4 ? acquire
                 : acquire + (1 - (xte - 0.1) / 0.3) * (hold - acquire);
        double d = Math.Abs(speedKmh) * 0.05 * g.GoalPointLookAheadMult * h + h;
        return Math.Max(g.MinLookAheadDistance, d);
    }

    /// <summary>
    /// Display-only guidance for free-drive: the steer angle the steering would command if
    /// engaged right now (the steer bar, #479) and the Pure Pursuit goal point it would chase
    /// (#95), on the pass the display line shows. Stateless — no PreviousState and a fresh
    /// global nearest search — so the integrals and the nearest-segment memory the engaged
    /// path keeps in _trackGuidanceState are untouched. Returns null when the track is
    /// degenerate; Goal is null under Stanley, which has no look-ahead target (#99).
    /// </summary>
    private (double SteerAngle, Vec2? Goal)? CalculateDisplayGuidance(
        Position pos, Models.Track.Track displayTrack,
        double pivotEasting, double pivotNorthing, double headingRad)
    {
        var config = _configStore;
        bool stanley = config.Guidance.IsStanley;
        double speedKmh = pos.Speed * 3.6;
        var output = _trackGuidanceService.CalculateGuidance(new Models.Track.TrackGuidanceInput
        {
            Track = displayTrack,
            PivotPosition = new Vec3(pivotEasting, pivotNorthing, headingRad),
            SteerPosition = new Vec3(
                pivotEasting + Math.Sin(headingRad) * config.Vehicle.Wheelbase,
                pivotNorthing + Math.Cos(headingRad) * config.Vehicle.Wheelbase,
                headingRad),
            UseStanley = stanley,
            StanleyHeadingErrorGain = StanleyHeadingGain,
            StanleyDistanceErrorGain = StanleyDistanceGain,
            Wheelbase = config.Vehicle.Wheelbase,
            MaxSteerAngle = config.Vehicle.MaxSteerAngle,
            GoalPointDistance = GoalLookAhead(speedKmh),
            FixHeading = headingRad,
            AvgSpeed = speedKmh,
            IsAutoSteerOn = false,
            ImuRoll = 88888,
            PreviousState = null,
            FindGlobalNearest = true,
        });
        // CalculateGuidance flags an unusable track/segment with a 32000 m distance.
        if (output.DistanceFromLinePivot >= 32000) return null;
        return (output.SteerAngle, stanley ? null : output.GoalPoint);
    }

    /// <summary>
    /// Display-only track update: finds nearest pass and updates map, without steering.
    /// Returns the detected nearest pass number, the offset display track and the pivot's
    /// cross-track error to it (m, the engaged guidance's sign) for the light bar.
    /// </summary>
    private (Models.Track.Track Track, List<Vec3> Points, int Pass, double Width, double Nudge, bool Extend, double Radius, int Piece, bool[]? Unfit) _toolPassKey;
    private IReadOnlyList<Vec3>? _toolPass;

    /// <summary>
    /// Where the tool runs on the pass shown: the pass's centre, without the tool shift the
    /// tractor's line has (PassGeometry). The map draws the tool's width along it, as AgOpenGPS's
    /// shadow on the current AB line shows where the tool will land; on a curve it follows the
    /// pass, its corners rounded as the tractor will drive them. The same list until the pass
    /// changes. On a closed track, only the stretch of the pass that fits nearest the tractor
    /// (<see cref="CurveProcessing.PassUnfit"/>): another list when the tractor comes nearer
    /// another stretch of the same pass.
    /// </summary>
    private IReadOnlyList<Vec3> ToolPass(Models.Track.Track track, int pass, double widthMinusOverlap, double nudge, bool extend,
        double easting, double northing)
    {
        double radius = _configStore.Guidance.UTurnRadius;
        double dist = Models.Track.PassGeometry.Offset(track, pass, widthMinusOverlap, nudge);
        // A closed track's pass that does not fit everywhere: the stretch that fits nearest the
        // tractor (found each cycle only on such a pass).
        bool[]? unfit = track.IsClosed && Math.Abs(dist) >= 0.01 ? PassUnfit(track, dist) : null;
        int piece = unfit != null ? CurveProcessing.FitPieceStart(_offsetPasses.Get(track, dist, radius).Points, unfit, easting, northing) : 0;
        // The track's own list and the unfit marks too: an edit replaces the list (the same length
        // or not), and the marks are made again with the turn radius and the tolerance.
        var key = (track, track.Points, pass, widthMinusOverlap, nudge, extend, radius, piece, unfit);
        if (_toolPass != null && ReferenceEquals(_toolPassKey.Track, track) && ReferenceEquals(_toolPassKey.Points, track.Points)
            && ReferenceEquals(_toolPassKey.Unfit, unfit)
            && _toolPassKey.Pass == pass && _toolPassKey.Width == widthMinusOverlap && _toolPassKey.Nudge == nudge
            && _toolPassKey.Extend == extend && _toolPassKey.Radius == radius && _toolPassKey.Piece == piece) return _toolPass;
        IReadOnlyList<Vec3> line;
        if (track.Points.Count == 2)
        {
            var a = track.Points[0];
            var b = track.Points[1];
            double right = Math.Atan2(b.Easting - a.Easting, b.Northing - a.Northing) + Math.PI / 2;
            double de = Math.Sin(right) * dist, dn = Math.Cos(right) * dist;
            line = new List<Vec3> { new(a.Easting + de, a.Northing + dn, a.Heading), new(b.Easting + de, b.Northing + dn, b.Heading) };
        }
        else
        {
            var made = Math.Abs(dist) < 0.01 ? CurveProcessing.ReferencePass(track.Points, track.IsClosed) : _offsetPasses.Get(track, dist, radius);
            line = unfit != null && unfit.Length == made.Points.Count ? CurveProcessing.FitPieceFrom(made.Points, unfit, piece)
                : extend ? CurveProcessing.ExtendPass(made) : made.Points;
        }
        _toolPassKey = key;
        return _toolPass = line;
    }

    /// <summary>The pass a planned or driven U-turn lands on, if one is planned.</summary>
    private int? TurnTargetPass() =>
        _youTurn.TurnPath is { Count: > 0 } ? _youTurn.ReturnPassTargetPath ?? _youTurn.PlannedNextPath : null;

    private (Models.Track.Track Track, List<Vec3> Points, int Pass, double Width, double Nudge, double Shift, bool Extend, int Count, int? Target) _guideKey;
    private IReadOnlyList<IReadOnlyList<Vec3>>? _guideLines;

    /// <summary>
    /// Where a closed track's pass does not fit (<see cref="CurveProcessing.PassUnfit"/>): nearer
    /// the reference than its offset by more than half a pass (never under 0.5 m), so there it runs
    /// nearer the next pass out than its own. Across a neck of the field narrower than twice the
    /// pass's offset the offset joins the pass along the fence (a tester's field: 0.1 m from it with
    /// an 8 m boom); a passage only a little narrower leaves the pass a metre or two in, which
    /// AutoSteer drives. Fork only.
    /// </summary>
    private bool[]? PassUnfit(Models.Track.Track track, double distAway)
    {
        double half = (_configStore.ActualToolWidth - _configStore.Tool.Overlap) / 2;
        return _offsetPasses.Unfit(track, distAway, _configStore.Guidance.UTurnRadius, Math.Max(0.5, half));
    }

    // The pass's own list and its unfit marks are made again when the track's points, the turn
    // radius or the tolerance change (OffsetPassCache), so they stand for all of those.
    private (List<Vec3> Pass, bool[] Unfit, int Start) _fitPieceKey;
    private Models.Track.Track? _fitPiece;

    /// <summary>
    /// The pass shown on a closed track: where part of it does not fit (a neck of the field
    /// narrower than twice its offset, <see cref="CurveProcessing.PassUnfit"/>), only the stretch
    /// that fits nearest the tractor, so the line across the neck along the fence is not shown as
    /// one to follow. The whole pass otherwise. Kept while the stretch is the same. Fork only.
    /// </summary>
    private Models.Track.Track FitPieceShown(Models.Track.Track track, double distAway, Models.Track.Track shown,
        double easting, double northing)
    {
        var unfit = PassUnfit(track, distAway);
        if (unfit == null || unfit.Length != shown.Points.Count) return shown;
        int start = CurveProcessing.FitPieceStart(shown.Points, unfit, easting, northing);
        var key = (shown.Points, unfit, start);
        if (_fitPiece != null && ReferenceEquals(_fitPieceKey.Pass, key.Points) && ReferenceEquals(_fitPieceKey.Unfit, unfit)
            && _fitPieceKey.Start == start) return _fitPiece;
        _fitPieceKey = key;
        return _fitPiece = new Models.Track.Track
        {
            Name = shown.Name,
            Points = CurveProcessing.FitPieceFrom(shown.Points, unfit, start),
            Type = shown.Type,
            IsVisible = true,
            IsActive = true
        };
    }

    /// <summary>
    /// The extra guidelines of a track: <paramref name="count"/> passes each side of
    /// <paramref name="pass"/>, offset from the reference with the collision test like the pass
    /// itself, so they round off at corners instead of pinching into spikes or folding over on a
    /// tight bend (#450). Adjacent passes are driven the other way, so the tool offset moves to
    /// the other side on every other one, as in AgOpenGPS (CABCurve.BuildCurveGuidelines). The
    /// same list is returned until the pass or the setting changes. With skip rows the pass a
    /// turn lands on can be driven either way, so while a turn is planned the alternation starts
    /// from its <paramref name="turnTarget"/>, driven the other way: the turn ends on a line (#591).
    /// A water pivot has none: AgOpenGPS builds side guidelines only for tracks that aren't a
    /// pivot (CABCurve.BuildCurveCurrentList), and rings round the centre were drawn (#590).
    /// </summary>
    private IReadOnlyList<IReadOnlyList<Vec3>> GuideLines(Models.Track.Track track, int pass, double widthMinusOverlap,
        double nudge, double toolShift, bool extend, int count, int? turnTarget)
    {
        if (track.IsPivot) return Array.Empty<IReadOnlyList<Vec3>>();
        var key = (track, track.Points, pass, widthMinusOverlap, nudge, toolShift, extend, count, turnTarget);
        if (_guideLines != null && _guideKey.Equals(key)) return _guideLines;

        var lines = new List<IReadOnlyList<Vec3>>(2 * count);
        for (int k = 1; k <= count; k++)
            foreach (int side in new[] { -1, 1 })
            {
                int q = pass + side * k;
                double shift = Models.Track.PassGeometry.IsDrivenOtherWay(q, pass, turnTarget) ? -toolShift : toolShift;
                double dist = Models.Track.PassGeometry.Offset(track, q, widthMinusOverlap, nudge, shift);
                if (track.Points.Count == 2)
                {
                    // An AB line: A and B moved sideways; the map draws it across the field.
                    var a = track.Points[0];
                    var b = track.Points[1];
                    double right = Math.Atan2(b.Easting - a.Easting, b.Northing - a.Northing) + Math.PI / 2;
                    double de = Math.Sin(right) * dist, dn = Math.Cos(right) * dist;
                    lines.Add(new List<Vec3> { new(a.Easting + de, a.Northing + dn, a.Heading), new(b.Easting + de, b.Northing + dn, b.Heading) });
                    continue;
                }
                var made = Math.Abs(dist) < 0.01 ? CurveProcessing.ReferencePass(track.Points, track.IsClosed) : _offsetPasses.Get(track, dist, _configStore.Guidance.UTurnRadius);
                if (made.Points.Count < 2) continue; // no pass there (#694)
                // A closed track's pass is drawn only where it fits (CurveProcessing.PassUnfit).
                if (track.IsClosed && PassUnfit(track, dist) is { } unfit
                    && unfit.Length == made.Points.Count)
                {
                    lines.AddRange(CurveProcessing.FitPieces(made.Points, unfit));
                    continue;
                }
                lines.Add(extend ? CurveProcessing.ExtendPass(made) : made.Points);
            }
        _guideKey = key;
        return _guideLines = lines;
    }

    // Passes of the active track wholly outside the hard outer boundary (HardFencePasses), worked out
    // once each and kept until the track, its points, the fence, the width or the nudge change.
    // Cycle-owned. Fork only.
    private readonly Dictionary<int, bool> _outsidePasses = new();
    private Models.Track.Track? _outsideTrack;
    private object? _outsidePoints;
    private int _outsideCount;
    private BoundaryPolygon? _outsideFence;
    private double _outsideWidth, _outsideNudge;
    private string? _passNotice;

    /// <summary>Whether pass <paramref name="pass"/> of <paramref name="track"/> lies wholly outside the
    /// hard outer boundary of <paramref name="boundary"/> (none, or a soft one: never).</summary>
    private bool PassOutsideHardFence(Models.Track.Track track, int pass, double nudge, Boundary? boundary)
    {
        if (boundary?.OuterBoundary is not { IsHard: true, IsValid: true } fence) return false;
        double width = _configStore.ActualToolWidth - _configStore.Tool.Overlap;
        if (width < 0.1) width = 1.0;
        if (!ReferenceEquals(track, _outsideTrack) || !ReferenceEquals(track.Points, _outsidePoints)
            || track.Points.Count != _outsideCount || !ReferenceEquals(fence, _outsideFence)
            || width != _outsideWidth || nudge != _outsideNudge)
        {
            _outsidePasses.Clear();
            _outsideTrack = track;
            _outsidePoints = track.Points;
            _outsideCount = track.Points.Count;
            _outsideFence = fence;
            _outsideWidth = width;
            _outsideNudge = nudge;
        }
        if (_outsidePasses.TryGetValue(pass, out bool outside)) return outside;
        outside = HardFencePasses.WhollyOutside(track, Models.Track.PassGeometry.Offset(track, pass, width, nudge), fence);
        if (_outsidePasses.Count > 4 * HardFencePasses.MaxSearch) _outsidePasses.Clear();
        _outsidePasses[pass] = outside;
        return outside;
    }

    private string? TakePassNotice()
    {
        var notice = _passNotice;
        _passNotice = null;
        return notice;
    }

    /// <summary>The last cycle's steer angle (°, + = right) when a line was steered or shown, else
    /// null: the curve the fence guard looks along (<see cref="HardFenceGuard"/>).</summary>
    private double? _lastLineSteerAngle;

    private const double PassPickIntervalSeconds = 0.66;
    private Models.Track.Track? _passPickTrack;
    private long _lastPassPick;

    private (int nearestPass, Models.Track.Track? displayTrack, double xte, bool onReference) UpdateDisplayTrack(
        Position pos, Models.Track.Track track, int passNumber, double nudgeOffset,
        double pivotEasting, double pivotNorthing,
        double sampleEasting, double sampleNorthing, Boundary? boundary)
    {
        var config = _configStore;
        double widthMinusOverlap = config.ActualToolWidth - config.Tool.Overlap;
        if (widthMinusOverlap < 0.1) widthMinusOverlap = 1.0;

        // Nearest-pass selection uses the *lookahead* sample (hysteresis: line jumps
        // ahead of the tractor in free-drive). XTE display uses the *pivot* (actual
        // cross-track error from the tractor position). See #261.
        double sampleDist = CalculatePerpendicularDistance(track, sampleEasting, sampleNorthing);

        // Match AgOpen CABLine.BuildCurrentABLineList — subtract the accumulated nudge (and
        // the half width between the reference line and pass 0) before rounding to the
        // nearest pass. Without the nudge, nudging the line perpendicular can cause the
        // auto-select to fight the nudge each cycle.
        // With a tool offset the pass is the one nearest the tool, and the line shown is the one
        // the tractor steers to put the tool on it (#446).
        double toolShift = Models.Track.PassGeometry.ToolShift(config.Tool.Offset, _guidanceWorking.IsHeadingSameWay);
        int nearestPass = Models.Track.PassGeometry.Nearest(track, sampleDist, widthMinusOverlap, nudgeOffset, toolShift);
        // The pass is picked again at most every 0.66 s, as AgOpenGPS (CABLine / CABCurve
        // BuildCurrentLine): between picks the line stays put, so it doesn't flick between two
        // passes when the tractor is halfway. A new track is picked at once.
        long now = Clock.Current.GetTimestamp();
        if (!ReferenceEquals(track, _passPickTrack) || Clock.Current.ElapsedSeconds(_lastPassPick, now) >= PassPickIntervalSeconds)
        {
            _passPickTrack = track;
            _lastPassPick = now;
            // Not a pass wholly outside a hard outer boundary: the nearest one that isn't (fork only).
            if (boundary?.OuterBoundary is { IsHard: true, IsValid: true })
                nearestPass = HardFencePasses.NearestInside(nearestPass, sampleDist,
                    p => PassOutsideHardFence(track, p, nudgeOffset, boundary),
                    p => Models.Track.PassGeometry.Offset(track, p, widthMinusOverlap, nudgeOffset, toolShift));
        }
        else nearestPass = passNumber;
        double distAway = Models.Track.PassGeometry.Offset(track, nearestPass, widthMinusOverlap, nudgeOffset, toolShift);

        // An open curve's pass is extended straight past A and B like the line the tractor steers,
        // the guidelines and the line shown while guiding, whether AutoSteer is engaged or not (#492).
        bool extend = track.Points.Count > 2 && !track.IsClosed;
        bool onReference = Math.Abs(distAway) < 0.01;
        double turnRadius = _configStore.Guidance.UTurnRadius;

        Models.Track.Track resultTrack;
        if (onReference && !extend)
        {
            // On the base track — show reference directly
            resultTrack = track;
        }
        else if (ReferenceEquals(_cachedOffsetSourceTrack, track)
                 && ReferenceEquals(_cachedOffsetSourcePoints, track.Points)
                 && _cachedOffsetSourceCount == track.Points.Count
                 && _cachedOffsetDistAway == distAway
                 && _cachedOffsetTurnRadius == turnRadius
                 && _cachedOffsetTrack != null)
        {
            // Inputs unchanged — reuse last offset track so the downstream
            // ReferenceEquals gate in ApplyResults can actually skip rebuild.
            resultTrack = _cachedOffsetTrack;
        }
        else
        {
            // The extended reference is the line itself: the caller leaves baseTrack out so it
            // isn't drawn twice at the same position.
            // A pass the offset removed altogether has no points: nothing is drawn (#694).
            var pass = onReference ? CurveProcessing.ReferencePass(track.Points, track.IsClosed) : _offsetPasses.Get(track, distAway, turnRadius);
            var offsetPoints = extend ? CurveProcessing.ExtendPass(pass) : new List<Vec3>(pass.Points);
            resultTrack = new Models.Track.Track
            {
                Name = $"{track.Name} (pass {nearestPass})",
                Points = offsetPoints,
                Type = track.Type,
                IsVisible = true,
                IsActive = true
            };
            _cachedOffsetSourceTrack = track;
            _cachedOffsetSourcePoints = track.Points;
            _cachedOffsetSourceCount = track.Points.Count;
            _cachedOffsetDistAway = distAway;
            _cachedOffsetTurnRadius = turnRadius;
            _cachedOffsetTrack = resultTrack;
        }

        // A closed track's pass is shown only where it fits (CurveProcessing.PassUnfit), the
        // stretch nearest the tractor.
        if (track.IsClosed && !onReference)
            resultTrack = FitPieceShown(track, distAway, resultTrack, pivotEasting, pivotNorthing);

        // The pass bent round its Go around obstacles is the line shown, and the light bar
        // shows the distance to it: driving by hand, the operator follows the bend. A closed
        // track's lap too, shown whole or the piece of it that fits (fork only).
        var lapShown = LapShown(track, distAway, resultTrack);
        var bent = GoRoundLine(track, distAway, resultTrack.Points, boundary, lapShown);
        if (bent != null)
        {
            resultTrack = BendTrack(bent, resultTrack.Name, track, lapShown == Track.GoAroundPasses.Lap.Whole);
            onReference = false;
        }

        // Update XTE display — actual pivot distance to the selected pass line.
        double xte = bent != null
            ? CalculatePerpendicularDistance(resultTrack, pivotEasting, pivotNorthing)
            : CalculatePerpendicularDistance(track, pivotEasting, pivotNorthing) - distAway;
        if (!_guidanceWorking.IsHeadingSameWay) xte = -xte; // set for this cycle before any line (#172, #446)
        _lastLineXte = xte;

        _autoSteerService.UpdateGuidanceResults(0, xte);
        return (nearestPass, resultTrack, xte, onReference);
    }

    /// <summary>
    /// Calculate YouTurn path-following guidance. Returns null if no path.
    /// Tuple includes diagnostic fields (anchor indices, anti-tangent guard
    /// firings) that surface on the GuidanceSnapshot so the debug recorder
    /// can correlate steering anomalies with the path-anchor advancement
    /// pattern.
    /// </summary>
    private (double steerAngle, double xte, double goalE, double goalN, bool turnComplete,
             int pointA, int pointB, int pathPointCount, bool antiTangentGuardFired)?
        CalculateYouTurnGuidance(Position currentPosition, List<Vec3> turnPath)
    {
        if (turnPath.Count == 0) return null;

        var config = _configStore;
        double headingRad = currentPosition.Heading * Math.PI / 180.0;
        double speedKmh = currentPosition.Speed * 3.6;

        // Use the SAME speed-scaled look-ahead as track guidance (CalculateTrackGuidance).
        // A fixed hold value here is smaller than the track follower's dynamic look-ahead
        // while moving, so the goal point jumped CLOSER at the track→turn handoff — a sudden
        // sharper steer that made the tractor hunt for ~½ s on entry (exit was gentler
        // because the goal jumped farther). Matching them makes the handoff seamless.
        // The operator's own values, never a tuning run's (LookAheadHold).
        double lookAhead = GoalLookAheadFor(speedKmh, _lastCrossTrackError, tuned: false); // same as track guidance (AgOpenGPS UpdateGoalPointDistance)

        var input = new YouTurnGuidanceInput
        {
            TurnPath = turnPath,
            PivotPosition = new Vec3(currentPosition.Easting, currentPosition.Northing, headingRad),
            // Front (steer) axle — Stanley measures its error there; Pure Pursuit ignores it.
            SteerPosition = new Vec3(
                currentPosition.Easting + Math.Sin(headingRad) * config.Vehicle.Wheelbase,
                currentPosition.Northing + Math.Cos(headingRad) * config.Vehicle.Wheelbase,
                headingRad),
            Wheelbase = config.Vehicle.Wheelbase,
            MaxSteerAngle = config.Vehicle.MaxSteerAngle,
            UseStanley = config.Guidance.IsStanley,
            StanleyHeadingErrorGain = config.Guidance.StanleyHeadingErrorGain,
            StanleyDistanceErrorGain = config.Guidance.StanleyDistanceErrorGain,
            GoalPointDistance = lookAhead,
            UTurnCompensation = config.Guidance.UTurnCompensation,
            FixHeading = headingRad,
            AvgSpeed = speedKmh,
            IsReverse = _isReverse,
            UTurnStyle = config.Guidance.UTurnStyle
        };

        var output = _youTurnGuidanceService.CalculateGuidance(input);

        if (output.IsTurnComplete)
            return (0, 0, 0, 0, true, 0, 0, 0, false);

        return (output.SteerAngle, output.DistanceFromCurrentLine,
            output.GoalPoint.Easting, output.GoalPoint.Northing, false,
            output.PointA, output.PointB, turnPath.Count, output.AntiTangentGuardFired);
    }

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
        var mode = config.Guidance.LineEntryMode;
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
            && !_isReverse && !_youTurn.IsExecuting;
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
        bool snapped = intents.GuidanceSnap.HasValue && !_youTurn.IsExecuting;
        bool joined = autoSteerEngaged && (engagedNow || snapped || trackSwitched);

        // Engaged in the headland with "Ignore worked tracks": the nearest pass still to do that the
        // way through the headland reaches straight, not the pass under the tractor. Renato on Tapada
        // da Casa: "go to the nearest clean pass you can get onto the line well; if it means going in
        // very crooked, avoid that one". A lateral move or another track is the operator's own
        // choice of pass and is left alone. Fork only.
        if (engagedNow && !snapped && skipWorked && canPlan && InHeadland(boundary!, headlandLine!, e, n))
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
                    _guidanceWorking.HowManyPathsAway = c.Pass;
                    _trackGuidanceState = null;
                    YouTurnStateMachine.DiscardPlannedTurn(_youTurn);
                    _passNotice = $"AutoSteer joins pass {PassName(c.Pass)}, the nearest one still to do";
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
                if (PassOutsideHardFence(track, pass, nudgeOffset, boundary)) continue;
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
            : _offsetPasses.Get(track, distAway, config.Guidance.UTurnRadius).Points;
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
        _guidanceWorking.IsHeadingSameWay = plan.HeadingSameWay;
        _trackGuidanceState = null;
        YouTurnStateMachine.DiscardPlannedTurn(_youTurn);
    }

    /// <summary>The steer along the way to the start of the pass; false (and the way dropped) at
    /// its end, where the line takes over in the same cycle.</summary>
    private bool FollowLineEntry(Position pivot, out (double steerAngle, double xte, double goalE, double goalN) steer)
    {
        steer = default;
        if (_lineEntryPath is { } path && CalculateYouTurnGuidance(pivot, path) is { turnComplete: false } g)
        {
            steer = (g.steerAngle, g.xte, g.goalE, g.goalN);
            return true;
        }
        _lineEntryPath = null;
        return false;
    }

    /// <summary>
    /// Plans the S onto the line when AutoSteer joins one sideways beside a hard fence (fork only:
    /// <see cref="SideStep"/>) and drops an S the line no longer matches. Not while the way to the
    /// start of the pass is driven or offered, in a U-turn, reversing or on contour. True when the
    /// tractor joined a line beside the fence and no S keeps the implement inside.
    /// </summary>
    private bool UpdateSideStep(in PipelineIntentBatch intents, ConfigurationStore config, bool autoSteerEngaged,
        bool joined, Models.Track.Track? track, int passNumber, double nudgeOffset, Boundary? boundary,
        List<Vec3>? headlandLine, bool youTurnEnabled, bool otherGuidance, double e, double n, double headingRad,
        double speed)
    {
        bool possible = autoSteerEngaged && !otherGuidance && track != null && track.Points.Count >= 2
            && !_isReverse && !_youTurn.IsExecuting && _lineEntryPath == null && _lineEntryOffer == null
            && boundary?.OuterBoundary is { IsHard: true, IsValid: true };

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
            _trackGuidanceState = null;
            YouTurnStateMachine.DiscardPlannedTurn(_youTurn);
        }
        return plan.Outcome == SideStepOutcome.NoRoom;
    }

    private SideStepPlan PlanSideStep(ConfigurationStore config, Models.Track.Track track, int passNumber,
        double nudgeOffset, Boundary boundary, List<Vec3>? headlandLine, bool youTurnEnabled,
        double e, double n, double headingRad, double speed)
    {
        bool sameWay = IsHeadingSameWayOn(track, e, n, headingRad);
        IReadOnlyList<Vec3>? pass;
        if (track.IsClosed)
        {
            double width = config.ActualToolWidth - config.Tool.Overlap;
            double distAway = Models.Track.PassGeometry.Offset(track, passNumber, width, nudgeOffset,
                Models.Track.PassGeometry.ToolShift(config.Tool.Offset, sameWay));
            pass = Math.Abs(distAway) < 0.01
                ? CurveProcessing.ReferencePass(track.Points, closed: true).Points
                : _offsetPasses.Get(track, distAway, config.Guidance.UTurnRadius).Points;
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

    /// <summary>The steer along the S onto the line; false (and the S dropped) at its end, where the
    /// line takes over in the same cycle.</summary>
    private bool FollowSideStep(Position pivot, out (double steerAngle, double xte, double goalE, double goalN) steer)
    {
        steer = default;
        if (_sideStepPath is { } path && CalculateYouTurnGuidance(pivot, path) is { turnComplete: false } g)
        {
            steer = (g.steerAngle, g.xte, g.goalE, g.goalN);
            return true;
        }
        _sideStepPath = null;
        return false;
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

    // ══════════════════════════════════════════════════════════════════════
    // Geometry helpers (pure math, no UI)
    // ══════════════════════════════════════════════════════════════════════

    /// <summary>Driving along the track's own direction (A→B) where the tractor is? An AB line by
    /// its A→B heading, a curve by its nearest segment.</summary>
    private static bool IsHeadingSameWayOn(Models.Track.Track track, double easting, double northing, double headingRad)
    {
        var pts = track.Points;
        if (pts.Count < 2) return true;
        double trackHeading = pts.Count == 2
            ? Math.Atan2(pts[1].Easting - pts[0].Easting, pts[1].Northing - pts[0].Northing)
            : FindNearestSegmentHeading(pts, easting, northing);
        double diff = headingRad - trackHeading;
        while (diff > Math.PI) diff -= 2 * Math.PI;
        while (diff < -Math.PI) diff += 2 * Math.PI;
        return Math.Abs(diff) < Math.PI / 2;
    }

    private static double FindNearestSegmentHeading(List<Vec3> points, double easting, double northing)
    {
        if (points.Count < 2) return 0;
        if (points.Count == 2) return points[0].Heading;

        double minDist = double.MaxValue;
        int nearestIdx = 0;

        for (int i = 0; i < points.Count - 1; i++)
        {
            var p1 = points[i];
            var p2 = points[i + 1];

            double segDx = p2.Easting - p1.Easting;
            double segDy = p2.Northing - p1.Northing;
            double segLenSq = segDx * segDx + segDy * segDy;

            double dist;
            if (segLenSq < 0.0001)
            {
                dist = Math.Sqrt((easting - p1.Easting) * (easting - p1.Easting) +
                                 (northing - p1.Northing) * (northing - p1.Northing));
            }
            else
            {
                double t = Math.Clamp(
                    ((easting - p1.Easting) * segDx + (northing - p1.Northing) * segDy) / segLenSq,
                    0, 1);
                double projE = p1.Easting + t * segDx;
                double projN = p1.Northing + t * segDy;
                dist = Math.Sqrt((easting - projE) * (easting - projE) +
                                 (northing - projN) * (northing - projN));
            }

            if (dist < minDist)
            {
                minDist = dist;
                nearestIdx = i;
            }
        }

        return points[nearestIdx].Heading;
    }

    /// <summary>
    /// The pass bent round the obstacles chosen as Go around that it runs into (null when it runs
    /// into none, or has room round none), from <see cref="Track.GoAroundPasses"/>. With
    /// <paramref name="report"/>, obstacles with no room either side are told to the operator,
    /// once for each pass: the U-turn planner makes a turn before them on this pass.
    /// </summary>
    private Track.ObstacleDetour.Bend? GoRoundBend(Models.Track.Track track, double distAway, IReadOnlyList<Vec3> pass,
        Boundary? boundary, bool report, Track.GoAroundPasses.Lap lap)
    {
        var bend = _goAround.For(track, distAway, pass, boundary, lap);
        if (bend == null) return null;
        if (report && bend.Blocked.Count > 0)
        {
            string key = $"{track.GetHashCode()}|{distAway:F2}|{string.Join(",", bend.Blocked)}";
            if (key != _blockedNoticeKey)
            {
                _blockedNoticeKey = key;
                var names = string.Join(", ", bend.Blocked.Select(i => $"Inner {i + 1}"));
                // A closed track's lap has no U-turn before it: AutoSteer goes off before it
                // (ObstacleAheadWithoutTurn, the obstacle taken as a U-turn one on this lap).
                _obstacleNotice = track.IsClosed
                    ? $"No room to go around {names} on this lap: steer round by hand"
                    : bend.Blocked.Count == 1
                        ? $"No room to go around {names} on this pass: U-turn before it"
                        : $"No room to go around {names} on this pass: U-turn before them";
                _logger.LogInformation("[Obstacles] {Notice}", _obstacleNotice);
            }
        }
        return bend;
    }

    /// <summary>The bent pass's points, or null when the pass goes round nothing.</summary>
    private List<Vec3>? GoRoundLine(Models.Track.Track track, double distAway, IReadOnlyList<Vec3> pass, Boundary? boundary,
        Track.GoAroundPasses.Lap lap)
    {
        var bend = GoRoundBend(track, distAway, pass, boundary, report: false, lap);
        return bend != null && bend.GoneRound.Count > 0 ? bend.Points : null;
    }

    /// <summary>
    /// What the line shown is of a closed track's lap: the whole lap, or the piece of it that fits
    /// (<see cref="FitPieceShown"/> made another track). Open tracks: not read.
    /// </summary>
    private Track.GoAroundPasses.Lap LapShown(Models.Track.Track track, double distAway, Models.Track.Track shown)
    {
        if (!track.IsClosed) return Track.GoAroundPasses.Lap.None;
        return ReferenceEquals(shown, _fitPiece) && Math.Abs(distAway) >= 0.01
            ? Track.GoAroundPasses.Lap.Piece
            : Track.GoAroundPasses.Lap.Whole;
    }

    // The track drawn for a bent pass, kept while the bend is the same. A whole lap bent round
    // obstacles ends where it starts (the bend gives a loop's points once each), so the line drawn
    // is joined at its seam.
    private Models.Track.Track BendTrack(List<Vec3> points, string name, Models.Track.Track track, bool wholeLap = false)
    {
        if (!ReferenceEquals(points, _shownBendPoints) || _shownBendTrack == null || _shownBendWholeLap != wholeLap)
        {
            _shownBendPoints = points;
            _shownBendWholeLap = wholeLap;
            _shownBendTrack = new Models.Track.Track
            {
                Name = name, Points = wholeLap && points.Count > 2 ? new List<Vec3>(points) { points[0] } : points,
                Type = track.Type, IsVisible = true, IsActive = true
            };
        }
        return _shownBendTrack;
    }

    private static double CalculatePerpendicularDistance(Models.Track.Track track, double easting, double northing)
    {
        if (track.Points.Count == 2)
        {
            var a = track.Points[0];
            var b = track.Points[1];
            double dx = b.Easting - a.Easting;
            double dy = b.Northing - a.Northing;
            double len = Math.Sqrt(dx * dx + dy * dy);
            if (len < 0.01) return 0;
            return ((easting - a.Easting) * dy - (northing - a.Northing) * dx) / len;
        }
        else
        {
            double minDist = double.MaxValue;
            double signedDist = 0;
            for (int i = 0; i < track.Points.Count - 1; i++)
            {
                var a = track.Points[i];
                var b = track.Points[i + 1];
                double dx = b.Easting - a.Easting;
                double dy = b.Northing - a.Northing;
                double segLen = Math.Sqrt(dx * dx + dy * dy);
                if (segLen < 0.01) continue;
                double t = Math.Clamp(
                    ((easting - a.Easting) * dx + (northing - a.Northing) * dy) / (segLen * segLen),
                    0, 1);
                double projE = a.Easting + t * dx;
                double projN = a.Northing + t * dy;
                double dist = Math.Sqrt((easting - projE) * (easting - projE) + (northing - projN) * (northing - projN));
                if (dist < minDist)
                {
                    minDist = dist;
                    signedDist = ((easting - a.Easting) * dy - (northing - a.Northing) * dx) / segLen;
                }
            }
            return signedDist;
        }
    }

    // Returns the synthetic headland line (inset of the outer boundary) plus
    // the inset distance, recomputing only when the boundary reference or the
    // relevant config values change. Called only from the cycle worker thread.
    private (List<Vec3>? Line, double Inset) GetOrComputeSyntheticHeadland(Boundary boundary)
    {
        var guidanceConfig = _configStore.Guidance;
        // AgOpen CTurn.BuildTurnLines: turn line = fence inset by uturnDistanceFromBoundary
        // ONLY (no turn-radius inset). A deeper inset would push a fence-hugging boundary
        // pass outside the "in-turn-bounds" polygon and it would never arm; the turn radius
        // is accounted for by MoveTurnInsideTurnLine fitting the arc, not by pre-insetting
        // this line.
        double inset = guidanceConfig.UTurnDistanceFromBoundary;
        double configKey = inset;

        if (ReferenceEquals(boundary, _syntheticHeadlandSourceBoundary)
            && Math.Abs(configKey - _syntheticHeadlandConfigKey) < 1e-9)
        {
            return (_syntheticHeadlandLine, _syntheticHeadlandInsetUsed);
        }

        var outerPoints = boundary.OuterBoundary!.Points
            .Select(p => new Vec2(p.Easting, p.Northing))
            .ToList();
        var inwardOffset = _syntheticHeadlandOffset.CreateInwardOffset(outerPoints, inset);
        _syntheticHeadlandLine = (inwardOffset != null && inwardOffset.Count >= 3)
            ? _syntheticHeadlandOffset.CalculatePointHeadings(inwardOffset)
            : null;
        _syntheticHeadlandSourceBoundary = boundary;
        _syntheticHeadlandConfigKey = configKey;
        _syntheticHeadlandInsetUsed = inset;
        _logger.LogDebug("[YouTurn] Synthesized turn line (no user headland): inset={I:F1}m (uturnDistanceFromBoundary), pts={P}",
            inset, _syntheticHeadlandLine?.Count ?? 0);
        return (_syntheticHeadlandLine, _syntheticHeadlandInsetUsed);
    }

    private void ComputeHeadlandProximity(
        List<Vec3>? headlandLine, Vec3 toolPivot, bool headlandOn,
        out double? distance, out bool warning)
    {
        distance = null;
        warning = false;

        if (headlandLine == null || headlandLine.Count < 3)
            return;

        var input = new Models.Headland.HeadlandDetectionInput
        {
            // The headland distance HUD follows the headland toggle (AgOpenGPS, #106).
            IsHeadlandOn = headlandOn,
            VehiclePosition = toolPivot,
            Boundaries = new List<Models.Headland.BoundaryData>
            {
                // The cycle's own copy (SetHeadlandLine), not copied again: only read.
                new Models.Headland.BoundaryData { HeadlandLine = headlandLine }
            }
        };

        var output = _headlandDetector.DetectHeadland(input);
        distance = output.HeadlandDistance;
        warning = output.ShouldTriggerWarning;
    }

    /// <summary>
    /// Is the pivot out of bounds (#494)? AgOpenGPS mc.isOutOfBounds (CFence.IsPointInsideFenceArea):
    /// outside the outer boundary or inside any inner one, drive-through or not (an inner boundary
    /// is an obstacle: a creek, a wet hole, a pylon); no boundary, never. With automatic U-turns on,
    /// inside the turn area (the turn line: the fence moved in by the U-turn distance) is in bounds, and outside it the test is made only
    /// when no turn is under way: a turn reaching past the turn line keeps the last answer.
    /// Inside an inner boundary is out of bounds whatever U-turns are doing (#611): AgOpenGPS
    /// counts it as turn area with U-turns on (IsPointInsideTurnArea != -1), so a tractor in a
    /// ditch sent no geoStop there; an inner boundary is never driven through.
    /// </summary>
    private bool OutOfBounds(Boundary? boundary, List<Vec3>? turnLine, bool youTurnArea,
        double easting, double northing)
    {
        if (boundary?.OuterBoundary is not { IsValid: true }) return false;
        foreach (var inner in boundary.InnerBoundaries)
            if (inner.IsPointInside(easting, northing)) return true;
        if (youTurnArea)
        {
            if (_turnLineIndex.Contains(turnLine!, easting, northing)) return false;
            if (_youTurn.IsTriggered || _youTurn.IsExecuting) return _isOutOfBounds;
        }
        return !boundary.OuterBoundary.IsPointInside(easting, northing);
    }

    /// <summary>
    /// Is the tool in the headland, as AgOpenGPS decides it for the lift and the tram lights
    /// (OpenGL.Designer.cs, CHead / HeadlandDetectionService): both outer corners of the tool
    /// out of the work area (inside the headland line), and no work area in the band ahead of
    /// the tool out to the lift look-ahead (speed × Machine look-ahead time, at most 20 m).
    /// Outside the boundary counts as headland. So the tool is "in" only once all of it has
    /// crossed the line, and "out" as soon as work area comes within the look-ahead: the
    /// implement goes up late enough to finish the pass and comes down early enough to start
    /// the next. False with the headland off or no headland line.
    /// </summary>
    private bool IsToolInHeadland(Vec3 toolPosition, double toolHeading, double speed,
        List<Vec3>? headlandLine, bool headlandOn)
    {
        if (!headlandOn || headlandLine == null || headlandLine.Count < 3) return false;
        int n = _sectionControlService.NumSections;
        if (n <= 0) return false;

        var (left, _) = _sectionControlService.GetSectionWorldPosition(0, toolPosition, toolHeading);
        var (_, right) = _sectionControlService.GetSectionWorldPosition(n - 1, toolPosition, toolHeading);
        if (InWorkArea(left) || InWorkArea(right)) return false;

        // The look-ahead band: AgOpenGPS scans every pixel across the tool out to the look-ahead
        // at each edge (the edges' own speeds; the tool's speed here). Three columns, four steps.
        double ahead = Math.Min(Math.Abs(speed) * Math.Max(0, _configStore.Machine.LookAhead), 20.0);
        double se = Math.Sin(toolHeading), ce = Math.Cos(toolHeading);
        var centre = new Vec2((left.Easting + right.Easting) / 2, (left.Northing + right.Northing) / 2);
        if (InWorkArea(centre)) return false;
        if (ahead > 0)
        {
            for (int step = 1; step <= 4; step++)
            {
                double d = ahead * step / 4;
                if (InWorkArea(new Vec2(left.Easting + se * d, left.Northing + ce * d)) ||
                    InWorkArea(new Vec2(centre.Easting + se * d, centre.Northing + ce * d)) ||
                    InWorkArea(new Vec2(right.Easting + se * d, right.Northing + ce * d)))
                    return false;
            }
        }
        return true;

        bool InWorkArea(Vec2 p) => _headlandIndex.Contains(headlandLine, p.Easting, p.Northing);
    }

    /// <summary>
    /// PGN 239's hydraulic-lift byte, AgOpenGPS CHead.SetHydPosition: 2 (raise) with the tool in
    /// the headland, 1 (lower) out of it; 0 with the lift or the headland off. Slow (under
    /// 0.2 km/h) or in reverse it holds the last value: a 0 there would cancel a raise or lower
    /// the machine module is still timing (Machine_UDP_v5 stops both on anything but 1 or 2).
    /// </summary>
    private byte HydLiftFor(bool toolInHeadland, double speed, List<Vec3>? headlandLine, Boundary? boundary, bool headlandOn)
    {
        if (!_configStore.Machine.HydraulicLiftEnabled || !headlandOn ||
            headlandLine == null || headlandLine.Count < 3 || boundary == null || !boundary.IsValid)
            return _lastHydLift = 0;
        if (Math.Abs(speed) * 3.6 <= 0.2 || _isReverse) return _lastHydLift;
        return _lastHydLift = toolInHeadland ? (byte)2 : (byte)1;
    }

    private byte _lastHydLift;

    /// <summary>The lift byte for a tool at this pose (the headland test and the lift together).</summary>
    private byte ComputeHydLiftState(Vec3 toolPosition, double toolHeading, double speed, List<Vec3>? headlandLine,
        Boundary? boundary, bool headlandOn)
        => HydLiftFor(IsToolInHeadland(toolPosition, toolHeading, speed, headlandLine, headlandOn),
            speed, headlandLine, boundary, headlandOn);

    // Monotonic ms clock; tests substitute it to step past the below-min-speed grace period.
    internal Func<long> NowMs { get; set; } = () => Environment.TickCount64;
    private long? _belowMinSteerSpeedSinceMs;
    private int _lastJumpCount; // the fusion's JumpCount already told
    private const long BelowMinSteerSpeedGraceMs = 8000; // AgOpenGPS: 80 frames at 10 Hz

    /// <summary>Why AutoSteer won't steer with a dual heading that runs across the direction of
    /// travel (<see cref="IGpsHeadingFusionService.IsDualHeadingOffTravel"/>), for the toast.</summary>
    public static string DualHeadingOffTravelText(double offDeg) =>
        string.Format(System.Globalization.CultureInfo.InvariantCulture,
            "the dual antenna heading is {0:F0}° off the direction of travel: check its Heading offset (GPS tab)",
            double.IsFinite(offDeg) ? offDeg : 90);

    /// <summary>
    /// AgOpenGPS steering speed limits: above Max steer speed disengages at once; below Min
    /// steer speed for ~8 s disengages (so you can engage from a standstill and pull away).
    /// A limit of 0 is off. Returns the disengage reason, or null. The panel settings used to
    /// be read by nothing (#106).
    /// </summary>
    private string? CheckSteerSpeedLimits(double speedKmh)
    {
        var a = _configStore.AutoSteer;
        if (a.MaxSteerSpeed > 0 && speedKmh > a.MaxSteerSpeed)
        {
            _belowMinSteerSpeedSinceMs = null;
            return $"AutoSteer disengaged - above maximum steering speed ({FormatSpeed(a.MaxSteerSpeed)})";
        }
        if (a.MinSteerSpeed > 0 && speedKmh < a.MinSteerSpeed)
        {
            long now = NowMs();
            _belowMinSteerSpeedSinceMs ??= now;
            if (now - _belowMinSteerSpeedSinceMs.Value >= BelowMinSteerSpeedGraceMs)
            {
                _belowMinSteerSpeedSinceMs = null;
                return $"AutoSteer disengaged - below minimum steering speed ({FormatSpeed(a.MinSteerSpeed)})";
            }
            return null;
        }
        _belowMinSteerSpeedSinceMs = null;
        return null;
    }

    private string FormatSpeed(double kmh) =>
        _configStore.IsMetric ? $"{kmh:0.#} km/h" : $"{kmh * 0.621371:0.#} mph";

    /// <summary>
    /// RTK fix alarm, as AgOpenGPS (isRTK_AlarmOn / isRTK_KillAutosteer): only when the
    /// "RTK lost alarm" setting is on; "lost" means leaving RTK fixed (quality 4) — float
    /// counts as lost. Returns true on the lost edge when "Alarm stops AutoSteer" is set, so
    /// the caller disengages. Both settings used to be ignored (#106): the sound played
    /// regardless and autosteer never stopped.
    /// </summary>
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

    private bool CheckRtkQualityChange(int fixQuality)
    {
        if (fixQuality == _previousFixQuality) return false;
        bool wasRtk = _previousFixQuality == 4;
        bool isRtk = fixQuality == 4;
        _previousFixQuality = fixQuality;

        var con = _configStore.Connections;
        if (!con.RtkLostAlarm) return false;

        if (wasRtk && !isRtk)
        {
            _audioService.Play(SoundEffect.RtkLost);
            return con.RtkLostAction != 0; // web toggle "Alarm stops AutoSteer" (1 = pause AutoSteer)
        }
        if (!wasRtk && isRtk)
            _audioService.Play(SoundEffect.RtkRecovered);
        return false;
    }

}
