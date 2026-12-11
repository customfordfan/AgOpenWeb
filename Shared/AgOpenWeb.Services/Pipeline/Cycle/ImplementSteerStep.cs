// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using System.Collections.Generic;
using System.Globalization;
using System.Text;
using AgOpenWeb.Models;
using AgOpenWeb.Models.Base;
using AgOpenWeb.Models.ImplementSteer;
using AgOpenWeb.Services.Implement;

namespace AgOpenWeb.Services.Pipeline;

/// <summary>What <see cref="GuidanceStep"/> asks of the implement steering on a line.</summary>
public interface IImplementLineSteering
{
    /// <summary>This cycle the line is steered for the implement (the setting on, AutoSteer on, set up): the guidance
    /// leaves the line as it is (no front-implement move) and asks <see cref="TrySteer"/>.</summary>
    bool Wants { get; }

    /// <summary>The angle that keeps the implement on <paramref name="line"/> (the line steered this cycle, in the
    /// cycle's drifted plane, driven in its points' order when <paramref name="sameWay"/>). False: none (a stop follows
    /// in the same cycle, <see cref="ImplementSteerStep.StopNow"/>).</summary>
    bool TrySteer(IReadOnlyList<Vec3> line, bool closed, bool sameWay, out double steerDeg);

    /// <summary>Phase 9: the angle that keeps the implement where <paramref name="path"/> puts it.
    /// <paramref name="planned"/>: a path planned for the tractor's rear axle (a U-turn, a way onto a pass, an S beside
    /// a fence, the way to a recorded path), driven in its points' order: the working point is held on the path it draws
    /// behind the tractor driving that path (<see cref="PlannedPathTarget"/>). Not planned: a line for the working point
    /// itself (a recorded path, the contour pass), as <see cref="TrySteer(IReadOnlyList{Vec3}, bool, bool, out double)"/>.</summary>
    bool TrySteerPath(IReadOnlyList<Vec3> path, bool planned, bool sameWay, out double steerDeg);
}

/// <summary>
/// Steering the tractor so a passive implement stays on its line (phase 8 of the plan, fork only): the GPS cycle's
/// step that runs <see cref="ImplementSteerCore"/> (the code the slide simulator's gates measured) on the app's own
/// fixes. Each fix (<see cref="OnFix"/>, before the guidance): the tractor's fix and the implement fixes heard since
/// (<see cref="ImplementSteerLink"/>) go to the estimator on one clock, the receivers' own time when both carry it,
/// else the motion clock's; on a line the guidance asks <see cref="TrySteer"/> for the angle that keeps the implement on
/// it; after the guidance <see cref="StopNow"/> says whether AutoSteer must go off and why (every stop of the plan: the
/// implement fix lost or not RTK fixed, the tractor's roll correction or a fitted implement roll sensor lost, the solver
/// failing twice, the wheels not following, an error that keeps growing). Never a fallback to plain line guidance:
/// what it can't steer turns AutoSteer off. Not in reverse. Phase 9: everywhere else AutoSteer steers forward too, on
/// a U-turn, a way onto a pass, an S beside a fence and the way to a recorded path (<see cref="TrySteerPath"/>: the
/// working point held where the path planned for the tractor puts it, <see cref="PlannedPathTarget"/>), and on a
/// recorded path and the contour pass (the working point on them, as on a line).
///
/// <para>Works in the field's plane less the Offset Fix (the ground map's frame): the line is moved by the drift and
/// the angle, which depends on no translation, is the same.</para>
///
/// <para><b>Thread.</b> The GPS cycle's worker owns all of it (inline on the host loop in the simulator's time-lapse).
/// The host loop's settings, the implement fixes and the map come through the link; the view, the stops and what was
/// learned go back through it. Nothing allocated per fix once warm but the view, made at most 5 times a second.</para>
/// </summary>
public sealed class ImplementSteerStep : IImplementLineSteering
{
    /// <summary>The log block's span, seconds.</summary>
    public const double LogSeconds = 10;
    /// <summary>The view is made at most this often, seconds.</summary>
    public const double ViewEvery = 0.2;
    /// <summary>What was learned is given to the host loop to save this often, seconds of driving.</summary>
    public const double LearnedEvery = 10;
    /// <summary>A day in centiseconds: the receivers' time of day is unwrapped across midnight.</summary>
    private const int DayCs = 24 * 3600 * 100;

    private readonly ImplementSteerLink _link;
    private ImplementSteerCore? _core;
    private int _coreStamp;
    private string _pair = "";
    private ImplementSteerSettings? _settingsUsed;
    private readonly LinePreview _line = new();
    private readonly LineWindow _window = new();
    private readonly WheelFollowWatch _wheels = new();
    private readonly GrowingErrorWatch _growing = new();
    // the backstop: the implement's distance itself, past BackstopM, kept growing (a plan whose forecast follows the
    // implement away is no excuse)
    private readonly GrowingErrorWatch _runaway = new();
    /// <summary>The implement this far off its line and still going is a runaway whatever the plan said, metres.</summary>
    public const double BackstopM = 2.0;
    private readonly PlannedPathTarget _target = new();

    /// <summary>How far ahead a plan's prediction is kept to judge the growing error by while the implement comes onto
    /// its line, seconds.</summary>
    public const double JoinCheckAheadS = 2.0;
    // coming onto the line: from AutoSteer on, a pass or line changed, or a planned path begun or ended, until the
    // implement is first within GrowingErrorWatch.MinErrorM of it. Meanwhile the error is judged against what the plan
    // made JoinCheckAheadS ago said it would be now (a trailed implement swings further out for seconds while the
    // tractor turns onto the line, which is planned, not a fault)
    private bool _joining = true;
    // the implement's nearest to its line since coming onto it began (NaN: not measured yet)
    private double _joinNearest = double.NaN;
    private readonly double[] _forecastAt = new double[64], _forecastOff = new double[64];
    private int _forecastHead, _forecastCount;

    // this cycle
    private SteerTractorFix _fix;
    private bool _haveFix, _engaged, _reverse, _onLine, _tractorRoll, _tractorRtk, _steered;
    // this cycle's path is one planned for the tractor (phase 9), and the last cycle's: the growing error is judged
    // against what the plan expects there, and its count starts again when that changes
    private bool _planned, _plannedBefore;
    private double _driftE, _driftN, _arrived, _wheelDeg;
    private SteerStop _stop;
    private string? _stopDetail;

    // the clock
    private bool? _receiverTime;
    private int _dayOffsetCs, _lastTractorCs = -1;
    private double _minLate = double.NaN;
    private object? _plane;

    // the implement's fixes
    private bool _implementRollFitted, _rollBorrowed, _implementRtk = true;
    private double _lastImplementT = double.NaN;
    private int _lastImplementCs = -1;

    private double _lastViewT = double.NegativeInfinity, _lastLearnedT = double.NegativeInfinity;
    private int _workHint;
    private double _measured = double.NaN, _predicted = double.NaN, _lastCmd;

    // the log ring: the last LogSeconds of inputs, predictions and errors
    private readonly Sample[] _ring = new Sample[1024];
    private int _ringHead, _ringCount;

    private readonly record struct Sample(double T, double E, double N, double HeadingDeg, double Speed, double Roll,
        double Pitch, double Wheel, double Cmd, double ImplRoll, bool Borrowed, double Measured, double Predicted,
        double MapTrust, SteerOutcome Outcome, int ImplementFixes, double ImplementAge);

    private int _implementFixesThisCycle;

    public ImplementSteerStep(ImplementSteerLink link) => _link = link;

    /// <summary>The core in use (tests).</summary>
    internal ImplementSteerCore? Core => _core;

    public bool Wants => _engaged && !_reverse && _core is not null && _haveFix;

    /// <summary>
    /// One fix, before the guidance. <paramref name="antennaE"/>, <paramref name="antennaN"/>: the antenna in the
    /// cycle's plane with the Offset Fix (<paramref name="driftE"/>, <paramref name="driftN"/>) added.
    /// <paramref name="plane"/>: the cycle's plane (implement fixes are placed on it). <paramref name="wheelDeg"/>: the
    /// wheel angle sensor's reading (NaN: none, or not fresh). <paramref name="rtkHeld"/>: the position is held over an
    /// RTK loss.
    /// </summary>
    public void OnFix(GpsData data, Position pos, double antennaE, double antennaN, double driftE, double driftN,
        double rollDeg, LocalPlane? plane, bool autoSteerEngaged, bool isReverse, double wheelDeg, bool rtkHeld)
    {
        _stop = SteerStop.None; _stopDetail = null;
        _onLine = false; _steered = false; _planned = false;
        _haveFix = false;
        var s = _link.Settings;
        _link.SawTractorFix(data.ImuValid || data.HasDualHeading, data.FixQuality == 4);
        _engaged = autoSteerEngaged;
        _reverse = isReverse;
        if (!s.On)
        {
            if (_core is not null) { _core = null; _settingsUsed = null; _link.View = ImplementSteerView.Off; }
            while (_link.TryTakeFix(out _)) { }
            return;
        }
        if (s.Chain is null)
        {
            _core = null;
            if (_engaged) { _stop = SteerStop.NotSetUp; _stopDetail = s.WhyNot; }
            Publish(double.NaN, s, force: !ReferenceEquals(_settingsUsed, s));
            _settingsUsed = s;
            while (_link.TryTakeFix(out _)) { }
            return;
        }
        if (_core is null || s.Stamp != _coreStamp || s.Pair != _pair) Build(s);
        _settingsUsed = s;
        if (!ReferenceEquals(plane, _plane)) { _plane = plane; Restart(); }
        if (plane is null) return;

        _driftE = driftE; _driftN = driftN;
        _tractorRoll = data.ImuValid || data.HasDualHeading;
        _tractorRtk = data.FixQuality == 4 && !rtkHeld;
        _wheelDeg = wheelDeg;

        // the clock: the receivers' own time when both carry it
        bool tractorTimed = data.FixTimeCentiseconds >= 0;
        double motionS = (data.MotionTimestamp != 0 ? data.MotionTimestamp : Models.Timing.MotionClock.GetTimestamp())
            / (double)Models.Timing.Clock.Current.Frequency;
        // the implement's next fix tells whether its board sends its receiver's time (an older firmware does not)
        if (!_hasPending && _link.TryTakeFix(out _pending)) _hasPending = true;
        bool implementTimed = _hasPending ? _pending.Fix.TimeCentiseconds >= 0 : _lastImplementCs >= 0;
        bool useReceiver = tractorTimed && implementTimed;
        if (_receiverTime is bool was && was != useReceiver)
        {
            var pending = _pending; bool hasPending = _hasPending;
            Restart();
            _pending = pending; _hasPending = hasPending;   // the fix that told is this clock's first
        }
        _receiverTime = useReceiver;
        double t;
        if (useReceiver)
        {
            int cs = data.FixTimeCentiseconds;
            if (_lastTractorCs >= 0 && cs < _lastTractorCs - DayCs / 2) _dayOffsetCs += DayCs;
            _lastTractorCs = cs;
            t = (cs + _dayOffsetCs) / 100.0;
            // how late this fix is against the quickest lately: the part of its age that varies (the link)
            double late = motionS - t;
            _minLate = double.IsNaN(_minLate) || late < _minLate ? late : _minLate + 0.002;
            _arrived = t + Math.Max(0, late - _minLate);
        }
        else
        {
            _lastTractorCs = tractorTimed ? data.FixTimeCentiseconds : -1;
            t = motionS;
            _arrived = t;
        }

        double roll = _tractorRoll ? rollDeg : double.NaN;
        double pitch = data.ImuValid ? data.ImuPitch : double.NaN;
        double yawRate = data.ImuValid && double.IsFinite(data.ImuYawRate) ? data.ImuYawRate : double.NaN;
        _fix = new SteerTractorFix(t, antennaE - driftE, antennaN - driftN, pos.Altitude, Math.Abs(pos.Speed) * (isReverse ? -1 : 1),
            pos.Heading, roll, pitch, yawRate, wheelDeg, data.FixQuality == 4);

        var core = _core!;
        if (_link.Map is { } map) core.Map = map();
        // the implement fixes heard up to this fix first, the tractor's, then any of this epoch or later
        _implementFixesThisCycle = 0;
        TakeImplementFixes(core, plane, s, upTo: t);
        if (!core.HasTractor) core.SettleFrom = t;
        core.AddTractor(_fix);
        TakeImplementFixes(core, plane, s, upTo: double.PositiveInfinity);
        _haveFix = double.IsFinite(_fix.HeadingDeg);
        _lastCmd = core.LastCommand;
    }

    private HeardImplementFix _pending;
    private bool _hasPending;

    private void TakeImplementFixes(ImplementSteerCore core, LocalPlane plane, ImplementSteerSettings s, double upTo)
    {
        while (_hasPending || _link.TryTakeFix(out _pending))
        {
            _hasPending = true;
            var f = _pending.Fix;
            double t;
            if (f.TimeCentiseconds >= 0 && _receiverTime == true)
            {
                int cs = f.TimeCentiseconds + _dayOffsetCs;
                double tractorCs = _lastTractorCs + _dayOffsetCs;
                if (cs < tractorCs - DayCs / 2) cs += DayCs;
                else if (cs > tractorCs + DayCs / 2) cs -= DayCs;
                t = cs / 100.0;
            }
            else t = _pending.HeardS;
            if (t > upTo + 1e-6) return;
            _hasPending = false;
            _lastImplementCs = f.TimeCentiseconds;
            _implementRtk = f.FixQuality == 4;
            if (f.FixQuality != 4) continue;
            var g = plane.ConvertWgs84ToGeoCoord(new Wgs84(f.Latitude, f.Longitude));
            double roll = double.IsNaN(f.Roll) ? double.NaN : (s.RollInvert ? -f.Roll : f.Roll) - s.RollZero;
            if (double.IsFinite(roll)) _implementRollFitted = true;
            var fix = new SteerImplementFix(t, g.Easting, g.Northing, roll, f.Heading);
            _rollBorrowed = !double.IsFinite(roll);
            if (_implementRollFitted && !double.IsFinite(roll) && _engaged && !_reverse)
            {
                _stop = SteerStop.ImplementRollLost;
                continue;
            }
            core.AddImplement(fix);
            _lastImplementT = t;
            _implementFixesThisCycle++;
        }
    }

    public bool TrySteer(IReadOnlyList<Vec3> line, bool closed, bool sameWay, out double steerDeg) =>
        Steer(line, closed, sameWay, planned: false, out steerDeg);

    public bool TrySteerPath(IReadOnlyList<Vec3> path, bool planned, bool sameWay, out double steerDeg) =>
        Steer(path, closed: false, sameWay, planned, out steerDeg);

    private bool Steer(IReadOnlyList<Vec3> line, bool closed, bool sameWay, bool planned, out double steerDeg)
    {
        steerDeg = 0;
        _onLine = true;
        _planned = planned;
        var core = _core;
        if (!Wants || core is null) return false;
        var (pe, pn, _) = core.Pivot(_fix);
        if (!_window.Fill(line, closed, sameWay, -_driftE, -_driftN, pe, pn, _line, out bool moved)) return false;
        if (moved) StartJoining();
        if (planned)
        {
            // the working point's path behind the tractor driving this path, made once for it (a cut of it keeps it)
            if (!_target.Matches(line, -_driftE, -_driftN))
            {
                var now = core.Estimator.Started ? core.Estimator.State : new ChainState { Psi1 = double.NaN, Psi2 = double.NaN };
                if (!core.Estimator.Started) { now.E = pe; now.N = pn; }
                _target.Build(line, -_driftE, -_driftN, now, core.Planner.Machine.Geometry);
            }
            _target.Fill(_line);
        }
        // after a path planned for the tractor, on the line it ends on: the working point's settling onto it, the path's
        // run-on (never on a line not after such a path: phase 8's lines are read as before)
        else if (_target.Ready && !_target.FillOnto(_line)) _target.Forget();
        double cmd = core.Steer(_fix, _arrived, _line, moved);
        if (core.LastOutcome == SteerOutcome.Failed) return false;
        steerDeg = cmd;
        _steered = true;
        _lastCmd = cmd;
        return true;
    }

    /// <summary>After the guidance: the stop this cycle (None: steering on). Only while AutoSteer steers a line for the
    /// implement; a stop restarts the steering (AutoSteer engaged again starts from what is measured then).</summary>
    public SteerStop StopNow(out string? detail)
    {
        detail = _stopDetail;
        var s = _link.Settings;
        var core = _core;
        if (core is null || !_haveFix)
        {
            if (_stop != SteerStop.None) Report(_stop, s);
            return Take(out detail);
        }
        double t = _fix.T;
        UpdateMeasures(core);
        if (_onLine && _engaged && !_reverse && _stop == SteerStop.None)
        {
            if (!_tractorRtk) _stop = SteerStop.TractorNotRtk;
            else if (!_tractorRoll) _stop = SteerStop.TractorRollLost;
            else if (!_implementRtk) _stop = SteerStop.ImplementNotRtk;
            // never heard yet: the first fixes after AutoSteer went on are given the settling time to come
            else if (core.Estimator.ImplementLost(t) && (core.Estimator.ImplementAge(t) < double.PositiveInfinity
                || t - core.SettleFrom >= core.SettleSeconds)) _stop = SteerStop.ImplementFixLost;
            else if (core.LastOutcome == SteerOutcome.Failed) _stop = SteerStop.SolverFailed;
            else if (_steered && core.LastOutcome != SteerOutcome.Settling)
            {
                if (_wheels.Add(t, _lastCmd, _wheelDeg, _fix.SpeedMs, core.Planner.Machine.Steering, core.Planner.Machine.MaxSteerDeg))
                    _stop = SteerStop.SteeringFault;
                else
                {
                    if (_planned != _plannedBefore) { _growing.Reset(); StartJoining(); }
                    double off = double.IsFinite(_measured) ? Math.Abs(_measured) : double.NaN;
                    if (_growing.Add(t, GrowingMeasure(t), off)) _stop = SteerStop.GrowingError;
                    else if (!_joining && _runaway.Add(t, Math.Max(0, off - BackstopM + GrowingErrorWatch.PastPlanM), off))
                        _stop = SteerStop.GrowingError;
                }
            }
        }
        if (!(_onLine && _engaged && _steered)) { _wheels.Reset(); _growing.Reset(); _runaway.Reset(); StartJoining(); }
        else KeepForecast(t, core);
        _plannedBefore = _planned;
        // the estimator holds the receivers' wander on a path planned for the tractor and just after (phase 9)
        core.Estimator.OnPlannedPath = _planned && _onLine && _engaged && _steered;
        Keep(core);
        if (t - _lastLearnedT >= LearnedEvery && core.Ground?.Learner is { } learner)
        {
            _lastLearnedT = t;
            _link.Learned = (_pair, learner.Save());
        }
        Publish(t, s, force: _stop != SteerStop.None);
        if (_stop != SteerStop.None && _stop != SteerStop.NotSetUp)
        {
            Report(_stop, s);
            Restart();
        }
        else if (_stop == SteerStop.NotSetUp) Report(_stop, s);
        return Take(out detail);
    }

    private SteerStop Take(out string? detail)
    {
        detail = _stopDetail;
        var stop = _stop;
        _stop = SteerStop.None;
        return stop;
    }

    private void Build(ImplementSteerSettings s)
    {
        var c = s.Chain!;
        _core = new ImplementSteerCore(c.Geometry, c.Steering, c.Tuning, c.MaxSteerDeg, c.MaxJointDeg)
        {
            ChecksMap = false,
            // the stronger learning (phase 11) trains on the link's trainer, away from the cycle
            Ground = new GroundLearning { StartFrom = s.Learned, Slip = new LearnedSlip { Trainer = _link.Trainer } },
        };
        _coreStamp = s.Stamp;
        _pair = s.Pair;
        Restart();
    }

    private void Restart()
    {
        _core?.Restart();
        _receiverTime = null;
        _dayOffsetCs = 0; _lastTractorCs = -1; _minLate = double.NaN;
        _implementRollFitted = false; _rollBorrowed = false; _implementRtk = true;
        _lastImplementT = double.NaN; _lastImplementCs = -1;
        _hasPending = false;
        _wheels.Reset(); _growing.Reset(); _runaway.Reset(); StartJoining();
        _measured = double.NaN; _predicted = double.NaN;
        _workHint = 0;
        _target.Forget();
    }

    /// <summary>What the growing-error watch is given. On a line, the working point's distance off it. On a path planned
    /// for the tractor (phase 9) the working point's own path there is the zero-slip one, which a raw way onto a pass (a
    /// Dubins path, its bends changing at once) asks more of than the wheels can give: the planner says how far off it
    /// will be, and only what goes past that grows (a fault, a sign wrong, is far past it). Judged against the path alone,
    /// the way onto a pass in the realistic rig stopped AutoSteer with the planner expecting the 0.8 m it got. Coming onto
    /// a line (AutoSteer put on, another pass, a planned path ended) only what goes past the plan's own forecast for now,
    /// or past the nearest the implement has been by more than the rig and the tractor's turn explain, until the
    /// implement is within <see cref="GrowingErrorWatch.MinErrorM"/> of the line and expected to stay there: a drill
    /// swung round by a turn by hand goes on further off for seconds as the tractor turns onto the line (T, 10 Dec 2026,
    /// AutoSteer taken off 10 to 12 m after it went on in the realistic simulator).</summary>
    private double GrowingMeasure(double t)
    {
        if (!_planned && _joining)
        {
            if (!double.IsFinite(_measured)) return double.NaN;
            // on the line once the implement is near it and the plan expects it to stay near it (not crossing it at an
            // angle on its way to swinging out the other side)
            if (Math.Abs(_measured) < GrowingErrorWatch.MinErrorM && double.IsFinite(_predicted)
                && Math.Abs(_predicted) < GrowingErrorWatch.MinErrorM)
            {
                // from here the distance itself is judged, afresh
                _joining = false;
                _growing.Reset();
                return _measured;
            }
            // still coming onto the line: only what goes past the plan's own forecast for now grows (a fault, a sign
            // wrong, a slide the plan does not know, is far past it; the implement swinging out as planned is not)
            double forecast = ForecastFor(t);
            double a = Math.Abs(_measured);
            _joinNearest = double.IsFinite(_joinNearest) ? Math.Min(_joinNearest, a) : a;
            // and never further than the rig's own length past the nearest it has been on the way (a plan that has
            // given up, its forecast following the implement away, is not an excuse)
            double past = a - _joinNearest - JoinSwingAllowance();
            double beyond = double.IsFinite(forecast) ? a - Math.Abs(forecast) : double.NaN;
            double m = double.IsFinite(beyond) ? Math.Max(beyond, past) : past;
            return Math.Max(0, m);
        }
        if (!_planned)
        {
            // on the line: how much further off than the plan made JoinCheckAheadS ago said it would be now. Round a
            // bend the plan knows the implement will be off (it can't do better there), and a steady drag inside comes
            // out of every forecast alike: neither grows. Steered the wrong way, or sliding beyond the model, the
            // implement goes on away from where the plan said: that grows. No forecast for now (the plan bridged): the
            // distance itself, as before
            if (!double.IsFinite(_measured)) return double.NaN;
            double f = ForecastFor(t);
            return double.IsFinite(f) ? Math.Max(0, Math.Abs(_measured) - Math.Abs(f)) : Math.Abs(_measured);
        }
        if (!double.IsFinite(_measured)) return double.NaN;
        double expected = double.IsFinite(_predicted) ? Math.Abs(_predicted) : 0;
        return Math.Max(0, Math.Abs(_measured) - expected);
    }

    /// <summary>How much further from its line than the nearest it has been the implement may swing while coming onto
    /// it, metres: the tractor's tightest turning radius (it goes past the line by up to that coming onto it square)
    /// and the rig's length from the tractor's rear axle to the implement's axle (a trailed implement goes on along its
    /// own heading for about that while the tractor turns it). In the realistic simulator, the drill crossing the line
    /// at a slant after a loop by hand swung 4.8 m out on the other side, as planned, with 10.6 m allowed.</summary>
    private double JoinSwingAllowance()
    {
        var m = _core?.Planner.Machine;
        if (m is null) return 0;
        var g = m.Geometry;
        double lock_ = Math.Clamp(m.MaxSteerDeg, 5, 60) * Math.PI / 180;
        double radius = g.Wheelbase / Math.Tan(lock_);
        double length = g.Bodies switch
        {
            0 => Math.Abs(g.MountedAlong),
            1 => g.PinBehind + g.ToolToAxle,
            _ => g.PinBehind + g.TankToAxle + g.TankToRearHitch + g.ToolToAxle,
        };
        return radius + Math.Max(1, length);
    }

    private void StartJoining()
    {
        _joining = true;
        _joinNearest = double.NaN;
        _growing.Reset();
        _forecastCount = 0;
    }

    /// <summary>Keeps the plan's forecast of the working point's distance off its line <see cref="JoinCheckAheadS"/>
    /// on (on a line, coming onto it and on it; not on a path planned for the tractor).</summary>
    private void KeepForecast(double t, ImplementSteerCore core)
    {
        if (_planned) return;
        var p = core.Planner;
        int i = (int)Math.Round(JoinCheckAheadS / ImplementLinePlanner.CostStep) - 1;
        if (core.LastOutcome != SteerOutcome.Planned || p.PredictedCount <= i) return;
        if (_forecastCount == _forecastAt.Length) { _forecastHead = (_forecastHead + 1) % _forecastAt.Length; _forecastCount--; }
        int k = (_forecastHead + _forecastCount) % _forecastAt.Length;
        _forecastAt[k] = t + JoinCheckAheadS; _forecastOff[k] = p.PredictedOff(i);
        _forecastCount++;
    }

    /// <summary>The forecast made for <paramref name="t"/> (the latest one for no later than a fix after it); NaN: none
    /// yet, or none near it.</summary>
    private double ForecastFor(double t)
    {
        double off = double.NaN;
        while (_forecastCount > 0 && _forecastAt[_forecastHead] <= t + 0.05)
        {
            if (t - _forecastAt[_forecastHead] < 0.5) off = _forecastOff[_forecastHead];
            _forecastHead = (_forecastHead + 1) % _forecastAt.Length; _forecastCount--;
        }
        return off;
    }

    private void UpdateMeasures(ImplementSteerCore core)
    {
        _measured = double.NaN; _predicted = double.NaN;
        if (!_steered || !core.Estimator.Started || _line.Count < 4) return;
        var w = core.Estimator.WorkingPoint;
        _workHint = _line.AnchorHint;
        double ws = _line.Project(w.E, w.N, ref _workHint, out double lateral);
        _measured = lateral - _line.TargetAt(ws);
        var p = core.Planner;
        if (core.LastOutcome is SteerOutcome.Planned or SteerOutcome.Bridged && p.PredictedCount > 0)
        {
            double worst = 0;
            for (int i = 0; i < p.PredictedCount; i++) if (Math.Abs(p.PredictedOff(i)) > Math.Abs(worst)) worst = p.PredictedOff(i);
            _predicted = worst;
        }
    }

    private void Keep(ImplementSteerCore core)
    {
        if (_ringCount == _ring.Length) { _ringHead = (_ringHead + 1) % _ring.Length; _ringCount--; }
        int i = (_ringHead + _ringCount) % _ring.Length;
        var (pe, pn, _) = core.Pivot(_fix);
        _ring[i] = new Sample(_fix.T, pe + _driftE, pn + _driftN, _fix.HeadingDeg, _fix.SpeedMs, _fix.RollDeg, _fix.PitchDeg,
            _wheelDeg, _lastCmd, double.NaN, _rollBorrowed, _measured, _predicted, core.LastMapTrust, core.LastOutcome,
            _implementFixesThisCycle, double.IsFinite(_lastImplementT) ? _fix.T - _lastImplementT : double.PositiveInfinity);
        _ringCount++;
        while (_ringCount > 0 && _fix.T - _ring[_ringHead].T > LogSeconds) { _ringHead = (_ringHead + 1) % _ring.Length; _ringCount--; }
    }

    private void Report(SteerStop stop, ImplementSteerSettings s)
    {
        string text = SteerStops.Text(stop, _stopDetail);
        var b = new StringBuilder();
        var inv = CultureInfo.InvariantCulture;
        b.Append(inv, $"[Implement steer] {text}. Pair {s.Pair}; the last {LogSeconds:F0} s (t, pivot E N, heading, speed m/s, roll, pitch, wheels, asked, roll borrowed, implement fixes, implement age s, error now m, predicted m, map trust, outcome):");
        for (int k = 0; k < _ringCount; k++)
        {
            var x = _ring[(_ringHead + k) % _ring.Length];
            b.Append('\n').Append(inv, $"  {x.T:F2} {x.E:F2} {x.N:F2} {x.HeadingDeg:F1} {x.Speed:F2} {x.Roll:F1} {x.Pitch:F1} {x.Wheel:F1} {x.Cmd:F1} {(x.Borrowed ? 1 : 0)} {x.ImplementFixes} {x.ImplementAge:F2} {x.Measured:F3} {x.Predicted:F3} {x.MapTrust:F2} {x.Outcome}");
        }
        _link.ReportStop(new ImplementSteerStopReport(stop, text, b.ToString()));
        _ringCount = 0;
    }

    private void Publish(double t, ImplementSteerSettings s, bool force)
    {
        if (!force && double.IsFinite(t) && t - _lastViewT < ViewEvery && t >= _lastViewT) return;
        _lastViewT = double.IsFinite(t) ? t : _lastViewT;
        var core = _core;
        if (core is null)
        {
            _link.View = ImplementSteerView.Off with { On = s.On, WhyNot = s.WhyNot, TractorRoll = _tractorRoll };
            return;
        }
        float[]? pe = null, pn = null;
        var p = core.Planner;
        if (_steered && core.LastOutcome is SteerOutcome.Planned or SteerOutcome.Bridged && p.PredictedCount > 1 && _line.Count > 4)
        {
            // the working point's predicted path: along the line at the speed, its predicted distance off, every 0.5 s
            var w = core.Estimator.WorkingPoint;
            int hint = _line.AnchorHint;
            double ws = _line.Project(w.E, w.N, ref hint, out _);
            int n = (p.PredictedCount + 4) / 5;
            pe = new float[n]; pn = new float[n];
            for (int k = 0; k < n; k++)
            {
                int i = Math.Min(p.PredictedCount - 1, k * 5);
                double st = ws + Math.Max(0, _fix.SpeedMs) * ImplementLinePlanner.CostStep * i;
                _line.PointAt(st, out double e, out double no, out double h);
                double off = p.PredictedOff(i) + _line.TargetAt(st);
                pe[k] = (float)(e + Math.Cos(h) * off + _driftE);
                pn[k] = (float)(no - Math.Sin(h) * off + _driftN);
            }
        }
        double gain = core.Ground?.Learner?.Gain ?? 0;
        _link.View = new ImplementSteerView(true, _steered && core.LastOutcome != SteerOutcome.Settling, s.WhyNot,
            core.Estimator.Started && core.LastOutcome != SteerOutcome.Settling,
            core.LastMapTrust >= 0.5, gain > 0, _rollBorrowed, _tractorRoll, _measured, _predicted,
            p.Biases.PlanShare, core.LastMapTrust, gain, core.LastSolveMs, pe, pn);
    }
}
