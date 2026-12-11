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
/// failing twice, the wheels not following). Never a fallback to plain line guidance:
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
    private readonly PlannedPathTarget _target = new();

    // this cycle
    private SteerTractorFix _fix;
    private bool _haveFix, _engaged, _reverse, _onLine, _tractorRoll, _tractorRtk, _steered;
    // this cycle's path is one planned for the tractor (phase 9)
    private bool _planned;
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
    // the implement's average distance from its line, as the light bar's "avg" for the tractor (AgOpenGPS: 98 % of the
    // last and 2 % of this fix's, about 5 s at 10 Hz); on a line only, not on a planned path (a U-turn, a way onto a
    // pass); NaN: none yet. Started afresh with the steering.
    internal const double AverageKeep = 0.98;
    private double _averageAbs = double.NaN;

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
    /// RTK loss. <paramref name="dualHeadingDeg"/>: the dual antennas' heading with its offset (NaN: no dual heading).
    /// The tractor's heading given to the model is the body's (<see cref="BodyHeading"/>): the dual heading, else the
    /// IMU's with an offset learned from the antenna's travel with the turn taken out, else the fused one.
    /// </summary>
    public void OnFix(GpsData data, Position pos, double antennaE, double antennaN, double driftE, double driftN,
        double rollDeg, LocalPlane? plane, bool autoSteerEngaged, bool isReverse, double wheelDeg, bool rtkHeld,
        double dualHeadingDeg = double.NaN)
    {
        _stop = SteerStop.None; _stopDetail = null;
        bool steeredLine = _steered && !_planned;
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
        var g = s.Chain.Geometry;
        double fromImu = _bodyHeading.Update(t, antennaE - driftE, antennaN - driftN,
            data.ImuValid ? data.ImuHeading : double.NaN, !isReverse, pos.Speed, g.AntennaAhead, g.AntennaRight, pos.Heading);
        // the body's heading where a line steered for the implement bends (not on a planned path, where the model is held),
        // the fused one on a straight and elsewhere, as before; eased from one to the other over BodyHeadingEaseSeconds
        bool bodyHeading = steeredLine && _core is { } bc && !bc.Estimator.HoldsWander && bc.BendNear >= BodyHeadingBend;
        double since = double.IsFinite(_bodyShareT) ? Math.Max(0, t - _bodyShareT) : 0;
        _bodyShareT = t;
        _bodyShare = Math.Clamp(_bodyShare + (bodyHeading ? 1 : -1) * since / BodyHeadingEaseSeconds, 0, 1);
        double eased = double.IsFinite(fromImu) && double.IsFinite(pos.Heading)
            ? pos.Heading + _bodyShare * ChainModel.Wrap((fromImu - pos.Heading) * Math.PI / 180) * 180 / Math.PI
            : pos.Heading;
        double heading = double.IsFinite(dualHeadingDeg) ? dualHeadingDeg : eased;
        _fix = new SteerTractorFix(t, antennaE - driftE, antennaN - driftN, pos.Altitude, Math.Abs(pos.Speed) * (isReverse ? -1 : 1),
            heading, roll, pitch, yawRate, wheelDeg, data.FixQuality == 4);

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
    private readonly BodyHeading _bodyHeading = new();
    private double _bodyShare, _bodyShareT = double.NaN;
    /// <summary>How long the heading given to the model takes to go from the fused one to the body's, or back.</summary>
    public const double BodyHeadingEaseSeconds = 2.0;
    /// <summary>A line bending this sharply (1/m) near the implement gets the body's heading: a 400 m radius puts the
    /// antenna's course a fifth of a degree off the body's with the antenna 1.5 m ahead.</summary>
    public const double BodyHeadingBend = 1.0 / 400;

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
            }
        }
        if (!(_onLine && _engaged && _steered)) _wheels.Reset();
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
        _bodyHeading.Reset();
        _bodyShare = 0; _bodyShareT = double.NaN;
        _receiverTime = null;
        _dayOffsetCs = 0; _lastTractorCs = -1; _minLate = double.NaN;
        _implementRollFitted = false; _rollBorrowed = false; _implementRtk = true;
        _lastImplementT = double.NaN; _lastImplementCs = -1;
        _hasPending = false;
        _wheels.Reset();
        _measured = double.NaN; _predicted = double.NaN; _averageAbs = double.NaN;
        _workHint = 0;
        _target.Forget();
    }

    private void UpdateMeasures(ImplementSteerCore core)
    {
        _measured = double.NaN; _predicted = double.NaN;
        if (!_steered || !core.Estimator.Started || _line.Count < 4) return;
        var w = core.Estimator.WorkingPoint;
        _workHint = _line.AnchorHint;
        double ws = _line.Project(w.E, w.N, ref _workHint, out double lateral);
        _measured = lateral - _line.TargetAt(ws);
        if (!_planned && double.IsFinite(_measured))
            _averageAbs = double.IsFinite(_averageAbs)
                ? _averageAbs * AverageKeep + Math.Abs(_measured) * (1 - AverageKeep)
                : Math.Abs(_measured);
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
            p.Biases.PlanShare, core.LastMapTrust, gain, core.LastSolveMs, pe, pn, _averageAbs,
            _rollBorrowed ? core.LastImplementRollDeg : double.NaN);
    }
}
