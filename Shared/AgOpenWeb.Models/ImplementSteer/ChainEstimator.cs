// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using AgOpenWeb.Models.GPS;

namespace AgOpenWeb.Models.ImplementSteer;

/// <summary>One fix of the tractor's receiver, as the estimator takes it. <paramref name="T"/>: the receiver's own time,
/// seconds. The antenna as the receiver gives it (the lean is taken out here). Degrees; NaN where nothing is fitted.</summary>
public readonly record struct TractorReading(
    double T, double AntennaE, double AntennaN, double SpeedMs, double HeadingDeg,
    double RollDeg, double PitchDeg, double YawRateDegS, double WheelDeg);

/// <summary>One fix of the implement's receiver: its own time (s), its antenna, and the implement's roll (degrees, + right
/// side down): its own sensor's, or the roll borrowed from the tractor's track (<see cref="BorrowedRoll"/>); NaN with
/// neither (taken as level). <paramref name="HeadingDeg"/>: the heading the implement's board sends (its IMU's, or dual
/// antennas'), NaN with none; taken with a slowly drifting offset of its own, so an IMU's heading that wanders off
/// north still tells how the body turns.</summary>
public readonly record struct ImplementReading(double T, double AntennaE, double AntennaN, double RollDeg,
    double HeadingDeg = double.NaN);

/// <summary>The estimator's noises. Simulator-only values (the slide simulator's receivers and IMU).</summary>
public sealed record ChainTuning
{
    /// <summary>A receiver's position, one axis, standard deviation (white noise and its slow wander), metres.</summary>
    public double PositionSigma { get; init; } = 0.02;
    public double HeadingSigmaDeg { get; init; } = 0.15;
    public double YawRateSigmaDegS { get; init; } = 0.25;
    /// <summary>The implement board's heading, and how fast its offset from the body's heading may drift (per √s).</summary>
    public double ImplementHeadingSigmaDeg { get; init; } = 0.2;
    public double ImplementHeadingDriftDeg { get; init; } = 0.05;
    /// <summary>How fast each part of the state may change unseen, standard deviation per √second.</summary>
    public double PositionWalk { get; init; } = 0.02;
    public double HeadingWalkDeg { get; init; } = 0.3;
    public double BodyWalkDeg { get; init; } = 0.2;
    public double RearBiasWalkDeg { get; init; } = 0.2;
    /// <summary>The turn the wheels do not explain, 1/m per √s.</summary>
    public double CurveBiasWalk { get; init; } = 0.0005;
    public double TankBiasWalkDeg { get; init; } = 0.2;
    /// <summary>A tow-between tank's bias returns to physics over this many seconds (one antenna, on the tool, sees the
    /// tank's slip only through the tool's place: on a straight the two biases can trade, so the tank's is held near
    /// physics and moves only where a curve shows it).</summary>
    public double TankBiasSeconds { get; init; } = 20;
    public double ImplementBiasWalkDeg { get; init; } = 0.8;
    public double BiasStartDeg { get; init; } = 2.0;
    /// <summary>A receiver's slow wander (one axis, standard deviation, metres) and how long it lasts (seconds): an
    /// RTK fix is off by a few millimetres that come and go over a minute. Both receivers take their corrections from one
    /// source (the only set-up supported), so most of it is the same on both and moves the whole rig as one: it is kept
    /// as the tractor receiver's wander, and the implement's fix carries it too, with its own part on top
    /// (<see cref="ReceiverOwnWander"/>): the implement's own drift is not taken for a slip, nor the tractor's for a
    /// move. 0: no wander states (the position noise is all white).</summary>
    public double ReceiverWander { get; init; } = 0.008;
    public double ReceiverWanderSeconds { get; init; } = 60;
    /// <summary>The part of each receiver's wander that is its own (one axis, metres): the implement's fix wanders from
    /// the tractor's by √2 of it. Simulator-only value.</summary>
    public double ReceiverOwnWander { get; init; } = 0.003;
    /// <summary>Turning tighter than this radius (metres), the receivers' wander is held as it is (phase 9): in a U-turn
    /// the model's slips are furthest from the ground's, and the filter put what it could not explain into the slow
    /// wander, which then held the implement 13 cm beside where it was for the first 30 m of the next pass (the U-turn
    /// rig: the drill 31 cm off its line there, where tractor-only was 8). Held, the wander's estimate and its
    /// uncertainty are left as they were (a Schmidt update) and the rest of the state takes the fix as before. A line
    /// or a field curve is never turned that tight, so nothing changes there. Infinity or 0: never held.</summary>
    public double HoldWanderRadius { get; init; } = 30;
    /// <summary>The wander is held on for this many metres after a tight turn: the implement settles behind the
    /// tractor over a few of its lengths. Simulator-only value.</summary>
    public double HoldWanderAfterMetres { get; init; } = 30;

    public static readonly ChainTuning Default = new();
}

/// <summary>
/// The plan's estimator (phase 4): an extended Kalman filter on every fix, at any receiver rate, timed by the receivers'
/// own time. Its state is the tractor's rear axle and heading, each trailed body's heading (the joint angles, from the
/// two receivers: no hitch sensor), the tractor's rear slip and the implement's slip as physics
/// (<see cref="SlipCoefficients"/>) plus a live bias each (they drift slowly, so the filter learns only the difference
/// from physics). The steering slip η comes from <see cref="SteeringSlipEstimator"/> (the wheel angle sensor against the
/// yaw rate) and drives the model. Measurements: the tractor's antenna and the implement's, each with its lean taken out
/// (the tractor's roll and pitch; the implement's roll, measured or borrowed, and the tractor's pitch), and the tractor's
/// heading. The Jacobians are taken numerically on <see cref="ChainModel"/>, so the model the estimator runs is the one
/// a prediction runs.
///
/// <para>An implement fix missing for longer than <see cref="ImplementLostSeconds"/> is a lost implement
/// (<see cref="ImplementLost"/>): one missing fix is bridged by the model, longer is for the caller to stop on. One
/// thread (its caller's); nothing allocated per fix.</para>
/// </summary>
public sealed class ChainEstimator
{
    /// <summary>The plan's limit: an implement fix missing longer than this is lost.</summary>
    public const double ImplementLostSeconds = 0.3;
    /// <summary>A gap in the tractor's fixes longer than this starts the estimator again.</summary>
    public const double MaxGapSeconds = 2.0;
    /// <summary>The fix interval the position noise is given for (10 Hz); faster fixes are each trusted less.</summary>
    public const double ReferenceFixSeconds = 0.1;

    private const int MaxStates = 16;
    private readonly ChainGeometry _g;
    private ChainSlips _k;
    private readonly ChainTuning _tune;
    private readonly int _n, _iPsi1, _iPsi2, _iCurve, _iRear, _iTank, _iImpl, _iHdg, _iWt, _iWi;
    // each receiver's wander, east and north (not part of the chain: the model never moves it)
    private double _wtE, _wtN, _wiE, _wiN;
    private readonly double[] _x, _p, _f, _tmp, _h;
    private ChainState _s;
    private double _t = double.NaN, _lastImplementT = double.NaN;
    // the implement board's heading less the body's (not part of the chain: the model never moves it)
    private double _hdgOffset;
    private bool _hdgSeen;
    private bool _started, _bodiesPlaced;
    // turning tighter than ChainTuning.HoldWanderRadius at the last tractor fix: the wander is not updated
    private bool _holdWander;

    public ChainEstimator(ChainGeometry geometry, ChainSlips? slips = null, ChainTuning? tuning = null)
    {
        _g = geometry;
        _k = slips ?? ChainSlips.Default;
        _tune = tuning ?? ChainTuning.Default;
        int bodies = geometry.Bodies;
        _iPsi1 = bodies >= 1 ? 3 : -1;
        _iPsi2 = bodies >= 2 ? 4 : -1;
        _iCurve = 3 + bodies;
        _iRear = _iCurve + 1;
        _iTank = bodies == 2 ? _iRear + 1 : -1;
        _iImpl = bodies > 0 ? _iRear + bodies : -1;
        _iHdg = bodies > 0 ? _iRear + bodies + 1 : -1;
        _n = _iRear + 1 + bodies + (bodies > 0 ? 1 : 0);
        bool wander = _tune.ReceiverWander > 0;
        _iWt = wander ? _n : -1;
        if (wander) _n += 2;
        _iWi = wander && geometry.ImplementAntenna is not null ? _n : -1;
        if (_iWi >= 0) _n += 2;
        _x = new double[_n];
        _p = new double[_n * _n];
        _f = new double[_n * _n];
        _tmp = new double[_n * _n];
        _h = new double[2 * _n];
        _s.Eta = 1;
    }

    public ChainGeometry Geometry => _g;
    public SteeringSlipEstimator SteeringSlip { get; } = new();

    /// <summary>The state now (a copy): what a prediction starts from.</summary>
    public ChainState State => _s;
    public bool Started => _started;
    /// <summary>The receiver time of the last fix taken, seconds.</summary>
    public double Time => _t;

    public double RearSlip => ChainModel.RearSlip(_s, _g, _k.Tractor);
    public double ImplementSlip => _g.Bodies > 0 ? ChainModel.ImplementSlip(_s, _g, _k.Implement) : 0;
    public double TankSlip => _g.Bodies == 2 ? ChainModel.TankSlip(_s, _g, _k.Tank) : 0;
    public (double E, double N, double Heading) WorkingPoint => ChainModel.WorkingPoint(_s, _g);
    /// <summary>The slip physics the model runs on (a prediction takes the same).</summary>
    public ChainSlips Slips => _k;

    /// <summary>The last body's heading less the tractor's, radians (0 mounted).</summary>
    public double HitchAngle => _g.Bodies == 0 ? 0
        : ChainModel.Wrap((_g.Bodies == 2 ? _s.Psi2 : _s.Psi1) - _s.Heading);

    /// <summary>The standard deviation of a part of the state (for the tests and the log).</summary>
    public double Sigma(int index) => index >= 0 && index < _n ? Math.Sqrt(Math.Max(0, _p[index * _n + index])) : double.NaN;
    public int ImplementBiasIndex => _iImpl;
    public int RearBiasIndex => _iRear;

    /// <summary>Seconds since the last implement fix at receiver time <paramref name="t"/> (∞ before the first).</summary>
    public double ImplementAge(double t) => double.IsNaN(_lastImplementT) ? double.PositiveInfinity : t - _lastImplementT;

    /// <summary>The implement has a receiver and its fix has been missing longer than <see cref="ImplementLostSeconds"/>.</summary>
    public bool ImplementLost(double t) => _g.ImplementAntenna is not null && ImplementAge(t) > ImplementLostSeconds;

    public void Reset()
    {
        _started = _bodiesPlaced = false;
        _t = _lastImplementT = double.NaN;
        _s = default;
        _s.Eta = 1;
        _wtE = _wtN = _wiE = _wiN = 0;
        _holdWander = false;
        _ringHead = _ringCount = 0;
        _lastHeading = double.NaN; _turnCurvature = 0; _sinceTight = double.PositiveInfinity;
        SteeringSlip.Reset();
    }

    /// <summary>The ground's memory under each body now (phase 7, <see cref="ChainState.ImplementMemory"/>), held until
    /// set again. NaN: not known (0).</summary>
    public void SetGroundMemory(double tractor, double tank, double implement)
    {
        _s.TractorMemory = double.IsFinite(tractor) ? tractor : 0;
        _s.TankMemory = double.IsFinite(tank) ? tank : 0;
        _s.ImplementMemory = double.IsFinite(implement) ? implement : 0;
    }

    /// <summary>The slips with their memory gains replaced (phase 7, the gains learned on the job).</summary>
    public void SetMemoryGains(double tractor, double tank, double implement) =>
        _k = new ChainSlips(_k.Tractor with { Memory = tractor }, _k.Tank with { Memory = tank }, _k.Implement with { Memory = implement });

    /// <summary>A tractor fix.</summary>
    public void AddTractor(in TractorReading r)
    {
        if (!double.IsFinite(r.T) || !double.IsFinite(r.AntennaE) || !double.IsFinite(r.AntennaN)
            || !double.IsFinite(r.HeadingDeg)) return;
        if (_started && (!(r.T >= _t) || r.T - _t > MaxGapSeconds)) Reset();
        double heading = r.HeadingDeg * Math.PI / 180;
        // the ground under the antenna, through the roll and the pitch
        var (de, dn, _) = GroundPoint.FromAntenna(heading, r.RollDeg, r.PitchDeg, _g.AntennaHeight);
        double ge = r.AntennaE + de, gn = r.AntennaN + dn;

        SteeringSlip.Add(r.T, r.SpeedMs, r.WheelDeg, r.YawRateDegS, _g.Wheelbase);
        if (!_started) { Start(r, heading, ge, gn); return; }

        double dtFix = r.T - _t;
        Predict(dtFix);
        _t = r.T;
        SetInputs(r);
        bool hold = TurningTight(r, heading, dtFix);
        if (hold && !_holdWander) TakeBackTurnEntry();
        _holdWander = hold;
        if (!hold) KeepForTurnEntry(r.T);
        // the antenna's place, then the heading
        UpdatePosition(ge, gn, tractor: true, dtFix);
        UpdateHeading(heading);
        if (double.IsFinite(r.YawRateDegS) && double.IsFinite(_s.WheelDeg)) UpdateYawRate(r.YawRateDegS * Math.PI / 180);
    }

    /// <summary>An implement fix. One older than the last tractor fix by more than a step is left out.</summary>
    public void AddImplement(in ImplementReading r)
    {
        if (!_started || _g.ImplementAntenna is not { } a || !double.IsFinite(r.T)
            || !double.IsFinite(r.AntennaE) || !double.IsFinite(r.AntennaN)) return;
        if (r.T < _t - 0.05) return;
        double dt = double.IsFinite(_lastImplementT) ? r.T - _lastImplementT : 0.1;
        if (r.T > _t) { Predict(r.T - _t); _t = r.T; }
        // with no roll from the implement, the tractor's (the caller borrows it from the tractor's track where it has one)
        double roll = double.IsFinite(r.RollDeg) ? r.RollDeg : _s.TractorRoll;
        _s.ImplementRoll = roll;
        _lastImplementT = r.T;
        if (!_bodiesPlaced) PlaceBodies(r, a);
        double bodyHeading = ChainModel.ImplementAntennaGround(_s, _g).Heading;
        var (de, dn, _) = GroundPoint.FromAntenna(bodyHeading, roll, _s.Pitch, a.Height);
        UpdatePosition(r.AntennaE + de, r.AntennaN + dn, tractor: false, dt);
        if (_iHdg >= 0 && double.IsFinite(r.HeadingDeg)) UpdateImplementHeading(r.HeadingDeg * Math.PI / 180);
    }

    // the implement board's heading: the body's heading plus an offset of its own
    private void UpdateImplementHeading(double heading)
    {
        double body = _g.Bodies == 2 ? _s.Psi2 : _s.Psi1;
        if (!_hdgSeen)
        {
            // the first: the offset is what it reads now (its uncertainty stays wide until the chain settles it)
            _hdgOffset = ChainModel.Wrap(heading - body);
            _hdgSeen = true;
            return;
        }
        int n = _n;
        Array.Clear(_h, 0, n);
        _h[_g.Bodies == 2 ? _iPsi2 : _iPsi1] = 1;
        _h[_iHdg] = 1;
        double sigma = _tune.ImplementHeadingSigmaDeg * Math.PI / 180;
        Update1(ChainModel.Wrap(heading - body - _hdgOffset), sigma * sigma);
    }

    private void Start(in TractorReading r, double heading, double ge, double gn)
    {
        var f = (E: Math.Sin(heading), N: Math.Cos(heading));
        var rt = (E: Math.Cos(heading), N: -Math.Sin(heading));
        _s = default;
        _s.E = ge - f.E * _g.AntennaAhead - rt.E * _g.AntennaRight;
        _s.N = gn - f.N * _g.AntennaAhead - rt.N * _g.AntennaRight;
        _s.Heading = heading;
        _s.Psi1 = _s.Psi2 = heading;
        SetInputs(r);
        _s.ImplementRoll = _s.TractorRoll;
        Array.Clear(_p);
        double pos = 0.05, ang = Math.PI / 180;
        Var(0, pos * pos); Var(1, pos * pos); Var(2, ang * ang);
        if (_iPsi1 >= 0) Var(_iPsi1, 25 * ang * ang);
        if (_iPsi2 >= 0) Var(_iPsi2, 25 * ang * ang);
        double b = _tune.BiasStartDeg * ang;
        Var(_iCurve, 0.005 * 0.005);
        Var(_iRear, b * b);
        if (_iTank >= 0) Var(_iTank, b * b);
        if (_iImpl >= 0) Var(_iImpl, b * b);
        if (_iHdg >= 0) Var(_iHdg, 1);
        double w2 = _tune.ReceiverWander * _tune.ReceiverWander, d2 = RelativeWander2;
        if (_iWt >= 0) { Var(_iWt, w2); Var(_iWt + 1, w2); }
        if (_iWi >= 0) { Var(_iWi, d2); Var(_iWi + 1, d2); }
        _wtE = _wtN = _wiE = _wiN = 0;
        _hdgOffset = 0;
        _hdgSeen = false;
        _t = r.T;
        _started = true;
        _bodiesPlaced = _g.Bodies == 0;
    }

    private void Var(int i, double v) => _p[i * _n + i] = v;

    private void SetInputs(in TractorReading r)
    {
        _s.Speed = double.IsFinite(r.SpeedMs) ? r.SpeedMs : 0;
        _s.WheelDeg = r.WheelDeg;
        _s.YawRateIn = double.IsFinite(r.YawRateDegS) ? r.YawRateDegS * Math.PI / 180 : double.NaN;
        _s.Eta = SteeringSlip.Eta;
        _s.TractorRoll = double.IsFinite(r.RollDeg) ? r.RollDeg : 0;
        _s.Pitch = double.IsFinite(r.PitchDeg) ? r.PitchDeg : 0;
    }

    // the trailed bodies' headings from the first implement fix: the chain solved through the antenna, as the
    // implement GPS code solves it (ImplementGpsGeometry)
    private void PlaceBodies(in ImplementReading r, AntennaPlace a)
    {
        var (pe, pn) = ChainModel.Pin(_s, _g);
        double roll = double.IsFinite(r.RollDeg) ? r.RollDeg : 0;
        if (_g.Kind == ChainKind.Trailed)
        {
            var pose = ImplementGpsGeometry.Solve(r.AntennaE, r.AntennaN, roll, double.NaN, pe, pn, _g.ToolToWork,
                a.Height, a.Right, pe, pn, _s.Heading);
            if (pose is { } p) _s.Psi1 = p.HeadingRad;
        }
        else if (_g.Kind == ChainKind.TowBetween)
        {
            var model = ChainModel.WorkingPoint(_s, _g);
            var pose = ImplementGpsGeometry.SolveTowBetween(r.AntennaE, r.AntennaN, roll, double.NaN, pe, pn,
                _g.TankToRearHitch, a.Behind, _g.ToolToWork, a.Height, a.Right, model.E, model.N, model.Heading);
            if (pose is { } p) { _s.Psi1 = p.TankHeadingRad; _s.Psi2 = p.HeadingRad; }
        }
        _bodiesPlaced = true;
    }

    // ---- the filter --------------------------------------------------------------------------------------------

    private void ToVector(in ChainState s, double[] x)
    {
        x[0] = s.E; x[1] = s.N; x[2] = s.Heading;
        if (_iPsi1 >= 0) x[_iPsi1] = s.Psi1;
        if (_iPsi2 >= 0) x[_iPsi2] = s.Psi2;
        x[_iCurve] = s.CurveBias;
        x[_iRear] = s.RearBias;
        if (_iTank >= 0) x[_iTank] = s.TankBias;
        if (_iImpl >= 0) x[_iImpl] = s.ImplementBias;
        if (_iHdg >= 0) x[_iHdg] = _hdgOffset;
        if (_iWt >= 0) { x[_iWt] = _wtE; x[_iWt + 1] = _wtN; }
        if (_iWi >= 0) { x[_iWi] = _wiE; x[_iWi + 1] = _wiN; }
    }

    private void FromVector(double[] x, ref ChainState s)
    {
        s.E = x[0]; s.N = x[1]; s.Heading = x[2];
        if (_iPsi1 >= 0) s.Psi1 = x[_iPsi1];
        if (_iPsi2 >= 0) s.Psi2 = x[_iPsi2];
        s.CurveBias = x[_iCurve];
        s.RearBias = x[_iRear];
        if (_iTank >= 0) s.TankBias = x[_iTank];
        if (_iImpl >= 0) s.ImplementBias = x[_iImpl];
        if (_iHdg >= 0) _hdgOffset = x[_iHdg];
        if (_iWt >= 0) { _wtE = x[_iWt]; _wtN = x[_iWt + 1]; }
        if (_iWi >= 0) { _wiE = x[_iWi]; _wiN = x[_iWi + 1]; }
    }

    private double Get(in ChainState s, int i) =>
        i == 0 ? s.E : i == 1 ? s.N : i == 2 ? s.Heading : i == _iPsi1 ? s.Psi1 : i == _iPsi2 ? s.Psi2
        : i == _iCurve ? s.CurveBias : i == _iRear ? s.RearBias : i == _iTank ? s.TankBias : i == _iImpl ? s.ImplementBias : 0;

    private void Set(ref ChainState s, int i, double v)
    {
        if (i == 0) s.E = v; else if (i == 1) s.N = v; else if (i == 2) s.Heading = v;
        else if (i == _iPsi1) s.Psi1 = v; else if (i == _iPsi2) s.Psi2 = v;
        else if (i == _iCurve) s.CurveBias = v; else if (i == _iRear) s.RearBias = v; else if (i == _iTank) s.TankBias = v; else if (i == _iImpl) s.ImplementBias = v;
    }

    private void Predict(double dt)
    {
        if (!(dt > 0)) return;
        int n = _n;
        var start = _s;
        var next = start;
        ChainModel.Step(ref next, _g, _k, dt);
        double wanderKeep = Math.Exp(-dt / Math.Max(0.1, _tune.ReceiverWanderSeconds));
        // F = ∂f/∂x, numerically
        for (int j = 0; j < n; j++)
        {
            if (j == _iHdg)
            {
                // the board's heading offset is not part of the chain: it stays as it is
                for (int i = 0; i < n; i++) _f[i * n + j] = i == j ? 1 : 0;
                continue;
            }
            if (IsWander(j))
            {
                // a receiver's wander fades towards none over its time
                for (int i = 0; i < n; i++) _f[i * n + j] = i == j ? wanderKeep : 0;
                continue;
            }
            double eps = j < 2 ? 1e-4 : 1e-6;
            var pert = start;
            Set(ref pert, j, Get(start, j) + eps);
            ChainModel.Step(ref pert, _g, _k, dt);
            for (int i = 0; i < n; i++)
                _f[i * n + j] = (Get(pert, i) - Get(next, i)) / eps;
        }
        if (_iTank >= 0)
        {
            double keep = Math.Exp(-dt / Math.Max(0.1, _tune.TankBiasSeconds));
            next.TankBias *= keep;
            for (int j = 0; j < n; j++) _f[_iTank * n + j] *= keep;
        }
        _s = next;
        _wtE *= wanderKeep; _wtN *= wanderKeep; _wiE *= wanderKeep; _wiN *= wanderKeep;
        // P = F P Fᵀ + Q dt
        Array.Clear(_tmp);
        for (int i = 0; i < n; i++)
            for (int k = 0; k < n; k++)
            {
                double fik = _f[i * n + k];
                if (fik == 0) continue;
                for (int j = 0; j < n; j++) _tmp[i * n + j] += fik * _p[k * n + j];
            }
        for (int i = 0; i < n; i++)
            for (int j = 0; j < n; j++)
            {
                double sum = 0;
                for (int k = 0; k < n; k++) sum += _tmp[i * n + k] * _f[j * n + k];
                _p[i * n + j] = sum;
            }
        double deg = Math.PI / 180;
        AddQ(0, _tune.PositionWalk, dt); AddQ(1, _tune.PositionWalk, dt); AddQ(2, _tune.HeadingWalkDeg * deg, dt);
        if (_iPsi1 >= 0) AddQ(_iPsi1, _tune.BodyWalkDeg * deg, dt);
        if (_iPsi2 >= 0) AddQ(_iPsi2, _tune.BodyWalkDeg * deg, dt);
        AddQ(_iCurve, _tune.CurveBiasWalk, dt);
        AddQ(_iRear, _tune.RearBiasWalkDeg * deg, dt);
        if (_iTank >= 0) AddQ(_iTank, _tune.TankBiasWalkDeg * deg, dt);
        if (_iImpl >= 0) AddQ(_iImpl, _tune.ImplementBiasWalkDeg * deg, dt);
        if (_iHdg >= 0) AddQ(_iHdg, _tune.ImplementHeadingDriftDeg * deg, dt);
        double wq = _tune.ReceiverWander * _tune.ReceiverWander * (1 - wanderKeep * wanderKeep);
        double dq = RelativeWander2 * (1 - wanderKeep * wanderKeep);
        for (int i = 0; i < n; i++) if (IsWander(i)) _p[i * n + i] += _iWi >= 0 && i >= _iWi && i <= _iWi + 1 ? dq : wq;
    }

    // the implement's fix's wander less the tractor's: each receiver's own part, the two together
    private double RelativeWander2
    {
        get
        {
            double own = Math.Min(Math.Max(0, _tune.ReceiverOwnWander), _tune.ReceiverWander);
            return 2 * own * own;
        }
    }

    // the turn's curvature from the heading's change between fixes over the distance (smoothed over about half a
    // second: the heading's noise), so a yaw rate that reads 0 with no IMU does not hide a turn
    private bool TurningTight(in TractorReading r, double heading, double dt)
    {
        double radius = _tune.HoldWanderRadius;
        bool was = double.IsFinite(_lastHeading);
        double last = _lastHeading;
        _lastHeading = heading;
        if (!(radius > 0) || double.IsPositiveInfinity(radius) || _iWt < 0 || !was || !(dt > 0)) return false;
        double v = Math.Abs(r.SpeedMs);
        if (!(v > 0.3)) { _turnCurvature = 0; return false; }
        double k = ChainModel.Wrap(heading - last) / (v * dt);
        if (!double.IsFinite(k)) return false;
        double share = 1 - Math.Exp(-dt / TurnSmoothSeconds);
        _turnCurvature += (k - _turnCurvature) * share;
        // and on until the implement has settled behind the tractor after it
        if (Math.Abs(_turnCurvature) > 1 / radius) _sinceTight = 0;
        else _sinceTight += v * dt;
        return _sinceTight < _tune.HoldWanderAfterMetres;
    }

    /// <summary>The turn's curvature is smoothed over this many seconds before it is held against the radius.</summary>
    private const double TurnSmoothSeconds = 0.5;
    private double _lastHeading = double.NaN, _turnCurvature, _sinceTight = double.PositiveInfinity;

    // The held states as they were over the last few seconds (one entry per tractor fix while not held), so a hold that
    // starts once the turn is tight enough takes back what the turn's entry put into them.
    private const int EntryRing = 64;
    /// <summary>A hold takes the held states back to what they were this many seconds before it started (the turn's
    /// entry, before the curvature smoothed over half a second reached the radius). Simulator-only value.</summary>
    private const double EntrySeconds = 2.0;
    private readonly double[] _ringT = new double[EntryRing];
    private readonly double[] _ringV = new double[EntryRing * 8];
    private int _ringHead, _ringCount;

    private void KeepForTurnEntry(double t)
    {
        int i = _ringHead;
        _ringT[i] = t;
        int o = i * 8;
        _ringV[o] = _s.CurveBias; _ringV[o + 1] = _s.RearBias; _ringV[o + 2] = _s.TankBias; _ringV[o + 3] = _s.ImplementBias;
        _ringV[o + 4] = _wtE; _ringV[o + 5] = _wtN; _ringV[o + 6] = _wiE; _ringV[o + 7] = _wiN;
        _ringHead = (i + 1) % EntryRing;
        if (_ringCount < EntryRing) _ringCount++;
    }

    private void TakeBackTurnEntry()
    {
        if (_ringCount == 0) return;
        // the newest entry at least EntrySeconds old, else the oldest kept
        int pick = -1;
        for (int k = 1; k <= _ringCount; k++)
        {
            int i = (_ringHead - k + EntryRing) % EntryRing;
            pick = i;
            if (_t - _ringT[i] >= EntrySeconds) break;
        }
        int o = pick * 8;
        _s.CurveBias = _ringV[o]; _s.RearBias = _ringV[o + 1];
        if (_iTank >= 0) _s.TankBias = _ringV[o + 2];
        if (_iImpl >= 0) _s.ImplementBias = _ringV[o + 3];
        if (_iWt >= 0) { _wtE = _ringV[o + 4]; _wtN = _ringV[o + 5]; }
        if (_iWi >= 0) { _wiE = _ringV[o + 6]; _wiN = _ringV[o + 7]; }
    }

    // a state the update leaves as it is: the wander while turning tight
    private bool Held(int i) => _holdWander && (IsWander(i) || IsBias(i));
    private bool IsBias(int i) => i == _iCurve || i == _iRear || i == _iTank || i == _iImpl;

    private bool IsWander(int i) => (_iWt >= 0 && (i == _iWt || i == _iWt + 1)) || (_iWi >= 0 && (i == _iWi || i == _iWi + 1));

    private void AddQ(int i, double sigmaPerRootS, double dt) => _p[i * _n + i] += sigmaPerRootS * sigmaPerRootS * dt;

    // a position measured: the tractor's antenna or the implement's, on the ground
    private void UpdatePosition(double ze, double zn, bool tractor, double dtFix)
    {
        int n = _n;
        var (he, hn) = Observe(_s, tractor);
        for (int j = 0; j < n; j++)
        {
            double eps = j < 2 ? 1e-4 : 1e-6;
            var pert = _s;
            Set(ref pert, j, Get(_s, j) + eps);
            var (pe, pn) = Observe(pert, tractor);
            _h[j] = (pe - he) / eps;
            _h[n + j] = (pn - hn) / eps;
        }
        // the receiver's wander adds to its place: the tractor's on both fixes, the implement's own part on its
        double we = 0, wn = 0;
        if (_iWt >= 0) { _h[_iWt] = 1; _h[n + _iWt + 1] = 1; we = _wtE; wn = _wtN; }
        if (!tractor && _iWi >= 0) { _h[_iWi] = 1; _h[n + _iWi + 1] = 1; we += _wiE; wn += _wiN; }
        // a receiver's error is not new at every fix (it wanders): faster fixes carry no more of the truth a second, so
        // each counts for less (as at 10 Hz whatever the rate)
        double r = _tune.PositionSigma * _tune.PositionSigma * Math.Max(1, ReferenceFixSeconds / Math.Max(1e-3, dtFix));
        Update2(ze - he - we, zn - hn - wn, r);
    }

    private (double E, double N) Observe(in ChainState s, bool tractor)
    {
        if (tractor) return ChainModel.TractorAntennaGround(s, _g);
        var (e, n, _) = ChainModel.ImplementAntennaGround(s, _g);
        return (e, n);
    }

    private void UpdateHeading(double heading)
    {
        int n = _n;
        Array.Clear(_h, 0, n);
        _h[2] = 1;
        double sigma = _tune.HeadingSigmaDeg * Math.PI / 180;
        Update1(ChainModel.Wrap(heading - _s.Heading), sigma * sigma);
    }

    // the yaw rate the IMU measured against the model's (from the wheels, η and the curve bias)
    private void UpdateYawRate(double yawRate)
    {
        int n = _n;
        double model = ChainModel.YawRate(_s, _g);
        for (int j = 0; j < n; j++)
        {
            double eps = j < 2 ? 1e-4 : 1e-6;
            var pert = _s;
            Set(ref pert, j, Get(_s, j) + eps);
            _h[j] = (ChainModel.YawRate(pert, _g) - model) / eps;
        }
        double sigma = _tune.YawRateSigmaDegS * Math.PI / 180;
        Update1(yawRate - model, sigma * sigma);
    }

    // a scalar measurement with H in _h[0..n)
    private void Update1(double innovation, double r)
    {
        int n = _n;
        Span<double> ph = stackalloc double[MaxStates];
        double s = r;
        for (int i = 0; i < n; i++)
        {
            double sum = 0;
            for (int k = 0; k < n; k++) sum += _p[i * n + k] * _h[k];
            ph[i] = sum;
            s += _h[i] * sum;
        }
        if (!(s > 0)) return;
        ToVector(_s, _x);
        for (int i = 0; i < n; i++) if (!Held(i)) _x[i] += ph[i] / s * innovation;
        // a held state keeps its own uncertainty (the Schmidt update: its gain is 0, the others' as before)
        for (int i = 0; i < n; i++)
            for (int j = 0; j < n; j++)
                if (!(Held(i) && Held(j))) _p[i * n + j] -= ph[i] * ph[j] / s;
        FromVector(_x, ref _s);
    }

    // a two-part measurement (east, north) with H in _h (row 0 then row 1)
    private void Update2(double ie, double inn, double r)
    {
        int n = _n;
        Span<double> ph0 = stackalloc double[MaxStates];
        Span<double> ph1 = stackalloc double[MaxStates];
        for (int i = 0; i < n; i++)
        {
            double a = 0, b = 0;
            for (int k = 0; k < n; k++) { a += _p[i * n + k] * _h[k]; b += _p[i * n + k] * _h[n + k]; }
            ph0[i] = a; ph1[i] = b;
        }
        double s00 = r, s01 = 0, s11 = r;
        for (int k = 0; k < n; k++)
        {
            s00 += _h[k] * ph0[k];
            s01 += _h[k] * ph1[k];
            s11 += _h[n + k] * ph1[k];
        }
        double det = s00 * s11 - s01 * s01;
        if (!(det > 0)) return;
        double i00 = s11 / det, i01 = -s01 / det, i11 = s00 / det;
        Span<double> k0 = stackalloc double[MaxStates];
        Span<double> k1 = stackalloc double[MaxStates];
        for (int i = 0; i < n; i++)
        {
            k0[i] = ph0[i] * i00 + ph1[i] * i01;
            k1[i] = ph0[i] * i01 + ph1[i] * i11;
        }
        ToVector(_s, _x);
        for (int i = 0; i < n; i++) if (!Held(i)) _x[i] += k0[i] * ie + k1[i] * inn;
        // P = P − K (H P), with H P = (P Hᵀ)ᵀ as P is symmetric; a held state keeps its own uncertainty (the Schmidt
        // update: its gain is 0, the others' as before, and the block between two held states stays)
        for (int i = 0; i < n; i++)
            for (int j = 0; j < n; j++)
                if (!(Held(i) && Held(j))) _p[i * n + j] -= k0[i] * ph0[j] + k1[i] * ph1[j];
        // keep it symmetric
        for (int i = 0; i < n; i++)
            for (int j = i + 1; j < n; j++)
            {
                double m = 0.5 * (_p[i * n + j] + _p[j * n + i]);
                _p[i * n + j] = _p[j * n + i] = m;
            }
        FromVector(_x, ref _s);
    }
}
