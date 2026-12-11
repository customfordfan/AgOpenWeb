// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;

namespace AgOpenWeb.Models.ImplementSteer;

/// <summary>The planner's cost weights (the plan's J). Simulator-only values (tuned on the slide simulator's line
/// scenarios, ImplementLineGateTests).</summary>
/// <param name="Implement">w_I: per square metre of the working point off its path, each 0.1 s.</param>
/// <param name="Tractor">w_T: per square metre of the tractor's rear axle off its own line (small: the tractor moves
/// off its line as far as the implement needs).</param>
/// <param name="SteerRate">w_r: per (degree a second)² of the wheels turning (calm steering).</param>
/// <param name="End">w_N: per square metre of the working point off its path at the horizon's end.</param>
/// <param name="Joint">Per (degree)² of a joint past its largest angle.</param>
/// <param name="Bend">Per square metre of the tractor path's bend at a knot (the second difference of its offsets): a
/// path a tractor drives, not a zig-zag the follower's look-ahead hides.</param>
/// <param name="Offset">Per square metre of a knot's offset: holds the knots the horizon hardly sees near the line.</param>
/// <param name="Change">Per square metre a second of the plan's offsets changing from one fix to the next (the cost is
/// this over the time since the last plan): a plan that holds from fix to fix, at any fix rate, rather than one that
/// jumps between two near-equal answers.</param>
/// <param name="EndHeading">Per square metre of the working point's and the tractor's heading off the path's at the
/// horizon's end, as the sideways metres it takes them over <see cref="ImplementLinePlanner.SettleMetres"/>: the plan ends
/// settled on the path, not crossing it (an end that crosses it is where a short horizon starts to swing).</param>
public sealed record PlannerWeights(double Implement = 1.0, double Tractor = 0.02, double SteerRate = 1e-3,
    double End = 1.0, double Joint = 0.01, double Bend = 0.5, double Offset = 0.01, double Change = 0.05,
    double EndHeading = 1.0)
{
    public static readonly PlannerWeights Default = new();
}

/// <summary>How much work a solve may do: phase 5b's trade of compute for precision (T: a faster PC is an option when it
/// buys precision). Simulator-only values.</summary>
/// <param name="MaxIterations">Gauss-Newton iterations a solve may run.</param>
/// <param name="ModelStep">The rollout's step, seconds (a whole share of <see cref="ImplementLinePlanner.CostStep"/>).</param>
/// <param name="MaxHorizon">The longest horizon, seconds.</param>
/// <param name="HorizonMetres">The horizon is this many metres of travel, within 3 s and <paramref name="MaxHorizon"/>.</param>
public sealed record PlannerEffort(int MaxIterations = 4, double ModelStep = 0.05, double MaxHorizon = 6,
    double HorizonMetres = 25)
{
    public static readonly PlannerEffort Default = new();
}

/// <summary>The tractor and the steering as the planner runs them: the chain and its slip physics, the steering's
/// response, the operator's Pure Pursuit and its limits. Set once per machine.</summary>
public sealed record PlannerMachine(ChainGeometry Geometry, ChainSlips Slips, SteeringResponse Steering,
    PurePursuitTuning PurePursuit, double MaxSteerDeg, double MaxJointDeg = 80)
{
    public PlannerWeights Weights { get; init; } = PlannerWeights.Default;

    /// <summary>How the estimator's live slip biases are planned with (<see cref="PlannedSlipBiases"/>).</summary>
    public BiasDamping Biases { get; init; } = BiasDamping.Default;

    /// <summary>The wheels the plan starts from: the steering's own answer to the angles asked (its lag and speed), pulled
    /// towards the wheel angle sensor by this share at each fix (10 Hz; scaled to the fix rate). The sensor's noise of a
    /// tenth of a degree, started from as it is, turned the plan a little at every fix. 1: the sensor as it reads.
    /// Simulator-only value.</summary>
    public double WheelTrust { get; init; } = 0.1;

    /// <summary>How much work a solve may do.</summary>
    public PlannerEffort Effort { get; init; } = PlannerEffort.Default;

    /// <summary>The planner sends the wheel angle itself (phase 5b's comparison): its decision is the angle asked at
    /// <see cref="ImplementLinePlanner.DefaultKnots"/> instants over the horizon, not a path for Pure Pursuit to follow,
    /// and the first is sent. Off: Pure Pursuit follows the plan.</summary>
    public bool SendsWheelAngles { get; init; }

    /// <summary>Phase 5b's robust plan: each plan is also rolled out on a machine this share softer and slower (the
    /// slips × (1 + share), the steering's rate ÷ (1 + share), its lag and dead time × (1 + share)) and one as much
    /// stiffer and quicker, and the three costs are added: a plan that only works on the machine as modelled is not
    /// taken. 0: the machine as modelled only. Simulator-only value.</summary>
    public double RobustShare { get; init; } = 0.4;

    /// <summary>The map preview (phase 6): the map's slope ahead is taken with the difference between what the IMU reads
    /// now and what the map says here added to it, as a slope on the ground (east and north), carried this many metres
    /// ahead before it fades (infinity: all the way). A map a little off as a whole (tilted by its survey, its datum, another
    /// year's tillage) is then right ahead as near the tractor. Measured: all the way did as well as 15 m on a right map and
    /// turned a map tilted 3° from 12 % worse than phase 5 to 4 % better. Simulator-only value.</summary>
    public double MapAnchorMetres { get; init; } = double.PositiveInfinity;

}

/// <summary>
/// The plan's predictive controller on lines (phase 5): each fix it finds the tractor path for the next few seconds that
/// keeps the implement's working point on its target path, as the operator's own Pure Pursuit will follow it, and is
/// called again at the next fix with the last answer as its start.
///
/// <para>The decision is the tractor path's offset from the target line at <see cref="DefaultKnots"/> knots, evenly
/// along the horizon and the look-ahead (<see cref="LinePlan"/>). For a set of offsets a rollout runs from the
/// estimator's state now: Pure Pursuit (<see cref="PurePursuitModel"/>, the operator's look-ahead and integral) takes its
/// goal on the path every <see cref="ModelStep"/>, the wheels follow it late, after the dead time and no faster than the
/// measured wheel speed (<see cref="SteeringResponse"/>), the chain (<see cref="ChainModel"/>) moves with its slips from
/// physics and the estimator's live biases, the tractor's roll held as now and the implement's taken from the ground the
/// tractor has driven (<see cref="LinePreview.TakeRollFrom"/>). Every 0.1 s the rollout gives its residuals: the working
/// point off its path, the tractor off its line, the wheels' rate and a joint past its largest angle; at the end the
/// working point again (the plan's J). Gauss-Newton with a Levenberg damping solves it, the Jacobian by finite
/// differences of the rollouts, at most <see cref="MaxIterations"/> iterations, warm-started from the last plan.</para>
///
/// <para>The horizon is max(3 s, 25 m / v), at most 6 s. Nothing is limited but the wheels (Max Steer Angle and the wheel
/// speed, in the model) and the joints (a cost past their largest angle): there is no off-line limit (T, 7 Dec 2026:
/// AgOpenWeb has none). One thread (its caller's, the GPS cycle's in phase 8); nothing allocated per solve.</para>
/// </summary>
public sealed class ImplementLinePlanner
{
    public const int DefaultKnots = 8;
    /// <summary>The rollout's step by default, seconds: Pure Pursuit and the steering are run at it, the chain in it
    /// (<see cref="PlannerEffort.ModelStep"/>).</summary>
    public const double ModelStep = 0.05;
    /// <summary>The cost's grid (the plan's fixed 0.1 s grid).</summary>
    public const double CostStep = 0.1;
    public const double MinHorizon = 3, MaxHorizon = 6, HorizonMetres = 25; // the defaults (PlannerEffort)
    /// <summary>The knots reach at least this far past the look-ahead, however slowly the tractor goes (standing, the
    /// plan is held where it was: nothing in the horizon moves).</summary>
    public const double MinReach = 6;
    public const int MaxIterations = 4;
    /// <summary>The metres a heading off the path at the horizon's end is weighed over.</summary>
    public const double SettleMetres = 5;
    /// <summary>The finite difference step of an offset, metres.</summary>
    private const double Eps = 0.01;
    /// <summary>The most one iteration moves a knot, metres.</summary>
    private const double MaxMove = 1.5;
    /// <summary>Sending wheel angles: the most one iteration moves a knot, degrees; and a degree's weight in the
    /// smoothing costs, as the metres of offset it stands for.</summary>
    private const double MaxMoveDeg = 6, DegreeAsMetres = 0.02;
    private const int MaxDelaySteps = 16;

    private readonly PlannerMachine _m;
    private readonly int _k;
    private readonly int _maxRows;
    private readonly double[] _x, _trial, _stations, _prev;
    private double _wC;
    private readonly double[] _r0, _rt, _jac, _a, _g, _dx, _chol;
    private readonly double[] _ring = new double[MaxDelaySteps + 1];
    private readonly double[] _predictedOff;
    private readonly PlannedSlipBiases _biases;

    // the solve's inputs, set by Solve and read by the rollouts
    private ChainState _now;
    private LinePreview _line = null!;
    private PurePursuitMemory _follower;
    private double _lastCommand, _pivotStation, _horizon, _tractorRoll;
    private double _wheel = double.NaN;
    // the map preview: how much it is trusted, and the IMU's difference from the map now (the tractor's roll and pitch,
    // the implement's roll), carried ahead and faded out
    private double _mapTrust, _dE, _dN, _dImplRoll, _implStation, _tractorPitch;
    // the ground's memory is read along the line in the rollouts (phase 7)
    private bool _memory;

    /// <summary>The state the last plan was made from: the estimator's, with the wheels and the slip biases as
    /// planned with.</summary>
    public ChainState PlannedFrom => _now;
    /// <summary>A plan has been made (<see cref="PlannedFrom"/> holds its state).</summary>
    public bool HasPlannedFrom { get; private set; }
    /// <summary>The slip biases as planned with.</summary>
    public PlannedSlipBiases Biases => _biases;
    private int _steps, _rows, _hint, _followEvery;
    private readonly double _wI, _wT, _wR, _wN, _wJ, _wB, _wD, _wH;
    private int _scenarios, _rowsOne;
    private readonly ChainSlips[] _scSlips = new ChainSlips[3];
    private readonly double[] _scRate = new double[3], _scLag = new double[3];
    private readonly int[] _scDelay = new int[3];
    private readonly bool _direct;
    private readonly PlannerEffort _effort;
    private readonly double _modelStep;
    private readonly int _costEvery;

    /// <summary>Sending wheel angles (<see cref="PlannerMachine.SendsWheelAngles"/>): the angle the last plan asks now.</summary>
    public double CommandNow => _x[0];

    public ImplementLinePlanner(PlannerMachine machine, int knots = DefaultKnots)
    {
        _m = machine;
        _k = knots;
        _direct = machine.SendsWheelAngles;
        _effort = machine.Effort;
        _modelStep = _effort.ModelStep;
        _costEvery = Math.Max(1, (int)Math.Round(CostStep / _modelStep));
        int samples = (int)Math.Ceiling(Math.Max(MinHorizon, _effort.MaxHorizon) / CostStep) + 1;
        _scenarios = machine.RobustShare > 0 ? 3 : 1;
        _maxRows = (4 * samples + 3 + 3 * knots) * _scenarios;
        for (int i = 0; i < _scenarios; i++)
        {
            double f = i == 0 ? 1 : i == 1 ? 1 + machine.RobustShare : 1 / (1 + machine.RobustShare);
            _scSlips[i] = i == 0 ? machine.Slips : Scaled(machine.Slips, f);
        }
        _x = new double[knots]; _trial = new double[knots]; _stations = new double[knots]; _prev = new double[knots];
        _r0 = new double[_maxRows]; _rt = new double[_maxRows];
        _jac = new double[_maxRows * knots];
        _a = new double[knots * knots]; _chol = new double[knots * knots];
        _g = new double[knots]; _dx = new double[knots];
        _predictedOff = new double[samples];
        _biases = new PlannedSlipBiases(machine.Geometry, machine.Slips, machine.Biases);
        _wI = Math.Sqrt(machine.Weights.Implement); _wT = Math.Sqrt(machine.Weights.Tractor);
        _wR = Math.Sqrt(machine.Weights.SteerRate); _wN = Math.Sqrt(machine.Weights.End); _wJ = Math.Sqrt(machine.Weights.Joint);
        _wB = Math.Sqrt(machine.Weights.Bend); _wD = Math.Sqrt(machine.Weights.Offset);
        _wH = Math.Sqrt(machine.Weights.EndHeading) * SettleMetres;
    }

    public PlannerMachine Machine => _m;

    /// <summary>The memory gains of the bodies' slips (phase 7, learned on the job, <see cref="MemoryGainLearner"/>), in
    /// every scenario of the robust plan.</summary>
    public void SetMemoryGains(double tractor, double tank, double implement)
    {
        for (int i = 0; i < _scSlips.Length; i++)
        {
            var k = _scSlips[i];
            if (k.Tractor.Memory == tractor && k.Tank.Memory == tank && k.Implement.Memory == implement) continue;
            _scSlips[i] = new ChainSlips(k.Tractor with { Memory = tractor }, k.Tank with { Memory = tank }, k.Implement with { Memory = implement });
        }
    }
    public int Knots => _k;

    /// <summary>The last solve: its cost, its iterations, the rollouts it ran, its horizon (seconds).</summary>
    public double Cost { get; private set; }
    public int Iterations { get; private set; }
    public int Rollouts { get; private set; }
    public double Horizon => _horizon;
    /// <summary>The last solve's work, counted the same on any machine: the steps of the chain model it ran (its
    /// rollouts, and the slip biases' settling).</summary>
    public int ModelSteps { get; private set; }

    /// <summary>The working point's predicted distance right of its path every 0.1 s of the last plan (the screen's
    /// predicted error in phase 8), <see cref="PredictedCount"/> of them.</summary>
    public double PredictedOff(int i) => _predictedOff[i];
    public int PredictedCount { get; private set; }

    /// <summary>The horizon at <paramref name="speedMs"/>: max(3 s, 25 m / v), at most 6 s.</summary>
    public static double HorizonFor(double speedMs) => HorizonFor(speedMs, PlannerEffort.Default);

    public static double HorizonFor(double speedMs, PlannerEffort effort) =>
        Math.Clamp(effort.HorizonMetres / Math.Max(0.1, Math.Abs(speedMs)), MinHorizon, Math.Max(MinHorizon, effort.MaxHorizon));

    /// <summary>
    /// Plans from <paramref name="now"/> (the estimator's state: the tractor's rear axle, the bodies, the slips, the
    /// wheels, the speed, the rolls) along <paramref name="line"/> (the target path, read ahead), with the follower's
    /// integral and the angle it last asked for. <paramref name="plan"/> is the last answer (its offsets the start, moved
    /// on to this fix's knots; one not <see cref="LinePlan.Valid"/> starts from the line) and takes the new one. False
    /// when no plan could be made (reversing, a line too short, a rollout that is no number; a plan is made at any speed
    /// forward, standing too): the plan is then left as it was, for the caller to bridge one miss and stop on the second. <paramref name="sinceLastPlan"/>:
    /// seconds since the plan given was made (the receivers' time between fixes). <paramref name="fixInterval"/>: the
    /// tractor receiver's time between fixes, how often Pure Pursuit takes a new goal.
    /// </summary>
    /// <para><paramref name="mapTrust"/> (0 to 1): how much the map's slope ahead in <paramref name="line"/>
    /// (<see cref="LinePreview.TakeGroundFrom"/>) is used for the ground the tractor and the implement come to, against
    /// the ground held as it is now (phase 5's). 0, or no map in the line: phase 5's plan exactly.</para>
    public bool Solve(in ChainState now, LinePreview line, in PurePursuitMemory follower, double lastCommandDeg,
        LinePlan plan, double sinceLastPlan = 0.1, double fixInterval = 0.1, double mapTrust = 0)
    {
        if (plan.Knots != _k) throw new ArgumentException("another number of knots", nameof(plan));
        double v = now.Speed;
        if (!(v >= 0) || line.Count < 4 || !double.IsFinite(now.E + now.N + now.Heading)) return false;

        _now = now;
        HasPlannedFrom = true;
        if (!double.IsFinite(_now.WheelDeg))
        {
            // no wheel angle sensor: the wheels from the yaw rate
            double yaw = double.IsFinite(now.YawRateIn) ? now.YawRateIn : 0;
            double eta = now.Eta > 0.2 ? now.Eta : 1;
            // (standing, a yaw rate says nothing of the wheels: straight)
            _now.WheelDeg = v > 0.1 ? Math.Atan(yaw / v * _m.Geometry.Wheelbase / eta) * 180 / Math.PI : 0;
        }
        _biases.Apply(ref _now, plan.Valid, sinceLastPlan, line, SlopeAheadDeg(line, now, v, mapTrust));
        FilterWheel(plan.Valid, sinceLastPlan, lastCommandDeg);
        _line = line;
        _follower = follower;
        _lastCommand = double.IsFinite(lastCommandDeg) ? lastCommandDeg : _now.WheelDeg;
        _hint = line.AnchorHint;
        _pivotStation = line.Project(now.E, now.N, ref _hint, out _);
        _tractorRoll = double.IsFinite(now.TractorRoll) ? now.TractorRoll : 0;
        _tractorPitch = double.IsFinite(now.Pitch) ? now.Pitch : 0;
        SetUpMap(mapTrust);
        _memory = line.MemoryPoints > 0;
        _horizon = HorizonFor(v, _effort);
        _steps = (int)Math.Round(_horizon / _modelStep);
        int samples = _steps / _costEvery;
        _rowsOne = 4 * samples + 3 + 3 * _k;
        _rows = _rowsOne * _scenarios;
        var st = _m.Steering;
        _followEvery = Math.Max(1, (int)Math.Round((double.IsFinite(fixInterval) ? fixInterval : 0.1) / _modelStep));
        for (int i = 0; i < _scenarios; i++)
        {
            double f = i == 0 ? 1 : i == 1 ? 1 + _m.RobustShare : 1 / (1 + _m.RobustShare);
            _scRate[i] = st.RateDegS / f;
            _scDelay[i] = Math.Clamp((int)Math.Round(st.DelayS * f / _modelStep), 0, MaxDelaySteps);
            _scLag[i] = st.LagS * f > 1e-3 ? 1 - Math.Exp(-_modelStep / (st.LagS * f)) : 1;
        }

        // the knots: over the goal points Pure Pursuit takes in the horizon, from the look-ahead now to the
        // look-ahead past the horizon's end (before the first, the first's offset)
        double look = _m.PurePursuit.LookAhead(v, follower.LastOffPath);
        double first = _pivotStation + look;
        double reach = Math.Max(v * _horizon, MinReach) + 2;
        if (line.End < first + reach * 0.5) return false;
        double spacing = reach / (_k - 1);
        for (int i = 0; i < _k; i++)
        {
            if (_direct)
            {
                // the knots are instants from now; the last plan's angles moved on by the time since it was made
                double t = i * _horizon / (_k - 1);
                _stations[i] = t;
                _x[i] = plan.Valid ? plan.OffsetAt(t + Math.Max(0, sinceLastPlan)) : _lastCommand;
            }
            else
            {
                double s = first + i * spacing;
                _stations[i] = s;
                _x[i] = plan.Valid ? plan.OffsetAt(s) : 0;
            }
            _prev[i] = _x[i];
        }
        _wC = plan.Valid && sinceLastPlan > 1e-3 ? Math.Sqrt(_m.Weights.Change / Math.Min(1, sinceLastPlan)) : 0;

        double cost = Rollout(_x, _r0, keep: false);
        int rollouts = 1, iterations = 0;
        if (!double.IsFinite(cost)) return false;
        double lambda = 1e-3;
        for (int it = 0; it < _effort.MaxIterations; it++)
        {
            iterations++;
            for (int j = 0; j < _k; j++)
            {
                double keep = _x[j];
                _x[j] = keep + Eps;
                Rollout(_x, _rt, keep: false);
                rollouts++;
                _x[j] = keep;
                for (int r = 0; r < _rows; r++) _jac[r * _k + j] = (_rt[r] - _r0[r]) / Eps;
            }
            // JᵀJ and Jᵀr
            for (int a = 0; a < _k; a++)
            {
                double g = 0;
                for (int r = 0; r < _rows; r++) g += _jac[r * _k + a] * _r0[r];
                _g[a] = g;
                for (int b = a; b < _k; b++)
                {
                    double sum = 0;
                    for (int r = 0; r < _rows; r++) sum += _jac[r * _k + a] * _jac[r * _k + b];
                    _a[a * _k + b] = sum;
                    _a[b * _k + a] = sum;
                }
            }
            bool better = false;
            for (int tries = 0; tries < 3 && !better; tries++)
            {
                if (!SolveDamped(lambda)) { lambda *= 10; continue; }
                double most = _direct ? MaxMoveDeg : MaxMove;
                for (int j = 0; j < _k; j++)
                {
                    _trial[j] = _x[j] + Math.Clamp(_dx[j], -most, most);
                    if (_direct) _trial[j] = Math.Clamp(_trial[j], -_m.MaxSteerDeg, _m.MaxSteerDeg);
                }
                double trialCost = Rollout(_trial, _rt, keep: false);
                rollouts++;
                if (double.IsFinite(trialCost) && trialCost < cost)
                {
                    double gain = (cost - trialCost) / Math.Max(1e-12, cost);
                    Array.Copy(_trial, _x, _k);
                    Array.Copy(_rt, _r0, _rows);
                    cost = trialCost;
                    lambda = Math.Max(1e-6, lambda * 0.3);
                    better = true;
                    if (gain < 1e-3) it = _effort.MaxIterations; // converged
                }
                else lambda *= 10;
            }
            if (!better) break;
        }

        // keep the answer, and the predicted error along it
        Rollout(_x, _rt, keep: true);
        rollouts++;
        for (int i = 0; i < _k; i++) plan.Set(i, _stations[i], _x[i]);
        plan.Valid = true;
        Cost = cost;
        Iterations = iterations;
        Rollouts = rollouts;
        ModelSteps = rollouts * _steps * _scenarios + _biases.LastSettleSteps;
        return true;
    }

    /// <summary>
    /// How far to move the plan to the line's right before the operator's Pure Pursuit follows it. The plan is made on
    /// the estimator's pose, but Pure Pursuit steers from the tractor's own fix, which is off that pose by the
    /// receiver's noise: followed as it is, each fix's noise would be steered on by Pure Pursuit and planned against by
    /// the plan, corrected twice. Moved by the fix's error across the line (its place, and its heading seen at the
    /// look-ahead), the path Pure Pursuit sees from its fix is the path planned from the estimate: the tractor is
    /// steered on the estimator's pose, both receivers together.
    /// </summary>
    public static double FollowerShift(LinePreview line, double estE, double estN, double estHeading, double fixE,
        double fixN, double fixHeading, double lookAhead)
    {
        int hint = line.AnchorHint;
        line.Project(estE, estN, ref hint, out double estLat);
        hint = line.AnchorHint;
        line.Project(fixE, fixN, ref hint, out double fixLat);
        double turn = ChainModel.Wrap(fixHeading - estHeading);
        double shift = fixLat - estLat + lookAhead * Math.Sin(turn);
        return double.IsFinite(shift) ? shift : 0;
    }

    /// <summary>The map preview's start: the trust, and the IMU's difference from the map where the tractor and the
    /// implement are now (none where the map has no slope there, or no roll is read).</summary>
    private void SetUpMap(double trust)
    {
        _mapTrust = double.IsFinite(trust) && _line.GroundPoints > 0 ? Math.Clamp(trust, 0, 1) : 0;
        _dE = _dN = _dImplRoll = 0;
        if (_mapTrust == 0) return;
        if (_line.GroundAt(_pivotStation + _m.Geometry.Wheelbase / 2, out var here))
        {
            // the difference as a slope on the ground, not as roll and pitch: a map tilted as a whole is then off by the
            // same everywhere, whichever way the line turns ahead
            var felt = GroundGradient.FromAttitude(_now.Heading, _tractorRoll, double.IsFinite(_tractorPitch) ? _tractorPitch : here.PitchDeg(_now.Heading));
            _dE = felt.East - here.East;
            _dN = felt.North - here.North;
        }
        var wp = ChainModel.WorkingPoint(_now, _m.Geometry);
        int hint = _hint;
        _implStation = _line.Project(wp.E, wp.N, ref hint, out _);
        if (double.IsFinite(_now.ImplementRoll) && _line.GroundAt(_implStation, out var at))
            _dImplRoll = _now.ImplementRoll - Corrected(at, Anchor(_implStation - _pivotStation)).RollDeg(wp.Heading);
    }

    /// <summary>The map's slope at a point with the IMU's difference from it carried there (<paramref name="carry"/>: the
    /// share still carried).</summary>
    private GroundGradient Corrected(GroundGradient map, double carry) => new(map.East + _dE * carry, map.North + _dN * carry);

    /// <summary>The steepest cross slope the map shows on the line over the horizon ahead of the tractor, degrees, times
    /// its trust (0 with no map): a slope the tractor is coming to shows the slips as a slope under it does.</summary>
    private double SlopeAheadDeg(LinePreview line, in ChainState now, double v, double trust)
    {
        if (!(trust > 0) || line.GroundPoints == 0) return 0;
        int hint = line.AnchorHint;
        double from = line.Project(now.E, now.N, ref hint, out _);
        double to = from + Math.Max(v * HorizonFor(v, _effort), MinReach);
        double most = 0;
        for (double st = from; st <= to; st += LinePreview.Spacing)
        {
            if (!line.GroundAt(st, out var g)) continue;
            line.PointAt(st, out _, out _, out double h);
            double r = Corrected(g, Anchor(st - from)).RollDeg(h);
            most = Math.Max(most, Math.Abs(r));
        }
        return most * Math.Clamp(trust, 0, 1);
    }

    /// <summary>A tow-between tank's ground in a rollout: where the tractor drove (the track), else the map's, else as the
    /// tractor's and the implement's are taken (their mean).</summary>
    private double TankRoll(in ChainState s, ref int hint)
    {
        var g = _m.Geometry;
        var (pe, pn) = ChainModel.Pin(s, g);
        double ae = pe - Math.Sin(s.Psi1) * g.TankToAxle, an = pn - Math.Cos(s.Psi1) * g.TankToAxle;
        double st = _line.Project(ae, an, ref hint, out _);
        double roll = _line.RollAt(st);
        if (double.IsFinite(roll)) return roll;
        double mean = 0.5 * (s.TractorRoll + s.ImplementRoll);
        if (!_line.GroundAt(st, out var gr)) return mean;
        double held = st >= _pivotStation ? _tractorRoll : mean;
        return held + _mapTrust * (Corrected(gr, Anchor(st - _pivotStation)).RollDeg(s.Psi1) + _dImplRoll * Anchor(st - _implStation) - held);
    }

    /// <summary>The share of the IMU's difference from the map still carried <paramref name="metres"/> ahead.</summary>
    private double Anchor(double metres)
    {
        double a = _m.MapAnchorMetres;
        if (double.IsPositiveInfinity(a)) return 1;
        return a > 1e-6 ? Math.Exp(-Math.Max(0, metres) / a) : 0;
    }

    /// <summary>The wheels planned from: the steering run on with the angle last asked, pulled towards the sensor.</summary>
    private void FilterWheel(bool running, double dt, double command)
    {
        double trust = Math.Clamp(_m.WheelTrust, 0, 1);
        if (!running || trust >= 1 || !double.IsFinite(_wheel) || !double.IsFinite(command))
        {
            _wheel = _now.WheelDeg;
            return;
        }
        var st = _m.Steering;
        double t = Math.Clamp(dt, 0, 1);
        double want = (command - _wheel) * (st.LagS > 1e-3 ? 1 - Math.Exp(-t / st.LagS) : 1);
        double most = st.RateDegS * t;
        _wheel += Math.Clamp(want, -most, most);
        double k = 1 - Math.Pow(1 - trust, Math.Max(0.1, t / 0.1));
        _wheel += (_now.WheelDeg - _wheel) * k;
        _now.WheelDeg = _wheel;
    }

    /// <summary>(JᵀJ + λ diag(JᵀJ) + λ I) dx = −Jᵀr by Cholesky. False when it is not positive definite.</summary>
    private bool SolveDamped(double lambda)
    {
        int n = _k;
        for (int i = 0; i < n; i++)
            for (int j = 0; j < n; j++)
                _chol[i * n + j] = _a[i * n + j] + (i == j ? lambda * (_a[i * n + i] + 1) : 0);
        for (int j = 0; j < n; j++)
        {
            double d = _chol[j * n + j];
            for (int p = 0; p < j; p++) d -= _chol[j * n + p] * _chol[j * n + p];
            if (!(d > 1e-15)) return false;
            d = Math.Sqrt(d);
            _chol[j * n + j] = d;
            for (int i = j + 1; i < n; i++)
            {
                double s = _chol[i * n + j];
                for (int p = 0; p < j; p++) s -= _chol[i * n + p] * _chol[j * n + p];
                _chol[i * n + j] = s / d;
            }
        }
        // forward: L y = −g; back: Lᵀ dx = y
        for (int i = 0; i < n; i++)
        {
            double s = -_g[i];
            for (int p = 0; p < i; p++) s -= _chol[i * n + p] * _dx[p];
            _dx[i] = s / _chol[i * n + i];
        }
        for (int i = n - 1; i >= 0; i--)
        {
            double s = _dx[i];
            for (int p = i + 1; p < n; p++) s -= _chol[p * n + i] * _dx[p];
            _dx[i] = s / _chol[i * n + i];
        }
        for (int i = 0; i < n; i++) if (!double.IsFinite(_dx[i])) return false;
        return true;
    }

    /// <summary>One rollout with the offsets <paramref name="x"/>: its residuals into <paramref name="r"/> (the first
    /// <c>_rows</c>), its cost (half the sum of their squares is not taken: the sum). <paramref name="keep"/>: keep the
    /// working point's predicted distance off its path.</summary>
    private double Rollout(double[] x, double[] r, bool keep)
    {
        double cost = 0;
        for (int sc = 0; sc < _scenarios; sc++) cost += RolloutOne(x, r, sc * _rowsOne, sc, keep && sc == 0);
        return cost;
    }

    private static ChainSlips Scaled(ChainSlips k, double f)
    {
        static SlipCoefficients S(SlipCoefficients c, double f) =>
            c with { Gravity = c.Gravity * f, Curve = c.Curve * f, Push = c.Push * f };
        return new ChainSlips(S(k.Tractor, f), S(k.Tank, f), S(k.Implement, f));
    }

    private double RolloutOne(double[] x, double[] r, int rowBase, int sc, bool keep)
    {
        var k = _scSlips[sc];
        var g = _m.Geometry;
        int delaySteps = _scDelay[sc];
        double lagShare = _scLag[sc];
        var line = _line;
        var tuning = _m.PurePursuit;
        double dt = _modelStep;
        var s = _now;
        var mem = _follower;
        double wheel = s.WheelDeg;
        double rate = _scRate[sc] * dt;
        for (int i = 0; i <= delaySteps; i++) _ring[i] = _lastCommand;
        int ringHead = 0;
        int pivotHint = _hint, workHint = _hint, groundHint = _hint, tankHint = _hint, memHint = _hint, tankLooseHint = _hint;
        double lastWheel = wheel;
        int row = rowBase, sample = 0;
        double cost = 0;
        double maxJoint = _m.MaxJointDeg > 0 ? _m.MaxJointDeg : double.PositiveInfinity;
        double workOff = 0;

        double command = _lastCommand;
        bool learned = line.LearnedPoints > 0;
        double baseBias = s.ImplementBias;
        for (int step = 1; step <= _steps; step++)
        {
            // Pure Pursuit on the tractor path, at each fix (the angle asked held between); or the angle planned
            if ((step - 1) % _followEvery == 0 && _direct)
                command = Math.Clamp(LinePlan.OffsetAt(_stations, x, (step - 1) * dt), -_m.MaxSteerDeg, _m.MaxSteerDeg);
            else if ((step - 1) % _followEvery == 0)
            {
                double ps = line.Project(s.E, s.N, ref pivotHint, out double pivotLat);
                double off = pivotLat - LinePlan.OffsetAt(_stations, x, ps);
                double look = tuning.LookAhead(s.Speed, mem.LastOffPath);
                LinePlan.Goal(line, _stations, x, ps, look, out double ge, out double gn);
                command = PurePursuitModel.Steer(s.E, s.N, s.Heading, ge, gn, g.Wheelbase, _m.MaxSteerDeg, s.Speed,
                    off, dt * _followEvery, tuning, ref mem);
            }

            // the wheels: after the dead time, late, no faster than they turn
            _ring[ringHead] = command;
            int delayed = (ringHead + 1) % (delaySteps + 1);
            double target = _ring[delaySteps == 0 ? ringHead : delayed];
            ringHead = (ringHead + 1) % (delaySteps + 1);
            double want = (target - wheel) * lagShare;
            wheel += Math.Clamp(want, -rate, rate);
            s.WheelDeg = wheel;

            // the tractor's ground: the map's ahead (phase 6), else as it is now
            if (_mapTrust > 0)
            {
                double ts = line.Project(s.E, s.N, ref groundHint, out _);
                if (line.GroundAt(ts + g.Wheelbase / 2, out var tg))
                {
                    var cg = Corrected(tg, Anchor(ts - _pivotStation));
                    s.TractorRoll = _tractorRoll + _mapTrust * (cg.RollDeg(s.Heading) - _tractorRoll);
                    s.Pitch = _tractorPitch + _mapTrust * (cg.PitchDeg(s.Heading) - _tractorPitch);
                }
                else { s.TractorRoll = _tractorRoll; s.Pitch = _tractorPitch; }
            }

            // the implement's ground: where the tractor drove, else the map's, else the tractor's roll now
            var wp = ChainModel.WorkingPoint(s, g);
            double ws = line.Project(wp.E, wp.N, ref workHint, out workOff);
            if (line.HasTarget) workOff -= line.TargetAt(ws);
            workOff -= line.TrimAt(ws);
            double roll = line.RollAt(ws);
            double held = ws >= _pivotStation ? _tractorRoll : _now.ImplementRoll;
            if (!double.IsFinite(roll) && _mapTrust > 0 && line.GroundAt(ws, out var ig))
                roll = held + _mapTrust * (Corrected(ig, Anchor(ws - _pivotStation)).RollDeg(wp.Heading) + _dImplRoll * Anchor(ws - _implStation) - held);
            s.ImplementRoll = double.IsFinite(roll) ? roll : held;
            if (_mapTrust > 0 && g.Bodies == 2) s.TankRollShift = TankRoll(s, ref tankHint) - 0.5 * (s.TractorRoll + s.ImplementRoll);
            // the stronger learning (phase 11): the live bias changed as the conditions there change it
            if (learned) s.ImplementBias = baseBias + line.LearnedAt(ws);
            if (_memory)
            {
                // the ground's memory under each body (phase 7): held where it is not known
                double li = line.MemoryAt(ws);
                if (double.IsFinite(li)) s.ImplementMemory = li;
                double lt = line.MemoryAt(line.Project(s.E, s.N, ref memHint, out _));
                if (double.IsFinite(lt)) s.TractorMemory = lt;
                if (g.Bodies == 2)
                {
                    var (pe, pn) = ChainModel.Pin(s, g);
                    double tankSt = line.Project(pe - Math.Sin(s.Psi1) * g.TankToAxle, pn - Math.Cos(s.Psi1) * g.TankToAxle, ref tankLooseHint, out _);
                    double ltk = line.MemoryAt(tankSt);
                    if (double.IsFinite(ltk)) s.TankMemory = ltk;
                }
            }
            ChainModel.Step(ref s, g, k, dt, dt);

            if (step % _costEvery == 0)
            {
                wp = ChainModel.WorkingPoint(s, g);
                double wst = line.Project(wp.E, wp.N, ref workHint, out workOff);
                if (line.HasTarget) workOff -= line.TargetAt(wst);
                workOff -= line.TrimAt(wst);
                line.Project(s.E, s.N, ref pivotHint, out double tractorOff);
                double wheelRate = (wheel - lastWheel) / CostStep;
                lastWheel = wheel;
                double joint = g.Bodies == 0 ? 0 : Math.Abs(ChainModel.Wrap((g.Bodies == 2 ? s.Psi2 : s.Psi1) - s.Heading)) * 180 / Math.PI;
                double over = Math.Max(0, joint - maxJoint);
                r[row++] = _wI * workOff;
                r[row++] = _wT * tractorOff;
                r[row++] = _wR * wheelRate;
                r[row++] = _wJ * over;
                if (keep && sample < _predictedOff.Length) _predictedOff[sample] = workOff;
                sample++;
            }
        }
        r[row++] = _wN * workOff;
        {
            var wp = ChainModel.WorkingPoint(s, g);
            double ws = line.Project(wp.E, wp.N, ref workHint, out _);
            line.PointAt(ws, out _, out _, out double wh);
            if (line.HasTarget) wh += line.TargetHeadingAt(ws);
            double ps = line.Project(s.E, s.N, ref pivotHint, out _);
            line.PointAt(ps, out _, out _, out double ph);
            r[row++] = _wH * Math.Sin(ChainModel.Wrap(wp.Heading - wh));
            r[row++] = _wH * Math.Sin(ChainModel.Wrap(s.Heading - ph));
        }
        double u = _direct ? DegreeAsMetres : 1;
        for (int i = 0; i < _k; i++)
        {
            r[row++] = _direct ? 0 : _wD * x[i];
            r[row++] = i == 0 || i == _k - 1 ? 0 : _wB * u * (x[i + 1] - 2 * x[i] + x[i - 1]);
            r[row++] = _wC * u * (x[i] - _prev[i]);
        }
        for (int i = row; i < rowBase + _rowsOne; i++) r[i] = 0;
        if (keep) PredictedCount = sample;
        for (int i = rowBase; i < rowBase + _rowsOne; i++) cost += r[i] * r[i];
        return cost;
    }
}
