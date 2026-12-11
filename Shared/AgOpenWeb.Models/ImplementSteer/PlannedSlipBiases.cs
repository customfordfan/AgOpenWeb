// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;

namespace AgOpenWeb.Models.ImplementSteer;

/// <summary>
/// How the estimator's live slip biases are planned with (<see cref="PlannedSlipBiases"/>). Simulator-only values (tuned
/// on the slide simulator's line scenarios, ImplementLineGateTests, 7-8 Dec 2026).
/// </summary>
/// <param name="SmoothSeconds">Each bias is planned with as its mean over about this long (receiver time): a slip that
/// lasts (a side hill, sand) is planned for, the fix-to-fix wander of its estimate is not chased. 0: every bias as
/// estimated, none damped.</param>
/// <param name="NoiseRatio">A bias stands out of its estimate's quick noise when it is more than this many times that
/// noise (its stray from a 2 s mean, a mean square over 30 s).</param>
/// <param name="CurveFloor">The tractor's curve bias (1/m) is never taken for more than noise under about this.</param>
/// <param name="RearFloor">The tractor's rear slip bias (rad) is never taken for more than noise under about this.</param>
/// <param name="ImplementFloor">A single trailed body's slip bias (rad) is never taken for more than noise under about
/// this.</param>
/// <param name="EffectFloor">The trailed bodies' biases together are planned with on level, straight ground only when
/// they move the working point about this far (metres) or more where it settles.</param>
/// <param name="ShownByBend">A line ahead bent this tightly (1/m) or more shows the trailed bodies' slips as they are.</param>
/// <param name="ShownBySlopeDeg">A roll of this many degrees or more shows the trailed bodies' slips as they are.</param>
/// <param name="MountedShownSeconds">With a mounted implement (no trailed body), the tractor's own slips are smoothed
/// over this long instead of <paramref name="SmoothSeconds"/> where the ground or the line shows them (the same bend and
/// roll). Phase 5b (8 Dec 2026) tried them as the estimator gives them (0 s, nor held to stand out of their noise): the
/// 3-point cultivator 20 to 80 % nearer its path on the first world, but on the second world with the machine's physics
/// 40 % off what the planner assumes it swung across the line by 3 to 6 m at 12 mph (the terrace, the sand, the Iowa
/// terraces). 5 s holds it there once the plan is also made for a softer and a stiffer machine
/// (<see cref="PlannerMachine.RobustShare"/>), and gains the most of the quicker slips on the side hill.</param>
/// <param name="LevelHandsBack">Where nothing shows a slip to correct (level ground, a straight line, the trailed bodies'
/// slips too small to move the working point), the plan is followed only as far as a slip shows (<see
/// cref="PlannedSlipBiases.PlanShare"/>): the tractor is steered on its line, as tractor-only guidance steers it. Phase
/// 5b (8 Dec 2026): on the second world's level ground the plan's corrections were the receivers' noise, chased through
/// the steering's play and the implement's own weight, half a centimetre worse than tractor-only.</param>
/// <param name="ShownDeadZone">How much of a slip's showing (0 to 1, by the bend ahead and the roll) counts for nothing
/// before the plan is followed and the mounted slips smoothed quicker; past it the share rises as its square. Phase 5b:
/// with none, the receivers' noise on level ground still moved the plan a little; at 0.25 level ground is steered as
/// tractor-only steers it, to the millimetre on 8 seeds on both worlds.</param>
/// <param name="SlopeSeconds">On a slope with the line ahead straight (the same roll and bend, each past its dead zone),
/// every bias is smoothed over this long instead of <paramref name="SmoothSeconds"/>: the soil's grip wanders along the
/// pass, and a 20 s mean lagged it (on the second world's 8° side hill at 12 mph the tow-between drifted 10 cm either
/// side over 100 m). Phase 5b (8 Dec 2026), 4 seeds paired at 12 mph: the side hill's tow-between 6.3 to 3.4 cm p95 on
/// the first world, 10.8 to 7.3 on the second 40 % off, the drawbar 7.9 to 5.0 there, the slope that changes sides
/// 21.9 to 12.7; round bends it chased the slips (the S-curve's tow-between 4 cm worse), so not there. At 6 mph the
/// trailed implements lose 2 to 4 mm p95 on the side hill, and gain 3.6 cm on the Iowa terraces; by distance instead
/// of time it was the same.</param>
/// <param name="BendSeconds">Where the line ahead bends (by <paramref name="ShownByBend"/>), every bias is smoothed over
/// this long instead (0: as estimated). The slips change with the bend: on the realistic simulator round a 25 m loop
/// (11 Dec 2026) a 20 s mean held a drill 5 cm outside its pass where tractor-only held it 3 cm off, and planned as
/// estimated it is 2.3 cm, every speed to 12 mph nearer than tractor-only; the slide simulator's gates hold.</param>
public sealed record BiasDamping(double SmoothSeconds = 20, double NoiseRatio = 2, double CurveFloor = 0.0005,
    double RearFloor = 0.001, double ImplementFloor = 0.001, double EffectFloor = 0.03, double ShownByBend = 0.01,
    double ShownBySlopeDeg = 2, double MountedShownSeconds = 5, bool LevelHandsBack = true, double ShownDeadZone = 0.25,
    double SlopeSeconds = 2.5, double BendSeconds = 0)
{
    public static readonly BiasDamping Default = new();
    /// <summary>Every bias as the estimator gives it.</summary>
    public static readonly BiasDamping None = new(SmoothSeconds: 0);
}

/// <summary>
/// The slip biases the plan is made with: the estimator's, smoothed, and each taken only as far as it stands out of
/// what its estimate does on its own. On level, straight ground the receivers' wander is read as small slips (a
/// tow-between's tank and implement trade a few thousandths of a radian against each other, their net next to
/// nothing), and planned with they made the implement weave: worse than the tractor steered alone. A slip that lasts
/// (a side hill, sand, a bend) is planned with whole.
/// <list type="bullet">
/// <item>The curve and the rear slip, each by its own noise: its share is s / (s + 1) for the curve and s² / (s² + 1)
/// for the rear, s its mean squared over the larger of its noise times <see cref="BiasDamping.NoiseRatio"/> squared and
/// its floor squared.</item>
/// <item>The trailed bodies' biases together, by how far they move the working point where it settles behind a
/// straight on level ground (<see cref="BiasDamping.EffectFloor"/>, share r⁴ / (r⁴ + 1)), unless a bend ahead or a
/// slope shows them (<see cref="BiasDamping.ShownByBend"/>, <see cref="BiasDamping.ShownBySlopeDeg"/>): there they are
/// what holds the implement on the line, however small. Judged one by one they trade; their net is what counts. A single
/// trailed body's bias is also taken by its own noise, as the rear slip is.</item>
/// </list>
/// Owned by the planner, on its caller's thread.
/// </summary>
public sealed class PlannedSlipBiases
{
    private const double FastSeconds = 2, NoiseSeconds = 30, NoiseWarmSeconds = 10, NoiseClip = 4;
    // settled over 40 m in steps of half a metre: only where the bodies come to rest counts, not the way there
    private const double SettleDistance = 40, SettleMetres = 0.5;

    private readonly ChainGeometry _g;
    private readonly ChainSlips _slips;
    private readonly BiasDamping _d;
    private double _curve = double.NaN, _rear, _tank, _impl;
    private Noise _nCurve, _nRear, _nImpl;

    public PlannedSlipBiases(ChainGeometry geometry, ChainSlips slips, BiasDamping damping)
    {
        _g = geometry;
        _slips = slips;
        _d = damping;
    }

    /// <summary>The share of the trailed bodies' biases last planned with (0 to 1).</summary>
    public double TrailedShare { get; private set; } = 1;
    /// <summary>How far the plan is followed (<see cref="BiasDamping.LevelHandsBack"/>): 1 where a slip shows (a slope, a
    /// bend ahead, trailed slips that move the working point), 0 on level, straight ground with none.</summary>
    public double PlanShare { get; private set; } = 1;
    /// <summary>How far the trailed bodies' smoothed biases move the working point where it settles (metres, + right).</summary>
    public double TrailedEffect { get; private set; }

    /// <summary>The chain model's steps the last <see cref="Apply"/> ran to settle the working point.</summary>
    public int LastSettleSteps { get; private set; }

    /// <summary>Puts the biases to plan with into <paramref name="now"/>. <paramref name="running"/>: a plan was made at
    /// the last fix (otherwise started afresh); <paramref name="dt"/>: seconds since; <paramref name="line"/>: the line
    /// read ahead.</summary>
    /// <para><paramref name="slopeAheadDeg"/>: the steepest cross slope the map shows ahead (phase 6), counted as a roll
    /// under the tractor; 0 without the map preview.</para>
    public void Apply(ref ChainState now, bool running, double dt, LinePreview line, double slopeAheadDeg = 0)
    {
        LastSettleSteps = 0;
        if (!(_d.SmoothSeconds > 0)) return;
        double shown = Math.Min(1, Math.Max(BendAhead(line) / _d.ShownByBend,
            Math.Max(Math.Max(Abs(now.TractorRoll), Abs(now.ImplementRoll)), Abs(slopeAheadDeg)) / _d.ShownBySlopeDeg));
        shown = _d.ShownDeadZone > 0 ? Math.Max(0, (shown - _d.ShownDeadZone) / (1 - _d.ShownDeadZone)) : shown;
        shown *= shown;
        // a mounted implement where the slip shows: the tractor's own slips smoothed over MountedShownSeconds
        double mountedShown = _g.Bodies == 0 ? shown : 0;
        // on a slope every bias smoothed over SlopeSeconds instead (the soil's grip wanders along the pass)
        double slope = Math.Min(1, Math.Max(Abs(now.TractorRoll), Abs(now.ImplementRoll)) / _d.ShownBySlopeDeg);
        slope = _d.ShownDeadZone > 0 ? Math.Max(0, (slope - _d.ShownDeadZone) / (1 - _d.ShownDeadZone)) : slope;
        slope *= slope;
        // ...where the line ahead is straight: round a bend the slips change with the bend, and a quick mean chases them
        slope *= 1 - Math.Min(1, BendAhead(line) / _d.ShownByBend);
        if (!running || !double.IsFinite(_curve))
        {
            _curve = now.CurveBias; _rear = now.RearBias; _tank = now.TankBias; _impl = now.ImplementBias;
            _nCurve.Reset(now.CurveBias); _nRear.Reset(now.RearBias); _nImpl.Reset(now.ImplementBias);
        }
        else
        {
            double t = Math.Clamp(dt, 0, 1);
            _nCurve.Add(now.CurveBias, t); _nRear.Add(now.RearBias, t); _nImpl.Add(now.ImplementBias, t);
            double tauAll = _d.SmoothSeconds + (_d.SlopeSeconds - _d.SmoothSeconds) * slope;
            if (double.IsFinite(_d.BendSeconds))
            {
                double bend = Math.Min(1, BendAhead(line) / _d.ShownByBend);
                tauAll += (_d.BendSeconds - tauAll) * bend;
            }
            double a = tauAll > 0 ? 1 - Math.Exp(-t / tauAll) : 1;
            double tau = tauAll + (_d.MountedShownSeconds - tauAll) * mountedShown;
            double aT = tau > 0 ? 1 - Math.Exp(-t / tau) : 1;
            _curve += (now.CurveBias - _curve) * aT;
            _rear += (now.RearBias - _rear) * aT;
            _tank += (now.TankBias - _tank) * a;
            _impl += (now.ImplementBias - _impl) * a;
        }

        double k2 = _d.NoiseRatio * _d.NoiseRatio;
        double sc = Clear(_curve, k2 * _nCurve.Var, _d.CurveFloor);
        double sr = Clear(_rear, k2 * _nRear.Var, _d.RearFloor);
        now.CurveBias = _curve * Soft(sc);
        now.RearBias = _rear * Sharp(sr);

        double effect = Settled(now, withBias: true) - Settled(now, withBias: false);
        double r = Clear(effect, 0, _d.EffectFloor);
        double share = Sharp(r);
        share += (1 - share) * shown;
        if (_g.Bodies < 2) share *= Soft(Clear(_impl, k2 * _nImpl.Var, _d.ImplementFloor));
        now.TankBias = _tank * share;
        now.ImplementBias = _impl * share;
        TrailedShare = share;
        PlanShare = _d.LevelHandsBack ? shown : 1;
        TrailedEffect = effect;
    }

    private static double Abs(double x) => double.IsFinite(x) ? Math.Abs(x) : 0;

    /// <summary>m² over the larger of the noise and the floor squared: how far a bias stands out (∞ with no noise to
    /// judge by).</summary>
    private static double Clear(double m, double noise2, double floor)
    {
        if (!double.IsFinite(m)) return 0;
        double v = Math.Max(noise2, floor * floor);
        return v > 0 ? m * m / v : double.PositiveInfinity;
    }

    private static double Soft(double s) => double.IsPositiveInfinity(s) ? 1 : s / (s + 1);
    private static double Sharp(double s) => double.IsPositiveInfinity(s) ? 1 : s * s / (s * s + 1);

    private static double BendAhead(LinePreview line)
    {
        double most = 0;
        for (int i = 0; i < line.Count; i++) most = Math.Max(most, Abs(line.Curvature(i)));
        return most;
    }

    /// <summary>Where the working point settles, metres right of a straight the tractor's rear axle drives (its heading
    /// crabbed to hold it) on level ground, with the trailed bodies' smoothed biases or without them.</summary>
    private double Settled(in ChainState now, bool withBias)
    {
        var s = now;
        s.E = 0; s.N = 0; s.Heading = 0; s.Psi1 = 0; s.Psi2 = 0; s.WheelDeg = 0; s.YawRateIn = double.NaN;
        s.CurveBias = 0; s.RearBias = 0; s.TractorRoll = 0; s.Pitch = 0; s.ImplementRoll = 0; s.Eta = 1;
        s.Speed = Math.Max(double.IsFinite(s.Speed) ? s.Speed : 0, 2 * ChainModel.SlipSpeed);
        s.TankBias = withBias ? _tank : 0;
        s.ImplementBias = withBias ? _impl : 0;
        int steps = (int)Math.Ceiling(SettleDistance / SettleMetres);
        double dt = SettleMetres / s.Speed;
        LastSettleSteps += steps;
        for (int i = 0; i < steps; i++)
        {
            s.Heading = -ChainModel.RearSlip(s, _g, _slips.Tractor);
            s.E = 0;
            ChainModel.Step(ref s, _g, _slips, dt, dt);
        }
        s.Heading = -ChainModel.RearSlip(s, _g, _slips.Tractor);
        s.E = 0;
        double e = ChainModel.WorkingPoint(s, _g).E;
        return double.IsFinite(e) ? e : 0;
    }

    /// <summary>A bias estimate's own quick noise: its mean over a couple of seconds, and how far the estimate strays
    /// from that, as a mean square over half a minute. A step of the slip itself (sand starts, the slope turns) is not
    /// noise: once settled, a stray is taken at no more than a few times the noise so far.</summary>
    private struct Noise
    {
        private double _fast, _age;
        private bool _started;
        public double Var { get; private set; }

        public void Reset(double raw)
        {
            _fast = raw; Var = 0; _age = 0; _started = double.IsFinite(raw);
        }

        public void Add(double raw, double dt)
        {
            if (!double.IsFinite(raw)) return;
            if (!_started) { Reset(raw); return; }
            double a = 1 - Math.Exp(-dt / FastSeconds), b = 1 - Math.Exp(-dt / NoiseSeconds);
            _fast += (raw - _fast) * a;
            double d = raw - _fast, d2 = d * d;
            if (_age >= NoiseWarmSeconds) d2 = Math.Min(d2, NoiseClip * Var);
            Var += (d2 - Var) * b;
            _age += dt;
        }
    }
}
