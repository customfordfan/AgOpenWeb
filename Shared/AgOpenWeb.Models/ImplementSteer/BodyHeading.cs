// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

namespace AgOpenWeb.Models.ImplementSteer;

/// <summary>
/// The tractor's body heading for steering the implement, from the IMU's heading and the antenna's travel. Not
/// thread-safe: the GPS cycle's own (the step that owns it).
/// <para>The app's fused heading (with Dual GPS off) is the IMU's heading held to the antenna's course by an offset it
/// learns all the time, so on a bend it is the antenna's course: the antenna ahead of the rear axle goes round outside
/// it, turned out by atan(ahead / radius) (2.7° with the antenna 1.2 m ahead on a 25 m bend). The tractor's model took
/// it for the body's heading, put the rear axle 4 cm and the implement 2 to 5 cm off where they were, and the implement
/// was steered off its line by that much round every bend (T, 11 Dec 2026: "the implement always drags to the inside").
/// Here the offset is learned from the antenna's course with the turn taken out: the chord over
/// <see cref="ChordMetres"/> of the antenna's track is its course at the chord's middle, and the IMU's heading there is
/// the mean of its two ends; the antenna's course is the body's turned by atan2(ω·ahead, v − ω·right). In a steady turn
/// both are exact, so the offset is the IMU's own (its zero, a slow drift) on bends and straights alike.</para>
/// <para>Going straight (the antenna's course within <see cref="StraightSwingDeg"/> of the body's) the fused heading is
/// given as it is, its offset from the IMU taken; round a bend the IMU turns that offset, held from the last straight
/// (the one learned here before any straight). The model is given it only where the line bends
/// (<c>ImplementSteerStep</c>): on a straight it is the fused heading, so a line is steered exactly as before.</para>
/// </summary>
public sealed class BodyHeading
{
    /// <summary>The length of the antenna's track a course is read over: long enough for 2 cm receiver noise to read
    /// 0.6° at most, short enough for the IMU's turn over it to be steady.</summary>
    public const double ChordMetres = 2.0;
    /// <summary>The distance the offset is averaged over once learned (the IMU's drift is slow).</summary>
    public const double OffsetMetres = 30.0;
    /// <summary>The slowest the antenna's course is read at (under it the receiver's noise is the course).</summary>
    public const double MinSpeedMs = 0.5;
    /// <summary>The course readings averaged before the offset is used: until then the fused heading is.</summary>
    public const int ReadingsToTrust = 5;
    /// <summary>A course reading further than this from the offset learned is a jump (a receiver's step), not taken.</summary>
    public const double OutlierDeg = 8.0;
    /// <summary>The most sideways acceleration (v·ω, m/s²) a course is learned from: turning harder, the tyres slip and
    /// the tractor travels a little beside its heading, which the antenna's course would teach as an IMU offset (on the
    /// way onto a pass from the headland, 5 m turns at 8 km/h, the drill started its pass 40 cm off where it was 16 off
    /// with the fused heading).</summary>
    public const double MaxLearnAccel = 0.3;
    /// <summary>The IMU's heading is judged at every turn of the body's course of this many degrees: its own turn must
    /// be within <see cref="FollowShare"/> of it (and 1° more for the receiver's noise). One that does not turn with the
    /// tractor (a sender that fills the field with a constant, an IMU's heading set up wrong) is not used from then on,
    /// until it follows a turn again. Until the first turn it is taken as the receiver sends it: valid.</summary>
    public const double FollowTurnDeg = 8;
    /// <summary>See <see cref="FollowTurnDeg"/>.</summary>
    public const double FollowShare = 0.25;

    private readonly record struct Sample(double T, double E, double N, double Imu);

    private readonly Sample[] _ring = new Sample[64];
    private int _head, _count;
    private double _offsetRad;
    private int _readings;
    private bool _follows = true, _hasAnchor;
    private double _anchorCourse, _anchorImu;

    /// <summary>The IMU's heading followed the tractor's last turn (<see cref="FollowTurnDeg"/>), or there has been none
    /// yet: it is used.</summary>
    public bool ImuFollows => _follows;

    /// <summary>The offset learned (degrees: the body's heading less the IMU's), NaN until trusted.</summary>
    public double OffsetDeg => _readings >= ReadingsToTrust ? _offsetRad * 180 / Math.PI : double.NaN;

    /// <summary>Forget everything (a new plane, steering set up anew).</summary>
    public void Reset()
    {
        _head = 0; _count = 0; _offsetRad = 0; _readings = 0;
        _follows = true; _hasAnchor = false; _swingRad = double.NaN; _hasFused = false;
    }

    /// <summary>
    /// One fix. <paramref name="imuDeg"/>: the IMU's heading (NaN: none). <paramref name="ahead"/>,
    /// <paramref name="right"/>: the antenna ahead of the rear axle and right of the centre line (metres). Going
    /// forward only (<paramref name="forward"/>). Returns the body's heading in degrees, or
    /// <paramref name="fallbackDeg"/> while there is no IMU or the offset is not trusted yet.
    /// </summary>
    public double Update(double t, double antennaE, double antennaN, double imuDeg, bool forward, double speedMs,
        double ahead, double right, double fallbackDeg)
    {
        if (!double.IsFinite(imuDeg) || !double.IsFinite(t) || !double.IsFinite(antennaE) || !double.IsFinite(antennaN))
        {
            Reset();
            return fallbackDeg;
        }
        double imu = imuDeg * Math.PI / 180;
        if (!forward || Math.Abs(speedMs) < MinSpeedMs)
        {
            _count = 0;   // a course starts again from where it next goes forward
            _swingRad = double.NaN;
        }
        else
        {
            Push(new Sample(t, antennaE, antennaN, imu));
            Learn(ahead, right);
        }
        if (_readings < ReadingsToTrust || !_follows || !double.IsFinite(fallbackDeg)) { _hasFused = false; return fallbackDeg; }
        // going straight the fused heading is the body's, and its offset from the IMU is taken as it is; round a bend the
        // antenna's course swings outside the body's and the fused heading with it: the offset from the last straight is
        // held there, and the IMU turns it (the offset learned here, before any straight)
        double fusedOff = Wrap(fallbackDeg * Math.PI / 180 - imu);
        bool straight = Math.Abs(_swingRad) < StraightSwingDeg * Math.PI / 180;   // NaN: not known, held
        if (straight) { _fusedOffRad = fusedOff; _hasFused = true; }
        else if (!_hasFused) { _fusedOffRad = _offsetRad; _hasFused = true; }
        return Wrap(imu + _fusedOffRad) * 180 / Math.PI;
    }

    /// <summary>Under this swing of the antenna's course from the body's (degrees) the tractor is going straight.</summary>
    public const double StraightSwingDeg = 0.25;

    private double _swingRad = double.NaN, _fusedOffRad;
    private bool _hasFused;

    private void Push(Sample s)
    {
        if (_count > 0)
        {
            var last = _ring[(_head - 1 + _ring.Length) % _ring.Length];
            if (s.T <= last.T) return;
        }
        _ring[_head] = s;
        _head = (_head + 1) % _ring.Length;
        if (_count < _ring.Length) _count++;
    }

    private void Learn(double ahead, double right)
    {
        var now = _ring[(_head - 1 + _ring.Length) % _ring.Length];
        // the newest sample at least the chord back along the track
        Sample? from = null;
        for (int i = 2; i <= _count; i++)
        {
            var s = _ring[(_head - i + _ring.Length) % _ring.Length];
            double de = now.E - s.E, dn = now.N - s.N;
            if (de * de + dn * dn >= ChordMetres * ChordMetres) { from = s; break; }
        }
        if (from is not { } a) return;
        double dE = now.E - a.E, dN = now.N - a.N;
        double chord = Math.Sqrt(dE * dE + dN * dN);
        if (chord > 3 * ChordMetres) { _ring[0] = now; _head = 1 % _ring.Length; _count = 1; return; }   // a jump, not travel
        double dt = now.T - a.T;
        if (dt <= 0) return;
        double turn = Wrap(now.Imu - a.Imu);
        double omega = turn / dt, v = chord / dt;
        double course = Math.Atan2(dE, dN);
        double imuMid = Wrap(a.Imu + turn / 2);
        // the antenna's course is the body's turned by its own sideways speed
        double swing = Math.Atan2(omega * ahead, v - omega * right);
        _swingRad = swing;
        double reading = Wrap(course - swing - imuMid);
        Judge(Wrap(course - swing), imuMid);
        if (Math.Abs(v * omega) > MaxLearnAccel) return;

        if (_readings == 0) { _offsetRad = reading; _readings = 1; return; }
        double off = Wrap(reading - _offsetRad);
        if (_readings >= ReadingsToTrust && Math.Abs(off) > OutlierDeg * Math.PI / 180) return;
        // the first readings averaged evenly, then over the distance: each by the step since the last sample (a gap of
        // seconds with nothing learned, a hard turn, weighed as the distance driven over it put the offset 3° out)
        var prev = _ring[(_head - 2 + _ring.Length) % _ring.Length];
        double step = Math.Min(Math.Sqrt((now.E - prev.E) * (now.E - prev.E) + (now.N - prev.N) * (now.N - prev.N)), ChordMetres);
        double w = Math.Max(1.0 / (_readings + 1), step / OffsetMetres);
        _offsetRad = Wrap(_offsetRad + off * w);
        _readings++;
    }

    // does the IMU's heading turn as the body's course does?
    private void Judge(double bodyCourse, double imu)
    {
        if (!_hasAnchor) { _anchorCourse = bodyCourse; _anchorImu = imu; _hasAnchor = true; return; }
        double turned = Wrap(bodyCourse - _anchorCourse);
        if (Math.Abs(turned) < FollowTurnDeg * Math.PI / 180) return;
        double imuTurned = Wrap(imu - _anchorImu);
        _follows = Math.Abs(imuTurned - turned) <= FollowShare * Math.Abs(turned) + Math.PI / 180;
        _anchorCourse = bodyCourse; _anchorImu = imu;
    }

    private static double Wrap(double a)
    {
        a %= 2 * Math.PI;
        if (a > Math.PI) a -= 2 * Math.PI;
        else if (a < -Math.PI) a += 2 * Math.PI;
        return a;
    }
}
