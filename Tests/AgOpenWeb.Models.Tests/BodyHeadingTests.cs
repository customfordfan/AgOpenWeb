// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using AgOpenWeb.Models.ImplementSteer;

namespace AgOpenWeb.Models.Tests;

/// <summary>
/// The tractor's body heading for steering the implement (<see cref="BodyHeading"/>): on a bend the antenna ahead of the
/// rear axle travels outside the body's heading, and the implement's model was given that course (T, 11 Dec 2026: the
/// implement dragged to the inside of every bend).
/// </summary>
public class BodyHeadingTests
{
    // A tractor driven at 10 Hz: the rear axle on a straight, then round a circle of radius r, the antenna ahead and
    // right of it, the IMU reading the body's heading plus its own offset, the receiver's noise on the antenna.
    private static IEnumerable<(double T, double E, double N, double Body, double Imu)> Drive(double r, double speed,
        double ahead, double right, double imuOffsetDeg, double noiseM, int seed)
    {
        var rng = new Random(seed);
        double e = 0, n = 0, h = 0, t = 0, dt = 0.1;
        for (int i = 0; i < 800; i++)
        {
            double travelled = speed * t;
            double omega = travelled > 40 ? speed / r : 0;
            double ae = e + Math.Sin(h) * ahead + Math.Cos(h) * right + Noise(rng) * noiseM;
            double an = n + Math.Cos(h) * ahead - Math.Sin(h) * right + Noise(rng) * noiseM;
            double body = h * 180 / Math.PI;
            yield return (t, ae, an, body, body - imuOffsetDeg);
            // the rear axle on its arc over the step
            h += omega * dt / 2; e += Math.Sin(h) * speed * dt; n += Math.Cos(h) * speed * dt; h += omega * dt / 2;
            t += dt;
        }
    }

    private static double Noise(Random rng) => Math.Sqrt(-2 * Math.Log(1 - rng.NextDouble())) * Math.Cos(2 * Math.PI * rng.NextDouble());

    private static double Wrap(double d) { d %= 360; return d > 180 ? d - 360 : d < -180 ? d + 360 : d; }

    [TestCase(25, 2.5, 1.2, 0.0)]
    [TestCase(25, 5.0, 1.2, 0.3)]
    [TestCase(-40, 2.5, 2.0, -0.4)]
    [TestCase(15, 1.5, 0.8, 0.0)]
    public void On_a_bend_the_heading_is_the_bodys_not_the_antennas_course(double r, double speed, double ahead, double right)
    {
        var b = new BodyHeading();
        var errors = new List<double>();
        double courseOff = 0;
        foreach (var f in Drive(r, speed, ahead, right, imuOffsetDeg: 7, noiseM: 0.01, seed: 3))
        {
            // what a course-held heading reads: the body's on the straight, the antenna's course round the bend
            double fused = f.Body + (speed * f.T > 41 ? Math.Atan2(ahead / r, 1) * 180 / Math.PI : 0);
            double h = b.Update(f.T, f.E, f.N, f.Imu, forward: true, speed, ahead, right, fused);
            if (f.T > 50) { errors.Add(Wrap(h - f.Body)); courseOff = Wrap(fused - f.Body); }
        }
        TestContext.Out.WriteLine($"R {r}: body heading off by {errors.Average():F3}° mean, {errors.Max(Math.Abs):F3}° at most; the antenna's course {courseOff:F2}°");
        Assert.That(Math.Abs(errors.Average()), Is.LessThan(0.05), "the body's heading on the bend, not the antenna's course");
        Assert.That(errors.Max(Math.Abs), Is.LessThan(0.3));
    }

    [Test]
    public void Going_straight_the_fused_heading_is_given_as_it_is()
    {
        var b = new BodyHeading();
        var rng = new Random(4);
        foreach (var f in Drive(25, 2.5, 1.2, 0, imuOffsetDeg: 7, noiseM: 0.01, seed: 5).Take(150))   // 37 m, all straight
        {
            double fused = f.Body + Noise(rng) * 0.2;
            double h = b.Update(f.T, f.E, f.N, f.Imu, forward: true, 2.5, 1.2, 0, fused);
            if (f.T > 3) Assert.That(Wrap(h - fused), Is.EqualTo(0).Within(1e-9));
        }
    }

    [Test]
    public void An_IMU_heading_that_does_not_turn_with_the_tractor_is_dropped_at_its_first_turn()
    {
        var b = new BodyHeading();
        int afterTurn = 0;
        foreach (var f in Drive(25, 2.5, 1.2, 0, imuOffsetDeg: 0, noiseM: 0.01, seed: 2))
        {
            double fused = f.Body + 2;
            double h = b.Update(f.T, f.E, f.N, 0, forward: true, 2.5, 1.2, 0, fused);   // a heading field left at 0
            if (Math.Abs(f.Body) > BodyHeading.FollowTurnDeg + 5) { afterTurn++; Assert.That(h, Is.EqualTo(fused)); }
        }
        Assert.That(afterTurn, Is.GreaterThan(100));
        Assert.That(b.ImuFollows, Is.False);
    }

    [Test]
    public void Without_an_IMU_the_fused_heading_is_used()
    {
        var b = new BodyHeading();
        Assert.That(b.Update(0, 0, 0, double.NaN, true, 2, 1, 0, 123.0), Is.EqualTo(123.0));
        Assert.That(b.OffsetDeg, Is.NaN);
    }

    [Test]
    public void Reversing_or_standing_learns_nothing_and_keeps_the_offset()
    {
        var b = new BodyHeading();
        foreach (var f in Drive(25, 2.5, 1.2, 0, imuOffsetDeg: 5, noiseM: 0, seed: 1).Take(300))   // into the bend
            b.Update(f.T, f.E, f.N, f.Imu, true, 2.5, 1.2, 0, f.Body);
        Assert.That(b.ImuFollows, Is.True);
        double learned = b.OffsetDeg;
        Assert.That(learned, Is.EqualTo(5).Within(0.01));
        // reversing: the antenna's course is the other way, never learned from
        double h = b.Update(31, 0, -1, 90, forward: false, -2, 1.2, 0, 0);
        Assert.That(h, Is.EqualTo(95).Within(0.01));
        Assert.That(b.OffsetDeg, Is.EqualTo(learned));
    }
}
