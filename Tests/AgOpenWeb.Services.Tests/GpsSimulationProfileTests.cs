// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using System.Collections.Generic;
using AgOpenWeb.Models;
using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Services.Gps;

namespace AgOpenWeb.Services.Tests;

/// <summary>
/// The simulator drives the tractor the profile describes (fork only; Renato, 5 Dec 2026: "the simulator must
/// use the values entered, not arbitrary ones"). AgOpenGPS's CSim turned every tractor as one of a 2 m wheelbase
/// with its degrees 5 % short, turned its wheels up to 180 degrees a second, and moved the GPS fix as if it were
/// the rear axle: the Maxxum (2.7 m, 23 degrees) turned on 5.0 m in the simulator and on 6.4 m in the field, so a
/// 4.3 m U-turn looked right in the simulator and ran 2.8 m wide on the tractor.
/// </summary>
[TestFixture]
public class GpsSimulationProfileTests
{
    private static readonly Wgs84 Start = new(39.5, -8.2);
    private const double Dt = 1.0 / 30.0;

    private static ConfigurationStore Tractor(double wheelbase, double maxSteer, double wheelSpeed = 0,
        double antennaAhead = 0, double antennaRight = 0)
    {
        var c = new ConfigurationStore();
        c.Vehicle.Wheelbase = wheelbase;
        c.Vehicle.MaxSteerAngle = maxSteer;
        c.AutoSteer.WheelSpeedDegS = wheelSpeed;
        c.Vehicle.AntennaPivot = antennaAhead;
        c.Vehicle.AntennaOffset = antennaRight;
        return c;
    }

    /// <summary>The radius the rear axle turns on with the wheels held at <paramref name="steer"/> (metres), and
    /// the same measured on the fixes sent, from a circle's worth of each.</summary>
    private static (double Pivot, double Fix) Circle(GpsSimulationService sim, double steer, double kmh = 5)
    {
        sim.Initialize(Start);
        sim.StepDistance = kmh / 40.0;
        Wgs84 fix = Start;
        sim.GpsDataUpdated += (_, e) => fix = e.Data.Position;
        for (int i = 0; i < 300; i++) sim.Tick(steer, Dt); // ten seconds: the wheels are where they were asked
        var plane = new LocalPlane(Start, new SharedFieldProperties());
        var pivots = new List<GeoCoord>();
        var fixes = new List<GeoCoord>();
        double turned = 0, last = sim.HeadingRadians;
        while (Math.Abs(turned) < 2 * Math.PI)
        {
            sim.Tick(steer, Dt);
            turned += Math.IEEERemainder(sim.HeadingRadians - last, 2 * Math.PI);
            last = sim.HeadingRadians;
            pivots.Add(plane.ConvertWgs84ToGeoCoord(sim.CurrentPosition));
            fixes.Add(plane.ConvertWgs84ToGeoCoord(fix));
        }
        return (Radius(pivots), Radius(fixes));
    }

    // A circle's radius from points round all of it: the mean distance from their centroid.
    private static double Radius(List<GeoCoord> points)
    {
        double e = 0, n = 0;
        foreach (var p in points) { e += p.Easting; n += p.Northing; }
        e /= points.Count; n /= points.Count;
        double r = 0;
        foreach (var p in points) r += Math.Sqrt((p.Easting - e) * (p.Easting - e) + (p.Northing - n) * (p.Northing - n));
        return r / points.Count;
    }

    [TestCase(2.7, 23, 6.36)]   // the Maxxum
    [TestCase(2.7, 42, 3.00)]   // the Maxxum at its wheels' stop
    [TestCase(3.1, 35, 4.43)]   // a longer tractor
    [TestCase(1.5, 30, 2.60)]   // a short one
    public void The_tractor_turns_on_its_own_wheelbase_and_angle(double wheelbase, double steer, double radius)
    {
        var sim = new GpsSimulationService(Tractor(wheelbase, steer));

        var (pivot, _) = Circle(sim, steer);

        Assert.That(radius, Is.EqualTo(wheelbase / Math.Tan(steer * Math.PI / 180)).Within(0.005), "the case's own sum");
        Assert.That(pivot, Is.EqualTo(radius).Within(radius * 0.01), "the rear axle turns on wheelbase / tan(angle)");
    }

    [Test]
    public void A_simulator_with_no_configuration_turns_as_AgOpenGPSs_CSim()
    {
        // CSim: a 2 m wheelbase and 0.0165329252 for a degree; the tests that compare the steering with AgOpenGPS's
        // build theirs so.
        var (csim, fix) = Circle(new GpsSimulationService(), 23);
        double expected = 2.0 / Math.Tan(23 * 0.0165329252);

        Assert.That(csim, Is.EqualTo(expected).Within(expected * 0.01));
        Assert.That(fix, Is.EqualTo(csim).Within(1e-6), "the point moved is the fix");
        Assert.That(csim, Is.LessThan(5.1), "5.0 m where the Maxxum needs 6.4: what hid the U-turn of 5 Dec");
    }

    [TestCase(20, 20)]     // as Tune steering measured it
    [TestCase(45, 45)]
    [TestCase(0, 15)]      // not measured: what the U-turn warning assumes
    [TestCase(-3, 15)]
    [TestCase(double.NaN, 15)]
    public void The_wheels_turn_at_the_tractors_wheel_speed(double setting, double degreesASecond)
    {
        var sim = new GpsSimulationService(Tractor(2.7, 40, wheelSpeed: setting));
        sim.Initialize(Start);
        double wheels = double.NaN;
        sim.GpsDataUpdated += (_, e) => wheels = e.Data.SteerAngleDegrees;

        for (int i = 0; i < 15; i++) sim.Tick(35, Dt); // half a second

        Assert.That(wheels, Is.EqualTo(Math.Min(35, degreesASecond / 2)).Within(1e-9));
        for (int i = 0; i < 90; i++) sim.Tick(35, Dt);
        Assert.That(wheels, Is.EqualTo(35).Within(1e-9), "and stop where they were asked");
        for (int i = 0; i < 15; i++) sim.Tick(-35, Dt);
        Assert.That(wheels, Is.EqualTo(35 - Math.Min(70, degreesASecond / 2)).Within(1e-9), "the other way too");
    }

    [Test]
    public void CSims_wheels_moved_up_to_six_degrees_a_step()
    {
        var sim = new GpsSimulationService();
        sim.Initialize(Start);
        double wheels = double.NaN;
        sim.GpsDataUpdated += (_, e) => wheels = e.Data.SteerAngleDegrees;

        for (int i = 0; i < 15; i++) sim.Tick(35, Dt);

        Assert.That(wheels, Is.GreaterThanOrEqualTo(34), "34 of 35 in half a second: six degrees a step at first");
    }

    [TestCase(0.0, 0.87, 0.75)]           // the Maxxum's antenna, facing north
    [TestCase(Math.PI / 2, 0.87, 0.75)]   // facing east
    [TestCase(2.3, 1.2, -0.4)]            // left of the middle
    [TestCase(4.0, -0.5, 0.0)]            // behind the rear axle
    public void The_fix_sent_is_where_the_antenna_is_and_the_GPS_cycle_takes_it_back_to_the_rear_axle(
        double heading, double ahead, double right)
    {
        var config = Tractor(2.7, 23, antennaAhead: ahead, antennaRight: right);
        var sim = new GpsSimulationService(config);
        sim.Initialize(Start);
        sim.SetHeading(heading);
        Wgs84 fix = Start;
        double fixHeading = double.NaN;
        sim.GpsDataUpdated += (_, e) => { fix = e.Data.Position; fixHeading = e.Data.HeadingRadians; };

        sim.Tick(0, Dt); // standing: the fix of a tractor at the start

        // The simulator moves on a sphere and the field's plane is the ellipsoid's: up to 3 mm a metre apart.
        var plane = new LocalPlane(Start, new SharedFieldProperties());
        var a = plane.ConvertWgs84ToGeoCoord(fix);
        var p = plane.ConvertWgs84ToGeoCoord(sim.CurrentPosition);
        double alongE = Math.Sin(heading), alongN = Math.Cos(heading);
        double rightE = Math.Cos(heading), rightN = -Math.Sin(heading);
        double dE = a.Easting - p.Easting, dN = a.Northing - p.Northing;
        Assert.That(dE * alongE + dN * alongN, Is.EqualTo(ahead).Within(0.005), "ahead of the rear axle");
        Assert.That(dE * rightE + dN * rightN, Is.EqualTo(right).Within(0.005), "right of the middle");

        double e = a.Easting, n = a.Northing;
        AntennaToPivotTransform.Apply(ref e, ref n, fixHeading, config.Vehicle, imuRollDegrees: 0);
        Assert.That(e, Is.EqualTo(p.Easting).Within(0.005));
        Assert.That(n, Is.EqualTo(p.Northing).Within(0.005), "the cycle's pivot is the simulated rear axle");
    }

    [Test]
    public void In_a_turn_the_antenna_ahead_of_the_axle_runs_on_a_wider_circle()
    {
        var (pivot, fix) = Circle(new GpsSimulationService(Tractor(2.7, 23, antennaAhead: 0.87)), 23);

        Assert.That(fix, Is.EqualTo(Math.Sqrt(pivot * pivot + 0.87 * 0.87)).Within(0.02));
    }

    [Test]
    public void A_wheelbase_that_is_no_length_turns_as_CSims()
    {
        Assert.That(GpsSimulationService.Wheelbase(0), Is.EqualTo(GpsSimulationService.CsimWheelbase));
        Assert.That(GpsSimulationService.Wheelbase(double.NaN), Is.EqualTo(GpsSimulationService.CsimWheelbase));
        Assert.That(GpsSimulationService.Wheelbase(-1), Is.EqualTo(GpsSimulationService.CsimWheelbase));
        Assert.That(GpsSimulationService.Wheelbase(2.7), Is.EqualTo(2.7));
    }

    [Test]
    public void A_wheelbase_changed_while_the_simulator_runs_is_turned_on_from_the_next_step()
    {
        var config = Tractor(2.7, 30, wheelSpeed: 90);
        var sim = new GpsSimulationService(config);
        sim.Initialize(Start);
        sim.StepDistance = 5.0 / 40.0;
        for (int i = 0; i < 60; i++) sim.Tick(30, Dt);

        double before = sim.HeadingRadians;
        sim.Tick(30, Dt);
        double atLong = Math.IEEERemainder(sim.HeadingRadians - before, 2 * Math.PI);
        config.Vehicle.Wheelbase = 1.35; // another tractor's profile
        before = sim.HeadingRadians;
        sim.Tick(30, Dt);
        double atShort = Math.IEEERemainder(sim.HeadingRadians - before, 2 * Math.PI);

        Assert.That(atShort, Is.EqualTo(2 * atLong).Within(1e-9), "half the wheelbase, twice the turn");
    }
}
