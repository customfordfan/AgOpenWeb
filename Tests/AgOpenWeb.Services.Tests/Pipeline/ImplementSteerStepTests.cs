// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using System.Collections.Generic;
using AgOpenWeb.Models;
using AgOpenWeb.Models.Base;
using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Models.GPS;
using AgOpenWeb.Models.ImplementSteer;
using AgOpenWeb.Services.Implement;
using AgOpenWeb.Services.Pipeline;
using NUnit.Framework;

namespace AgOpenWeb.Services.Tests.Pipeline;

/// <summary>
/// The GPS cycle's steering for the implement (passive implement steering, phase 8; fork only), on a small kinematic
/// rig: a tractor whose wheels turn at 30°/s towards the angle asked, a drill trailed 1.5 m behind its rear axle with its
/// wheels 4 m behind the pin and its antenna 3 m behind the pin. It steers the drill onto a straight line, and every stop
/// of the supervisor is made to happen: each one is what takes AutoSteer off in the cycle, never a fall back to the
/// line's own guidance.
/// </summary>
[TestFixture]
public class ImplementSteerStepTests
{
    private const double Dt = 0.1;
    private const double PinBehind = 1.5, ToolToAxle = 4, AntennaBehindPin = 3, Wheelbase = 2.9;

    private static readonly Wgs84 Origin = new(43.7128, -74.006);

    private sealed class Rig
    {
        public readonly LocalPlane Plane = new(Origin, new SharedFieldProperties());
        public readonly ImplementSteerLink Link = new();
        public readonly ImplementSteerStep Step;
        public readonly ConfigurationStore Store = new();
        public double E = 0.6, N = -100, H, Psi, Wheel, Speed = 8 / 3.6, SlipLeft;
        public int Cs;
        public double Cmd;
        public bool FollowCommand = true;
        public bool InvertCommand;              // the wheels turn the other way from the angle asked
        public bool TractorRtk = true, TractorRoll = true, ImplementRtk = true, SendImplement = true;
        public double ImplementRoll = 0;
        public double Roll;                     // the ground's roll under both (+ right side down), degrees
        public double? WheelReading;            // the wheel angle sensor's reading (null: the true wheels)
        public double SpeedReading = double.NaN; // the speed the fix says (NaN: the true speed)
        public readonly List<Vec3> Line = new() { new Vec3(0, -500, 0), new Vec3(0, 2000, 0) };

        public Rig()
        {
            var s = Store;
            s.Vehicle.Wheelbase = Wheelbase;
            s.Vehicle.AntennaPivot = 0; s.Vehicle.AntennaOffset = 0; s.Vehicle.AntennaHeight = 2;
            s.Vehicle.HitchLength = PinBehind;
            s.Vehicle.MaxSteerAngle = 35;
            s.Tool.IsToolTrailing = true; s.Tool.IsToolRearFixed = false; s.Tool.IsToolFrontFixed = false; s.Tool.IsToolTBT = false;
            s.Tool.TrailingHitchLength = ToolToAxle;
            s.Tool.TrailingToolToPivotLength = 0;
            s.AutoSteer.WheelSpeedDegS = 30;
            s.Connections.ImplementGpsEnabled = true;
            s.Connections.ImplementGpsAntennaBehindHitch = AntennaBehindPin;
            s.Connections.ImplementGpsAntennaHeight = 2;
            Assert.That(ProfileChain.WhyNot(s.Vehicle, s.Tool, s.Connections, s.Guidance), Is.Null);
            var chain = ProfileChain.From(s.Vehicle, s.Tool, s.Connections, s.Guidance, s.AutoSteer);
            Link.Settings = new ImplementSteerSettings(true, chain, null, 1, "rig", false, 0, null);
            Step = new ImplementSteerStep(Link);
        }

        public (double E, double N) Pin => (E - Math.Sin(H) * PinBehind, N - Math.Cos(H) * PinBehind);

        /// <summary>A point of the drill <paramref name="behindPin"/> behind its pin (its axle, its antenna).</summary>
        public (double E, double N) ImplementAt(double behindPin)
        {
            var (pe, pn) = Pin;
            return (pe - Math.Sin(Psi) * behindPin, pn - Math.Cos(Psi) * behindPin);
        }

        /// <summary>One fix: the implement's first (heard), the tractor's to the step, the line steered, the supervisor.</summary>
        public SteerStop Cycle(bool engaged = true)
        {
            Cs += 10;
            if (SendImplement)
            {
                var (ge, gn) = ImplementAt(AntennaBehindPin);
                // the antenna, 2 m up, leans with the ground: the ground point less the lean
                var (de, dn, _) = GroundPoint.FromAntenna(Psi, Roll, 0, 2);
                double ae = ge - de, an = gn - dn;
                var w = Plane.ConvertGeoCoordToWgs84(new GeoCoord(an, ae));
                Link.Heard(new ImplementGpsFix(Cs, w.Latitude, w.Longitude, ImplementRtk ? 4 : 5, 20, 0.6, 100, 1,
                    Speed / 0.514444, Psi * 180 / Math.PI, false, double.IsNaN(ImplementRoll) ? double.NaN : ImplementRoll + Roll, false));
            }
            var (tde, tdn, _) = GroundPoint.FromAntenna(H, Roll, 0, 2);
            double te = E - tde, tn = N - tdn;
            var tw = Plane.ConvertGeoCoordToWgs84(new GeoCoord(tn, te));
            double speed = double.IsNaN(SpeedReading) ? Speed : SpeedReading;
            var pos = new Position { Latitude = tw.Latitude, Longitude = tw.Longitude, Heading = H * 180 / Math.PI, Speed = speed, Altitude = 100 };
            var data = new GpsData
            {
                CurrentPosition = pos, FixQuality = TractorRtk ? 4 : 5, IsValid = true,
                ImuValid = TractorRoll, ImuRoll = Roll, ImuPitch = 0, FixTimeCentiseconds = Cs,
            };
            Step.OnFix(data, pos, te, tn, 0, 0, Roll, Plane, engaged, false, WheelReading ?? Wheel, rtkHeld: false);
            if (Step.Wants && Step.TrySteer(Line, false, true, out double deg)) Cmd = deg;
            else Cmd = PurePursuitOnLine();
            var stop = Step.StopNow(out _);
            Move();
            return stop;
        }

        // the line's own guidance stood in for by a plain pursuit of the tractor's line (only while settling)
        private double PurePursuitOnLine()
        {
            double look = 4;
            double alpha = Math.Atan2(-E, look) - H;
            return Math.Clamp(Math.Atan(2 * Wheelbase * Math.Sin(alpha) / look) * 180 / Math.PI, -35, 35);
        }

        private void Move()
        {
            double want = FollowCommand ? (InvertCommand ? -Cmd : Cmd) : 0;
            double step = 30 * Dt;
            Wheel += Math.Clamp(want - Wheel, -step, step);
            double hRate = Speed / Wheelbase * Math.Tan(Wheel * Math.PI / 180);
            // the trailer about the pin, the pin PinBehind behind the axle
            double rel = H - Psi;
            // the drill's wheels slipping sideways (left, downhill) swing it about the pin
            double psiRate = (Speed * Math.Sin(rel) - PinBehind * hRate * Math.Cos(rel) + SlipLeft) / ToolToAxle;
            E += Math.Sin(H) * Speed * Dt;
            N += Math.Cos(H) * Speed * Dt;
            H += hRate * Dt;
            Psi += psiRate * Dt;
        }

        public SteerStop Run(double seconds, bool engaged = true)
        {
            for (int i = 0; i < (int)Math.Round(seconds / Dt); i++)
            {
                var s = Cycle(engaged);
                if (s != SteerStop.None) return s;
            }
            return SteerStop.None;
        }

        public double WorkOff => ImplementAt(ToolToAxle).E;
    }

    [Test]
    public void It_steers_the_drill_onto_the_line_and_keeps_it_there_with_no_stop()
    {
        var rig = new Rig();
        Assert.That(rig.Run(30), Is.EqualTo(SteerStop.None));
        double worst = 0;
        for (int i = 0; i < 100; i++)
        {
            Assert.That(rig.Cycle(), Is.EqualTo(SteerStop.None));
            worst = Math.Max(worst, Math.Abs(rig.WorkOff));
        }
        TestContext.Out.WriteLine($"the drill's axle at most {worst * 100:F1} cm off the line over the last 10 s");
        Assert.That(worst, Is.LessThan(0.03));
        Assert.That(rig.Link.View.Steering, Is.True);
        Assert.That(rig.Link.View.PathE, Is.Not.Null);
    }

    [Test]
    public void The_screen_gets_the_implements_average_distance_from_the_line()
    {
        // the light bar's line for the implement: its distance now and its average (T, 11 Dec 2026), as the tractor's
        // "avg": 98 % of the last and 2 % of each fix's, either side of the line
        var rig = new Rig();
        Assert.That(rig.Run(30), Is.EqualTo(SteerStop.None));
        double mean = 0;
        int n = 0;
        for (int i = 0; i < 200; i++)
        {
            Assert.That(rig.Cycle(), Is.EqualTo(SteerStop.None));
            if (i >= 100) { mean += Math.Abs(rig.Link.View.MeasuredErrorM); n++; }
        }
        mean /= n;
        double avg = rig.Link.View.AverageErrorM;
        TestContext.Out.WriteLine($"average shown {avg * 100:F2} cm, mean of the last 10 s {mean * 100:F2} cm");
        Assert.That(avg, Is.GreaterThanOrEqualTo(0));
        Assert.That(avg, Is.EqualTo(mean).Within(0.01), "the average of the distances the screen has been shown");
    }

    [Test]
    public void A_drill_sliding_downhill_is_held_on_the_line()
    {
        // a 6° side hill (left side down): the drill slides downhill, left
        var rig = new Rig { Roll = -6 };
        Assert.That(rig.Run(20), Is.EqualTo(SteerStop.None));
        // the drill's wheels slip downhill at 5 cm/s from here on (a softer soil): left alone it settles a metre down
        rig.SlipLeft = 0.05;
        for (int k = 0; k < 8; k++)
        {
            Assert.That(rig.Run(5), Is.EqualTo(SteerStop.None));
            var v = rig.Link.View;
            TestContext.Out.WriteLine($"{(k + 1) * 5} s on: drill {rig.WorkOff * 100:F1} cm, tractor {rig.E * 100:F1} cm; measured {v.MeasuredErrorM * 100:F1}, share {v.Confidence:F2}, outcome {rig.Step.Core!.LastOutcome}");
        }
        Assert.That(Math.Abs(rig.WorkOff), Is.LessThan(0.05), "the tractor steers uphill so the drill is back on the line");
    }

    [Test]
    public void The_implements_fix_lost_stops_it()
    {
        var rig = new Rig();
        Assert.That(rig.Run(10), Is.EqualTo(SteerStop.None));
        rig.SendImplement = false;
        var stop = rig.Run(1);
        Assert.That(stop, Is.EqualTo(SteerStop.ImplementFixLost));
        Assert.That(rig.Link.TryTakeStop(out var report), Is.True);
        Assert.That(report.Text, Does.StartWith("AutoSteer off"));
        Assert.That(report.LogBlock, Does.StartWith("[Implement steer]"));
        Assert.That(report.LogBlock.Split('\n').Length, Is.GreaterThan(50), "the last 10 s are in the log block");
    }

    [Test]
    public void The_implement_no_longer_RTK_stops_it()
    {
        var rig = new Rig();
        Assert.That(rig.Run(10), Is.EqualTo(SteerStop.None));
        rig.ImplementRtk = false;
        Assert.That(rig.Run(1), Is.EqualTo(SteerStop.ImplementNotRtk));
    }

    [Test]
    public void The_tractor_no_longer_RTK_stops_it()
    {
        var rig = new Rig();
        Assert.That(rig.Run(10), Is.EqualTo(SteerStop.None));
        rig.TractorRtk = false;
        Assert.That(rig.Run(1), Is.EqualTo(SteerStop.TractorNotRtk));
    }

    [Test]
    public void The_tractors_roll_lost_stops_it()
    {
        var rig = new Rig();
        Assert.That(rig.Run(10), Is.EqualTo(SteerStop.None));
        rig.TractorRoll = false;
        Assert.That(rig.Run(1), Is.EqualTo(SteerStop.TractorRollLost));
    }

    [Test]
    public void A_fitted_implement_roll_sensor_that_stops_reporting_stops_it()
    {
        var rig = new Rig();
        Assert.That(rig.Run(10), Is.EqualTo(SteerStop.None));
        rig.ImplementRoll = double.NaN;
        Assert.That(rig.Run(1), Is.EqualTo(SteerStop.ImplementRollLost));
    }

    [Test]
    public void An_implement_with_no_roll_sensor_borrows_the_tractors_and_steers()
    {
        var rig = new Rig { ImplementRoll = double.NaN };
        Assert.That(rig.Run(20), Is.EqualTo(SteerStop.None));
        Assert.That(rig.Link.View.RollBorrowed, Is.True);
        Assert.That(Math.Abs(rig.WorkOff), Is.LessThan(0.05));
    }

    [Test]
    public void The_solver_failing_twice_running_stops_it()
    {
        var rig = new Rig();
        Assert.That(rig.Run(10), Is.EqualTo(SteerStop.None));
        // a speed the line ahead is far too short for: no plan, twice
        rig.SpeedReading = 80;
        Assert.That(rig.Run(0.3), Is.EqualTo(SteerStop.SolverFailed));
    }

    [Test]
    public void Wheels_that_do_not_follow_for_2_s_stop_it()
    {
        var rig = new Rig { E = 2 };
        Assert.That(rig.Run(5), Is.EqualTo(SteerStop.None));
        // the wheel angle sensor reads the wheels held straight while the plan asks them over
        rig.WheelReading = 0;
        rig.FollowCommand = false;
        rig.E += 1.5;
        Assert.That(rig.Run(4), Is.EqualTo(SteerStop.SteeringFault));
    }

    [Test]
    public void An_error_that_keeps_growing_stops_it()
    {
        var rig = new Rig();
        Assert.That(rig.Run(10), Is.EqualTo(SteerStop.None));
        // the drill slides away faster than the tractor can bring it back (the wheels go straight whatever is asked,
        // with no wheel angle sensor to tell)
        rig.FollowCommand = false;
        rig.WheelReading = double.NaN;
        rig.SlipLeft = 0.5;
        Assert.That(rig.Run(10), Is.EqualTo(SteerStop.GrowingError));
    }

    [Test]
    // Coming onto a line the growing error is judged against the plan's own forecast (a drill swung out by a turn by
    // hand goes on further off for seconds, as planned): a plan that has given up, its forecast following the drill
    // away, still stops it once the drill is further out than the rig and the tractor's turn can explain
    public void A_steering_that_turns_the_wrong_way_while_coming_onto_the_line_still_stops_it()
    {
        var rig = new Rig { E = -4, H = 45 * Math.PI / 180, Psi = 80 * Math.PI / 180 };
        Assert.That(rig.Run(4), Is.EqualTo(SteerStop.None));
        // still on its way to the line: the wheels turn the other way from the angle asked, with no wheel angle sensor
        // to tell
        Assert.That(Math.Abs(rig.ImplementAt(ToolToAxle).E), Is.GreaterThan(0.5), "still coming onto the line");
        rig.InvertCommand = true;
        rig.WheelReading = double.NaN;
        Assert.That(rig.Run(20), Is.EqualTo(SteerStop.GrowingError));
    }

    [Test]
    public void Not_set_up_it_refuses_AutoSteer_rather_than_steer_the_tractor_alone()
    {
        var rig = new Rig();
        rig.Link.Settings = rig.Link.Settings with { Chain = null, WhyNot = "Steering for the implement follows Pure Pursuit" };
        Assert.That(rig.Cycle(), Is.EqualTo(SteerStop.NotSetUp));
        Assert.That(rig.Cycle(engaged: false), Is.EqualTo(SteerStop.None), "with AutoSteer off nothing is stopped");
    }

    [Test]
    public void With_AutoSteer_off_nothing_stops_and_it_does_not_steer()
    {
        var rig = new Rig();
        rig.TractorRtk = false;
        Assert.That(rig.Run(5, engaged: false), Is.EqualTo(SteerStop.None));
        Assert.That(rig.Step.Wants, Is.False);
    }

    [Test]
    public void What_was_learned_is_handed_on_for_saving()
    {
        var rig = new Rig();
        Assert.That(rig.Run(25), Is.EqualTo(SteerStop.None));
        Assert.That(rig.Link.Learned, Is.Not.Null);
        Assert.That(rig.Link.Learned!.Value.Pair, Is.EqualTo("rig"));
    }
}
