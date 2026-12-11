// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using AgOpenWeb.Models;
using AgOpenWeb.Models.Base;
using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Models.GPS;
using AgOpenWeb.Models.ImplementSteer;
using AgOpenWeb.Models.State;
using AgOpenWeb.Models.Timing;
using AgOpenWeb.Services.AutoSteer;
using AgOpenWeb.Services.Coverage;
using AgOpenWeb.Services.Gps;
using AgOpenWeb.Services.Implement;
using AgOpenWeb.Services.Interfaces;
using AgOpenWeb.Services.Pipeline;
using AgOpenWeb.Services.Section;
using AgOpenWeb.Services.Tool;
using AgOpenWeb.Services.Track;
using AgOpenWeb.Services.YouTurn;
using Microsoft.Extensions.Logging.Abstractions;
using NSubstitute;
using NUnit.Framework;

namespace AgOpenWeb.Services.Tests.Pipeline;

/// <summary>
/// Phase 8's full rig (the plan for steering a passive implement): the slide simulator's physics as the app runs it
/// (the sim bar's <i>realistic</i> simulator, phase 7b: the tractor, a trailed drill sliding on an ordinary field's side
/// hills, its own board's <c>$PANDA</c>), every fix through the app's real GPS cycle, every implement sentence through
/// the implement receiver's parser into the steering, the wheels driven by what the cycle asks. The drill's working point
/// against its pass, the truth taken from the physics: with the steering for the implement on, against tractor-only.
/// </summary>
[TestFixture, NonParallelizable] // ConfigurationStore and the clock are statics
public class ImplementSteerFullRigTests
{
    private static readonly Wgs84 Start = new(41.0203, -95.4497);
    private const double Dt = 0.1, Kmh = 9, ToolWidth = 6;

    private GpsService _gps = null!;
    private GpsPipelineService _pipeline = null!;
    private LocalPlane _plane = null!;
    private ImplementSteerLink _link = null!;
    private List<GpsCycleResult> _results = null!;
    private TestClock _clock = null!;

    [SetUp]
    public void SetUp()
    {
        _clock = new TestClock();
        Clock.Set(_clock);
        ConfigurationStore.SetInstance(new ConfigurationStore());
        var c = ConfigurationStore.Instance;
        c.Vehicle.Wheelbase = 2.9; c.Vehicle.TrackWidth = 1.9; c.Vehicle.AntennaPivot = 1.2; c.Vehicle.AntennaHeight = 3.2;
        c.Vehicle.AntennaOffset = 0; c.Vehicle.MaxSteerAngle = 35; c.Vehicle.HitchLength = 1.5;
        c.AutoSteer.WheelSpeedDegS = 25;
        c.Tool.Width = ToolWidth; c.NumSections = 1; c.Tool.SetSectionWidth(0, ToolWidth * 100); c.Tool.Overlap = 0;
        c.Tool.IsToolTrailing = true; c.Tool.IsToolTBT = false; c.Tool.IsToolRearFixed = false; c.Tool.IsToolFrontFixed = false;
        c.Tool.TrailingHitchLength = 5; c.Tool.TrailingToolToPivotLength = 0;
        c.Connections.ImplementGpsEnabled = true;
        // the simulated board's antenna is over the drill's axle (RealisticSimulation.Implement), 2 m up
        c.Connections.ImplementGpsAntennaBehindHitch = 5;
        c.Connections.ImplementGpsAntennaHeight = 2;
        c.Connections.RtkHold = false;

        _gps = new GpsService();
        _gps.Start();
        var toolPosition = new ToolPositionService(c);
        var coverage = new CoverageMapService(c);
        var sections = new SectionControlService(toolPosition, coverage, c);
        var autoSteer = new AutoSteerService(new TrackGuidanceService(), Substitute.For<IUdpCommunicationService>(), _gps, c);
        _pipeline = new GpsPipelineService(_gps, toolPosition, new TrackGuidanceService(), sections, coverage, autoSteer,
            new YouTurnGuidanceService(),
            new YouTurnStateMachine(
                new YouTurnCreationService(NullLogger<YouTurnCreationService>.Instance, new Geometry.PolygonOffsetService(), c),
                new YouTurnPathingService(NullLogger<YouTurnPathingService>.Instance, c),
                NullLogger<YouTurnStateMachine>.Instance, c),
            Substitute.For<IAudioService>(), new PipelineIntents(), new GpsHeadingFusionService(c),
            NullLogger<GpsPipelineService>.Instance, c, new PositionEstimator());
        _plane = new LocalPlane(Start, new SharedFieldProperties());
        _pipeline.SetLocalPlane(_plane);
        _pipeline.SynchronousMode = true;
        _link = new ImplementSteerLink();
        _pipeline.ImplementSteer = _link;
        _pipeline.Start();
        _results = new List<GpsCycleResult>();
        _pipeline.CycleCompleted += r => _results.Add(r);
        _pipeline.SetActiveTrack(new Models.Track.Track
        {
            Name = "AB", Points = new List<Vec3> { new(0, -500, 0), new(0, 3000, 0) }, Type = Models.Track.TrackType.ABLine,
        }, passNumber: 0, nudgeOffset: 0);
    }

    /// <summary>A curve: 300 m north from (0, -400), an arc of <paramref name="radius"/> through 170° to the left
    /// (<paramref name="turn"/> 1) or the right (-1) from (0, -100), then 200 m straight on.</summary>
    private void UseCurve(double radius, int turn)
    {
        var pts = new List<Vec3>();
        for (double n = -400; n < -100; n += 2) pts.Add(new Vec3(0, n, 0));
        double cE = -turn * radius;
        for (int i = 0; i <= 170; i++)
        {
            double a = i * Math.PI / 180;
            pts.Add(new Vec3(cE + turn * radius * Math.Cos(a), -100 + radius * Math.Sin(a), 0));
        }
        double end = 170 * Math.PI / 180, e0 = cE + turn * radius * Math.Cos(end), n0 = -100 + radius * Math.Sin(end);
        for (int k = 2; k <= 200; k += 2) pts.Add(new Vec3(e0 - turn * Math.Sin(end) * k, n0 + Math.Cos(end) * k, 0));
        _pipeline.SetActiveTrack(new Models.Track.Track
        {
            Name = "Curve", Points = Models.Guidance.CurveProcessing.CalculateHeadings(pts), Type = Models.Track.TrackType.Curve,
        }, passNumber: 0, nudgeOffset: 0);
    }

    [TearDown]
    public void TearDown()
    {
        _pipeline.Stop();
        _gps.Stop();
        Clock.Reset();
    }

    private sealed record Run(double MeanM, double P95M, int Steered, int Fixes, string? Stopped);

    /// <summary><paramref name="metres"/> along the AB line's pass 0 from a standing start on it, AutoSteer on, the
    /// steering for the implement <paramref name="on"/>; the drill's working point against its pass from 80 m on.</summary>
    private Run Drive(bool on, double metres, double startRight = 0, double startHeading = 0, double handSteer = 0,
        double handSeconds = 0, double radius = 0, int turn = 1, bool realistic = true)
    {
        if (radius > 0) UseCurve(radius, turn);
        var c = ConfigurationStore.Instance;
        _link.Settings = new ImplementSteerSettings(on,
            ProfileChain.From(c.Vehicle, c.Tool, c.Connections, c.Guidance, c.AutoSteer), null, 1, "rig", false, 0, null);
        var sim = new GpsSimulationService(c) { IsRealistic = realistic };
        // the pass lies half the implement's width right of the line: start the tractor there, facing north
        var at = _plane.ConvertGeoCoordToWgs84(new GeoCoord(radius > 0 ? -400 : -100, ToolWidth / 2 + startRight));
        sim.Initialize(at);
        sim.SetHeading(startHeading);
        sim.StepDistance = Kmh / 40.0;
        sim.GpsDataUpdated += (_, e) => Feed(e.Data);
        sim.ImplementSentence += s =>
        {
            if (ImplementGpsSentence.TryParse(Encoding.ASCII.GetBytes(s), out var fix)) _link.Heard(fix);
        };
        for (double h = 0; h < handSeconds; h += Dt) { _clock.AdvanceSeconds(Dt); sim.Tick(handSteer, Dt); }
        _pipeline.SetAutoSteerEngaged(true);
        var off = new List<double>();
        double steer = 0;
        int steered = 0, fixes = 0;
        string? stopped = null;
        double travelled = 0;
        double lastN = double.NaN, lastE = double.NaN;
        while (travelled < metres && stopped == null)
        {
            _clock.AdvanceSeconds(Dt);
            int before = _results.Count;
            sim.Tick(steer, Dt);
            if (_results.Count == before) continue;
            var r = _results[^1];
            fixes++;
            if (r.AutoSteerDisengagedThisCycle) stopped = $"{r.DisengageReason} after {travelled:F0} m";
            steer = r.IsAutoSteerEngaged ? r.Guidance?.SteerAngle ?? 0 : 0;
            if (_link.View.Steering) steered++;
            GeoCoord wp;
            if (realistic)
            {
                var w = sim.Realistic!.Rig!.WorkingPoint;
                wp = _plane.ConvertWgs84ToGeoCoord(sim.Realistic.Plane!.ConvertGeoCoordToWgs84(new GeoCoord(w.N, w.E)));
            }
            else
            {
                var w = sim.ImplementGps!.Working;
                wp = _plane.ConvertWgs84ToGeoCoord(sim.ImplementGps.Plane!.ConvertGeoCoordToWgs84(new GeoCoord(w.N, w.E)));
            }
            if (radius > 0)
            {
                if (double.IsFinite(lastN)) travelled += Math.Sqrt(Sq(wp.Northing - lastN) + Sq(wp.Easting - lastE));
                lastN = wp.Northing; lastE = wp.Easting;
                // on the arc, from 20° in to 150°: the working point against the pass, which runs half the implement's
                // width right of the curve (outside a left arc, inside a right one)
                double dE = wp.Easting + turn * radius, dN = wp.Northing + 100;
                double along = Math.Atan2(dN, turn * dE) * 180 / Math.PI;
                if (along > 20 && along < 150) off.Add(Math.Abs(Math.Sqrt(dE * dE + dN * dN) - (radius + turn * ToolWidth / 2)));
                continue;
            }
            if (double.IsFinite(lastN)) travelled += Math.Abs(wp.Northing - lastN);
            lastN = wp.Northing;
            // against the nearest pass (coming onto the line from the side, the tractor may take another pass)
            double d = wp.Easting - ToolWidth / 2;
            if (travelled > 80) off.Add(Math.Abs(d - ToolWidth * Math.Round(d / ToolWidth)));
        }
        off.Sort();
        return new Run(off.Count == 0 ? double.NaN : off.Average(), off.Count == 0 ? double.NaN : off[(int)(0.95 * (off.Count - 1))],
            steered, fixes, stopped);
    }

    private static double Sq(double x) => x * x;

    // The simulator's fix as the app gives it to the GPS service (MainViewModel.OnSimulatorGpsDataUpdated), stamped with
    // the motion clock as the app's are (no receiver time on the simulator's fixes or its board's sentences)
    private void Feed(SimulatedGpsData fix) => _gps.UpdateGpsData(new GpsData
    {
        CurrentPosition = new Position
        {
            Latitude = fix.Position.Latitude, Longitude = fix.Position.Longitude, Altitude = fix.Altitude,
            Heading = fix.HeadingDegrees, Speed = fix.SpeedKmh / 3.6,
        },
        FixQuality = 4, SatellitesInUse = fix.SatellitesTracked, Hdop = fix.Hdop,
        HasDualHeading = true, ImuHeading = fix.HeadingDegrees, ImuValid = true,
        ImuRoll = fix.RollDegrees, ImuPitch = fix.PitchDegrees, ImuYawRate = fix.YawRateDegS, SimulatorWheelDeg = fix.SteerAngleDegrees,
        SentenceType = GpsSentenceType.Simulator, IsValid = true,
        Timestamp = Clock.Current.Now, MotionTimestamp = Clock.Current.GetTimestamp(),
    });

    [Test]
    public void On_an_ordinary_field_the_drill_is_held_closer_to_its_pass_than_by_tractor_only()
    {
        var tractorOnly = Drive(false, 500);
        TearDown(); SetUp();
        var forImplement = Drive(true, 500);
        TestContext.Out.WriteLine($"tractor-only: mean {tractorOnly.MeanM * 100:F2} cm, p95 {tractorOnly.P95M * 100:F2} cm");
        TestContext.Out.WriteLine($"for the implement: mean {forImplement.MeanM * 100:F2} cm, p95 {forImplement.P95M * 100:F2} cm, " +
            $"steered for it {forImplement.Steered} of {forImplement.Fixes} fixes");
        Assert.Multiple(() =>
        {
            Assert.That(tractorOnly.Stopped, Is.Null);
            Assert.That(forImplement.Stopped, Is.Null, "no stop on an ordinary field");
            Assert.That(forImplement.Steered, Is.GreaterThan(forImplement.Fixes * 0.9));
            Assert.That(forImplement.MeanM, Is.LessThanOrEqualTo(tractorOnly.MeanM), "mean: never worse than tractor-only");
            Assert.That(forImplement.P95M, Is.LessThanOrEqualTo(tractorOnly.P95M), "p95: never worse than tractor-only");
        });
    }

    // T saw the app's simulator miss the precision reported (10 Dec 2026): on a bend it held the drill 10 to 30 cm off,
    // further than tractor-only. The simulator gave the app neither a yaw rate (0, read as "not turning") nor a wheel
    // angle (no steer module), and the implement's model drove every bend as a straight. Measured before the fix in this
    // rig at 30 ticks a second, 9 km/h, mean (p95): a 60 m arc left 15.4 (18.1) cm against tractor-only's 5.9 (9.6), right 15.5 (19.0) against
    // 13.5 (19.2), a 25 m arc left 29.2 (33.6) against 18.6 (22.9).
    [TestCase(60, 1)]
    [TestCase(60, -1)]
    [TestCase(25, 1)]
    public void Round_a_bend_the_drill_is_held_closer_to_its_pass_than_by_tractor_only(double radius, int turn)
    {
        double metres = 300 + radius * Math.PI * 170 / 180 + 60;
        var tractorOnly = Drive(false, metres, radius: radius, turn: turn);
        TearDown(); SetUp();
        var forImplement = Drive(true, metres, radius: radius, turn: turn);
        TestContext.Out.WriteLine($"R {radius} turn {turn}: tractor-only mean {tractorOnly.MeanM * 100:F2} cm, p95 {tractorOnly.P95M * 100:F2} cm; " +
            $"for the implement mean {forImplement.MeanM * 100:F2} cm, p95 {forImplement.P95M * 100:F2} cm");
        Assert.Multiple(() =>
        {
            Assert.That(tractorOnly.Stopped, Is.Null);
            Assert.That(forImplement.Stopped, Is.Null, "no stop on the bend");
            Assert.That(forImplement.MeanM, Is.LessThanOrEqualTo(tractorOnly.MeanM), "mean: never worse than tractor-only");
            Assert.That(forImplement.P95M, Is.LessThanOrEqualTo(tractorOnly.P95M), "p95: never worse than tractor-only");
            Assert.That(forImplement.MeanM, Is.LessThan(0.05), "within 5 cm on average round the bend");
        });
    }

    // T, 10 Dec 2026: "I keep getting warnings that turn off the AutoSteer while I'm still acquiring the line". AutoSteer
    // put on after a turn by hand, the drill still swung round behind the tractor: as the tractor turns onto the line
    // the drill goes on further off it for seconds, as the plan expects, and "the implement kept moving further off its
    // line" took AutoSteer off 10 to 12 m after it went on
    // T (11 Dec 2026): "it says no implement GPS when I try to engage AutoSteer in the simulator". Without the realistic
    // tick box the simulator sent no implement board's sentences, so AutoSteer went off a few seconds after it went on.
    [TestCase(0, 1)]
    [TestCase(60, 1)]
    [TestCase(60, -1)]
    [TestCase(25, 1)]
    [TestCase(25, -1)]
    public void Without_the_realistic_tick_box_the_simulator_gives_the_implement_its_GPS(double radius, int turn)
    {
        double metres = radius > 0 ? 300 + radius * Math.PI * 170 / 180 + 60 : 500;
        var tractorOnly = Drive(false, metres, radius: radius, turn: turn, realistic: false);
        TearDown(); SetUp();
        var forImplement = Drive(true, metres, radius: radius, turn: turn, realistic: false);
        TestContext.Out.WriteLine($"R{radius} {turn}: tractor-only mean {tractorOnly.MeanM * 100:F2} cm, p95 {tractorOnly.P95M * 100:F2}; " +
            $"for the implement mean {forImplement.MeanM * 100:F2} cm, p95 {forImplement.P95M * 100:F2}, " +
            $"steered for it {forImplement.Steered} of {forImplement.Fixes}");
        Assert.Multiple(() =>
        {
            Assert.That(tractorOnly.Stopped, Is.Null);
            Assert.That(forImplement.Stopped, Is.Null, "no stop: the implement's GPS is there");
            Assert.That(forImplement.Steered, Is.GreaterThan(forImplement.Fixes * 0.9));
            Assert.That(forImplement.MeanM, Is.LessThanOrEqualTo(tractorOnly.MeanM), "mean: never worse than tractor-only");
            Assert.That(forImplement.P95M, Is.LessThanOrEqualTo(tractorOnly.P95M), "p95: never worse than tractor-only");
        });
    }

    [Test]
    public void Without_the_realistic_tick_box_a_mounted_implement_has_its_GPS_too()
    {
        void Rear()
        {
            var c = ConfigurationStore.Instance;
            c.Tool.IsToolTrailing = false; c.Tool.IsToolRearFixed = true;
            c.Vehicle.ThreePointHitchLength = 1.1; c.Tool.WorkingPointFromHitch = 1.0;
            c.Connections.ImplementGpsAntennaBehindHitch = 0.8;
        }
        double metres = 300 + 60 * Math.PI * 170 / 180 + 60;
        Rear();
        var tractorOnly = Drive(false, metres, radius: 60, turn: 1, realistic: false);
        TearDown(); SetUp(); Rear();
        var run = Drive(true, metres, radius: 60, turn: 1, realistic: false);
        TestContext.Out.WriteLine($"rear mounted, R60: tractor-only mean {tractorOnly.MeanM * 100:F2} cm, p95 {tractorOnly.P95M * 100:F2}; " +
            $"for the implement mean {run.MeanM * 100:F2} cm, p95 {run.P95M * 100:F2}, steered {run.Steered} of {run.Fixes}");
        Assert.Multiple(() =>
        {
            Assert.That(run.Stopped, Is.Null, "no stop: the mounted implement's GPS is there");
            Assert.That(run.Steered, Is.GreaterThan(run.Fixes * 0.9));
            Assert.That(run.MeanM, Is.LessThanOrEqualTo(tractorOnly.MeanM), "mean: never worse than tractor-only");
            Assert.That(run.P95M, Is.LessThanOrEqualTo(tractorOnly.P95M), "p95: never worse than tractor-only");
        });
    }

    [TestCase(-15, 60, -15, 6)]
    [TestCase(-10, 180, 30, 8)]
    [TestCase(-20, 90, -30, 5)]
    [TestCase(-8, 180, 35, 7)]
    [TestCase(2, 0, 25, 2)]
    public void AutoSteer_put_on_after_a_turn_by_hand_comes_onto_the_line_without_a_stop(double right, double heading,
        double handSteer, double handSeconds)
    {
        var r = Drive(true, 150, right, heading, handSteer, handSeconds);
        TestContext.Out.WriteLine($"stopped {r.Stopped ?? "no"}, mean {r.MeanM * 100:F1} cm, p95 {r.P95M * 100:F1} cm");
        Assert.Multiple(() =>
        {
            Assert.That(r.Stopped, Is.Null);
            Assert.That(r.P95M, Is.LessThan(0.05), "the drill is on its pass");
        });
    }
}
