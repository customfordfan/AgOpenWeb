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
    private Run Drive(bool on, double metres, double startRight = 0, double startHeading = 0, double handSteer = 0, double handSeconds = 0)
    {
        var c = ConfigurationStore.Instance;
        _link.Settings = new ImplementSteerSettings(on,
            ProfileChain.From(c.Vehicle, c.Tool, c.Connections, c.Guidance, c.AutoSteer), null, 1, "rig", false, 0, null);
        var sim = new GpsSimulationService(c) { IsRealistic = true };
        // the pass lies half the implement's width right of the line: start the tractor there, facing north
        var at = _plane.ConvertGeoCoordToWgs84(new GeoCoord(-100, ToolWidth / 2 + startRight));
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
        double lastN = double.NaN;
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
            var rig = sim.Realistic!.Rig!;
            var w = rig.WorkingPoint;
            var wp = _plane.ConvertWgs84ToGeoCoord(sim.Realistic.Plane!.ConvertGeoCoordToWgs84(new GeoCoord(w.N, w.E)));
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
        ImuRoll = fix.RollDegrees, ImuPitch = fix.PitchDegrees,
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

    // T, 10 Dec 2026: "I keep getting warnings that turn off the AutoSteer while I'm still acquiring the line". AutoSteer
    // put on after a turn by hand, the drill still swung round behind the tractor: as the tractor turns onto the line
    // the drill goes on further off it for seconds, as the plan expects, and "the implement kept moving further off its
    // line" took AutoSteer off 10 to 12 m after it went on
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
