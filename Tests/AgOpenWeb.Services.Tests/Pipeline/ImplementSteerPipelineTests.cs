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
using AgOpenWeb.Models.State;
using AgOpenWeb.Services.AutoSteer;
using AgOpenWeb.Services.Coverage;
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
/// Steering for the implement through the real GPS cycle (phase 8; fork only): the cycle's AB line is steered by the
/// planner for a trailed drill whose own GPS is heard through the link, a stop takes AutoSteer off with the alarm and
/// its words (never a fall back to the line's own guidance), and with the setting off the cycle steers as it did.
/// </summary>
[TestFixture]
[NonParallelizable] // ConfigurationStore is a singleton.
public class ImplementSteerPipelineTests
{
    private const double Wheelbase = 2.9, PinBehind = 1.5, ToolToAxle = 4, AntennaBehindPin = 3, Dt = 0.1;
    private readonly Wgs84 _origin = new(43.7128, -74.006);
    private LocalPlane _plane = null!;
    private GpsService _gpsService = null!;
    private GpsPipelineService _pipeline = null!;
    private IAudioService _audio = null!;
    private List<GpsCycleResult> _results = null!;
    private ImplementSteerLink _link = null!;

    // the rig: tractor pivot, heading, wheels; the drill's heading about the pin
    private double _e, _n, _h, _psi, _wheel;
    private int _cs;
    private bool _sendImplement = true;

    [SetUp]
    public void SetUp()
    {
        ConfigurationStore.SetInstance(new ConfigurationStore());
        var config = ConfigurationStore.Instance;
        config.Vehicle.AntennaPivot = 0; config.Vehicle.AntennaOffset = 0; config.Vehicle.AntennaHeight = 0;
        config.Vehicle.Wheelbase = Wheelbase; config.Vehicle.HitchLength = PinBehind; config.Vehicle.MaxSteerAngle = 35;
        config.Tool.Width = 6; config.NumSections = 1; config.Tool.SetSectionWidth(0, 600); config.Tool.Overlap = 0;
        config.Tool.IsToolTrailing = true; config.Tool.IsToolRearFixed = false; config.Tool.IsToolFrontFixed = false;
        config.Tool.IsToolTBT = false; config.Tool.TrailingHitchLength = ToolToAxle; config.Tool.TrailingToolToPivotLength = 0;
        config.AutoSteer.WheelSpeedDegS = 30;
        config.Connections.ImplementGpsEnabled = true;
        config.Connections.ImplementGpsAntennaBehindHitch = AntennaBehindPin;
        config.Connections.ImplementGpsAntennaHeight = 0;
        config.Connections.RtkHold = false;

        _gpsService = new GpsService();
        _gpsService.Start();
        var toolPosition = new ToolPositionService(config);
        var coverage = new CoverageMapService(config);
        var sectionControl = new SectionControlService(toolPosition, coverage, config);
        var autoSteer = new AutoSteerService(new TrackGuidanceService(), Substitute.For<IUdpCommunicationService>(), _gpsService, config);
        var headingFusion = Substitute.For<IGpsHeadingFusionService>();
        headingFusion.FuseHeading(Arg.Any<double>(), Arg.Any<double>(), Arg.Any<bool>(),
                Arg.Any<double>(), Arg.Any<double>(), Arg.Any<double>(), Arg.Any<bool>())
            .Returns(ci => ci.ArgAt<double>(0));
        _audio = Substitute.For<IAudioService>();
        _pipeline = new GpsPipelineService(_gpsService, toolPosition, new TrackGuidanceService(), sectionControl, coverage,
            autoSteer, new YouTurnGuidanceService(),
            new YouTurnStateMachine(
                new YouTurnCreationService(NullLogger<YouTurnCreationService>.Instance, new Geometry.PolygonOffsetService(), config),
                new YouTurnPathingService(NullLogger<YouTurnPathingService>.Instance, config),
                NullLogger<YouTurnStateMachine>.Instance, config),
            _audio, new PipelineIntents(), headingFusion, NullLogger<GpsPipelineService>.Instance, config, new PositionEstimator());
        _plane = new LocalPlane(_origin, new SharedFieldProperties());
        _pipeline.SetLocalPlane(_plane);
        _pipeline.SynchronousMode = true;
        _link = new ImplementSteerLink();
        _pipeline.ImplementSteer = _link;
        _pipeline.Start();
        _results = new List<GpsCycleResult>();
        _pipeline.CycleCompleted += r => _results.Add(r);
        _pipeline.SetActiveTrack(new Models.Track.Track
        {
            Name = "AB", Points = new List<Vec3> { new(0, -500, 0), new(0, 2000, 0) }, Type = Models.Track.TrackType.ABLine,
        }, passNumber: 0, nudgeOffset: 0);
        _e = 0.5; _n = -100; _h = 0; _psi = 0; _wheel = 0; _cs = 0; _sendImplement = true;
    }

    [TearDown]
    public void TearDown()
    {
        _pipeline.Stop();
        _gpsService.Stop();
    }

    private void SetOn(bool on)
    {
        var c = ConfigurationStore.Instance;
        _link.Settings = new ImplementSteerSettings(on,
            ProfileChain.From(c.Vehicle, c.Tool, c.Connections, c.Guidance, c.AutoSteer), null, 1, "pipe", false, 0, null);
    }

    private GpsCycleResult Cycle()
    {
        _cs += 10;
        double pe = _e - Math.Sin(_h) * PinBehind, pn = _n - Math.Cos(_h) * PinBehind;
        if (_sendImplement)
        {
            var iw = _plane.ConvertGeoCoordToWgs84(new GeoCoord(pn - Math.Cos(_psi) * AntennaBehindPin, pe - Math.Sin(_psi) * AntennaBehindPin));
            _link.Heard(new ImplementGpsFix(_cs, iw.Latitude, iw.Longitude, 4, 20, 0.6, 100, 1, 8 / 3.6 / 0.514444,
                _psi * 180 / Math.PI, false, 0, false));
        }
        var w = _plane.ConvertGeoCoordToWgs84(new GeoCoord(_n, _e));
        _gpsService.UpdateGpsData(new GpsData
        {
            CurrentPosition = new Position { Latitude = w.Latitude, Longitude = w.Longitude, Heading = _h * 180 / Math.PI, Speed = 8 / 3.6 },
            FixQuality = 4, IsValid = true, ImuValid = true, ImuHeading = _h * 180 / Math.PI, ImuRoll = 0, FixTimeCentiseconds = _cs,
        });
        var r = _results[^1];
        double cmd = r.Guidance?.SteerAngle ?? 0;
        if (!r.IsAutoSteerEngaged) cmd = 0;
        _wheel += Math.Clamp(cmd - _wheel, -3, 3);
        double v = 8 / 3.6, hRate = v / Wheelbase * Math.Tan(_wheel * Math.PI / 180), rel = _h - _psi;
        double psiRate = (v * Math.Sin(rel) - PinBehind * hRate * Math.Cos(rel)) / ToolToAxle;
        _e += Math.Sin(_h) * v * Dt; _n += Math.Cos(_h) * v * Dt; _h += hRate * Dt; _psi += psiRate * Dt;
        return r;
    }

    private double DrillAxleOff => _e - Math.Sin(_h) * PinBehind - Math.Sin(_psi) * ToolToAxle;

    [Test]
    public void The_cycle_steers_the_drill_onto_its_line()
    {
        SetOn(true);
        _pipeline.SetAutoSteerEngaged(true);
        int steered = 0;
        for (int i = 0; i < 300; i++)
        {
            var r = Cycle();
            Assert.That(r.AutoSteerDisengagedThisCycle, Is.False, r.DisengageReason);
            if (_link.View.Steering) steered++;
        }
        // pass 0 of an AB line lies half the implement's width (3 m) beside it
        TestContext.Out.WriteLine($"the drill's axle {(DrillAxleOff - 3) * 100:F1} cm off the line, steered for it {steered} of 300 fixes");
        Assert.That(Math.Abs(DrillAxleOff - 3), Is.LessThan(0.03));
        Assert.That(steered, Is.GreaterThan(250), "steered for the implement from its settling on");
    }

    [Test]
    public void A_stop_takes_AutoSteer_off_with_the_alarm_and_its_words()
    {
        SetOn(true);
        _pipeline.SetAutoSteerEngaged(true);
        for (int i = 0; i < 100; i++) Assert.That(Cycle().AutoSteerDisengagedThisCycle, Is.False);
        _sendImplement = false;
        GpsCycleResult? off = null;
        for (int i = 0; i < 10 && off == null; i++) { var r = Cycle(); if (r.AutoSteerDisengagedThisCycle) off = r; }
        Assert.That(off, Is.Not.Null, "the implement's fix lost takes AutoSteer off");
        Assert.That(off!.DisengageReason, Is.EqualTo(SteerStops.Text(SteerStop.ImplementFixLost, null)));
        Assert.That(_pipeline.IsAutoSteerEngaged, Is.False);
        _audio.Received().Play(SoundEffect.UTurnTooClose);
        Assert.That(_link.TryTakeStop(out var report), Is.True);
        Assert.That(report.Stop, Is.EqualTo(SteerStop.ImplementFixLost));
    }

    [Test]
    public void With_the_setting_off_the_cycle_steers_as_it_did()
    {
        // the same drive twice from the same start: once with no link at all, once with the link and the setting off
        var without = new List<double>();
        _pipeline.ImplementSteer = null;
        _pipeline.SetAutoSteerEngaged(true);
        for (int i = 0; i < 100; i++) without.Add(Cycle().Guidance!.SteerAngle);
        TearDown();
        SetUp();
        SetOn(false);
        _pipeline.SetAutoSteerEngaged(true);
        for (int i = 0; i < 100; i++) Assert.That(Cycle().Guidance!.SteerAngle, Is.EqualTo(without[i]).Within(1e-9), $"fix {i}");
    }
}
