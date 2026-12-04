// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using System.Collections.Generic;
using AgOpenWeb.Models;
using AgOpenWeb.Models.Base;
using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Models.Pipeline;
using AgOpenWeb.Models.State;
using AgOpenWeb.Services;
using AgOpenWeb.Services.AutoSteer;
using AgOpenWeb.Services.Coverage;
using AgOpenWeb.Services.Interfaces;
using AgOpenWeb.Services.Pipeline;
using AgOpenWeb.Services.Section;
using AgOpenWeb.Services.Tool;
using AgOpenWeb.Services.Track;
using AgOpenWeb.Services.YouTurn;
using Microsoft.Extensions.Logging.Abstractions;
using NSubstitute;

namespace AgOpenWeb.Services.Tests.Pipeline;

/// <summary>
/// The tractor's line moved so a trailed implement that slides on a slope works on the pass (fork only;
/// <c>ImplementLineShift</c>, <see cref="GpsPipelineService.SetImplementLineShift"/>): the guidance steers a tractor
/// moved the other way by the shift, so the real one runs that far beside the pass, on the side the line was moved to.
/// </summary>
[TestFixture]
[NonParallelizable] // ConfigurationStore is a singleton.
public class ImplementLineShiftGuidanceTests
{
    private GpsService _gpsService = null!;
    private GpsPipelineService _pipeline = null!;
    private List<GpsCycleResult> _results = null!;

    [SetUp]
    public void SetUp()
    {
        ConfigurationStore.SetInstance(new ConfigurationStore());
        var config = ConfigurationStore.Instance;
        config.Vehicle.AntennaPivot = 0;
        config.Vehicle.AntennaOffset = 0;
        config.Vehicle.AntennaHeight = 0;
        config.Tool.Width = 6;
        config.NumSections = 1;
        config.Tool.SetSectionWidth(0, 600);
        config.Tool.Offset = 0;
        config.Tool.IsToolTrailing = true;   // a trailed drill
        config.Tool.IsToolTBT = false;
        config.Tool.IsToolRearFixed = false;
        config.Tool.IsToolFrontFixed = false;

        _gpsService = new GpsService();
        _gpsService.Start();

        var toolPosition = new ToolPositionService(config);
        var coverage = new CoverageMapService(config);
        var sectionControl = new SectionControlService(toolPosition, coverage, config);
        var autoSteer = new AutoSteerService(new TrackGuidanceService(),
            Substitute.For<IUdpCommunicationService>(), _gpsService, config);

        var headingFusion = Substitute.For<IGpsHeadingFusionService>();
        headingFusion.FuseHeading(Arg.Any<double>(), Arg.Any<double>(), Arg.Any<bool>(),
                Arg.Any<double>(), Arg.Any<double>(), Arg.Any<double>(), Arg.Any<bool>())
            .Returns(ci => ci.ArgAt<double>(0));

        _pipeline = new GpsPipelineService(
            _gpsService, toolPosition, new TrackGuidanceService(),
            sectionControl, coverage, autoSteer,
            new YouTurnGuidanceService(),
            new YouTurnStateMachine(
                new YouTurnCreationService(NullLogger<YouTurnCreationService>.Instance,
                    Substitute.For<AgOpenWeb.Services.Geometry.IPolygonOffsetService>(), config),
                new YouTurnPathingService(NullLogger<YouTurnPathingService>.Instance, config),
                NullLogger<YouTurnStateMachine>.Instance, config),
            Substitute.For<IAudioService>(),
            new PipelineIntents(),
            headingFusion,
            NullLogger<GpsPipelineService>.Instance,
            config,
            new PositionEstimator());

        _pipeline.SetLocalPlane(new LocalPlane(new Wgs84(43.7128, -74.006), new SharedFieldProperties()));
        _pipeline.SynchronousMode = true;
        _pipeline.Start();

        _results = new List<GpsCycleResult>();
        _pipeline.CycleCompleted += r => _results.Add(r);
    }

    [TearDown]
    public void TearDown()
    {
        _pipeline.Stop();
        _gpsService.Stop();
    }

    // A north-running reference line at easting x; pass 0 is half the 6 m tool to its right.
    private static List<Vec3> NorthLine(double x, bool curve)
    {
        var pts = new List<Vec3>();
        int n = curve ? 21 : 2;
        for (int i = 0; i < n; i++) pts.Add(new Vec3(x, -100 + 200.0 * i / (n - 1), 0));
        return pts;
    }

    // Cross-track error of a tractor at the origin, heading north or south, on pass 0.
    private double Xte(List<Vec3> pts, double headingDeg)
    {
        var track = new Models.Track.Track
        {
            Name = "T", Points = pts,
            Type = pts.Count == 2 ? Models.Track.TrackType.ABLine : Models.Track.TrackType.Curve,
        };
        _pipeline.SetActiveTrack(track, passNumber: 0, nudgeOffset: 0);
        _pipeline.SetAutoSteerEngaged(true);
        for (int i = 0; i < 3; i++) // the first cycle learns the direction of travel
            _gpsService.UpdateGpsData(new GpsData
            {
                CurrentPosition = new Position { Latitude = 43.7128, Longitude = -74.006, Heading = headingDeg, Speed = 3 },
                FixQuality = 4,
                IsValid = true,
            });
        return _results[^1].Guidance!.CrossTrackError;
    }

    // Pass 0's centre is 3 m right of the line (east going north, as the tool offset's test lays it). The drill slides
    // 10 cm left, so the line is moved 10 cm right: the tractor runs 10 cm right of the pass. Going north that is east,
    // a pass at -0.10 under the tractor at the origin (the line at -3.10); going south it is west, a pass at +0.10 (the
    // line at -2.90).
    [TestCase(false, 0.0, -3.10, TestName = "AB_North_TheTractorRunsRightOfThePass")]
    [TestCase(false, 180.0, -2.90, TestName = "AB_South_TheTractorRunsRightOfThePass")]
    [TestCase(true, 0.0, -3.10, TestName = "Curve_North_TheTractorRunsRightOfThePass")]
    [TestCase(true, 180.0, -2.90, TestName = "Curve_South_TheTractorRunsRightOfThePass")]
    public void The_line_moved_for_the_implement_is_the_line_steered(bool curve, double headingDeg, double lineX)
    {
        _pipeline.SetImplementLineShift(0.10);
        Assert.That(Xte(NorthLine(lineX, curve), headingDeg), Is.EqualTo(0).Within(0.02));
    }

    [Test]
    public void Without_a_shift_the_same_tractor_is_ten_centimetres_off_that_pass()
    {
        Assert.That(Math.Abs(Xte(NorthLine(-3.10, curve: false), 0)), Is.EqualTo(0.10).Within(0.02));
    }

    [Test]
    public void A_tool_that_is_not_trailed_is_not_moved()
    {
        var tool = ConfigurationStore.Instance.Tool;
        tool.IsToolTrailing = false;
        tool.IsToolRearFixed = true;
        _pipeline.SetImplementLineShift(0.10);
        Assert.That(Math.Abs(Xte(NorthLine(-3.10, curve: false), 0)), Is.EqualTo(0.10).Within(0.02),
            "a fixed tool does not slide behind the tractor: a shift from the implement's GPS is not for it");
    }

    [Test]
    public void The_shift_is_never_more_than_twenty_centimetres()
    {
        _pipeline.SetImplementLineShift(1.5);
        Assert.That(Xte(NorthLine(-3.20, curve: false), 0), Is.EqualTo(0).Within(0.02));
        _pipeline.SetImplementLineShift(double.NaN);
        Assert.That(Math.Abs(Xte(NorthLine(-3.20, curve: false), 0)), Is.EqualTo(0.20).Within(0.02), "not a number: no shift");
    }
}
