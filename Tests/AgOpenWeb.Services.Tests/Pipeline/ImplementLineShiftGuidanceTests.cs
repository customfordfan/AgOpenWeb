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

    private static Models.Track.Track Line(List<Vec3> pts) => new()
    {
        Name = "T", Points = pts,
        Type = pts.Count == 2 ? Models.Track.TrackType.ABLine : Models.Track.TrackType.Curve,
    };

    // Cross-track error of a tractor at the origin, heading north or south, on a pass of the line.
    private double Xte(Models.Track.Track track, double headingDeg, int pass = 0)
    {
        _pipeline.SetActiveTrack(track, passNumber: pass, nudgeOffset: 0);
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
    // line at -2.90). The shift is told with its pass: the line, pass 0 and the way along it (north is A to B).
    [TestCase(false, 0.0, -3.10, TestName = "AB_North_TheTractorRunsRightOfThePass")]
    [TestCase(false, 180.0, -2.90, TestName = "AB_South_TheTractorRunsRightOfThePass")]
    [TestCase(true, 0.0, -3.10, TestName = "Curve_North_TheTractorRunsRightOfThePass")]
    [TestCase(true, 180.0, -2.90, TestName = "Curve_South_TheTractorRunsRightOfThePass")]
    public void The_line_moved_for_the_implement_is_the_line_steered(bool curve, double headingDeg, double lineX)
    {
        var track = Line(NorthLine(lineX, curve));
        _pipeline.SetImplementLineShift(0.10, track, 0, sameWay: headingDeg == 0);
        Assert.That(Xte(track, headingDeg), Is.EqualTo(0).Within(0.02));
    }

    [Test]
    public void Without_a_shift_the_same_tractor_is_ten_centimetres_off_that_pass()
    {
        Assert.That(Math.Abs(Xte(Line(NorthLine(-3.10, curve: false)), 0)), Is.EqualTo(0.10).Within(0.02));
    }

    [Test]
    public void A_tool_that_is_not_trailed_is_not_moved()
    {
        var tool = ConfigurationStore.Instance.Tool;
        tool.IsToolTrailing = false;
        tool.IsToolRearFixed = true;
        var track = Line(NorthLine(-3.10, curve: false));
        _pipeline.SetImplementLineShift(0.10, track, 0, sameWay: true);
        Assert.That(Math.Abs(Xte(track, 0)), Is.EqualTo(0.10).Within(0.02),
            "a fixed tool does not slide behind the tractor: a shift from the implement's GPS is not for it");
    }

    [Test]
    public void The_shift_is_never_more_than_twenty_centimetres()
    {
        var track = Line(NorthLine(-3.20, curve: false));
        _pipeline.SetImplementLineShift(1.5, track, 0, sameWay: true);
        Assert.That(Xte(track, 0), Is.EqualTo(0).Within(0.02));
        _pipeline.SetImplementLineShift(double.NaN, track, 0, sameWay: true);
        Assert.That(Math.Abs(Xte(track, 0)), Is.EqualTo(0.20).Within(0.02), "not a number: no shift");
    }

    // The host loop puts the shift to 0 for another pass only once it has the result of the cycle that first steered
    // it, a cycle or more late: the cycle itself moves the line of the pass the shift was measured on and of no other
    // (Sourcery on fork #524). The shift is + right of the way its pass was driven, so on the next pass, driven the
    // other way, it moved the line up to 20 cm the wrong way until the host loop caught up.
    [Test]
    public void A_pass_moved_onto_is_not_steered_by_the_last_passs_shift()
    {
        var track = Line(NorthLine(-3.10, curve: false));
        double plain = Xte(track, 0, pass: 1);

        _pipeline.SetImplementLineShift(0.10, track, 0, sameWay: true);   // measured on pass 0, where the tractor was
        Assert.That(Xte(track, 0, pass: 1), Is.EqualTo(plain).Within(1e-6),
            "the pass beside is steered where it is, before the host loop has heard of it");

        _pipeline.SetImplementLineShift(0.10, track, 1, sameWay: true);   // and once measured on pass 1 itself
        Assert.That(Math.Abs(Xte(track, 0, pass: 1) - plain), Is.EqualTo(0.10).Within(0.02), "its own shift moves it");
    }

    // The host loop names the pass from the cycle's own result (ImplementGpsService.PassOf: the guidance snapshot's
    // line, pass and way). Told back with those, the cycle takes it for the pass it steers.
    [TestCase(0.0, 0, TestName = "ThePassACyclesResultNames_IsThePassItMoves_North")]
    [TestCase(180.0, 0, TestName = "ThePassACyclesResultNames_IsThePassItMoves_South")]
    [TestCase(0.0, 2, TestName = "ThePassACyclesResultNames_IsThePassItMoves_NorthTwoOver")]
    [TestCase(180.0, -1, TestName = "ThePassACyclesResultNames_IsThePassItMoves_SouthOneLeft")]
    public void The_pass_a_cycles_result_names_is_the_pass_the_cycle_moves(double headingDeg, int pass)
    {
        var track = Line(NorthLine(-3.10, curve: false));
        double plain = Xte(track, headingDeg, pass);
        var named = _results[^1].Guidance!;
        Assume.That(named.ActiveTrack, Is.Not.Null);

        _pipeline.SetImplementLineShift(0.10, named.ActiveTrack, named.HowManyPathsAway, named.IsHeadingSameWay);
        Assert.That(Math.Abs(Xte(track, headingDeg, pass) - plain), Is.EqualTo(0.10).Within(0.02));
    }

    [Test]
    public void The_same_pass_driven_the_other_way_is_not_steered_by_the_shift_of_the_way_before()
    {
        var track = Line(NorthLine(-3.10, curve: false));
        double plain = Xte(track, 180);

        _pipeline.SetImplementLineShift(0.10, track, 0, sameWay: true);   // measured going north
        Assert.That(Xte(track, 180), Is.EqualTo(plain).Within(1e-6),
            "going south the slope's slip is on the other side: right of the way driven is the other side of the pass");
    }

    [Test]
    public void Another_line_is_not_steered_by_the_shift_of_the_line_before()
    {
        var before = Line(NorthLine(-3.10, curve: false));
        var track = Line(NorthLine(-3.10, curve: false));
        double plain = Xte(track, 0);

        _pipeline.SetImplementLineShift(0.10, before, 0, sameWay: true);
        Assert.That(Xte(track, 0), Is.EqualTo(plain).Within(1e-6));
    }
}
