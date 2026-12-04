// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System.Collections.Generic;
using System.Linq;
using AgOpenWeb.Models;
using AgOpenWeb.Models.Base;
using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Models.Pipeline;
using AgOpenWeb.Models.State;
using AgOpenWeb.Models.Timing;
using AgOpenWeb.Services.AutoSteer;
using AgOpenWeb.Services.Coverage;
using AgOpenWeb.Services.Gps;
using AgOpenWeb.Services.Interfaces;
using AgOpenWeb.Services.Pipeline;
using AgOpenWeb.Services.Section;
using AgOpenWeb.Services.Tool;
using AgOpenWeb.Services.Track;
using AgOpenWeb.Services.YouTurn;
using Microsoft.Extensions.Logging.Abstractions;
using NSubstitute;

namespace AgOpenWeb.Services.Tests;

/// <summary>
/// A steer module set to Button (or None) takes the app's PGN 254 status 0 for the screen's
/// button, so reversing with AutoSteer on and Steer in reverse off stops it: the app pauses the
/// steering, the AiO latches its switch off and reports "not steering", and the app said "Steer
/// module stopped steering (kickout, switch or button)". A tester in an olive grove looked at his
/// hands and his button twice, with the pressure at 12 % and the AiO's own log saying "by the
/// program" (4 Dec 2026). The stop is now named by the pause that caused it.
/// </summary>
[TestFixture]
[NonParallelizable] // ConfigurationStore and Clock are singletons.
public class ModuleSteeringStopTests
{
    private static AutoSteerConfig Config(int externalEnable, bool pressure = false)
        => new() { ExternalEnable = externalEnable, PressureSensorEnabled = pressure, PressureTripPoint = 65 };

    [Test]
    public void Reversing_with_a_button_is_named_as_the_app_s_pause()
    {
        var (reason, notice) = ModuleSteeringStop.Why(Config(2, pressure: true), 12, SteerPause.Reverse);

        Assert.That(notice, Is.EqualTo("AutoSteer off: reversing (Steer in reverse is off)"));
        Assert.That(reason, Is.EqualTo(
            "reversing (Steer in reverse is off): the app paused the steering and the steer module stopped with it, "
            + "pressure sensor 12% (trip point 65%)"));
    }

    [Test]
    public void A_direction_change_not_yet_known_is_named_too()
    {
        var (reason, notice) = ModuleSteeringStop.Why(Config(2), 0, SteerPause.DirectionUnsettled);

        Assert.That(notice, Is.EqualTo("AutoSteer off: the direction of travel was changing"));
        Assert.That(reason, Does.StartWith("the direction of travel was changing: the app paused the steering"));
    }

    [Test]
    public void With_no_switch_the_pause_leaves_AutoSteer_on_and_tells_nothing()
    {
        var (reason, notice) = ModuleSteeringStop.Why(Config(0), 0, SteerPause.Reverse);

        Assert.That(notice, Is.Null, "the module steers again when the app asks; nothing went wrong");
        Assert.That(reason, Does.StartWith("reversing (Steer in reverse is off)"));
    }

    [Test]
    public void A_switch_is_read_by_the_module_so_its_stop_is_its_own()
    {
        var (reason, notice) = ModuleSteeringStop.Why(Config(1), 0, SteerPause.Reverse);

        Assert.That(notice, Is.EqualTo(ModuleSteeringStop.ModuleStoppedNotice));
        Assert.That(reason, Is.EqualTo("steer module stopped steering (switch, button or kickout)"));
    }

    [Test]
    public void With_no_pause_it_is_the_module_s_stop_as_before()
    {
        var (reason, notice) = ModuleSteeringStop.Why(Config(2, pressure: true), 41.2, SteerPause.None);

        Assert.That(notice, Is.EqualTo("Steer module stopped steering (kickout, switch or button)"));
        Assert.That(reason, Is.EqualTo(
            "steer module stopped steering (switch, button or kickout), pressure sensor 41% (trip point 65%)"));
    }

    [Test]
    public void The_service_keeps_the_pause_for_a_second_after_it_was_last_asked()
    {
        var clock = new TestClock();
        Clock.Set(clock);
        try
        {
            var config = new ConfigurationStore();
            var svc = new AutoSteerService(new TrackGuidanceService(),
                Substitute.For<IUdpCommunicationService>(), new GpsService(), config);
            Assert.That(svc.RecentSteerPause, Is.EqualTo(SteerPause.None));

            svc.SetSteerPaused(SteerPause.Reverse);
            clock.AdvanceMs(400);
            svc.SetSteerPaused(SteerPause.None);   // forward again, or AutoSteer off
            clock.AdvanceMs(500);
            Assert.That(svc.RecentSteerPause, Is.EqualTo(SteerPause.Reverse),
                "the module answers on its next PGN 253, after the pause has ended");

            clock.AdvanceMs(600);
            Assert.That(svc.RecentSteerPause, Is.EqualTo(SteerPause.None), "1.1 s on, a stop is the module's own");
        }
        finally { Clock.Reset(); }
    }

    // The real GPS cycle and AutoSteer service, a dual antenna (the tester's): forward 10 m
    // with AutoSteer on, then back the way it came.
    [TestCase(false, SteerPause.Reverse)]
    [TestCase(true, SteerPause.None)]
    public void Reversing_in_the_GPS_cycle_keeps_the_cause(bool steerInReverse, SteerPause expected)
    {
        const double lat0 = 43.7128, lon0 = -74.006, mPerDegLat = 111_132.0;
        ConfigurationStore.SetInstance(new ConfigurationStore());
        var config = ConfigurationStore.Instance;
        config.Vehicle.AntennaPivot = 0;
        config.Vehicle.AntennaOffset = 0;
        config.Vehicle.AntennaHeight = 0;
        config.Tool.Width = 6;
        config.NumSections = 1;
        config.Tool.SetSectionWidth(0, 600);
        config.Connections.IsDualGps = true;
        config.Connections.DualHeadingOffset = 0;
        config.AutoSteer.SteerInReverse = steerInReverse;

        var gps = new GpsService();
        gps.Start();
        var toolPosition = new ToolPositionService(config);
        var coverage = new CoverageMapService(config);
        var autoSteer = new AutoSteerService(new TrackGuidanceService(),
            Substitute.For<IUdpCommunicationService>(), gps, config);
        var pipeline = new GpsPipelineService(
            gps, toolPosition, new TrackGuidanceService(),
            new SectionControlService(toolPosition, coverage, config), coverage, autoSteer,
            new YouTurnGuidanceService(),
            new YouTurnStateMachine(
                new YouTurnCreationService(NullLogger<YouTurnCreationService>.Instance,
                    Substitute.For<AgOpenWeb.Services.Geometry.IPolygonOffsetService>(), config),
                new YouTurnPathingService(NullLogger<YouTurnPathingService>.Instance, config),
                NullLogger<YouTurnStateMachine>.Instance, config),
            Substitute.For<IAudioService>(),
            new PipelineIntents(),
            new GpsHeadingFusionService(config),
            NullLogger<GpsPipelineService>.Instance,
            config,
            new PositionEstimator());
        pipeline.SetLocalPlane(new LocalPlane(new Wgs84(lat0, lon0), new SharedFieldProperties()));
        pipeline.SynchronousMode = true;
        pipeline.Start();
        var results = new List<GpsCycleResult>();
        pipeline.CycleCompleted += r => results.Add(r);
        try
        {
            pipeline.SetAutoSteerEngaged(true);
            void Fix(double north) => gps.UpdateGpsData(new GpsData
            {
                CurrentPosition = new Position
                {
                    Latitude = lat0 + north / mPerDegLat, Longitude = lon0, Heading = 0, Speed = 1.0,
                },
                FixQuality = 4,
                HasDualHeading = true,
                IsValid = true,
            });
            for (double n = 0; n <= 10; n += 0.25) Fix(n);
            Assert.That(autoSteer.RecentSteerPause, Is.EqualTo(SteerPause.None), "forward: steering");

            for (double n = 9.75; n >= 7; n -= 0.25) Fix(n);

            Assert.That(results[^1].IsReverse, Is.True);
            Assert.That(results[^1].AutoSteerDisengagedThisCycle, Is.False);
            Assert.That(autoSteer.RecentSteerPause, Is.EqualTo(expected));
        }
        finally
        {
            pipeline.Stop();
            gps.Stop();
        }
    }
}
