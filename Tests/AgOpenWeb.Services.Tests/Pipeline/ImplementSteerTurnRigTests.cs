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
/// Phase 9's rig (the plan for steering a passive implement, "everywhere else"): phase 8's full rig (the app's realistic
/// simulator, a trailed drill sliding on an ordinary field's gentle side hills, its own board's sentences, every fix
/// through the real GPS cycle) driven up a pass, round the automatic U-turn at the headland and down the next pass. The
/// plan's U-turn target was the working point off the planned turn (where the drill goes when the tractor drives the
/// turn exactly and nothing slides, <see cref="PlannedPathTarget"/>) 20 cm or less; T (9 Dec 2026): a U-turn need not be
/// precise, never at the cost of the lines. So what holds: the turn is never worse than the app's own turn guidance
/// (tractor-only), mean and 95th percentile, and on the next pass the drill is never worse either. The turn here is a
/// keyhole (passes 6 m apart, radius 7 m): where it swings from right to left no tractor follows the path exactly (the
/// wheels turn 25°/s), so both stay some decimetres off it there. Measured (10 Dec 2026): in the turn 34 cm mean, 71 cm
/// p95 against tractor-only's 37 and 88; the next pass 1.7 cm p95 against 7.8.
/// </summary>
[TestFixture, NonParallelizable] // ConfigurationStore and the clock are statics
public class ImplementSteerTurnRigTests
{
    private static readonly Wgs84 Start = new(41.0203, -95.4497);
    private const double Dt = 0.1, Kmh = 8, ToolWidth = 6, Half = 150, HeadlandLine = 125;

    private GpsService _gps = null!;
    private GpsPipelineService _pipeline = null!;
    private LocalPlane _plane = null!;
    private ImplementSteerLink _link = null!;
    private List<GpsCycleResult> _results = null!;
    private TestClock _clock = null!;
    private PipelineIntents _intents = null!;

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
        c.Connections.ImplementGpsAntennaBehindHitch = 5;
        c.Connections.ImplementGpsAntennaHeight = 2;
        c.Connections.RtkHold = false;
        c.Guidance.UTurnRadius = 7;
        c.Guidance.UTurnDistanceFromBoundary = 2;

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
            Substitute.For<IAudioService>(), _intents = new PipelineIntents(), new GpsHeadingFusionService(c),
            NullLogger<GpsPipelineService>.Instance, c, new PositionEstimator());
        _plane = new LocalPlane(Start, new SharedFieldProperties());
        _pipeline.SetLocalPlane(_plane);
        _pipeline.SynchronousMode = true;
        _link = new ImplementSteerLink();
        _pipeline.ImplementSteer = _link;
        _pipeline.Start();
        _results = new List<GpsCycleResult>();
        _pipeline.CycleCompleted += r => _results.Add(r);

        var boundary = new Boundary
        {
            OuterBoundary = new BoundaryPolygon { Points = Square(Half).Select(p => new BoundaryPoint(p.Easting, p.Northing, 0)).ToList() },
        };
        _pipeline.SetHasActiveField(true);
        _pipeline.SetBoundary(boundary);
        _pipeline.SetHeadlandLine(Square(HeadlandLine));
        _pipeline.SetHeadlandOn(true);
        _pipeline.SetActiveTrack(Models.Track.Track.FromABLine("AB", new Vec3(0, -Half, 0), new Vec3(0, Half, 0)), 0, 0);
        _pipeline.SetYouTurnConfig(uTurnSkipRows: 0, isSkipWorkedMode: false,
            headlandCalculatedWidth: Half - HeadlandLine, headlandDistance: Half - HeadlandLine);
        _pipeline.SetYouTurnEnabled(true);
    }

    [TearDown]
    public void TearDown()
    {
        _pipeline.Stop();
        _gps.Stop();
        Clock.Reset();
    }

    private static List<Vec3> Square(double half)
    {
        var r = new List<Vec3>();
        for (double x = -half; x < half; x++) r.Add(new(x, -half, 0));
        for (double y = -half; y < half; y++) r.Add(new(half, y, 0));
        for (double x = half; x > -half; x--) r.Add(new(x, half, 0));
        for (double y = half; y > -half; y--) r.Add(new(-half, y, 0));
        return r;
    }

    private sealed record Run(double MeanM, double P95M, double MaxM, int TurnFixes, int Steered, bool Completed, string? Stopped,
        double AfterP95M);

    /// <summary>From 40 m up pass 0 to 40 m down the next pass, round the U-turn: the drill's working point against the
    /// turn planned for it (the turn's own path driven exactly, nothing sliding), and against the next pass after.</summary>
    private Run Drive(bool on)
    {
        var c = ConfigurationStore.Instance;
        var chain = ProfileChain.From(c.Vehicle, c.Tool, c.Connections, c.Guidance, c.AutoSteer);
        _link.Settings = new ImplementSteerSettings(on, chain, null, 1, "rig", false, 0, null);
        var sim = new GpsSimulationService(c) { IsRealistic = true };
        var at = _plane.ConvertGeoCoordToWgs84(new GeoCoord(-100, ToolWidth / 2));
        sim.Initialize(at);
        sim.SetHeading(0);
        sim.StepDistance = Kmh / 40.0;
        sim.GpsDataUpdated += (_, e) => Feed(e.Data);
        sim.ImplementSentence += s =>
        {
            if (ImplementGpsSentence.TryParse(Encoding.ASCII.GetBytes(s), out var fix)) _link.Heard(fix);
        };
        _pipeline.SetAutoSteerEngaged(true);

        var off = new List<double>();
        var after = new List<double>();
        PlannedPathTarget? nominal = null;
        IReadOnlyList<Vec3>? turn = null;
        bool completed = false;
        double southAtCompletion = double.NaN;
        double steer = 0;
        int steered = 0, turnFixes = 0;
        string? stopped = null;
        for (double t = 0; t < 400 && stopped == null; t += Dt)
        {
            _clock.AdvanceSeconds(Dt);
            int before = _results.Count;
            sim.Tick(steer, Dt);
            if (_results.Count == before) continue;
            var r = _results[^1];
            if (r.AutoSteerDisengagedThisCycle) stopped = r.DisengageReason;
            steer = r.IsAutoSteerEngaged ? r.Guidance?.SteerAngle ?? 0 : 0;
            var rig = sim.Realistic!.Rig!;
            var w = rig.WorkingPoint;
            var wp = _plane.ConvertWgs84ToGeoCoord(sim.Realistic.Plane!.ConvertGeoCoordToWgs84(new GeoCoord(w.N, w.E)));

            if (!completed && r.YouTurn is { IsTriggered: true, TurnPath.Count: > 2 } yt)
            {
                if (turn is null)
                {
                    // the turn as the drill should drive it: the path driven exactly from the drill in line behind its start
                    turn = yt.TurnPath.ToList();
                    nominal = new PlannedPathTarget();
                    var p0 = turn[0];
                    nominal.Build(turn, 0, 0, new ChainState { E = p0.Easting, N = p0.Northing, Psi1 = double.NaN, Psi2 = double.NaN },
                        chain.Geometry);
                }
                turnFixes++;
                if (_link.View.Steering) steered++;
                off.Add(DistanceTo(nominal!, wp.Easting, wp.Northing));
            }
            if (!completed && r.YouTurn is { JustCompleted: true })
            {
                completed = true;
                southAtCompletion = wp.Northing;
            }
            if (completed)
            {
                double down = southAtCompletion - wp.Northing;
                // the next pass is a drill's width west: its working line at x = -ToolWidth / 2
                if (down > 20) after.Add(Math.Abs(wp.Easting + ToolWidth / 2));
                if (down > 60) break;
            }
        }
        off.Sort(); after.Sort();
        double P95(List<double> x) => x.Count == 0 ? double.NaN : x[(int)(0.95 * (x.Count - 1))];
        return new Run(off.Count == 0 ? double.NaN : off.Average(), P95(off), off.Count == 0 ? double.NaN : off[^1],
            turnFixes, steered, completed, stopped, P95(after));
    }

    private static double DistanceTo(PlannedPathTarget p, double e, double n)
    {
        double best = double.PositiveInfinity;
        for (int i = 1; i < p.Count; i++)
        {
            double ax = p.E(i - 1), ay = p.N(i - 1), dx = p.E(i) - ax, dy = p.N(i) - ay;
            double l2 = dx * dx + dy * dy;
            double t = l2 < 1e-12 ? 0 : Math.Clamp(((e - ax) * dx + (n - ay) * dy) / l2, 0, 1);
            double px = ax + dx * t - e, py = ay + dy * t - n;
            best = Math.Min(best, px * px + py * py);
        }
        return Math.Sqrt(best);
    }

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
    public void Round_a_U_turn_the_drill_is_held_on_the_turn_planned_for_it()
    {
        var tractorOnly = Drive(false);
        TearDown(); SetUp();
        var forImplement = Drive(true);
        void Say(string name, Run r) => TestContext.Out.WriteLine(
            $"{name}: in the turn mean {r.MeanM * 100:F1} cm, p95 {r.P95M * 100:F1} cm, max {r.MaxM * 100:F1} cm " +
            $"({r.TurnFixes} fixes, {r.Steered} steered for the implement); next pass p95 {r.AfterP95M * 100:F1} cm; " +
            $"completed {r.Completed}, stopped: {r.Stopped ?? "no"}");
        Say("tractor-only", tractorOnly);
        Say("for the implement", forImplement);
        Assert.Multiple(() =>
        {
            Assert.That(tractorOnly.Completed && forImplement.Completed, "both turns made");
            Assert.That(forImplement.Stopped, Is.Null, "no stop in the turn");
            Assert.That(forImplement.Steered, Is.GreaterThan(forImplement.TurnFixes * 0.9), "steered for the implement in the turn");
            Assert.That(forImplement.MeanM, Is.LessThanOrEqualTo(tractorOnly.MeanM), "mean: never worse than tractor-only");
            Assert.That(forImplement.P95M, Is.LessThanOrEqualTo(tractorOnly.P95M), "p95: never worse than tractor-only");
            Assert.That(forImplement.AfterP95M, Is.LessThanOrEqualTo(tractorOnly.AfterP95M), "on the next pass: never worse");
        });
    }

    // the passes' working lines lie every drill width from x = ToolWidth / 2
    private static double OffNearestPass(double e)
    {
        double k = Math.Round((e - ToolWidth / 2) / ToolWidth);
        return Math.Abs(e - ToolWidth / 2 - k * ToolWidth);
    }

    private sealed record EntryRun(double MeanM, double P95M, int WayFixes, int Steered, bool OnPass, string? Stopped);

    /// <summary>AutoSteer engaged in the headland, slanting towards pass 0, with *Start of the pass*: the way onto the
    /// pass driven, then the pass. What counts is where the work starts: the drill's working point off its pass over the
    /// first 40 m of crop.</summary>
    private EntryRun DriveOnto(bool on)
    {
        var c = ConfigurationStore.Instance;
        c.Guidance.LineEntryMode = LineEntryMode.PassStart;
        _pipeline.SetYouTurnEnabled(false);
        var chain = ProfileChain.From(c.Vehicle, c.Tool, c.Connections, c.Guidance, c.AutoSteer);
        _link.Settings = new ImplementSteerSettings(on, chain, null, 1, "rig", false, 0, null);
        var sim = new GpsSimulationService(c) { IsRealistic = true };
        sim.Initialize(_plane.ConvertGeoCoordToWgs84(new GeoCoord(-145, -25)));
        sim.SetHeading(55 * Math.PI / 180);
        sim.StepDistance = Kmh / 40.0;
        sim.GpsDataUpdated += (_, e) => Feed(e.Data);
        sim.ImplementSentence += s =>
        {
            if (ImplementGpsSentence.TryParse(Encoding.ASCII.GetBytes(s), out var fix)) _link.Heard(fix);
        };
        // a few fixes standing to settle the estimator, then AutoSteer on
        double steer = 0;
        for (int k = 0; k < 20; k++) { _clock.AdvanceSeconds(Dt); sim.Tick(0, Dt); }
        _pipeline.SetAutoSteerEngaged(true);

        var off = new List<double>();
        int wayFixes = 0, steered = 0;
        bool sawWay = false;
        string? stopped = null;
        for (double t = 0; t < 200 && stopped == null; t += Dt)
        {
            _clock.AdvanceSeconds(Dt);
            int before = _results.Count;
            sim.Tick(steer, Dt);
            if (_results.Count == before) continue;
            var r = _results[^1];
            if (r.AutoSteerDisengagedThisCycle)
            {
                stopped = r.DisengageReason;
            }
            steer = r.IsAutoSteerEngaged ? r.Guidance?.SteerAngle ?? 0 : 0;
            if (r.LineEntryPath is { Count: > 1 })
            {
                sawWay = true; wayFixes++;
                if (_link.View.Steering) steered++;
            }
            var w = sim.Realistic!.Rig!.WorkingPoint;
            var wp = _plane.ConvertWgs84ToGeoCoord(sim.Realistic.Plane!.ConvertGeoCoordToWgs84(new GeoCoord(w.N, w.E)));
            if (wp.Northing > -HeadlandLine && wp.Northing < -HeadlandLine + 40) off.Add(OffNearestPass(wp.Easting));
            if (wp.Northing > -HeadlandLine + 40) break;
        }
        off.Sort();
        return new EntryRun(off.Count == 0 ? double.NaN : off.Average(),
            off.Count == 0 ? double.NaN : off[(int)(0.95 * (off.Count - 1))], wayFixes, steered, sawWay && off.Count > 20, stopped);
    }

    [Test]
    public void Onto_a_pass_from_the_headland_the_drill_starts_its_work_on_the_pass()
    {
        var tractorOnly = DriveOnto(false);
        TearDown(); SetUp();
        var forImplement = DriveOnto(true);
        void Say(string name, EntryRun r) => TestContext.Out.WriteLine(
            $"{name}: first 40 m of crop mean {r.MeanM * 100:F1} cm, p95 {r.P95M * 100:F1} cm " +
            $"({r.WayFixes} fixes on the way, {r.Steered} steered for the implement); on the pass {r.OnPass}, stopped: {r.Stopped ?? "no"}");
        Say("tractor-only", tractorOnly);
        Say("for the implement", forImplement);
        Assert.Multiple(() =>
        {
            Assert.That(tractorOnly.OnPass && forImplement.OnPass, "both drove the way onto the pass");
            Assert.That(forImplement.Stopped, Is.Null);
            Assert.That(forImplement.Steered, Is.GreaterThan(0), "steered for the implement on the way");
            Assert.That(forImplement.MeanM, Is.LessThanOrEqualTo(tractorOnly.MeanM), "mean: never worse than tractor-only");
            Assert.That(forImplement.P95M, Is.LessThanOrEqualTo(tractorOnly.P95M), "p95: never worse than tractor-only");
        });
    }

    private static double P95(List<double> v)
    {
        var c = new List<double>(v);
        c.Sort();
        return c[(int)(0.95 * (c.Count - 1))];
    }

    private sealed record StepRun(double MeanM, double P95M, int SFixes, int Steered, bool SawS, string? Stopped, double WorstOutM, double EndE,
        double AfterMeanM, double AfterP95M, int AfterSteered);

    /// <summary>On the pass beside the hard west fence's pass, moved one pass left onto it (the drill's west end on the
    /// fence there): the S beside the fence, then the pass. The S keeps the app's own steering (held to the working
    /// point's path behind it, the drill swung 11 cm over the fence after it, against 3 cm); the pass after it is steered
    /// for the implement. The drill's working point off its pass from the move to 160 m on, on the pass after the S, and how far its west end
    /// went over the fence.</summary>
    private StepRun DriveStep(bool on)
    {
        var c = ConfigurationStore.Instance;
        _pipeline.SetYouTurnEnabled(false);
        _pipeline.SetBoundary(new Boundary
        {
            OuterBoundary = new BoundaryPolygon
            {
                Points = Square(Half).Select(p => new BoundaryPoint(p.Easting, p.Northing, 0)).ToList(), IsHard = true,
            },
        });
        var chain = ProfileChain.From(c.Vehicle, c.Tool, c.Connections, c.Guidance, c.AutoSteer);
        _link.Settings = new ImplementSteerSettings(on, chain, null, 1, "rig", false, 0, null);
        var sim = new GpsSimulationService(c) { IsRealistic = true };
        const double from = -141; // pass -24's working line, the one beside the fence's at -147
        _pipeline.SetActiveTrack(Models.Track.Track.FromABLine("AB", new Vec3(0, -Half, 0), new Vec3(0, Half, 0)), -24, 0);
        sim.Initialize(_plane.ConvertGeoCoordToWgs84(new GeoCoord(-110, from)));
        sim.SetHeading(0);
        sim.StepDistance = Kmh / 40.0;
        sim.GpsDataUpdated += (_, e) => Feed(e.Data);
        sim.ImplementSentence += s =>
        {
            if (ImplementGpsSentence.TryParse(Encoding.ASCII.GetBytes(s), out var fix)) _link.Heard(fix);
        };
        _pipeline.SetAutoSteerEngaged(true);

        var off = new List<double>();
        var after = new List<double>();
        int sFixes = 0, steered = 0, afterSteered = 0;
        bool sawS = false;
        double movedAt = double.NaN, sEndedAt = double.NaN, worstOut = 0, steer = 0, endE = double.NaN;
        string? stopped = null;
        for (double t = 0; t < 200 && stopped == null; t += Dt)
        {
            _clock.AdvanceSeconds(Dt);
            int before = _results.Count;
            sim.Tick(steer, Dt);
            if (_results.Count == before) continue;
            var r = _results[^1];
            if (r.AutoSteerDisengagedThisCycle) stopped = r.DisengageReason;
            steer = r.IsAutoSteerEngaged ? r.Guidance?.SteerAngle ?? 0 : 0;
            var rig = sim.Realistic!.Rig!;
            var w = rig.WorkingPoint;
            var wp = _plane.ConvertWgs84ToGeoCoord(sim.Realistic.Plane!.ConvertGeoCoordToWgs84(new GeoCoord(w.N, w.E)));
            if (double.IsNaN(movedAt) && wp.Northing > -60) { _intents.RequestGuidanceSnap(left: true); movedAt = wp.Northing; }
            if (r.LineEntryPath is { Count: > 1 }) { sawS = true; sFixes++; if (_link.View.Steering) steered++; }
            else if (sawS && double.IsNaN(sEndedAt)) sEndedAt = wp.Northing;
            if (!double.IsNaN(movedAt))
            {
                // the drill's west end, half its width left of the working point across its heading
                double westE = wp.Easting - Math.Cos(w.Heading) * ToolWidth / 2;
                worstOut = Math.Max(worstOut, -Half - westE);
                if (wp.Northing > movedAt + 5) off.Add(OffNearestPass(wp.Easting));
                if (wp.Northing > sEndedAt + 10) { after.Add(OffNearestPass(wp.Easting)); if (_link.View.Steering) afterSteered++; }
                endE = wp.Easting;
                if (wp.Northing > movedAt + 160) break;
            }
        }
        off.Sort();
        return new StepRun(off.Count == 0 ? double.NaN : off.Average(),
            off.Count == 0 ? double.NaN : off[(int)(0.95 * (off.Count - 1))], sFixes, steered, sawS, stopped, worstOut, endE,
            after.Count == 0 ? double.NaN : after.Average(), after.Count == 0 ? double.NaN : P95(after), afterSteered);
    }

    [Test]
    public void Moved_onto_the_pass_along_a_hard_fence_the_S_keeps_the_apps_own_steering()
    {
        var tractorOnly = DriveStep(false);
        TearDown(); SetUp();
        var forImplement = DriveStep(true);
        void Say(string name, StepRun r) => TestContext.Out.WriteLine(
            $"{name}: from the move on mean {r.MeanM * 100:F2} cm, p95 {r.P95M * 100:F2} cm off its pass " +
            $"({r.SFixes} fixes on the S, {r.Steered} steered for the implement); S {r.SawS}, west end at most " +
            $"{r.WorstOutM * 100:F2} cm over the fence, ends at E {r.EndE:F2}, stopped: {r.Stopped ?? "no"}; " +
            $"the pass after the S mean {r.AfterMeanM * 100:F2} cm, p95 {r.AfterP95M * 100:F2} cm " +
            $"({r.AfterSteered} fixes steered for the implement)");
        Say("tractor-only", tractorOnly);
        Say("for the implement", forImplement);
        // Phase 8's code gives these same numbers to the last digit (run on its tree, 10 Dec 2026): on this flat pass
        // the line steered for the implement is within 1 mm of tractor-only (p95 2.96 cm against 2.87, the west end
        // 3.1 cm over the fence against 2.9). Held here so a change shows; raised with T as phase 8's.
        const double Tie = 0.002;
        Assert.Multiple(() =>
        {
            Assert.That(tractorOnly.SawS && forImplement.SawS, "the S driven both times");
            Assert.That(forImplement.Steered, Is.Zero, "the S keeps the app's own steering");
            Assert.That(forImplement.AfterSteered, Is.GreaterThan(0), "the pass after the S steered for the implement");
            Assert.That(tractorOnly.Stopped, Is.Null);
            Assert.That(forImplement.Stopped, Is.Null);
            Assert.That(forImplement.EndE, Is.EqualTo(-Half + ToolWidth / 2).Within(0.1), "on the pass along the fence");
            Assert.That(forImplement.MeanM, Is.LessThanOrEqualTo(tractorOnly.MeanM + Tie), "mean");
            Assert.That(forImplement.P95M, Is.LessThanOrEqualTo(tractorOnly.P95M + Tie), "p95");
            Assert.That(forImplement.AfterMeanM, Is.LessThanOrEqualTo(tractorOnly.AfterMeanM + Tie), "the pass after: mean");
            Assert.That(forImplement.AfterP95M, Is.LessThanOrEqualTo(tractorOnly.AfterP95M + Tie), "the pass after: p95");
            Assert.That(forImplement.WorstOutM, Is.LessThanOrEqualTo(Math.Max(tractorOnly.WorstOutM, 0) + 0.003),
                "over the fence");
        });
    }
}
