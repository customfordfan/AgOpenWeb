// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System.Globalization;
using System.Net;
using System.Net.Sockets;
using System.Text;
using AgOpenWeb.Models;
using AgOpenWeb.Models.Base;
using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Models.Pipeline;
using AgOpenWeb.Models.State;
using AgOpenWeb.Services;
using AgOpenWeb.Services.Implement;
using AgOpenWeb.Services.Interfaces;
using AgOpenWeb.Services.Threading;
using Microsoft.Extensions.Logging.Abstractions;
using NSubstitute;

namespace AgOpenWeb.ViewModels.Tests;

/// <summary>
/// The implement's GPS as a service of its own (fork only): it takes its settings and state by injection, the
/// backend starts and stops it, and its state is the host loop's. What it does with the board's sentences is in
/// <c>ImplementGpsTrackerTests</c> (Services) and <see cref="ImplementWorkSwitchTests"/>.
/// </summary>
[TestFixture, NonParallelizable] // UDP 9990, the data folder
public class ImplementGpsServiceTests
{
    private ConfigurationStore _config = null!;
    private List<ManualUiTimer> _timers = null!;
    private ImplementGpsService _service = null!;
    private string _dataRoot = null!;
    private string? _dataRootBefore;

    [SetUp]
    public void SetUp()
    {
        _dataRootBefore = Environment.GetEnvironmentVariable(AppDataRoot.EnvVar);
        _dataRoot = Path.Combine(Path.GetTempPath(), "aow-implsvc-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(_dataRoot);
        Environment.SetEnvironmentVariable(AppDataRoot.EnvVar, _dataRoot);   // the day's file: not in the developer's own folder
        _config = new ConfigurationStore();   // its own: nothing here reads the static one
        _timers = new List<ManualUiTimer>();
        _service = new ImplementGpsService(_config, new InlineUiDispatcher(),
            new RecordingTimerFactory(_timers), NullLogger<ImplementGpsService>.Instance);
    }

    [TearDown]
    public void TearDown()
    {
        _service.Dispose();
        Environment.SetEnvironmentVariable(AppDataRoot.EnvVar, _dataRootBefore);
        try { Directory.Delete(_dataRoot, true); } catch (IOException) { }
    }

    // nobody else holds the port
    private static bool PortIsFree()
    {
        try
        {
            using var s = new Socket(AddressFamily.InterNetwork, SocketType.Dgram, ProtocolType.Udp);
            s.Bind(new IPEndPoint(IPAddress.Any, ImplementGpsReceiver.Port));
            return true;
        }
        catch (SocketException) { return false; }
    }

    [Test]
    public void It_looks_at_its_setting_five_times_a_second_on_a_timer_the_backend_starts()
    {
        Assert.That(_timers, Has.Count.EqualTo(1));
        Assert.That(_timers[0].Interval, Is.EqualTo(TimeSpan.FromMilliseconds(200)));
        Assert.That(_timers[0].IsEnabled, Is.False, "made, not started: the backend starts the services");

        _service.Start();
        Assert.That(_timers[0].IsEnabled, Is.True);

        _config.Connections.ImplementGpsEnabled = true;
        _timers[0].Fire();
        Assert.That(_service.View.Enabled, Is.True);
        Assert.That(_service.View.Listening, Is.True, _service.View.Error);
    }

    [Test]
    public void With_the_setting_off_nothing_is_opened_and_the_work_switch_is_not_its_own()
    {
        _config.Connections.ImplementGpsWorkSwitch = true;   // the option alone, Implement GPS off: not in force
        _service.StatusTick();
        _service.OnCycle(new GpsCycleResult());

        Assert.That(_service.View, Is.SameAs(ImplementGpsView.Off));
        Assert.That(_service.OwnsWorkSwitch, Is.False);
        Assert.That(PortIsFree(), Is.True);
    }

    [Test]
    public void The_port_follows_the_setting()
    {
        _config.Connections.ImplementGpsEnabled = true;
        _service.StatusTick();
        Assert.That(_service.View.Listening, Is.True, _service.View.Error);
        Assert.That(PortIsFree(), Is.False);

        _config.Connections.ImplementGpsEnabled = false;
        _service.StatusTick();
        Assert.That(_service.View, Is.SameAs(ImplementGpsView.Off));
        Assert.That(PortIsFree(), Is.True);
    }

    // the simulator's implement board (phase 7b): a $PANDA with no time, as RealisticSimulation writes it
    private static string SimulatedBoardSentence()
    {
        const string body = "PANDA,,3907.2345678,N,00851.6789012,W,4,14,0.7,85.1,1.0,3.9,65535,12,,,W1";
        byte sum = 0;
        foreach (char ch in body) sum ^= (byte)ch;
        return "$" + body + "*" + sum.ToString("X2", CultureInfo.InvariantCulture) + "\r\n";
    }

    [Test]
    public void The_simulators_implement_opens_the_listener_without_the_setting_and_lets_it_go_when_it_stops()
    {
        Assume.That(PortIsFree(), Is.True, "another program holds UDP 9990");
        Assume.That(_config.Connections.ImplementGpsEnabled, Is.False);

        _service.TakeSimulated(SimulatedBoardSentence());
        _service.StatusTick();
        Assert.That(_service.View.Enabled, Is.True, "the sim bar's tick box alone: the card shows the implement");
        Assert.That(_service.View.Listening, Is.True, _service.View.Error);
        Assert.That(_service.View.Heard, Is.True);
        Assert.That(_service.View.Sentence, Is.EqualTo("PANDA"));
        Assert.That(PortIsFree(), Is.False);

        Thread.Sleep((int)ImplementGpsService.SimulatorHoldMs + 150);   // the simulator unticked: nothing more comes
        _service.StatusTick();
        Assert.That(_service.View, Is.SameAs(ImplementGpsView.Off));
        Assert.That(PortIsFree(), Is.True, "let go once the simulator's sentences stop");
    }

    [Test]
    public void The_simulators_implement_is_not_taken_after_the_backend_stopped()
    {
        _service.Start();
        _service.Stop();
        _service.TakeSimulated(SimulatedBoardSentence());
        Assert.That(PortIsFree(), Is.True);
        Assert.That(_service.View, Is.SameAs(ImplementGpsView.Off));
    }

    [Test]
    public void The_backend_stopping_closes_the_port_at_once_and_it_is_not_opened_again()
    {
        _service.Start();
        _config.Connections.ImplementGpsEnabled = true;
        _service.StatusTick();
        Assume.That(_service.View.Listening, Is.True, _service.View.Error);

        _service.Stop();
        Assert.That(PortIsFree(), Is.True, "closed by the stop itself, whatever thread it came from: no host-loop turn waited for");

        _service.StatusTick();   // a look the host loop still had queued, the setting still on
        Assert.That(_service.View, Is.SameAs(ImplementGpsView.Off));
        Assert.That(_timers[0].IsEnabled, Is.False, "and its timer stopped, on the host loop");
        _service.StatusTick();
        Assert.That(PortIsFree(), Is.True, "not opened again: this backend is gone");

        Assert.DoesNotThrow(() => _service.Stop(), "a second stop (the container disposing it) does nothing more");
    }

    // where the board's sentences below say its antenna is: the planes of the tests start there
    private static LocalPlane PlaneAtTheAntenna() =>
        new(new Wgs84(39.0 + 7.2345678 / 60, -(8.0 + 51.6789012 / 60)), new SharedFieldProperties());

    // the tractor's fix of 10:15:00 + tenths, as a GPS cycle gives it: its pin 3 m north of the antenna, heading north
    private static GpsCycleResult TractorFix(int tenths) => new()
    {
        GpsValid = true, IsToolPositionReady = true, FixTimeCentiseconds = (10 * 3600 + 15 * 60) * 100 + tenths * 10,
        HitchEasting = 0, HitchNorthing = 3, ToolEasting = 0, ToolNorthing = 0, ToolHeadingRadians = 0,
        Easting = 0, Northing = 5, Heading = 0, Speed = 2, FixQuality = 4,
    };

    // the board's fix of the same instant, heard agoMs ago
    private void BoardFix(int tenths, long agoMs = 0)
    {
        string body = string.Create(CultureInfo.InvariantCulture,
            $"PAOGI,1015{tenths / 10:00}.{tenths % 10}0,3907.2345678,N,00851.6789012,W,4,30,0.5,85.1,0.8,3.9,271.35,-1.72,0.4,0,W1");
        byte sum = 0;
        foreach (char ch in body) sum ^= (byte)ch;
        _service.Hear(Encoding.ASCII.GetBytes("$" + body + "*" + sum.ToString("X2", CultureInfo.InvariantCulture) + "\r\n"),
            Environment.TickCount64 - agoMs);
    }

    [Test]
    public void It_solves_on_the_plane_the_view_model_pushes_and_another_plane_forgets_the_tractors_fixes()
    {
        _config.Tool.IsToolTrailing = true;
        _config.Tool.IsToolTBT = false;
        _config.Tool.IsToolRearFixed = false;
        _config.Tool.IsToolFrontFixed = false;
        _config.Connections.ImplementGpsEnabled = true;
        _service.StatusTick();
        Assume.That(_service.View.Listening, Is.True, _service.View.Error);

        // no plane pushed yet (no field, no first fix): heard, with nothing to draw
        _service.OnCycle(TractorFix(0));
        BoardFix(0);
        _service.StatusTick();
        Assert.That(_service.View.Heard, Is.True);
        Assert.That(_service.View.HasPose, Is.False);
        Assert.That(_service.View.Why, Is.EqualTo("no_plane"));

        // the view model pushes the field's plane: the next pair of fixes is solved on it
        _service.SetLocalPlane(PlaneAtTheAntenna());
        _service.OnCycle(TractorFix(1));
        BoardFix(1);
        _service.StatusTick();
        Assert.That(_service.View.HasPose, Is.True, _service.View.Why);
        Assert.That(_service.View.Paired, Is.True, "beside the tractor's fix of the same receiver time");
        Assert.That(_service.View.AntennaAcrossM, Is.EqualTo(0).Within(0.01), "the antenna is on the model's centre line here");

        // another field: its plane is another one, and the tractor's fixes kept are in the old one's metres
        _service.SetLocalPlane(PlaneAtTheAntenna());
        BoardFix(2, agoMs: ImplementGpsTracker.HoldMs + 100);   // it has waited for its tractor fix long enough
        _service.StatusTick();
        Assert.That(_service.View.HasPose, Is.False, "not put beside a tractor fix of the old plane");
        Assert.That(_service.View.Why, Is.EqualTo("no_tractor_fix"));

        // the same plane pushed again (a property raised twice) forgets nothing
        var plane = PlaneAtTheAntenna();
        _service.SetLocalPlane(plane);
        _service.OnCycle(TractorFix(3));
        _service.SetLocalPlane(plane);
        BoardFix(3);
        _service.StatusTick();
        Assert.That(_service.View.HasPose, Is.True, _service.View.Why);
    }

    [Test]
    public void A_tractor_fix_with_late_corrections_is_still_put_beside_the_implement()
    {
        _config.Tool.IsToolTrailing = true;
        _config.Tool.IsToolTBT = false;
        _config.Tool.IsToolRearFixed = false;
        _config.Tool.IsToolFrontFixed = false;
        _config.Connections.ImplementGpsEnabled = true;
        _service.StatusTick();
        Assume.That(_service.View.Listening, Is.True, _service.View.Error);
        _service.SetLocalPlane(PlaneAtTheAntenna());

        // the fix checks turned it down (its corrections older than Max differential age), the app steers by it
        _service.OnCycle(TractorFix(0) with { GpsValid = false, DifferentialAge = 12.0 });
        BoardFix(0);
        _service.StatusTick();
        Assert.That(_service.View.HasPose, Is.True, _service.View.Why);
        Assert.That(_service.View.Paired, Is.True, "beside the tractor's fix of the same receiver time");

        // a cycle with no position at all is still not a tractor fix: half a second on, the board's fix has only
        // the one above beside it, too far off for a pose
        _service.OnCycle(TractorFix(5) with { GpsValid = false, FixQuality = 0 });
        BoardFix(5, agoMs: ImplementGpsTracker.HoldMs + 100);
        _service.StatusTick();
        Assert.That(_service.View.HasPose, Is.False);
        Assert.That(_service.View.Why, Is.EqualTo("tractor_fix_missing"));
    }

    // A tester's field day (3 Dec 2026): his bug reports carried the tractor's GPS log and not the drill's, so the
    // drill's real angle at full lock and its WORK input had to be asked for as a file of their own.
    [Test]
    public void A_bug_report_gets_the_rows_of_the_last_five_minutes_as_the_days_file_has_them()
    {
        _config.Tool.IsToolTrailing = true;
        _config.Tool.IsToolTBT = false;
        _config.Tool.IsToolRearFixed = false;
        _config.Tool.IsToolFrontFixed = false;
        Assert.That(_service.RecentCsv(), Is.Null, "nothing made with the setting off: the report has no such file");

        _config.Connections.ImplementGpsEnabled = true;
        _service.StatusTick();
        Assume.That(_service.View.Listening, Is.True, _service.View.Error);
        _service.SetLocalPlane(PlaneAtTheAntenna());
        for (int t = 0; t < 3; t++)
        {
            _service.OnCycle(TractorFix(t));
            BoardFix(t);
            _service.StatusTick();
        }

        string? csv = _service.RecentCsv();
        Assert.That(csv, Is.Not.Null);
        var lines = csv!.TrimEnd('\n').Split('\n');
        Assert.Multiple(() =>
        {
            Assert.That(lines[0], Is.EqualTo(ImplementGpsLog.Header), "the file's own columns");
            Assert.That(lines, Has.Length.EqualTo(4), "a row for each fix of the board");
            Assert.That(lines[1].Split(',').Length, Is.EqualTo(ImplementGpsLog.Header.Split(',').Length));
            int work = Array.IndexOf(ImplementGpsLog.Header.Split(','), "impl_work_input");
            Assert.That(lines[3].Split(',')[work], Is.EqualTo("1"), "the WORK input with it");
        });

        _config.Connections.ImplementGpsEnabled = false;
        _service.StatusTick();
        Assert.That(_service.RecentCsv(), Is.EqualTo(csv), "switched off just before the report: what was heard is still in it");
    }

    // A report made between two looks of the host loop: the fixes heard since the last one are taken first, as a look
    // takes them, so the report ends with the newest fix (Sourcery on fork #521: it ended with the last look's).
    [Test]
    public void A_bug_report_ends_with_the_fixes_heard_since_the_last_look()
    {
        _config.Tool.IsToolTrailing = true;
        _config.Tool.IsToolTBT = false;
        _config.Tool.IsToolRearFixed = false;
        _config.Tool.IsToolFrontFixed = false;
        _config.Connections.ImplementGpsEnabled = true;
        _service.StatusTick();
        Assume.That(_service.View.Listening, Is.True, _service.View.Error);
        _service.SetLocalPlane(PlaneAtTheAntenna());
        for (int t = 0; t < 2; t++)
        {
            _service.OnCycle(TractorFix(t));
            BoardFix(t);
            _service.StatusTick();
        }
        _service.OnCycle(TractorFix(2));
        BoardFix(2);   // heard, its tractor fix there, no look since

        var lines = _service.RecentCsv()!.TrimEnd('\n').Split('\n');
        int implementTime = Array.IndexOf(ImplementGpsLog.Header.Split(','), "implement_time");
        Assert.That(lines.Skip(1).Select(l => l.Split(',')[implementTime]),
            Is.EqualTo(new[] { "10:15:00.00", "10:15:00.10", "10:15:00.20" }), "a row for each fix, the newest last");
    }

    [Test]
    public void The_days_file_has_the_cross_track_and_the_pass_of_the_cycles_guidance()
    {
        _config.Tool.IsToolTrailing = true;
        _config.Tool.IsToolTBT = false;
        _config.Tool.IsToolRearFixed = false;
        _config.Tool.IsToolFrontFixed = false;
        _config.Connections.ImplementGpsEnabled = true;
        _service.StatusTick();
        Assume.That(_service.View.Listening, Is.True, _service.View.Error);
        _service.SetLocalPlane(PlaneAtTheAntenna());

        // on a line: the cycle says so with HasGuidance (the snapshot's IsGuidanceActive is never set by the cycle)
        _service.OnCycle(TractorFix(0) with
        {
            Guidance = new GuidanceSnapshot { HasGuidance = true, CrossTrackError = 0.123, CurrentLineLabel = "3R" },
        });
        BoardFix(0);
        _service.StatusTick();
        // no line: both columns empty
        _service.OnCycle(TractorFix(5) with
        {
            Guidance = new GuidanceSnapshot { HasGuidance = false, CrossTrackError = 0.456, CurrentLineLabel = "4R" },
        });
        BoardFix(5);
        _service.StatusTick();
        _service.Stop();   // the file flushed and closed

        string file = Directory.GetFiles(_dataRoot, "ImplementGps_*.csv", SearchOption.AllDirectories).Single();
        string[] lines = File.ReadAllLines(file);
        string[] header = lines[0].Split(',');
        int xte = Array.IndexOf(header, "xte_cm"), pass = Array.IndexOf(header, "pass");
        Assume.That(xte, Is.GreaterThan(0));
        Assume.That(pass, Is.GreaterThan(0));
        Assert.That(lines, Has.Length.EqualTo(3), "a row for each fix of the board");
        string[] onLine = lines[1].Split(','), offLine = lines[2].Split(',');
        Assert.That(onLine[xte], Is.EqualTo("12.3"));
        Assert.That(onLine[pass], Is.EqualTo("3R"));
        Assert.That(offLine[xte], Is.Empty);
        Assert.That(offLine[pass], Is.Empty);
    }

    // ---- Another implement: the tractor fixes kept for pairing are forgotten ----

    private static readonly Models.Track.Track NorthLine = new()
    {
        Name = "AB", Type = Models.Track.TrackType.ABLine,
        Points = [new Vec3(0, -500, 0), new Vec3(0, 500, 0)],
    };

    // A trailed drill heard on its own GPS, the tractor on pass 0 of a north line, the work switch closed to ground.
    private void ADrillOnAPass()
    {
        _config.Tool.IsToolTrailing = true;
        _config.Tool.IsToolTBT = false;
        _config.Tool.IsToolRearFixed = false;
        _config.Tool.IsToolFrontFixed = false;
        _config.Tool.TrailingHitchLength = 3;   // the model's working centre 3 m behind the pin
        _config.Tool.TrailingToolToPivotLength = 0;
        _config.Tool.IsWorkSwitchActiveLow = true;   // the board's W1, closed to ground, is in work
        _config.Connections.ImplementGpsAntennaHeight = 0;   // no roll term: the antenna is where the implement is
        _config.Connections.ImplementGpsEnabled = true;
        _service.StatusTick();
        Assume.That(_service.View.Listening, Is.True, _service.View.Error);
    }

    private readonly long _arrivedBase = Environment.TickCount64 - 10_000_000;

    // One tenth of a second at 7.2 km/h north on x = 0: the tractor's fix, then the board's of the same instant with its
    // antenna on the implement's working centre, slipM right of the model's (+ east), and both put beside each other.
    private void Drive(LocalPlane plane, int tenths, double slipM, Func<GpsCycleResult, GpsCycleResult>? cycle = null,
        string work = "W1")
    {
        var fix = OnThePass(tenths);
        _service.OnCycle(cycle == null ? fix : cycle(fix));
        HearTheBoard(plane, tenths, slipM, work);
        _service.StatusTick();
    }

    // The tractor's fix of that tenth of a second: the pivot on x = 0, on pass 0 of the north line, driven A to B.
    private static GpsCycleResult OnThePass(int tenths)
    {
        double n = tenths * 0.2;   // the pivot
        return new GpsCycleResult
        {
            GpsValid = true, IsToolPositionReady = true, FixTimeCentiseconds = (10 * 3600 + 15 * 60) * 100 + tenths * 10,
            Easting = 0, Northing = n, Heading = 0, Speed = 2, FixQuality = 4,
            HitchEasting = 0, HitchNorthing = n - 2, ToolEasting = 0, ToolNorthing = n - 5, ToolHeadingRadians = 0,
            Guidance = new GuidanceSnapshot { HasGuidance = true, ActiveTrack = NorthLine, HowManyPathsAway = 0, IsHeadingSameWay = true },
        };
    }

    // The board's fix of that tenth of a second, its antenna slipM right of the model's working centre.
    private void HearTheBoard(LocalPlane plane, int tenths, double slipM, string work = "W1", long? arrived = null)
    {
        double n = tenths * 0.2;
        var at = plane.ConvertGeoCoordToWgs84(new GeoCoord(n - 5, slipM));
        double secs = 15 * 60 + tenths / 10.0;
        int min = (int)(secs / 60);
        double sec = secs - min * 60, lat = at.Latitude, lon = -at.Longitude;
        string body = string.Create(CultureInfo.InvariantCulture,
            $"PAOGI,10{min:00}{sec:00.00},{(int)lat:00}{(lat - (int)lat) * 60:00.0000000},N,{(int)lon:000}{(lon - (int)lon) * 60:00.0000000},W,4,30,0.5,85.1,0.8,7.2,0.0,0.0,0.0,0,{work}");
        byte sum = 0;
        foreach (char ch in body) sum ^= (byte)ch;
        _service.Hear(Encoding.ASCII.GetBytes("$" + body + "*" + sum.ToString("X2", CultureInfo.InvariantCulture) + "\r\n"),
            arrived ?? _arrivedBase + tenths * 100L);   // 10 a second, as a board sends them (more than 50 are refused)
    }

    // The tractor fixes kept were made with the last tool profile's model of the implement: another profile in use
    // forgets them, so the next implement fix is not put beside the last implement's model.
    [Test]
    public void Another_tool_profile_forgets_the_tractor_fixes_kept_for_pairing()
    {
        ADrillOnAPass();
        var plane = PlaneAtTheAntenna();
        _service.SetLocalPlane(plane);
        for (int t = 0; t < 20; t++) Drive(plane, t, slipM: -0.08);
        Assume.That(_service.View.HasPose, Is.True, _service.View.Why);

        _config.ActiveToolProfileName = "Another trailed implement";
        _service.StatusTick();
        HearTheBoard(plane, 20, slipM: -0.08, arrived: Environment.TickCount64 - 1000);   // heard a second ago: not silent, its half second for a tractor fix over
        _service.StatusTick();
        Assert.That(_service.View.Why, Is.EqualTo("no_tractor_fix"), "no tractor fix of the last implement's kept");
    }

#if DEBUG
    [Test]
    public void A_call_from_another_thread_than_the_host_loop_fails_in_debug_builds()
    {
        var offLoop = Substitute.For<IUiDispatcher>();
        offLoop.CheckAccess().Returns(false);
        using var service = new ImplementGpsService(_config, offLoop,
            new ManualUiTimerFactory(), NullLogger<ImplementGpsService>.Instance);

        Assert.Throws<InvalidOperationException>(() => service.StatusTick());
        Assert.Throws<InvalidOperationException>(() => service.SetLocalPlane(null));
        Assert.Throws<InvalidOperationException>(() => service.OnCycle(new GpsCycleResult()));
        Assert.Throws<InvalidOperationException>(() => service.WorkSwitchHigh(_config.Tool));
        Assert.Throws<InvalidOperationException>(() => service.RecentCsv());
        Assert.DoesNotThrow(() => { _ = service.View; }, "the view is read from any thread");
        Assert.DoesNotThrow(() => service.Stop(), "and the stop may come from any thread");
    }
#endif

    // Phase 10's field trials judge a day by its file: how it was steered, and why AutoSteer went off whatever took it off.
    [Test]
    public void The_days_file_says_how_the_implement_was_steered_and_why_AutoSteer_went_off_once()
    {
        _config.Tool.IsToolTrailing = true;
        _config.Tool.IsToolTBT = false;
        _config.Tool.IsToolRearFixed = false;
        _config.Tool.IsToolFrontFixed = false;
        var link = new ImplementSteerLink();
        _service.SteerLink = link;
        link.Settings = link.Settings with { On = true };
        link.View = ImplementSteerView.Off with { On = true, Steering = true, MeasuredErrorM = 0.021, PredictedErrorM = -0.03 };
        _config.Connections.ImplementGpsEnabled = true;
        _service.StatusTick();
        Assume.That(_service.View.Listening, Is.True, _service.View.Error);
        _service.SetLocalPlane(PlaneAtTheAntenna());

        _service.OnCycle(TractorFix(0));
        BoardFix(0);
        _service.StatusTick();
        _service.Told("Toast: AutoSteer off: implement fix lost");
        _service.OnCycle(TractorFix(1) with { AutoSteerDisengagedThisCycle = true, DisengageReason = "Implement fix lost" });
        link.View = ImplementSteerView.Off with { On = true };
        BoardFix(1);
        _service.StatusTick();
        _service.OnCycle(TractorFix(2));
        link.Settings = link.Settings with { On = false };
        BoardFix(2);
        _service.StatusTick();

        var lines = _service.RecentCsv()!.TrimEnd('\n').Split('\n');
        var cols = ImplementGpsLog.Header.Split(',');
        string V(int row, string name) => lines[row].Split(',')[Array.IndexOf(cols, name)];
        Assert.Multiple(() =>
        {
            Assert.That(lines, Has.Length.EqualTo(4));
            Assert.That(V(1, "impl_steer"), Is.EqualTo("steering"));
            Assert.That(V(1, "impl_steer_est_cm"), Is.EqualTo("2.1"));
            Assert.That(V(1, "autosteer_off"), Is.Empty);
            Assert.That(V(2, "impl_steer"), Is.EqualTo("on"));
            Assert.That(V(2, "autosteer_off"), Is.EqualTo("Implement fix lost"), "the first row after");
            Assert.That(V(2, "told"), Is.EqualTo("Toast: AutoSteer off: implement fix lost"));
            Assert.That(V(3, "impl_steer"), Is.EqualTo("off"), "the setting off: tractor-only");
            Assert.That(V(3, "autosteer_off"), Is.Empty, "once");
            Assert.That(V(3, "told"), Is.Empty, "once");
            Assert.That(V(3, "profiles"), Is.EqualTo(_config.ActiveVehicleProfileName + "+" + _config.ActiveToolProfileName));
        });
    }
}
