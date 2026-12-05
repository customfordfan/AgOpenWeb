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

    // ---- The line moved so the implement works on the pass (ImplementLineShift) ----

    private static readonly Models.Track.Track NorthLine = new()
    {
        Name = "AB", Type = Models.Track.TrackType.ABLine,
        Points = [new Vec3(0, -500, 0), new Vec3(0, 500, 0)],
    };

    private List<double> _pushed = null!;
    private List<(Models.Track.Track? Track, int Pass, bool SameWay)> _pushedFor = null!;   // the pass each was pushed for

    // A trailed drill heard on its own GPS, the tractor on pass 0 of a north line, the work switch closed to ground.
    private void ADrillOnAPass(bool steer)
    {
        _config.Tool.IsToolTrailing = true;
        _config.Tool.IsToolTBT = false;
        _config.Tool.IsToolRearFixed = false;
        _config.Tool.IsToolFrontFixed = false;
        _config.Tool.TrailingHitchLength = 3;   // the model's working centre 3 m behind the pin
        _config.Tool.TrailingToolToPivotLength = 0;
        _config.Tool.IsWorkSwitchActiveLow = true;   // the board's W1, closed to ground, is in work
        _config.Connections.ImplementGpsAntennaHeight = 0;   // no roll term: the antenna is where the implement is
        _config.Connections.ImplementGpsSteer = steer;
        _config.Connections.ImplementGpsEnabled = true;
        _service.StatusTick();
        Assume.That(_service.View.Listening, Is.True, _service.View.Error);
        _pushed = new List<double>();
        _pushedFor = new List<(Models.Track.Track?, int, bool)>();
        _service.LineShiftChanged += (shift, track, pass, sameWay) =>
        {
            _pushed.Add(shift);
            _pushedFor.Add((track, pass, sameWay));
        };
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
    private void HearTheBoard(LocalPlane plane, int tenths, double slipM, string work = "W1")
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
            _arrivedBase + tenths * 100L);   // 10 a second, as a board sends them (more than 50 are refused)
    }

    [Test]
    public void A_drill_sliding_left_moves_the_tractors_line_right_with_the_option_on()
    {
        ADrillOnAPass(steer: true);
        var plane = PlaneAtTheAntenna();
        _service.SetLocalPlane(plane);

        for (int t = 0; t < 200; t++) Drive(plane, t, slipM: -0.08);   // 40 m

        Assert.Multiple(() =>
        {
            Assert.That(_service.View.SteerOn, Is.True);
            Assert.That(_service.View.LineMeasuring, Is.True);
            Assert.That(_service.View.LineWouldM, Is.EqualTo(0.08).Within(0.005));
            Assert.That(_service.View.LineShiftM, Is.EqualTo(0.08).Within(0.005));
            Assert.That(_pushed[^1], Is.EqualTo(0.08).Within(0.005), "the pipeline is told");
            Assert.That(_pushedFor[^1], Is.EqualTo((NorthLine, 0, true)),
                "and which pass it is for: the line, its pass and the way along it the slip was measured on");
            Assert.That(_pushed.Zip(_pushed.Skip(1), (a, b) => Math.Abs(b - a)).Max(), Is.LessThanOrEqualTo(0.02 * 0.2 + 1e-9),
                "never faster than 2 cm a metre");
        });

        // the U-turn: the slip is on the other side once driven back, so the line goes back to its pass
        for (int t = 200; t < 205; t++)
            Drive(plane, t, slipM: -0.08, cycle: f => f with { YouTurn = new YouTurnSnapshot { IsExecuting = true } });
        Assert.That(_pushed[^1], Is.EqualTo(0.06).Within(0.005), "eased back 2 cm in the first metre of the turn");
        Assert.That(_service.View.LineMeasuring, Is.False);

        // the implement's GPS switched off with AutoSteer on: the line eases back to its pass as the tractor drives,
        // never moved at once
        _config.Connections.ImplementGpsEnabled = false;
        _service.StatusTick();
        Assume.That(_service.View.Listening, Is.False);
        Assert.That(_pushed[^1], Is.EqualTo(0.06).Within(0.005), "not moved by switching off");
        Drive(plane, 205, slipM: double.NaN);
        Assert.That(_pushed[^1], Is.EqualTo(0.056).Within(0.005), "2 cm a metre");
        for (int t = 206; t < 240; t++) Drive(plane, t, slipM: double.NaN);
        Assert.That(_pushed[^1], Is.EqualTo(0), "back on its pass");
        Assert.That(_pushed.Zip(_pushed.Skip(1), (a, b) => Math.Abs(b - a)).Max(), Is.LessThanOrEqualTo(0.02 * 0.2 + 1e-9),
            "never faster than 2 cm a metre, switching off too");
    }

    [Test]
    public void The_last_passs_slip_is_not_taken_for_the_next_one()
    {
        ADrillOnAPass(steer: true);
        var plane = PlaneAtTheAntenna();
        _service.SetLocalPlane(plane);
        for (int t = 0; t < 200; t++) Drive(plane, t, slipM: -0.08);
        Assume.That(_service.View.LineShiftM, Is.EqualTo(0.08).Within(0.005));

        // moved a pass over: the board's last fix, paired with the tractor's on pass 0, was drained after it
        Func<GpsCycleResult, GpsCycleResult> nextPass = f => f with { Guidance = f.Guidance! with { HowManyPathsAway = 1 } };
        Drive(plane, 200, slipM: -0.08, cycle: nextPass);
        Assert.Multiple(() =>
        {
            Assert.That(_service.View.LineShiftM, Is.EqualTo(0), "the last pass's shift is not this one's");
            Assert.That(_service.View.LineMeasuring, Is.False, "nor is its slip this pass's first measure");
            Assert.That(_service.View.LineWouldM, Is.EqualTo(0));
        });

        Drive(plane, 201, slipM: -0.08, cycle: nextPass);
        Assert.That(_service.View.LineMeasuring, Is.True, "measured again from this pass's own fixes");
    }

    [Test]
    public void A_tool_that_is_not_trailing_forgets_the_shift_so_a_trailing_one_again_starts_from_nothing()
    {
        ADrillOnAPass(steer: true);
        var plane = PlaneAtTheAntenna();
        _service.SetLocalPlane(plane);
        for (int t = 0; t < 200; t++) Drive(plane, t, slipM: -0.08);
        Assume.That(_pushed[^1], Is.EqualTo(0.08).Within(0.005));

        // another tool profile, standing: a fixed sprayer
        _config.Tool.IsToolTrailing = false;
        _config.Tool.IsToolRearFixed = true;
        _service.StatusTick();
        Assert.Multiple(() =>
        {
            Assert.That(_pushed[^1], Is.EqualTo(0), "no line moved for a fixed tool");
            Assert.That(_service.View.LineWouldM, Is.EqualTo(0));
        });

        // and the drill again, still standing: nothing of the old shift comes back
        _config.Tool.IsToolRearFixed = false;
        _config.Tool.IsToolTrailing = true;
        _service.StatusTick();
        Assert.That(_pushed[^1], Is.EqualTo(0));
        Drive(plane, 200, slipM: -0.08);
        Assert.That(_pushed[^1], Is.EqualTo(0), "nor a slip drained before the sprayer was chosen: measured afresh");
        Drive(plane, 201, slipM: -0.08);
        Assert.That(_pushed[^1], Is.EqualTo(0.004).Within(0.0005), "from 0 at 2 cm a metre");
    }

    // The GPS cycle steers another pass before this service has that cycle's result, so the shift is told with its
    // pass and the cycle moves no other pass's line (Sourcery on fork #524).
    [Test]
    public void Every_shift_is_told_with_the_pass_it_was_measured_on_and_another_pass_gets_none()
    {
        ADrillOnAPass(steer: true);
        var plane = PlaneAtTheAntenna();
        _service.SetLocalPlane(plane);
        for (int t = 0; t < 200; t++) Drive(plane, t, slipM: -0.08);
        Assume.That(_pushed[^1], Is.EqualTo(0.08).Within(0.005));
        Assert.That(_pushedFor, Is.All.EqualTo((NorthLine, 0, true)), "every step of the shift names pass 0, A to B");

        // in the U-turn the shift eases, still the last pass's: the turn itself is not moved, and neither would
        // another pass's line be
        for (int t = 200; t < 205; t++)
            Drive(plane, t, slipM: -0.08, cycle: f => f with { YouTurn = new YouTurnSnapshot { IsExecuting = true } });
        Assert.That(_pushed[^1], Is.GreaterThan(0.05));
        Assert.That(_pushedFor[^1], Is.EqualTo((NorthLine, 0, true)));

        // landed on the next pass, driven the other way: no shift, and no pass named with none
        Drive(plane, 205, slipM: -0.08,
            cycle: f => f with { Guidance = f.Guidance! with { HowManyPathsAway = 1, IsHeadingSameWay = false } });
        Assert.That(_pushed[^1], Is.EqualTo(0));
        Assert.That(_pushedFor[^1].Track, Is.Null);

        // measured on that pass, its shift names that pass
        for (int t = 206; t < 260; t++)
            Drive(plane, t, slipM: -0.08,
                cycle: f => f with { Guidance = f.Guidance! with { HowManyPathsAway = 1, IsHeadingSameWay = false } });
        Assert.That(_pushed[^1], Is.GreaterThan(0.05));
        Assert.That(_pushedFor[^1], Is.EqualTo((NorthLine, 1, false)));
    }

    // With the listener off and no line moved the shift was not stepped, so the place its next step is measured from
    // stayed where the listener stopped (Sourcery on fork #524).
    [Test]
    public void Switched_off_and_on_again_a_few_metres_on_the_first_slip_heard_moves_the_line_one_fixs_worth()
    {
        ADrillOnAPass(steer: true);
        var plane = PlaneAtTheAntenna();
        _service.SetLocalPlane(plane);
        // 20 m with the drill lifted: nothing measured, no line moved
        for (int t = 0; t < 100; t++) Drive(plane, t, slipM: -0.08, work: "W0");
        Assume.That(_service.View.LineShiftM, Is.EqualTo(0));
        Assume.That(_service.View.LineWouldM, Is.EqualTo(0));

        // switched off for 4 m of driving
        _config.Connections.ImplementGpsEnabled = false;
        _service.StatusTick();
        Assume.That(_service.View.Listening, Is.False);
        for (int t = 100; t < 120; t++) _service.OnCycle(OnThePass(t));

        // on again with the drill lowered, and the board's fix is heard before the tractor's of the same instant, 8 cm left
        _config.Connections.ImplementGpsEnabled = true;
        _service.StatusTick();
        Assume.That(_service.View.Listening, Is.True, _service.View.Error);
        HearTheBoard(plane, 120, slipM: -0.08);
        _service.OnCycle(OnThePass(120));
        _service.StatusTick();

        Assert.Multiple(() =>
        {
            Assert.That(_service.View.LineMeasuring, Is.True, "the slip was taken");
            Assert.That(_service.View.LineWouldM, Is.GreaterThan(0).And.LessThanOrEqualTo(0.02 * 0.2 + 1e-9),
                "one fix of 0.2 m at 2 cm a metre, not the 4 m driven with the listener off in one step");
            Assert.That(_service.View.LineShiftM, Is.GreaterThan(0).And.LessThanOrEqualTo(0.02 * 0.2 + 1e-9));
            Assert.That(_pushed.Max(), Is.LessThanOrEqualTo(0.02 * 0.2 + 1e-9), "the cycle is told no more");
        });
    }

    // Two trailed implements slide differently: the second one starts from nothing (Sourcery on fork #524).
    [Test]
    public void Another_trailed_implement_starts_from_nothing()
    {
        ADrillOnAPass(steer: true);
        var plane = PlaneAtTheAntenna();
        _service.SetLocalPlane(plane);
        for (int t = 0; t < 200; t++) Drive(plane, t, slipM: -0.08);
        Assume.That(_pushed[^1], Is.EqualTo(0.08).Within(0.005));

        // another tool profile loaded, a trailed implement too, with the tractor on the same pass
        _config.ActiveToolProfileName = "Another trailed implement";
        Drive(plane, 200, slipM: 0.02);
        Assert.Multiple(() =>
        {
            Assert.That(_pushed[^1], Is.EqualTo(0), "the first implement's shift is not this one's");
            Assert.That(_service.View.LineShiftM, Is.EqualTo(0));
            Assert.That(_service.View.LineWouldM, Is.EqualTo(0));
        });

        // its own slip, 2 cm right, is measured from its own fixes only: the first one's 8 cm left are not in the window
        for (int t = 201; t < 260; t++) Drive(plane, t, slipM: 0.02);
        Assert.Multiple(() =>
        {
            Assert.That(_service.View.LineMeasuring, Is.True);
            Assert.That(_service.View.LineWouldM, Is.EqualTo(-0.02).Within(0.005), "2 cm left, from this implement's slips");
            Assert.That(_pushed.Skip(_pushed.LastIndexOf(0)).Max(), Is.LessThanOrEqualTo(1e-9),
                "never moved right again, as the first implement's slips would have it");
        });
    }

    // The same profile seen on the 5 Hz look, with no tractor fix coming.
    [Test]
    public void Another_trailed_implement_loaded_while_standing_is_seen_on_the_look()
    {
        ADrillOnAPass(steer: true);
        var plane = PlaneAtTheAntenna();
        _service.SetLocalPlane(plane);
        for (int t = 0; t < 200; t++) Drive(plane, t, slipM: -0.08);
        Assume.That(_pushed[^1], Is.EqualTo(0.08).Within(0.005));

        _config.ActiveToolProfileName = "Another trailed implement";
        _service.StatusTick();
        Assert.That(_pushed[^1], Is.EqualTo(0));
        Assert.That(_service.View.LineWouldM, Is.EqualTo(0));
    }

    [Test]
    public void With_the_option_off_the_line_is_not_moved_and_the_file_says_what_it_would_have_done()
    {
        ADrillOnAPass(steer: false);
        var plane = PlaneAtTheAntenna();
        _service.SetLocalPlane(plane);

        for (int t = 0; t < 200; t++) Drive(plane, t, slipM: -0.08);
        _service.Stop();   // the file flushed and closed

        Assert.Multiple(() =>
        {
            Assert.That(_pushed, Is.Empty, "the pipeline is never told to move the line");
            Assert.That(_service.View.LineShiftM, Is.EqualTo(0));
        });
        string file = Directory.GetFiles(_dataRoot, "ImplementGps_*.csv", SearchOption.AllDirectories).Single();
        string[] lines = File.ReadAllLines(file);
        string[] header = lines[0].Split(',');
        int would = Array.IndexOf(header, "line_would_cm"), shift = Array.IndexOf(header, "line_shift_cm"),
            across = Array.IndexOf(header, "across_cm");
        string[] last = lines[^1].Split(',');
        Assert.Multiple(() =>
        {
            Assert.That(double.Parse(last[across], CultureInfo.InvariantCulture), Is.EqualTo(-8).Within(0.5), "the drill measured 8 cm left");
            Assert.That(double.Parse(last[would], CultureInfo.InvariantCulture), Is.EqualTo(8).Within(0.5), "the line would go 8 cm right");
            Assert.That(last[shift], Is.EqualTo("0.0"), "and is not moved");
        });
    }

    [Test]
    public void A_drill_lifted_by_its_WORK_input_measures_nothing()
    {
        ADrillOnAPass(steer: true);
        var plane = PlaneAtTheAntenna();
        _service.SetLocalPlane(plane);

        for (int t = 0; t < 200; t++) Drive(plane, t, slipM: -0.08, work: "W0");

        Assert.Multiple(() =>
        {
            Assert.That(_service.View.HasPose, Is.True, _service.View.Why);
            Assert.That(_service.View.LineMeasuring, Is.False);
            Assert.That(_service.View.LineWouldM, Is.EqualTo(0));
            Assert.That(_pushed, Is.Empty);
        });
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
}
