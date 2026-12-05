// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using System.Collections.Generic;
using System.Threading;
using System.Threading.Tasks;
using AgOpenWeb.Models;
using AgOpenWeb.Models.Base;
using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Models.State;
using VehicleState = AgOpenWeb.Models.State.VehicleState;
using AgOpenWeb.Models.Timing;
using AgOpenWeb.Services.Interfaces;
using AgOpenWeb.Services.Threading;
using Microsoft.Extensions.Logging;

namespace AgOpenWeb.Services.Fields;

/// <summary>
/// How much of the field is still to paint and how long it will take (fork only): the field data card's
/// Remaining, Pace and Time left, the status bar's Done and Left, and the field card's <i>Unpainted in an area</i>.
/// <list type="bullet">
/// <item>The ground still to paint is counted on the coverage map inside the field's boundary, less its
/// obstacles (<see cref="ICoverageMapService.MeasureCoverage"/>), every <see cref="CountEverySeconds"/> s off the
/// host loop. The status bar's "Left" was the headland's area less every pass painted (headland passes, overlap and
/// paint outside the fence too), which went below 0: "Done 11.26 ha Left -14%" on Tapada da Casa (simulator,
/// 23 Nov 2026).</item>
/// <item>The time left is that ground at the job's own pace (<see cref="JobPace"/>, sampled every second), not at
/// the instant speed times the width, which jumped with every change of speed. The job keeps its pace
/// (<see cref="Models.Job.Job.WorkSeconds"/>, <see cref="Models.Job.Job.WorkPaintedSqM"/>), so a job opened again
/// goes on at its own pace.</item>
/// <item>An area selected on the map (<see cref="SetAreaSelection"/>) is counted with the field: its ground inside
/// the field, how much of that is still to paint and the time to paint it.</item>
/// <item>The field card's Work time and Sections on are the job's own too: the pace's seconds of work, and the
/// seconds with at least one section on (<see cref="ISectionControlService.IsAnySectionOn"/> at each sample), both
/// kept in the job (<see cref="Models.Job.Job.SectionsOnSeconds"/>). A tester asked for the time spent working
/// (5 Dec 2026).</item>
/// </list>
///
/// <para>A service of its own (it was the view model's part <c>MainViewModel.FieldProgress.cs</c> until the rules of
/// the MainViewModel refactor came to the fork). Registered in <c>BackendServices</c> and given the three parts of the
/// application's state it reads, not the whole state (a service takes none, <c>ThreadingModelTests</c>): the field's
/// boundary (<see cref="FieldState"/>), the tractor's speed and place (<see cref="VehicleState"/>) and the area
/// selected (<see cref="FieldToolsState"/>, which the Scene draws). The view model keeps one field and two lines: its
/// field session's open step calls <see cref="Open"/> once the coverage is loaded, its close step <see cref="Close"/>
/// with the autosave. <c>RemoteServerWiring</c> takes the service from the container for the field card's numbers and
/// for <c>area.select</c> / <c>area.clear</c>; <c>WebBackend.StopServices</c> calls <see cref="Stop"/>.</para>
///
/// <para><b>Thread.</b> The host loop owns its state: <see cref="Open"/>, <see cref="Close"/>,
/// <see cref="SetAreaSelection"/> and its 1 s timer (<see cref="Tick"/>) run there, and debug and test builds fail a
/// call from another thread (<see cref="OwnerThread"/>). The count itself runs on a worker task, one at a time; it
/// writes the five numbers below with <see cref="Volatile"/> and drops its result when the field was opened or closed
/// meanwhile (a generation number) or the selection changed. The numbers (<see cref="FieldInsideSqM"/> and the rest)
/// are read by the web server's threads for the Status frame: each is one double, read whole, the job's pace and its
/// two times too (the host loop writes them after each sample; <see cref="JobPace"/> itself is the host loop's alone).
/// <see cref="Stop"/> may come from any thread: it only stops the timer.</para>
/// </summary>
public sealed class FieldProgressService
{
    /// <summary>The field is counted every this many seconds.</summary>
    public const int CountEverySeconds = 3;

    /// <summary>The tractor counts as on the field within this distance of its outer boundary (a turn can take the
    /// pivot a little out).</summary>
    public const double PaceFieldReachM = 30;

    /// <summary>A selection has at most this many corners (one tapped on the map has a few dozen).</summary>
    public const int MaxSelectionCorners = 1000;

    /// <summary>Faster than this the instant rate (speed times the width) stands in for a pace the job doesn't have
    /// yet (AgOpenGPS: no estimate below 2 km/h).</summary>
    private const double InstantRateMinMps = 2 / 3.6;

    private readonly ICoverageMapService _coverage;
    private readonly IJobService _jobs;
    private readonly ISectionControlService _sections;
    private readonly ConfigurationStore _config;
    private readonly FieldState _field;
    private readonly VehicleState _vehicle;
    private readonly FieldToolsState _tools;
    private readonly IUiDispatcher _dispatcher;
    private readonly IUiTimerFactory _timers;
    private readonly ILogger<FieldProgressService> _logger;

    private readonly JobPace _jobPace = new();
    private IUiTimer? _timer;
    private bool _open;                 // a field is open with its coverage loaded
    private int _ticks;
    private int _countInFlight;         // 1 while a count runs (Interlocked)
    private int _generation;            // a count started before the last Open/Close is dropped
    private bool _countPending;
    private double _fieldInsideSqM = double.NaN;
    private double _fieldPaintedSqM = double.NaN;
    private double _selectionInsideSqM = double.NaN;
    private double _selectionPaintedSqM = double.NaN;
    private double _paceSqMPerSecond = double.NaN; // the job's pace after its last sample, for the other threads
    private double _workSeconds = double.NaN;       // and its work time and time with a section on
    private double _sectionsOnSeconds = double.NaN;
    private double _lastTimeScale = 1;  // the motion clock's rate at the last tick (the simulator's time-lapse)

    public FieldProgressService(
        ICoverageMapService coverage,
        IJobService jobs,
        ISectionControlService sections,
        ConfigurationStore config,
        FieldState field,
        VehicleState vehicle,
        FieldToolsState tools,
        IUiDispatcher dispatcher,
        IUiTimerFactory timers,
        ILogger<FieldProgressService> logger)
    {
        _coverage = coverage;
        _jobs = jobs;
        _sections = sections;
        _config = config;
        _field = field;
        _vehicle = vehicle;
        _tools = tools;
        _dispatcher = dispatcher;
        _timers = timers;
        _logger = logger;
    }

    /// <summary>Ground inside the field (boundary less obstacles) at the last count, m²; NaN before the first count
    /// and with no boundary.</summary>
    public double FieldInsideSqM => Volatile.Read(ref _fieldInsideSqM);

    /// <summary>Of that, the ground painted, m².</summary>
    public double FieldPaintedSqM => Volatile.Read(ref _fieldPaintedSqM);

    /// <summary>The ground inside the field still to paint, m²; NaN when not counted.</summary>
    public double FieldUnpaintedSqM => Unpainted(FieldInsideSqM, FieldPaintedSqM);

    /// <summary>The area selected on the map: its ground inside the field (less the obstacles), m²; NaN with no
    /// selection or before its first count.</summary>
    public double SelectionInsideSqM => Volatile.Read(ref _selectionInsideSqM);

    /// <summary>Of that, the ground still to paint, m².</summary>
    public double SelectionUnpaintedSqM => Unpainted(SelectionInsideSqM, Volatile.Read(ref _selectionPaintedSqM));

    /// <summary>The job's pace, ha/hr; NaN until it has <see cref="JobPace.MinWorkSeconds"/> of work.</summary>
    public double JobPaceHaPerHour => Volatile.Read(ref _paceSqMPerSecond) * 3600 / 10000;

    /// <summary>The job's time of work so far, seconds (moving on or near the field, turns included: the pace's own
    /// hours); NaN with no field open.</summary>
    public double JobWorkSeconds => Volatile.Read(ref _workSeconds);

    /// <summary>The job's time with at least one section on so far, seconds; NaN with no field open.</summary>
    public double JobSectionsOnSeconds => Volatile.Read(ref _sectionsOnSeconds);

    /// <summary>The time to paint what is left of the field, seconds: at the job's pace, or before it has one at the
    /// speed times the whole implement; NaN with no boundary or nothing to go on.</summary>
    public double FieldTimeLeftSeconds =>
        JobPace.TimeLeftSeconds(FieldUnpaintedSqM, Volatile.Read(ref _paceSqMPerSecond), InstantSqMPerSecond());

    /// <summary>The time to paint what is left of the selection, seconds, as <see cref="FieldTimeLeftSeconds"/>.</summary>
    public double SelectionTimeLeftSeconds =>
        JobPace.TimeLeftSeconds(SelectionUnpaintedSqM, Volatile.Read(ref _paceSqMPerSecond), InstantSqMPerSecond());

    private static double Unpainted(double inside, double painted) =>
        double.IsFinite(inside) && double.IsFinite(painted) ? Math.Max(0, inside - painted) : double.NaN;

    /// <summary>The speed times the whole implement, m²/s, above walking pace; else 0.</summary>
    private double InstantSqMPerSecond()
    {
        double speed = Math.Abs(_vehicle.Speed);
        return speed > InstantRateMinMps ? speed * Math.Max(0, _config.ActualToolWidth) : 0;
    }

    /// <summary>A field is open with its coverage loaded: start counting it and timing its job, which goes on from
    /// the pace it kept. The view model's field session calls it next to the coverage autosave.</summary>
    public void Open()
    {
        OwnerThread.Assert(_dispatcher, "Field progress");
        _jobPace.Start(_jobs.ActiveJob);
        PublishPace();
        _ticks = 0;
        _lastTimeScale = 1;
        _open = true;
        Forget();
        if (_timer != null) return;
        _timer = _timers.Create();
        _timer.Interval = TimeSpan.FromSeconds(1);
        _timer.Tick += OnTimerTick;
        _timer.Start();
    }

    /// <summary>The field closes: the timer stops and the numbers go back to unknown. Called where the coverage
    /// autosave stops.</summary>
    public void Close()
    {
        OwnerThread.Assert(_dispatcher, "Field progress");
        _open = false;
        StopTimer();
        Forget();
        _jobPace.Start(0, 0);
        Volatile.Write(ref _paceSqMPerSecond, double.NaN);
        Volatile.Write(ref _workSeconds, double.NaN);
        Volatile.Write(ref _sectionsOnSeconds, double.NaN);
    }

    /// <summary>The pace and the job's two times as the last sample left them, for the other threads.</summary>
    private void PublishPace()
    {
        Volatile.Write(ref _paceSqMPerSecond, _jobPace.PaceSqMPerSecond);
        Volatile.Write(ref _workSeconds, _jobPace.WorkSeconds);
        Volatile.Write(ref _sectionsOnSeconds, _jobPace.SectionsOnSeconds);
    }

    /// <summary>The backend stops (<c>WebBackend.StopServices</c>): the timer goes, and a tick already on its way
    /// does nothing. Any thread.</summary>
    public void Stop() => StopTimer();

    private void StopTimer()
    {
        var timer = Interlocked.Exchange(ref _timer, null);
        if (timer == null) return;
        timer.Stop();
        timer.Tick -= OnTimerTick;
    }

    /// <summary>The counts back to unknown and the selection cleared (another field, or none): a count still running
    /// is dropped.</summary>
    private void Forget()
    {
        Interlocked.Increment(ref _generation);
        _countPending = false;
        _tools.AreaSelection = null;
        Volatile.Write(ref _fieldInsideSqM, double.NaN);
        Volatile.Write(ref _fieldPaintedSqM, double.NaN);
        Volatile.Write(ref _selectionInsideSqM, double.NaN);
        Volatile.Write(ref _selectionPaintedSqM, double.NaN);
    }

    /// <summary>Select an area on the map (its corners, field metres, three to <see cref="MaxSelectionCorners"/>), or
    /// clear the selection (null, or fewer than three corners, or a corner not a number). It is counted at once, or as
    /// soon as the count running ends.</summary>
    public void SetAreaSelection(IReadOnlyList<Vec2>? corners)
    {
        OwnerThread.Assert(_dispatcher, "Field progress");
        Vec2[]? selection = null;
        if (corners != null && corners.Count >= 3 && corners.Count <= MaxSelectionCorners)
        {
            selection = new Vec2[corners.Count];
            for (int i = 0; i < selection.Length; i++)
            {
                var c = corners[i];
                if (!double.IsFinite(c.Easting) || !double.IsFinite(c.Northing)) { selection = null; break; }
                selection[i] = c;
            }
        }
        _tools.AreaSelection = selection;
        Volatile.Write(ref _selectionInsideSqM, double.NaN);
        Volatile.Write(ref _selectionPaintedSqM, double.NaN);
        if (selection != null && _open) StartCount();
    }

    private void OnTimerTick(object? sender, EventArgs e) => Tick();

    /// <summary>One second: a sample of the job's pace, and every <see cref="CountEverySeconds"/> a count of the
    /// field. Public so tests can drive it without the timer.</summary>
    public void Tick()
    {
        OwnerThread.Assert(_dispatcher, "Field progress");
        if (!_open || Volatile.Read(ref _timer) == null) return; // no field, or a tick on its way when the backend stopped
        // The motion clock runs ten times faster in the simulator's time-lapse: a tick is then ten seconds of work,
        // not a gap. The faster of its rate now and at the last tick, so the tick a change falls in counts too.
        double scale = MotionClock.Scale;
        SampleJobPace(MotionClock.GetTimestamp() / (double)Clock.Current.Frequency, Math.Max(scale, _lastTimeScale));
        _lastTimeScale = scale;
        bool due = _ticks++ % CountEverySeconds == 0;
        if (due || _countPending) StartCount();
    }

    /// <summary>The pace's sample at <paramref name="seconds"/> on the motion clock, which ran
    /// <paramref name="timeScale"/> times faster than real time since the last one; the job keeps what it has.</summary>
    public void SampleJobPace(double seconds, double timeScale = 1)
    {
        _jobPace.Sample(seconds, _coverage.ActualAreaCovered, IsWorking(), timeScale, _sections.IsAnySectionOn);
        PublishPace();
        if (_jobs.ActiveJob is { } job) _jobPace.CopyTo(job);
    }

    /// <summary>Moving, and on the field or near it (anywhere, with no boundary).</summary>
    private bool IsWorking()
    {
        if (Math.Abs(_vehicle.Speed) < JobPace.MovingMps) return false;
        var outer = _field.CurrentBoundary?.OuterBoundary;
        if (outer == null || !outer.IsValid) return true;
        double e = _vehicle.Easting, n = _vehicle.Northing;
        return outer.IsPointInside(e, n) || DistanceToRing(outer.Points, e, n) <= PaceFieldReachM;
    }

    private static double DistanceToRing(IReadOnlyList<BoundaryPoint> pts, double e, double n)
    {
        double best = double.PositiveInfinity;
        for (int i = 0; i < pts.Count; i++)
        {
            var a = pts[i];
            var b = pts[(i + 1) % pts.Count];
            double dx = b.Easting - a.Easting, dy = b.Northing - a.Northing, len2 = dx * dx + dy * dy;
            double t = len2 > 0 ? Math.Clamp(((e - a.Easting) * dx + (n - a.Northing) * dy) / len2, 0, 1) : 0;
            double px = a.Easting + t * dx - e, py = a.Northing + t * dy - n;
            best = Math.Min(best, px * px + py * py);
        }
        return Math.Sqrt(best);
    }

    /// <summary>The field's rings as the count takes them: the outer boundary and every obstacle (each a hole:
    /// nothing is applied in one, drive-through or not); null with no boundary.</summary>
    public IReadOnlyList<IReadOnlyList<Vec2>>? FieldRings()
    {
        var b = _field.CurrentBoundary;
        if (b?.OuterBoundary == null || !b.OuterBoundary.IsValid) return null;
        var rings = new List<IReadOnlyList<Vec2>> { RingOf(b.OuterBoundary.Points) };
        foreach (var inner in b.InnerBoundaries)
            if (inner.IsValid) rings.Add(RingOf(inner.Points));
        return rings;
    }

    private static Vec2[] RingOf(List<BoundaryPoint> pts)
    {
        var ring = new Vec2[pts.Count];
        for (int i = 0; i < ring.Length; i++) ring[i] = new Vec2(pts[i].Easting, pts[i].Northing);
        return ring;
    }

    /// <summary>Count the field and the selection on a worker thread (one count at a time; asked for while one runs,
    /// the next tick starts it); a result is dropped when the field closed or opened again meanwhile, and the
    /// selection's when it changed.</summary>
    private void StartCount()
    {
        var rings = FieldRings();
        var selection = _tools.AreaSelection;
        if (rings == null)
        {
            Volatile.Write(ref _fieldInsideSqM, double.NaN);
            Volatile.Write(ref _fieldPaintedSqM, double.NaN);
            if (selection == null) return;
        }
        if (Interlocked.CompareExchange(ref _countInFlight, 1, 0) != 0) { _countPending = true; return; }
        _countPending = false;
        int generation = Volatile.Read(ref _generation);
        _ = Task.Run(() =>
        {
            try { Count(rings, selection, generation); }
            catch (Exception ex)
            {
                _logger.LogWarning(ex, "[Field] Counting the ground left to paint failed");
            }
            finally
            {
                Interlocked.Exchange(ref _countInFlight, 0);
            }
        });
    }

    /// <summary>The count itself: the field (when it has a boundary), then the selection kept to it.</summary>
    private void Count(IReadOnlyList<IReadOnlyList<Vec2>>? rings, IReadOnlyList<Vec2>? selection, int generation)
    {
        if (rings != null)
        {
            var (inside, painted) = _coverage.MeasureCoverage(rings);
            if (generation != Volatile.Read(ref _generation)) return;
            Volatile.Write(ref _fieldInsideSqM, inside);
            Volatile.Write(ref _fieldPaintedSqM, painted);
        }
        if (selection == null) return;
        var (selInside, selPainted) = _coverage.MeasureCoverage(new[] { selection }, rings);
        if (generation != Volatile.Read(ref _generation)
            || !ReferenceEquals(selection, _tools.AreaSelection)) return;
        Volatile.Write(ref _selectionInsideSqM, selInside);
        Volatile.Write(ref _selectionPaintedSqM, selPainted);
    }

    /// <summary>Count the field and the selection now, on this thread (tests).</summary>
    public void CountNow() => Count(FieldRings(), _tools.AreaSelection, Volatile.Read(ref _generation));
}
