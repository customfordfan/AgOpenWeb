// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using AgOpenWeb.Models.Job;

namespace AgOpenWeb.Services.Fields;

/// <summary>
/// The pace of a job: the ground painted for each hour of work, so the time left is the ground still to paint
/// at the pace the job has gone so far, turns and the headland included. The instant speed times the width
/// (AgOpenGPS's time left) jumped with every change of speed on a slope and was ∞ in every turn and stop.
/// Work is time with the tractor moving (above <see cref="MovingMps"/>) on or near the field; a stop (a refill,
/// a word with someone) or a trip off the field is not counted, nor is ground painted then. Kept in the job
/// (<see cref="AgOpenWeb.Models.Job.Job.WorkSeconds"/>), so a job opened again goes on at its own pace. The time
/// with a section on is kept beside it (<see cref="SectionsOnSeconds"/>): the field card shows both. Fork only.
/// </summary>
public sealed class JobPace
{
    /// <summary>Slower than this (about 1 km/h) the tractor is standing, not working.</summary>
    public const double MovingMps = 0.3;

    /// <summary>A longer step between samples is a gap (the host held up, a tablet asleep): not counted. Real
    /// seconds: in the simulator's time-lapse a real second is ten seconds of work (<see cref="Sample"/>'s
    /// <c>realSeconds</c>).</summary>
    public const double MaxStepSeconds = 5;

    /// <summary>More ground than this per second between two samples is a job's coverage loading or
    /// another job's, not work: no implement paints 1000 m² a second (36 m at 100 km/h).</summary>
    public const double MaxPaintSqMPerSecond = 1000;

    /// <summary>The pace is used once the job has this much work behind it; before, the time left comes
    /// from the speed and the width, as before.</summary>
    public const double MinWorkSeconds = 120, MinPaintedSqM = 1000;

    private double _lastSeconds = double.NaN;
    private double _lastReal = double.NaN;
    private double _lastPainted = double.NaN;

    /// <summary>Seconds of work in the job.</summary>
    public double WorkSeconds { get; private set; }

    /// <summary>Ground painted while working, m² (painted once; overlap is not new ground).</summary>
    public double PaintedSqM { get; private set; }

    /// <summary>Seconds with at least one section on (applying) in the job. Counted wherever the tractor is and
    /// whether it moves or not (a section on is product going out), with the same gaps left out as the work.</summary>
    public double SectionsOnSeconds { get; private set; }

    /// <summary>Start on a job with what it had: the next sample is the first, so the job's coverage
    /// already on the map is not taken for work.</summary>
    public void Start(double workSeconds, double paintedSqM, double sectionsOnSeconds = 0)
    {
        WorkSeconds = PositiveOrZero(workSeconds);
        PaintedSqM = PositiveOrZero(paintedSqM);
        SectionsOnSeconds = PositiveOrZero(sectionsOnSeconds);
        _lastSeconds = double.NaN;
        _lastReal = double.NaN;
        _lastPainted = double.NaN;
    }

    /// <summary>Start on <paramref name="job"/> with what it has kept (none: from nothing). Its three numbers are
    /// taken as one (<see cref="Job.Work"/>).</summary>
    public void Start(Job? job)
    {
        var kept = job?.Work ?? JobWorkTotals.None;
        Start(kept.WorkSeconds, kept.WorkPaintedSqM, kept.SectionsOnSeconds);
    }

    /// <summary>What the job has done so far, into <paramref name="job"/> (saved with it): one object put in its
    /// place in one write, so the coverage autosave, which writes job.json from a worker thread, never saves the
    /// work time of one sample beside the painted ground or the section time of another (Sourcery on fork
    /// #568).</summary>
    public void CopyTo(Job job) => job.Work = new JobWorkTotals(WorkSeconds, PaintedSqM, SectionsOnSeconds);

    private static double PositiveOrZero(double v) => double.IsFinite(v) && v > 0 ? v : 0;

    /// <summary>One sample: the clock the work is timed on (s; the motion clock, which the simulator's time-lapse
    /// runs ten times faster), the ground painted on the map at least once (m²), and whether the tractor is working
    /// (moving on or near the field). <paramref name="realSeconds"/> is the real clock at the sample (left out or no
    /// number: the same clock): the work is the first clock's step, a gap is a step of the real one past
    /// <see cref="MaxStepSeconds"/>, whatever the first clock's rate was meanwhile. Held to the work's own clock, a
    /// sample at 10x was ten seconds, a gap, and the pace of a job driven at 10x never came; held to the faster of
    /// the rates at the two samples (the first fix), a real pause just after the 10x went off counted as work.
    /// <paramref name="sectionsOn"/> is whether at least one section is on: its time is counted moving or not, on
    /// the field or off it (<see cref="SectionsOnSeconds"/>), the same gaps left out.</summary>
    public void Sample(double seconds, double paintedSqM, bool working, double realSeconds = double.NaN, bool sectionsOn = false)
    {
        double dt = seconds - _lastSeconds, dA = paintedSqM - _lastPainted;
        double realDt = double.IsFinite(realSeconds) && double.IsFinite(_lastReal) ? realSeconds - _lastReal : dt;
        bool first = double.IsNaN(_lastSeconds);
        _lastSeconds = seconds;
        _lastReal = realSeconds;
        _lastPainted = paintedSqM;
        if (first) return;
        if (paintedSqM <= 0 && dA < 0)
        {
            // The applied area was deleted: the job starts again. Whoever deletes it also says so
            // (FieldProgressService.AppliedAreaDeleted: a job with nothing painted yet shows no fall here); this
            // is for a map emptied any other way.
            WorkSeconds = 0;
            PaintedSqM = 0;
            SectionsOnSeconds = 0;
            return;
        }
        if (!(dt > 0) || !(realDt <= MaxStepSeconds)) return;
        if (sectionsOn) SectionsOnSeconds += dt;
        if (!working) return;
        WorkSeconds += dt;
        if (dA > 0 && dA <= MaxPaintSqMPerSecond * dt) PaintedSqM += dA;
    }

    /// <summary>m² painted per second of work; NaN until the job has <see cref="MinWorkSeconds"/> and
    /// <see cref="MinPaintedSqM"/> behind it.</summary>
    public double PaceSqMPerSecond =>
        WorkSeconds >= MinWorkSeconds && PaintedSqM >= MinPaintedSqM ? PaintedSqM / WorkSeconds : double.NaN;

    /// <summary>The time to paint <paramref name="leftSqM"/>, seconds: at the job's pace, or before the job
    /// has one at <paramref name="instantSqMPerSecond"/> (the speed times the width; 0 or less when standing);
    /// NaN when neither is known.</summary>
    public double TimeLeftSeconds(double leftSqM, double instantSqMPerSecond) =>
        TimeLeftSeconds(leftSqM, PaceSqMPerSecond, instantSqMPerSecond);

    /// <summary>The same for a pace already read (<paramref name="paceSqMPerSecond"/>, NaN for none yet): what a
    /// thread that does not own the job's pace uses, with the one number it was given.</summary>
    public static double TimeLeftSeconds(double leftSqM, double paceSqMPerSecond, double instantSqMPerSecond)
    {
        if (!double.IsFinite(leftSqM)) return double.NaN;
        if (leftSqM <= 0) return 0;
        if (paceSqMPerSecond > 0) return leftSqM / paceSqMPerSecond;
        return instantSqMPerSecond > 0 ? leftSqM / instantSqMPerSecond : double.NaN;
    }
}
