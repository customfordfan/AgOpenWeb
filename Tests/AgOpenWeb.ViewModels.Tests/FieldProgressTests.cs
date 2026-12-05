// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using AgOpenWeb.Models;
using AgOpenWeb.Models.Base;
using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Models.Job;
using NSubstitute;

namespace AgOpenWeb.ViewModels.Tests;

/// <summary>
/// The field data card's Remaining and Time left, and the status bar's Done and Left (fork only): the ground
/// inside the field still to paint, from the coverage map, and the time to paint it at the job's pace
/// (<see cref="AgOpenWeb.Services.Fields.FieldProgressService"/>, the real service over the builder's coverage map
/// and job service, as the view model is given it). The job keeps its pace, so it goes on from there when opened
/// again; a trip off the field is not work. An area selected on the map is counted the same way, kept to the field.
/// The view model only tells it when a field's coverage is loaded and when the field closes.
/// The job keeps its work time and its time with a section on too, for the card's Work time and Sections on.
/// </summary>
[TestFixture]
[NonParallelizable] // ConfigurationStore is a singleton
public class FieldProgressTests
{
    private MainViewModelBuilder _b = null!;
    private MainViewModel _vm = null!;
    private AgOpenWeb.Services.Fields.FieldProgressService _p = null!;
    private Job _job = null!;
    private double _painted;

    [SetUp]
    public void SetUp()
    {
        ConfigurationStore.SetInstance(new ConfigurationStore());
        _b = new MainViewModelBuilder();
        _painted = 0; // one fixture for every test
        _job = new Job { TaskName = "Spray", WorkSeconds = 0, WorkPaintedSqM = 0 };
        _b.JobService.ActiveJob.Returns(_job);
        _b.CoverageMapService.ActualAreaCovered.Returns(_ => _painted);
        _vm = _b.Build();
        _p = _b.FieldProgress;
        _vm.State.Field.CurrentBoundary = new Boundary
        {
            OuterBoundary = Polygon(0, 200, 0, 500),
            InnerBoundaries = { Polygon(90, 110, 240, 260) },
        };
    }

    [TearDown]
    public void TearDown() => ConfigurationStore.SetInstance(new ConfigurationStore());

    private static BoundaryPolygon Polygon(double minE, double maxE, double minN, double maxN)
    {
        var p = new BoundaryPolygon();
        p.Points.Add(new BoundaryPoint(minE, minN, 0));
        p.Points.Add(new BoundaryPoint(maxE, minN, 0));
        p.Points.Add(new BoundaryPoint(maxE, maxN, 0));
        p.Points.Add(new BoundaryPoint(minE, maxN, 0));
        p.UpdateBounds();
        return p;
    }

    [Test]
    public void The_field_is_counted_as_its_boundary_and_its_obstacles()
    {
        IReadOnlyList<IReadOnlyList<Vec2>>? asked = null;
        _b.CoverageMapService.MeasureCoverage(Arg.Any<IReadOnlyList<IReadOnlyList<Vec2>>>(), null)
            .Returns(c => { asked = (IReadOnlyList<IReadOnlyList<Vec2>>)c[0]; return (99600.0, 30000.0); });

        _p.CountNow();

        Assert.Multiple(() =>
        {
            Assert.That(asked, Has.Count.EqualTo(2), "the outer boundary and the obstacle (a hole)");
            Assert.That(_p.FieldUnpaintedSqM, Is.EqualTo(69600));
            Assert.That(_p.FieldPaintedSqM, Is.EqualTo(30000));
        });
    }

    [Test]
    public void The_time_left_is_at_the_job_pace_once_it_has_one_and_the_job_keeps_it()
    {
        _b.CoverageMapService.MeasureCoverage(Arg.Any<IReadOnlyList<IReadOnlyList<Vec2>>>(), null).Returns((99600.0, 0.0));
        ConfigurationStore.Instance.NumSections = 1;
        ConfigurationStore.Instance.Tool.SetSectionWidth(0, 1200); // a 12 m boom
        _vm.State.Vehicle.Easting = 100; _vm.State.Vehicle.Northing = 100;
        _vm.State.Vehicle.Speed = 10 / 3.6;
        // Three minutes: 2 of them spraying at 10 km/h, 1 turning (10 x 12 m x 120 s / 3.6 = 4000 m²).
        double t = 1000;
        _p.SampleJobPace(t);
        for (int s = 0; s < 180; s++)
        {
            t += 1;
            if (s < 120) _painted += 12 * 10 / 3.6;
            _p.SampleJobPace(t);
        }
        _b.CoverageMapService.MeasureCoverage(Arg.Any<IReadOnlyList<IReadOnlyList<Vec2>>>(), null).Returns((99600.0, _painted));
        _p.CountNow();

        double pace = _painted / 180; // m² a second of work
        Assert.Multiple(() =>
        {
            Assert.That(_p.JobPaceHaPerHour, Is.EqualTo(pace * 0.36).Within(1e-9), "2/3 of the time painting: 8 ha/hr");
            Assert.That(_p.FieldTimeLeftSeconds, Is.EqualTo((99600 - _painted) / pace).Within(1e-6));
            Assert.That(_job.WorkSeconds, Is.EqualTo(180).Within(1e-9), "kept in the job (job.json)");
            Assert.That(_job.WorkPaintedSqM, Is.EqualTo(_painted).Within(1e-9));
        });

        // Standing (a refill): the time left stays what it was, not ∞.
        _vm.State.Vehicle.Speed = 0;
        double before = _p.FieldTimeLeftSeconds;
        for (int s = 0; s < 60; s++) { t += 1; _p.SampleJobPace(t); }
        Assert.That(_p.FieldTimeLeftSeconds, Is.EqualTo(before), "a stop is not work");
    }

    [Test]
    public void Driving_off_the_field_is_not_work()
    {
        _vm.State.Vehicle.Easting = 100; _vm.State.Vehicle.Northing = -200; // 200 m south of the fence
        _vm.State.Vehicle.Speed = 20 / 3.6;
        _p.SampleJobPace(0);
        for (int s = 1; s <= 60; s++) _p.SampleJobPace(s);

        Assert.That(_job.WorkSeconds, Is.Zero);

        _vm.State.Vehicle.Northing = -20; // a turn just outside: on the field
        for (int s = 61; s <= 70; s++) _p.SampleJobPace(s);

        Assert.That(_job.WorkSeconds, Is.EqualTo(10).Within(1e-9));
    }

    [Test]
    public void The_job_keeps_its_work_time_and_its_time_with_a_section_on()
    {
        // The field card's Work time and Sections on (fork only): moving on the field is work, a section on is
        // counted standing too (product going out). The card reads them from the service, the job keeps them.
        bool on = false;
        _b.SectionControlService.IsAnySectionOn.Returns(_ => on);
        _vm.State.Vehicle.Easting = 100; _vm.State.Vehicle.Northing = 100;
        _vm.State.Vehicle.Speed = 8 / 3.6;
        _p.SampleJobPace(0);
        for (int s = 1; s <= 60; s++) { on = s > 20; _p.SampleJobPace(s); } // a minute, the last 40 s spraying
        _vm.State.Vehicle.Speed = 0;
        for (int s = 61; s <= 70; s++) _p.SampleJobPace(s);                  // stopped, a section still on

        Assert.Multiple(() =>
        {
            Assert.That(_p.JobWorkSeconds, Is.EqualTo(60).Within(1e-9));
            Assert.That(_p.JobSectionsOnSeconds, Is.EqualTo(50).Within(1e-9));
            Assert.That(_job.WorkSeconds, Is.EqualTo(60).Within(1e-9));
            Assert.That(_job.SectionsOnSeconds, Is.EqualTo(50).Within(1e-9));
        });
    }

    [Test]
    public void An_area_selected_is_counted_kept_to_the_field_with_its_time_left()
    {
        // The selection: its own ring, the field's rings as the clip.
        _b.CoverageMapService.MeasureCoverage(Arg.Any<IReadOnlyList<IReadOnlyList<Vec2>>>(), null).Returns((99600.0, 50000.0));
        IReadOnlyList<IReadOnlyList<Vec2>>? clip = null;
        _b.CoverageMapService.MeasureCoverage(Arg.Is<IReadOnlyList<IReadOnlyList<Vec2>>>(r => r.Count == 1), Arg.Is<IReadOnlyList<IReadOnlyList<Vec2>>?>(c => c != null))
            .Returns(c => { clip = (IReadOnlyList<IReadOnlyList<Vec2>>?)c[1]; return (8000.0, 6000.0); });
        _vm.State.Vehicle.Speed = 10 / 3.6;
        ConfigurationStore.Instance.NumSections = 1;
        ConfigurationStore.Instance.Tool.SetSectionWidth(0, 1200);

        _p.SetAreaSelection(new[] { new Vec2(-50, 0), new Vec2(80, 0), new Vec2(80, 100), new Vec2(-50, 100) });
        _p.CountNow();

        Assert.Multiple(() =>
        {
            Assert.That(_vm.State.FieldTools.AreaSelection, Has.Count.EqualTo(4), "kept for the map (the Scene)");
            Assert.That(clip, Has.Count.EqualTo(2), "kept to the field: its boundary and its obstacle");
            Assert.That(_p.SelectionInsideSqM, Is.EqualTo(8000));
            Assert.That(_p.SelectionUnpaintedSqM, Is.EqualTo(2000));
            Assert.That(_p.SelectionTimeLeftSeconds, Is.EqualTo(2000 / (12 * 10 / 3.6)).Within(1e-6),
                "no pace yet: at the speed times the width");
            Assert.That(_p.FieldUnpaintedSqM, Is.EqualTo(49600), "the field counted as before");
        });

        _p.SetAreaSelection(null);
        Assert.Multiple(() =>
        {
            Assert.That(_vm.State.FieldTools.AreaSelection, Is.Null);
            Assert.That(_p.SelectionInsideSqM, Is.NaN);
            Assert.That(_p.SelectionTimeLeftSeconds, Is.NaN);
        });
    }

    [Test]
    public void An_area_of_two_corners_or_with_a_corner_not_a_number_is_no_selection()
    {
        _p.SetAreaSelection(new[] { new Vec2(0, 0), new Vec2(10, 0) });
        Assert.That(_vm.State.FieldTools.AreaSelection, Is.Null);

        _p.SetAreaSelection(new[] { new Vec2(0, 0), new Vec2(10, 0), new Vec2(double.NaN, 5) });
        Assert.That(_vm.State.FieldTools.AreaSelection, Is.Null);
    }

    [Test]
    public void Before_the_first_count_nothing_is_known()
    {
        Assert.Multiple(() =>
        {
            Assert.That(_p.FieldUnpaintedSqM, Is.NaN);
            Assert.That(_p.FieldTimeLeftSeconds, Is.NaN);
            Assert.That(_p.JobPaceHaPerHour, Is.NaN);
        });
    }

    [Test]
    public void A_field_opened_goes_on_at_the_pace_its_job_kept_and_closed_knows_nothing()
    {
        // A job opened again: 10 minutes of work and 2 ha painted are in its job.json.
        _job.WorkSeconds = 600;
        _job.WorkPaintedSqM = 20000;
        _job.SectionsOnSeconds = 480;
        _b.CoverageMapService.MeasureCoverage(Arg.Any<IReadOnlyList<IReadOnlyList<Vec2>>>(), null).Returns((99600.0, 20000.0));
        int timersBefore = _b.Timers.Count;

        _p.Open();

        var timer = _b.Timers[^1];
        Assert.Multiple(() =>
        {
            Assert.That(_b.Timers, Has.Count.EqualTo(timersBefore + 1), "its own timer, made when the field opens");
            Assert.That(timer.IsEnabled, Is.True);
            Assert.That(timer.Interval, Is.EqualTo(TimeSpan.FromSeconds(1)));
            Assert.That(_p.JobPaceHaPerHour, Is.EqualTo(20000.0 / 600 * 0.36).Within(1e-9), "the job's own pace: 12 ha/hr");
            Assert.That(_p.JobWorkSeconds, Is.EqualTo(600), "and its own times, for the card");
            Assert.That(_p.JobSectionsOnSeconds, Is.EqualTo(480));
            Assert.That(_p.FieldUnpaintedSqM, Is.NaN, "not counted yet");
        });

        _p.CountNow();
        Assert.That(_p.FieldTimeLeftSeconds, Is.EqualTo(79600 / (20000.0 / 600)).Within(1e-6));

        _p.SetAreaSelection(new[] { new Vec2(0, 0), new Vec2(80, 0), new Vec2(80, 100) });
        _p.Close();

        Assert.Multiple(() =>
        {
            Assert.That(timer.IsEnabled, Is.False, "stopped with the field");
            Assert.That(_p.FieldUnpaintedSqM, Is.NaN);
            Assert.That(_p.JobPaceHaPerHour, Is.NaN, "the next field's job starts its own");
            Assert.That(_p.JobWorkSeconds, Is.NaN);
            Assert.That(_p.JobSectionsOnSeconds, Is.NaN);
            Assert.That(_vm.State.FieldTools.AreaSelection, Is.Null, "the selection was the closed field's");
            Assert.That(_job.WorkSeconds, Is.EqualTo(600), "the job keeps what it had");
            Assert.That(_job.SectionsOnSeconds, Is.EqualTo(480));
        });
    }

    [Test]
    public void The_backend_stopping_stops_its_timer_and_a_tick_already_on_its_way_does_nothing()
    {
        _p.Open();
        var timer = _b.Timers[^1];
        _vm.State.Vehicle.Easting = 100; _vm.State.Vehicle.Northing = 100;
        _vm.State.Vehicle.Speed = 10 / 3.6;
        timer.Fire();
        Thread.Sleep(5);
        timer.Fire();
        double worked = _job.WorkSeconds;

        _p.Stop();
        timer.Fire();
        _p.Tick(); // one the host loop had already taken from the timer

        Assert.Multiple(() =>
        {
            Assert.That(timer.IsEnabled, Is.False);
            Assert.That(_job.WorkSeconds, Is.EqualTo(worked), "no sample after the stop");
            Assert.That(worked, Is.GreaterThan(0), "the two ticks before it were work");
        });
    }

    [Test]
    public void With_no_field_open_a_tick_samples_and_counts_nothing()
    {
        _vm.State.Vehicle.Speed = 10 / 3.6;
        _p.Tick();
        _p.Tick();

        Assert.Multiple(() =>
        {
            Assert.That(_job.WorkSeconds, Is.Zero);
            _b.CoverageMapService.DidNotReceive().MeasureCoverage(Arg.Any<IReadOnlyList<IReadOnlyList<Vec2>>>(), Arg.Any<IReadOnlyList<IReadOnlyList<Vec2>>?>());
        });
    }

    [Test]
    public void At_the_simulators_ten_x_the_job_gets_its_pace()
    {
        // The time-lapse: the motion clock runs ten times faster and the service's timer still ticks each real second,
        // so a tick is ten seconds of work. Taken for a gap (over JobPace.MaxStepSeconds), the pace never came at 10x.
        var clock = new AgOpenWeb.Models.Timing.TestClock();
        clock.AdvanceSeconds(100);
        AgOpenWeb.Models.Timing.Clock.Set(clock);
        AgOpenWeb.Models.Timing.MotionClock.Reset();
        try
        {
            ConfigurationStore.Instance.NumSections = 1;
            ConfigurationStore.Instance.Tool.SetSectionWidth(0, 1200); // a 12 m boom
            _vm.State.Vehicle.Easting = 100; _vm.State.Vehicle.Northing = 100;
            _vm.State.Vehicle.Speed = 7 / 3.6;
            _p.Open();
            var timer = _b.Timers[^1];
            AgOpenWeb.Models.Timing.MotionClock.SetScale(10);

            timer.Fire(); // the first sample
            for (int s = 1; s <= 13; s++)
            {
                clock.AdvanceSeconds(1);
                _painted += 233; // 12 m at 7 km/h for ten seconds
                timer.Fire();
            }

            Assert.Multiple(() =>
            {
                Assert.That(_job.WorkSeconds, Is.EqualTo(130).Within(1e-6), "13 ticks of ten seconds each");
                Assert.That(_job.WorkPaintedSqM, Is.EqualTo(13 * 233).Within(1e-6));
                Assert.That(_p.JobPaceHaPerHour, Is.EqualTo(23.3 * 0.36).Within(1e-6), "8.4 ha/hr, as at 1x");
            });

            // Back to 1x between two ticks: that tick is part at 10x, and is work too.
            clock.AdvanceSeconds(0.5);
            AgOpenWeb.Models.Timing.MotionClock.SetScale(1);
            clock.AdvanceSeconds(0.5);
            timer.Fire();
            Assert.That(_job.WorkSeconds, Is.EqualTo(135.5).Within(1e-6), "5 s at 10x and half a second at 1x");

            // At 1x again a real gap is a gap: the tablet asleep for ten seconds.
            clock.AdvanceSeconds(1);
            timer.Fire();
            clock.AdvanceSeconds(10);
            timer.Fire();
            Assert.That(_job.WorkSeconds, Is.EqualTo(136.5).Within(1e-6));
        }
        finally
        {
            _p.Close();
            AgOpenWeb.Models.Timing.MotionClock.Reset();
            AgOpenWeb.Models.Timing.Clock.Reset();
        }
    }
}
