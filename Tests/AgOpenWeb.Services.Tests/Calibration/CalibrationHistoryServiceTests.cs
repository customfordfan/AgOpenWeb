// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using System.IO;
using System.Linq;
using AgOpenWeb.Models.Calibration;
using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Services.Calibration;
using AgOpenWeb.Services.Interfaces;
using AgOpenWeb.Services.Threading;
using NSubstitute;

namespace AgOpenWeb.Services.Tests.Calibration;

/// <summary>Each vehicle profile's calibration history on the disk and in the bug report (fork only).</summary>
[TestFixture]
public class CalibrationHistoryServiceTests
{
    private string _dir = null!;
    private ConfigurationStore _store = null!;
    private IConfigurationService _config = null!;
    private CalibrationHistoryService _service = null!;

    [SetUp]
    public void SetUp()
    {
        _dir = Path.Combine(Path.GetTempPath(), "aow-calibrations-" + Guid.NewGuid().ToString("N"));
        _store = new ConfigurationStore { ActiveVehicleProfileName = "Puma" };
        _store.Calibrations.Clock = () => new DateTimeOffset(2026, 12, 1, 10, 30, 0, TimeSpan.Zero);
        _config = Substitute.For<IConfigurationService>();
        _config.Store.Returns(_store);
        _service = new CalibrationHistoryService(_store, new InlineUiDispatcher(), _config, folder: _dir);
        _service.Start();
    }

    [TearDown]
    public void TearDown()
    {
        _service.Stop();
        if (Directory.Exists(_dir))
            Directory.Delete(_dir, recursive: true);
    }

    private static CalibrationRecord Locks(double right, double left) =>
        new CalibrationRecord(CalibrationKinds.MaxSteeringAngle, CalibrationOutcomes.Set, "locks")
            .Value("rightDeg", right).Value("leftDeg", left);

    [Test]
    public void Each_record_is_one_line_of_the_vehicles_file_as_it_comes()
    {
        _store.Calibrations.Add(Locks(36, -34));
        _store.Calibrations.Add(new CalibrationRecord(CalibrationKinds.TuneSteering, CalibrationOutcomes.Stopped, "Stopped.")
            .Row("wheelSpeed", new[] { "pwm", "rightDegS", "leftDegS" }, 80, 12.5, double.NaN));

        var lines = File.ReadAllLines(Path.Combine(_dir, "Puma.jsonl"));
        Assert.That(lines, Has.Length.EqualTo(2));
        Assert.That(lines[0], Does.Contain("\"kind\":\"maxSteeringAngle\"").And.Contain("\"rightDeg\":36").And.Contain("2026-12-01T10:30:00"));
        var back = CalibrationHistoryService.FromLine(lines[1])!;
        Assert.That(back.Tables["wheelSpeed"].Rows[0][2], Is.NaN, "a value not measured reads back as not measured");
    }

    [Test]
    public void Another_vehicle_profile_gets_its_own_history_and_the_first_is_kept()
    {
        _store.Calibrations.Add(Locks(36, -34));

        _store.ActiveVehicleProfileName = "Maxxum";
        Assert.That(_store.Calibrations.Records, Is.Empty);
        _store.Calibrations.Add(Locks(40, -38));

        _store.ActiveVehicleProfileName = "Puma";
        Assert.That(_store.Calibrations.Records.Single().Get("rightDeg"), Is.EqualTo(36));
        Assert.That(File.Exists(Path.Combine(_dir, "Maxxum.jsonl")), Is.True);
    }

    [Test]
    public void A_line_cut_short_is_left_out_and_the_rest_read()
    {
        Directory.CreateDirectory(_dir);
        File.WriteAllText(Path.Combine(_dir, "Maxxum.jsonl"),
            CalibrationHistoryService.ToLine(Locks(40, -38)) + "\n{\"kind\":\"cpdCirc\n");

        _store.ActiveVehicleProfileName = "Maxxum";

        Assert.That(_store.Calibrations.Records, Has.Count.EqualTo(1));
    }

    [Test]
    public void A_renamed_vehicle_profile_takes_its_history_with_it()
    {
        _store.Calibrations.Add(Locks(36, -34));

        _store.ActiveVehicleProfileName = "Puma 2";
        _config.VehicleProfileRenamed += Raise.Event<EventHandler<VehicleProfileRename>>(_config, new VehicleProfileRename("Puma", "Puma 2"));

        Assert.That(File.Exists(Path.Combine(_dir, "Puma.jsonl")), Is.False);
        Assert.That(_store.Calibrations.Records.Single().Get("rightDeg"), Is.EqualTo(36));
    }

    [Test]
    public void A_renamed_vehicle_profile_by_case_alone_keeps_its_history()
    {
        // Sourcery on fork #422: on a disk that ignores case (Windows, macOS) "Puma" and "puma" are one file, which was
        // added to itself and deleted. The move now takes the history out of the old name's way first.
        _store.Calibrations.Add(Locks(36, -34));

        _store.ActiveVehicleProfileName = "puma";
        _config.VehicleProfileRenamed += Raise.Event<EventHandler<VehicleProfileRename>>(_config, new VehicleProfileRename("Puma", "puma"));

        Assert.That(Directory.GetFiles(_dir).Select(Path.GetFileName), Is.EqualTo(new[] { "puma.jsonl" }));
        Assert.That(File.ReadAllLines(Path.Combine(_dir, "puma.jsonl")), Has.Length.EqualTo(1));
        Assert.That(_store.Calibrations.Records.Single().Get("rightDeg"), Is.EqualTo(36));
    }

    [Test]
    public void A_history_already_under_the_new_name_is_merged_in_time_order()
    {
        // Sourcery on fork #422: the old history was added after the one under the new name, so the newest record
        // could be read as an older one.
        Directory.CreateDirectory(_dir);
        var later = Locks(40, -38);
        later.When = new DateTimeOffset(2026, 12, 1, 11, 0, 0, TimeSpan.Zero);
        later.Vehicle = "Puma 2";
        File.WriteAllText(Path.Combine(_dir, "Puma 2.jsonl"), CalibrationHistoryService.ToLine(later) + "\n");
        _store.Calibrations.Add(Locks(36, -34)); // 10:30

        _store.ActiveVehicleProfileName = "Puma 2";
        _config.VehicleProfileRenamed += Raise.Event<EventHandler<VehicleProfileRename>>(_config, new VehicleProfileRename("Puma", "Puma 2"));

        Assert.That(_store.Calibrations.Records.Select(r => r.Get("rightDeg")), Is.EqualTo(new double?[] { 36, 40 }));
        Assert.That(_store.Calibrations.Latest(CalibrationKinds.MaxSteeringAngle)!.Get("rightDeg"), Is.EqualTo(40));
        Assert.That(Directory.GetFiles(_dir).Select(Path.GetFileName), Is.EqualTo(new[] { "Puma 2.jsonl" }));
    }

    [Test]
    public void A_rename_the_disk_refuses_is_read_from_both_files_and_made_with_the_next_record()
    {
        // Sourcery on fork #422: a move that failed left the renamed profile with no history.
        _store.Calibrations.Add(Locks(36, -34));
        string blocker = Path.Combine(_dir, "Puma 2.jsonl.moving");
        Directory.CreateDirectory(blocker); // the disk refuses the move's first step

        _store.ActiveVehicleProfileName = "Puma 2";
        _config.VehicleProfileRenamed += Raise.Event<EventHandler<VehicleProfileRename>>(_config, new VehicleProfileRename("Puma", "Puma 2"));

        Assert.That(_store.Calibrations.Records.Single().Get("rightDeg"), Is.EqualTo(36), "read from the old name's file");
        Assert.That(_service.Report(), Does.Contain("Not moved yet with a rename: Puma -> Puma 2"));

        Directory.Delete(blocker);
        _store.Calibrations.Add(Locks(40, -38));

        Assert.That(File.Exists(Path.Combine(_dir, "Puma.jsonl")), Is.False);
        var lines = File.ReadAllLines(Path.Combine(_dir, "Puma 2.jsonl"));
        Assert.That(lines.Select(l => CalibrationHistoryService.FromLine(l)!.Get("rightDeg")), Is.EqualTo(new double?[] { 36, 40 }));
        Assert.That(_service.Report(), Does.Not.Contain("Not moved yet"));
    }

    [Test]
    public void A_move_left_half_way_is_finished_at_the_next_start()
    {
        _service.Stop();
        Directory.CreateDirectory(_dir);
        var older = Locks(30, -30);
        older.When = new DateTimeOffset(2026, 11, 30, 9, 0, 0, TimeSpan.Zero);
        File.WriteAllText(Path.Combine(_dir, "Puma.jsonl.moving"), CalibrationHistoryService.ToLine(older) + "\n");
        var newer = Locks(36, -34);
        newer.When = new DateTimeOffset(2026, 12, 1, 10, 30, 0, TimeSpan.Zero);
        File.WriteAllText(Path.Combine(_dir, "Puma.jsonl"), CalibrationHistoryService.ToLine(newer) + "\n");

        _service.Start();

        Assert.That(Directory.GetFiles(_dir).Select(Path.GetFileName), Is.EqualTo(new[] { "Puma.jsonl" }));
        Assert.That(_store.Calibrations.Records.Select(r => r.Get("rightDeg")), Is.EqualTo(new double?[] { 30, 36 }));
    }

    [Test]
    public void A_run_s_record_kept_as_its_profile_is_renamed_goes_with_the_history()
    {
        // A line tune run names the vehicle it started on, and a rename ends it (the profile name changes before the
        // rename is told): its record is written under the old name, then moved with the rest.
        _store.Calibrations.Add(Locks(36, -34));
        _store.PropertyChanged += (_, e) =>
        {
            if (e.PropertyName == nameof(ConfigurationStore.ActiveVehicleProfileName) && _store.ActiveVehicleProfileName == "Puma 2")
                _store.Calibrations.Add(new CalibrationRecord(CalibrationKinds.LineTune, CalibrationOutcomes.Stopped, "renamed") { Vehicle = "Puma" });
        };

        _store.ActiveVehicleProfileName = "Puma 2";
        _config.VehicleProfileRenamed += Raise.Event<EventHandler<VehicleProfileRename>>(_config, new VehicleProfileRename("Puma", "Puma 2"));

        Assert.That(_store.Calibrations.Latest(CalibrationKinds.LineTune)?.Summary, Is.EqualTo("renamed"));
        Assert.That(File.ReadAllLines(Path.Combine(_dir, "Puma 2.jsonl")), Has.Length.EqualTo(2));
    }

    [Test]
    public void Two_names_never_share_a_file()
    {
        // Sourcery on fork #422: "A:B" and "A_B" both wrote A_B.jsonl, one history for two vehicles.
        _store.ActiveVehicleProfileName = "A:B";
        _store.Calibrations.Add(Locks(36, -34));
        _store.ActiveVehicleProfileName = "A_B";
        _store.Calibrations.Add(Locks(40, -38));
        _store.ActiveVehicleProfileName = "A:B";

        Assert.That(_store.Calibrations.Records.Single().Get("rightDeg"), Is.EqualTo(36));
        Assert.That(File.Exists(Path.Combine(_dir, "A%3AB.jsonl")), Is.True);
        Assert.Multiple(() =>
        {
            Assert.That(CalibrationHistoryService.SafeName("Puma 180"), Is.EqualTo("Puma 180"), "an ordinary name is itself");
            Assert.That(CalibrationHistoryService.SafeName("Puma/7"), Is.EqualTo("Puma%2F7"));
            Assert.That(CalibrationHistoryService.SafeName("50%"), Is.EqualTo("50%25"));
            Assert.That(CalibrationHistoryService.SafeName(""), Is.EqualTo("%"));
            Assert.That(CalibrationHistoryService.SafeName(".."), Is.EqualTo("%2E%2E"));
            Assert.That(CalibrationHistoryService.SafeName(" Puma"), Is.Not.EqualTo(CalibrationHistoryService.SafeName("Puma")));
            foreach (var name in new[] { "A:B", "A_B", "50%", "", "..", " Puma.", "Puma/7", "A%3AB" })
                Assert.That(CalibrationHistoryService.NameOf(CalibrationHistoryService.SafeName(name)), Is.EqualTo(name));
        });
    }

    [Test]
    public void A_record_the_disk_refused_is_written_before_the_next_and_kept_meanwhile()
    {
        // Sourcery on fork #422: it was kept in memory only, and lost at the next vehicle profile.
        string blocker = Path.Combine(_dir, "Puma.jsonl");
        Directory.CreateDirectory(blocker); // the disk refuses the Puma's file
        _store.Calibrations.Add(Locks(36, -34));
        Assert.That(_service.LastWriteError, Is.Not.Null);

        _store.ActiveVehicleProfileName = "Maxxum";
        _store.ActiveVehicleProfileName = "Puma";
        Assert.That(_store.Calibrations.Records.Single().Get("rightDeg"), Is.EqualTo(36), "still the Puma's");
        Assert.That(_service.Report(), Does.Contain("Not written to the disk yet: 1"));

        Directory.Delete(blocker);
        _store.Calibrations.Add(Locks(40, -38));

        var lines = File.ReadAllLines(blocker);
        Assert.That(lines.Select(l => CalibrationHistoryService.FromLine(l)!.Get("rightDeg")), Is.EqualTo(new double?[] { 36, 40 }));
        Assert.That(_service.LastWriteError, Is.Null);
        Assert.That(_store.Calibrations.Unwritten, Is.Empty);
    }

    [Test]
    public void Only_the_newest_records_are_read_and_the_report_counts_them_all()
    {
        // Sourcery on fork #422: a long history was read whole, and the report counted only those in memory.
        Directory.CreateDirectory(_dir);
        File.WriteAllLines(Path.Combine(_dir, "Maxxum.jsonl"), Enumerable.Range(0, CalibrationLog.Kept + 100).Select(i =>
            CalibrationHistoryService.ToLine(new CalibrationRecord(CalibrationKinds.WasZero, CalibrationOutcomes.Set,
                i.ToString(System.Globalization.CultureInfo.InvariantCulture)))));

        _store.ActiveVehicleProfileName = "Maxxum";

        Assert.That(_store.Calibrations.Records, Has.Count.EqualTo(CalibrationLog.Kept));
        Assert.That(_store.Calibrations.Records[0].Summary, Is.EqualTo("100"));
        Assert.That(_service.Report(), Does.StartWith("Calibrations measured on the vehicle profile \"Maxxum\": 600 "));
        _store.Calibrations.Add(Locks(40, -38));
        Assert.That(_service.Report(), Does.StartWith("Calibrations measured on the vehicle profile \"Maxxum\": 601 "));
    }

    [Test]
    public void The_bug_report_lists_every_value_newest_first_and_the_other_vehicles()
    {
        _store.ActiveVehicleProfileName = "Maxxum";
        _store.Calibrations.Add(Locks(40, -38));
        _store.ActiveVehicleProfileName = "Puma";
        _store.Calibrations.Add(Locks(36, -34));
        _store.Calibrations.Add(new CalibrationRecord(CalibrationKinds.TuneSteering, CalibrationOutcomes.Found, "Found Max Limit 90.")
            .Row("gains", new[] { "kp", "settleS" }, 40, 0.42).Note("first movement right: PWM 31"));

        string report = _service.Report();

        Assert.Multiple(() =>
        {
            Assert.That(report, Does.StartWith("Calibrations measured on the vehicle profile \"Puma\": 2 (file Calibrations/Puma.jsonl)."));
            Assert.That(report, Does.Contain("Other vehicle profiles with a calibration history: Maxxum"));
            Assert.That(report.IndexOf("Tune the Wheel Response: found", StringComparison.Ordinal),
                Is.LessThan(report.IndexOf("Maximum Steering Angle: set", StringComparison.Ordinal)), "newest first");
            Assert.That(report, Does.Contain("2026-12-01 10:30:00 UTC"));
            Assert.That(report, Does.Contain("rightDeg 36, leftDeg -34"));
            Assert.That(report, Does.Contain("gains: kp | settleS\n    40 | 0.42"));
            Assert.That(report, Does.Contain("· first movement right: PWM 31"));
        });
    }

    [Test]
    public void After_stop_nothing_more_is_written_until_the_next_start()
    {
        // Sourcery on fork #422: a run that ended after the backend's stop was kept in memory only. On Android and iOS
        // the process outlives the backend, and the next one writes it.
        _service.Stop();
        _store.Calibrations.Add(Locks(36, -34));
        Assert.That(File.Exists(Path.Combine(_dir, "Puma.jsonl")), Is.False);

        _service.Start();

        Assert.That(File.ReadAllLines(Path.Combine(_dir, "Puma.jsonl")), Has.Length.EqualTo(1));
        Assert.That(_store.Calibrations.Records, Has.Count.EqualTo(1), "read once, not twice");
    }
}
