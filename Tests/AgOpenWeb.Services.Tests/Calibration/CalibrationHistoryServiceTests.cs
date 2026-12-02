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
    public void A_name_a_file_cannot_hold_is_written_with_underscores()
    {
        _store.ActiveVehicleProfileName = "Puma/7";
        _store.Calibrations.Add(Locks(36, -34));

        Assert.That(File.Exists(Path.Combine(_dir, "Puma_7.jsonl")), Is.True);
        Assert.That(CalibrationHistoryService.SafeName(""), Is.EqualTo("_"));
        Assert.That(CalibrationHistoryService.SafeName(".."), Is.EqualTo("_"));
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
    public void After_stop_nothing_more_is_written()
    {
        _service.Stop();
        _store.Calibrations.Add(Locks(36, -34));
        Assert.That(File.Exists(Path.Combine(_dir, "Puma.jsonl")), Is.False);
    }
}
