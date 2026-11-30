// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System.Text.Json;
using AgOpenWeb.Models.Configuration;
using NUnit.Framework;

namespace AgOpenWeb.Models.Tests;

/// <summary>Fork: how fast the steering turns the wheels (°/s), measured by Tune steering and kept in the vehicle
/// profile's AutoSteer settings for the warning to slow down before a U-turn. Nothing of it goes to the module.</summary>
[TestFixture]
public class WheelSpeedSettingTests
{
    [Test]
    public void It_is_0_not_measured_by_definition_and_in_a_profile_saved_before_it()
    {
        Assert.That(new AutoSteerConfig().WheelSpeedDegS, Is.EqualTo(0));
        var a = new AutoSteerConfig { WheelSpeedDegS = 25 };
        a.ApplyFromDto(JsonSerializer.Deserialize<AutoSteerConfigDto>("{}")!);
        Assert.That(a.WheelSpeedDegS, Is.EqualTo(0));
    }

    [TestCase(24.0, 24.0)]
    [TestCase(25.04, 25.0)]
    [TestCase(-3.0, 0.0)]
    [TestCase(400.0, AutoSteerConfig.MaxWheelSpeedDegS)]
    [TestCase(double.NaN, 0.0)]
    [TestCase(double.PositiveInfinity, 0.0)]
    public void It_is_kept_between_0_and_90_to_a_tenth(double set, double expected)
    {
        Assert.That(new AutoSteerConfig { WheelSpeedDegS = set }.WheelSpeedDegS, Is.EqualTo(expected));
    }

    [Test]
    public void It_round_trips_through_the_profile_and_goes_back_to_0_on_a_reset()
    {
        var json = JsonSerializer.Serialize(new AutoSteerConfig { WheelSpeedDegS = 24.5 }.ToDto());
        var b = new AutoSteerConfig();
        b.ApplyFromDto(JsonSerializer.Deserialize<AutoSteerConfigDto>(json)!);
        Assert.That(b.WheelSpeedDegS, Is.EqualTo(24.5));

        b.ResetToDefaults();
        Assert.That(b.WheelSpeedDegS, Is.EqualTo(0));
    }
}
