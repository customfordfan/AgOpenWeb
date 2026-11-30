// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using AgOpenWeb.Models;

namespace AgOpenWeb.Models.Tests;

/// <summary>
/// An obstacle's level (<see cref="BoundaryPolygon.Level"/>): soft, low (a ditch) or hard, kept as
/// <see cref="BoundaryPolygon.IsHard"/> and <see cref="BoundaryPolygon.IsLow"/>. A low obstacle is hard, so
/// every check that reads <see cref="BoundaryPolygon.IsHard"/> keeps the tractor and the implement out of
/// it as before; a soft one is never low. Fork only.
/// </summary>
public class ObstacleLevelTests
{
    [TestCase(ObstacleLevel.Soft, false, false)]
    [TestCase(ObstacleLevel.Low, true, true)]
    [TestCase(ObstacleLevel.Hard, true, false)]
    public void A_level_is_its_hard_and_low_flags(ObstacleLevel level, bool hard, bool low)
    {
        var p = new BoundaryPolygon { Level = level };
        Assert.That((p.IsHard, p.IsLow, p.Level), Is.EqualTo((hard, low, level)));
    }

    [Test]
    public void A_soft_obstacle_is_never_low()
    {
        var p = new BoundaryPolygon { IsLow = true };
        Assert.That(p.Level, Is.EqualTo(ObstacleLevel.Soft));
        Assert.That(p.IsLow, Is.False);

        p.IsHard = true;
        Assert.That(p.Level, Is.EqualTo(ObstacleLevel.Hard), "low is never set on a soft one");
    }

    [Test]
    public void A_low_obstacle_made_soft_and_hard_again_is_hard()
    {
        var p = new BoundaryPolygon { Level = ObstacleLevel.Low };
        p.IsHard = false;
        Assert.That(p.IsLow, Is.False);
        p.IsHard = true;
        Assert.That(p.Level, Is.EqualTo(ObstacleLevel.Hard), "a ditch is marked low on purpose, never by the hard flag");
    }

    [Test]
    public void A_new_obstacle_is_hard_not_low()
    {
        var b = new Boundary();
        var p = new BoundaryPolygon();
        b.AddNewObstacle(p);
        Assert.That(p.Level, Is.EqualTo(ObstacleLevel.Hard));
    }

    [TestCase("soft", ObstacleLevel.Soft)]
    [TestCase("low", ObstacleLevel.Low)]
    [TestCase("hard", ObstacleLevel.Hard)]
    public void A_level_has_a_name_for_web_commands(string name, ObstacleLevel level)
    {
        Assert.That(ObstacleLevelNames.Parse(name), Is.EqualTo(level));
        Assert.That(level.ToName(), Is.EqualTo(name));
    }

    [Test]
    public void A_name_that_is_no_level_is_none()
    {
        Assert.That(ObstacleLevelNames.Parse("ditch"), Is.Null);
        Assert.That(ObstacleLevelNames.Parse(null), Is.Null);
    }
}
