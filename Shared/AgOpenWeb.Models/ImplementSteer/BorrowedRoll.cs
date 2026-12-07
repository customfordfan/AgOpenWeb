// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System.Globalization;

namespace AgOpenWeb.Models.ImplementSteer;

/// <summary>The roll borrowed for an implement: what the tractor read at the spot of its track nearest the implement's
/// antenna, turned to the implement's heading.</summary>
/// <param name="RollDeg">The implement's roll as borrowed, + right side down.</param>
/// <param name="PitchDeg">Its pitch as borrowed, + nose up (0 where the tractor had no pitch reading).</param>
/// <param name="FromM">How far the track point it came from is from the implement's antenna.</param>
/// <param name="BackM">How far back along the track that point is from the tractor now.</param>
public readonly record struct BorrowedRollReading(double RollDeg, double PitchDeg, double FromM, double BackM)
{
    /// <summary>Near enough to the tractor's track to stand for the ground the implement is on.</summary>
    public bool IsNear => FromM <= BorrowedRoll.MaxFromTrackM;
}

/// <summary>
/// An implement with no roll sensor of its own borrows the tractor's (the plan, "Roll on the implement"): the roll the
/// tractor read at the spot the implement is on now, the nearest point of its track (<see cref="TractorTrack"/>), turned
/// to the implement's heading (in a curve the two point different ways, and the tractor's pitch is then part of the
/// implement's roll). Pure, nothing allocated.
///
/// <para>Borrowed roll is wrong wherever the implement's wheels stand on other ground than the tractor's did (a wide
/// implement over a terrace ridge, ridged ground, wheels spaced differently), and the implement antenna's place is then
/// off by its height times the roll's error (<see cref="LeanError"/>): 7 cm for 2° with a 2 m antenna, 17 cm for 5°.</para>
/// </summary>
public static class BorrowedRoll
{
    /// <summary>Further than this from the tractor's track, the ground the tractor read is not the implement's.
    /// Simulator-only.</summary>
    public const double MaxFromTrackM = 3.0;

    /// <summary>The roll borrowed for an implement antenna at (<paramref name="e"/>, <paramref name="n"/>) heading
    /// <paramref name="implementHeadingRad"/>; false with no track point that had a roll reading.</summary>
    public static bool TryAt(TractorTrack track, double e, double n, double implementHeadingRad, out BorrowedRollReading reading)
    {
        reading = default;
        if (!track.TryNearest(e, n, out var p, out double d) || !double.IsFinite(p.RollDeg)) return false;
        double pitch = double.IsFinite(p.PitchDeg) ? p.PitchDeg : 0;
        var g = GroundGradient.FromAttitude(p.HeadingRad, p.RollDeg, pitch);
        double h = double.IsFinite(implementHeadingRad) ? implementHeadingRad : p.HeadingRad;
        reading = new BorrowedRollReading(g.RollDeg(h), double.IsFinite(p.PitchDeg) ? g.PitchDeg(h) : 0, d,
            track.Newest.Along - p.Along);
        return true;
    }

    /// <summary>How far an antenna <paramref name="antennaHeightM"/> high is put sideways by a roll
    /// <paramref name="rollErrorDeg"/> wrong, metres.</summary>
    public static double LeanError(double antennaHeightM, double rollErrorDeg) =>
        antennaHeightM * Math.Sin(Math.Abs(rollErrorDeg) * Math.PI / 180);

    /// <summary>What the setting's page says before steering can be switched on without an implement roll sensor, for
    /// the implement antenna's height entered.</summary>
    public static string CostText(double antennaHeightM)
    {
        var inv = CultureInfo.InvariantCulture;
        double cm2 = LeanError(antennaHeightM, 2) * 100, cm5 = LeanError(antennaHeightM, 5) * 100;
        return string.Format(inv,
            "No roll sensor on the implement: the tractor's roll is borrowed. Wherever the implement's wheels stand on other " +
            "ground than the tractor's (a terrace ridge, ridged ground, wheels spaced differently) its antenna, {0:0.0} m high, " +
            "is placed {1:0} cm wrong for each 2° of roll difference and {2:0} cm for 5°.", antennaHeightM, cm2, cm5);
    }
}
