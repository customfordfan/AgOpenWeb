// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using AgOpenWeb.Models.ImplementSteer;
using NUnit.Framework;

namespace AgOpenWeb.Models.Tests;

/// <summary>Phase 3 of the plan for steering a passive implement: the terrain surface, the tractor's track, the roll
/// borrowed from it and the live check of the map. The simulator's terrace field holds the gate
/// (<c>GroundAheadGateTests</c>); these hold each piece to closed-form answers.</summary>
public class TerrainSurfaceTests
{
    private const double Deg = Math.PI / 180;

    /// <summary>A plane falling <paramref name="slopeDeg"/> towards <paramref name="downhillDeg"/> (0 north, clockwise).</summary>
    private static double PlaneHeight(double e, double n, double slopeDeg, double downhillDeg) =>
        100 - Math.Tan(slopeDeg * Deg) * (e * Math.Sin(downhillDeg * Deg) + n * Math.Cos(downhillDeg * Deg));

    /// <summary>What a tractor heading <paramref name="headingRad"/> reads on that plane.</summary>
    private static (double Roll, double Pitch) Reads(double headingRad, double slopeDeg, double downhillDeg)
    {
        double t = Math.Tan(slopeDeg * Deg);
        var g = new GroundGradient(-t * Math.Sin(downhillDeg * Deg), -t * Math.Cos(downhillDeg * Deg));
        return (g.RollDeg(headingRad), g.PitchDeg(headingRad));
    }

    /// <summary>Passes north and south <paramref name="spacing"/> apart, a point every <paramref name="along"/> metres.</summary>
    private static TerrainSurfaceBuilder PlaneField(double slopeDeg, double downhillDeg, double spacing = 3, double along = 1,
        bool withRoll = true, byte source = 1, double heightOffset = 0, TerrainSurfaceBuilder? into = null, double startE = 0)
    {
        var b = into ?? new TerrainSurfaceBuilder();
        for (double e = startE; e <= 40; e += spacing)
        {
            bool north = ((int)Math.Round(e / spacing) & 1) == 0;
            double h = north ? 0 : Math.PI;
            var (roll, pitch) = Reads(h, slopeDeg, downhillDeg);
            for (double n = 0; n <= 40; n += along)
                b.Add(new TerrainPoint(e, n, PlaneHeight(e, n, slopeDeg, downhillDeg) + heightOffset, h,
                    withRoll ? roll : double.NaN, withRoll ? pitch : double.NaN, source));
        }
        return b;
    }

    [TestCase(0.0, 8.0, 3.0)]
    [TestCase(1.2, -6.0, 0.0)]
    [TestCase(4.0, 2.5, -1.5)]
    public void A_gradient_read_back_at_its_own_heading_gives_the_roll_and_pitch_it_was_made_from(double heading, double roll, double pitch)
    {
        var g = GroundGradient.FromAttitude(heading, roll, pitch);
        Assert.That(g.RollDeg(heading), Is.EqualTo(roll).Within(1e-9));
        Assert.That(g.PitchDeg(heading), Is.EqualTo(pitch).Within(1e-9));
        // turned round, the roll and pitch change sign; a quarter turn, they swap
        Assert.That(g.RollDeg(heading + Math.PI), Is.EqualTo(-roll).Within(1e-9));
        Assert.That(g.PitchDeg(heading + Math.PI / 2), Is.EqualTo(-roll).Within(0.05));
    }

    [Test]
    public void Ground_falling_east_rolls_a_tractor_heading_north_right_side_down()
    {
        var (roll, pitch) = Reads(0, 8, 90);
        Assert.That(roll, Is.EqualTo(8).Within(1e-9));
        Assert.That(pitch, Is.EqualTo(0).Within(1e-9));
        // heading east, downhill: nose down
        Assert.That(Reads(Math.PI / 2, 8, 90).Pitch, Is.EqualTo(-8).Within(1e-9));
    }

    [Test]
    public void A_plane_logged_on_passes_is_mapped_with_its_slope_and_height()
    {
        var map = PlaneField(6, 120).Build();
        foreach (var (e, n) in new[] { (10.3, 20.7), (25.0, 5.5), (1.5, 38.2) })
        {
            Assert.That(map.TryRead(e, n, out var c), Is.True);
            Assert.That(c.Gradient.SlopeDeg, Is.EqualTo(6).Within(0.01));
            Assert.That(c.Height, Is.EqualTo(PlaneHeight(Math.Floor(e) + 0.5, Math.Floor(n) + 0.5, 6, 120)).Within(0.002));
            Assert.That(map.TryAttitude(e, n, 0, out var a), Is.True);
            var (roll, pitch) = Reads(0, 6, 120);
            Assert.That(a.RollDeg, Is.EqualTo(roll).Within(0.02));
            Assert.That(a.PitchDeg, Is.EqualTo(pitch).Within(0.02));
        }
    }

    [Test]
    public void One_pass_alone_gives_a_cross_slope_from_the_tractors_roll()
    {
        // one pass north: its heights lie on a line, so only the roll the tractor read says how the ground falls across it
        var b = new TerrainSurfaceBuilder();
        var (roll, pitch) = Reads(0, 7, 90);
        for (double n = 0; n <= 60; n += 0.25)
            b.Add(new TerrainPoint(10, n, PlaneHeight(10, n, 7, 90), 0, roll, pitch, 1));
        var map = b.Build();
        Assert.That(map.TryAttitude(12.5, 30, 0, out var a), Is.True, "2.5 m beside the pass");
        Assert.That(a.RollDeg, Is.EqualTo(7).Within(0.05));

        var heightsOnly = new TerrainSurfaceBuilder();
        for (double n = 0; n <= 60; n += 0.25)
            heightsOnly.Add(new TerrainPoint(10, n, PlaneHeight(10, n, 7, 90), 0, double.NaN, double.NaN, 1));
        Assert.That(heightsOnly.Build().TryRead(10.5, 30, out _), Is.False, "a line of heights alone can turn about itself");
    }

    [Test]
    public void Two_seasons_a_few_centimetres_apart_in_height_share_their_slope()
    {
        var b = PlaneField(5, 200, spacing: 6, source: 0, heightOffset: 0.06);
        PlaneField(5, 200, spacing: 6, source: 3, into: b, startE: 3);
        var map = b.Build();
        Assert.That(map.TryRead(20.2, 20.2, out var c), Is.True);
        Assert.That(c.Gradient.SlopeDeg, Is.EqualTo(5).Within(0.02));
        Assert.That(c.RmsM, Is.LessThan(0.002), "no residual: each season has its own height");
        Assert.That(c.Height, Is.EqualTo(PlaneHeight(20.5, 20.5, 5, 200)).Within(0.002), "the newest season's height");
    }

    [Test]
    public void Nothing_within_6_m_is_no_data()
    {
        var map = PlaneField(3, 90, spacing: 100).Build();   // one pass, at e = 0
        Assert.Multiple(() =>
        {
            Assert.That(map.TryRead(4.5, 20, out _), Is.True, "4.5 m from the pass: the 6 m reach");
            Assert.That(map.CellAt(7.5, 20).State, Is.EqualTo(TerrainCellState.NoData));
            Assert.That(map.CellAt(500, 500).State, Is.EqualTo(TerrainCellState.NoData));
        });
    }

    [Test]
    public void A_step_in_the_ground_is_a_poor_fit_not_a_slope()
    {
        // a flat field with a 0.4 m step along e = 20 (a terrace's face, sharper than any fit can follow)
        var b = new TerrainSurfaceBuilder();
        for (double e = 0; e <= 40; e += 1)
            for (double n = 0; n <= 40; n += 1)
                b.Add(new TerrainPoint(e, n, e < 20 ? 100 : 100.4, 0, 0, 0, 1));
        var map = b.Build();
        Assert.That(map.CellAt(19.5, 20).State, Is.Not.EqualTo(TerrainCellState.Data));
        Assert.That(map.TryAttitude(5.5, 20, 0, out var flat), Is.True, "away from the step");
        Assert.That(flat.RollDeg, Is.EqualTo(0).Within(0.01));
    }

    [Test]
    public void A_new_build_keeps_the_tiles_no_point_was_added_near()
    {
        var b = PlaneField(4, 0);
        var first = b.Build();
        Assert.That(b.DirtyTiles, Is.Zero);
        b.Add(new TerrainPoint(300, 300, 50, 0, 0, 0, 1));
        var second = b.Build();
        Assert.That(second.Version, Is.EqualTo(first.Version + 1));
        Assert.That(second.CellAt(10.5, 10.5), Is.EqualTo(first.CellAt(10.5, 10.5)));
        Assert.That(second.DataCells, Is.EqualTo(first.DataCells), "one point far off makes no plane");
    }

    [Test]
    public void The_track_keeps_a_point_every_quarter_metre_for_its_length_and_finds_the_nearest()
    {
        var track = new TractorTrack(antennaToAntennaM: 8);
        Assert.That(track.Length, Is.EqualTo(50), "twice 8 m is under 50 m");
        Assert.That(new TractorTrack(40).Length, Is.EqualTo(80));
        for (int i = 0; i <= 400; i++)
            track.Add(0, i * 0.25, 0, 0, i * 0.025, 0);   // 100 m north, the roll rising
        Assert.That(track.Count, Is.EqualTo(201), "50 m at 0.25 m");
        Assert.That(track.TryNearest(0.4, 70.0, out var p, out double d), Is.True);
        Assert.That(p.N, Is.EqualTo(70.0).Within(0.15));
        Assert.That(d, Is.EqualTo(0.4).Within(0.15));
        Assert.That(track.TryNearest(0, 20, out p, out d), Is.True);
        Assert.That(p.N, Is.EqualTo(50.0).Within(0.3), "ground further back is no longer kept");
        Assert.That(track.TryBack(10, out p), Is.True);
        Assert.That(p.N, Is.EqualTo(90).Within(0.3));
        Assert.That(track.TryBack(60, out _), Is.False);
        track.Add(30, 100, 0, 0, 0, 0);
        Assert.That(track.Count, Is.EqualTo(1), "a jump starts it again");
    }

    [Test]
    public void The_roll_borrowed_is_the_tractors_turned_to_the_implements_heading()
    {
        var track = new TractorTrack();
        // the tractor heading north on ground falling east 6°, nose 2° up
        var g = GroundGradient.FromAttitude(0, 6, 2);
        for (double n = 0; n <= 30; n += 0.25) track.Add(0, n, 0, 0, 6, 2);
        Assert.That(BorrowedRoll.TryAt(track, 0.3, 20, 0, out var same), Is.True);
        Assert.That(same.RollDeg, Is.EqualTo(6).Within(1e-9));
        Assert.That(same.IsNear, Is.True);
        Assert.That(same.BackM, Is.EqualTo(10).Within(0.3));
        // an implement heading 30° off the tractor's (in a curve) reads the same ground at its own heading
        Assert.That(BorrowedRoll.TryAt(track, 0, 20, 30 * Deg, out var turned), Is.True);
        Assert.That(turned.RollDeg, Is.EqualTo(g.RollDeg(30 * Deg)).Within(1e-9));
        Assert.That(turned.PitchDeg, Is.EqualTo(g.PitchDeg(30 * Deg)).Within(1e-9));
        Assert.That(BorrowedRoll.TryAt(track, 5, 20, 0, out var far), Is.True);
        Assert.That(far.IsNear, Is.False);
    }

    [Test]
    public void The_cost_of_borrowed_roll_is_told_for_the_antenna_height()
    {
        Assert.That(BorrowedRoll.LeanError(2, 2), Is.EqualTo(0.07).Within(0.001));
        Assert.That(BorrowedRoll.LeanError(2, -5), Is.EqualTo(0.174).Within(0.001));
        Assert.That(BorrowedRoll.CostText(2), Does.Contain("7 cm").And.Contain("17 cm").And.Contain("2.0 m"));
    }

    [Test]
    public void The_live_check_takes_out_a_map_that_disagrees_with_the_IMU_for_3_seconds()
    {
        var map = PlaneField(5, 90).Build();     // the map says 5° falling east
        var check = new TerrainMapCheck();
        var takeOut = new HashSet<long>();
        // the tractor drives north reading flat ground (the map is wrong): 10 fixes a second
        var outcomes = new List<TerrainCheckOutcome>();
        for (int i = 0; i <= 40; i++)
            outcomes.Add(check.Look(map, i * 0.1, 20, 5 + i * 0.3, 0, 0, 0, 3, takeOut));
        Assert.Multiple(() =>
        {
            Assert.That(outcomes[0], Is.EqualTo(TerrainCheckOutcome.Disagrees));
            Assert.That(outcomes[29], Is.EqualTo(TerrainCheckOutcome.Disagrees), "2.9 s");
            Assert.That(outcomes[30], Is.EqualTo(TerrainCheckOutcome.TakeOut), "3 s");
            Assert.That(check.LastDiffDeg, Is.EqualTo(5).Within(0.05));
            Assert.That(check.TakeOuts, Is.EqualTo(1));
        });
        var checkedMap = map.WithNotUsed(takeOut);
        Assert.That(checkedMap.CellAt(20.2, 6).State, Is.EqualTo(TerrainCellState.NotUsed), "where the spell began");
        Assert.That(checkedMap.CellAt(22.4, 17).State, Is.EqualTo(TerrainCellState.NotUsed), "within 3 m of the way");
        Assert.That(checkedMap.TryRead(30.5, 10, out _), Is.True, "elsewhere still used");
        Assert.That(checkedMap.Version, Is.EqualTo(map.Version));
    }

    [Test]
    public void A_short_disagreement_or_one_that_agrees_again_takes_nothing_out()
    {
        var map = PlaneField(5, 90).Build();
        var check = new TerrainMapCheck();
        var takeOut = new HashSet<long>();
        for (int i = 0; i < 40; i++)
        {
            // 2 s off (a bump), 2 s on, ...
            bool off = (i / 20) % 2 == 0;
            var outcome = check.Look(map, i * 0.1, 20, 5 + i * 0.3, 0, off ? 0 : 5.3, 0, 3, takeOut);
            Assert.That(outcome, Is.Not.EqualTo(TerrainCheckOutcome.TakeOut));
        }
        Assert.That(check.Look(map, 5, 20, 20, 0, 0, 0, 0.5, takeOut), Is.EqualTo(TerrainCheckOutcome.NotChecked), "too slow");
        Assert.That(check.Look(map, 5, 20, 20, 0, double.NaN, 0, 3, takeOut), Is.EqualTo(TerrainCheckOutcome.NotChecked), "no roll");
        Assert.That(check.Look(map, 5, 200, 200, 0, 0, 0, 3, takeOut), Is.EqualTo(TerrainCheckOutcome.NotChecked), "no map");
        Assert.That(takeOut, Is.Empty);
    }
}
