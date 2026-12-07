// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using AgOpenWeb.SlideSimulator;

namespace AgOpenWeb.SlideSimulator.Tests;

/// <summary>Every implement type sliding, each cause on its own: the plan's phase 2 "Builds".</summary>
public class SlideTests
{
    private static IEnumerable<ImplementSpec> Every() => new[]
    {
        ImplementSpec.ThreePointTool, ImplementSpec.FrontBoom, ImplementSpec.DrawbarPlanter,
        ImplementSpec.SemiMountedDrill, ImplementSpec.TowBetweenSeeder,
    };

    [TestCaseSource(nameof(Every))]
    public void On_flat_firm_ground_every_implement_follows_the_tractor_onto_the_line(ImplementSpec implement)
    {
        var (_, rec) = Drive.Run(Courses.Flat(), implement, Units.Mph(10));
        var settled = rec.Between(100, 380);
        Assert.That(settled.Select(t => t.WorkOffPath).P95Abs(), Is.LessThan(0.03));
        Assert.That(settled.Select(t => t.ImplementSlip).P95Abs() * Drive.Deg, Is.LessThan(0.2));
    }

    [TestCaseSource(nameof(Every))]
    public void On_a_side_hill_every_implement_slides_and_the_tractor_crabs_downhill(ImplementSpec implement)
    {
        var (_, rec) = Drive.Run(Courses.SideHill(8), implement, Units.Mph(10));
        var settled = rec.Between(150, 380);
        Assert.That(settled.Select(t => t.RearSlip).Mean() * Drive.Deg, Is.InRange(0.5, 2.5), "the rear axle crabs downhill");
        Assert.That(Math.Abs(settled.Select(t => t.PivotOffPath).Mean()), Is.LessThan(0.03), "the tractor holds its line");
        if (implement.Trailed)
        {
            Assert.That(settled.Select(t => t.ImplementSlip).Mean() * Drive.Deg, Is.InRange(0.5, 3.0));
            Assert.That(settled.Select(t => t.WorkOffPath).Mean(), Is.InRange(0.05, 0.6), "the implement sits downhill");
        }
        else if (implement.Linkage == Linkage.RearMounted)
            Assert.That(settled.Select(t => t.WorkOffPath).Mean(), Is.InRange(0.01, 0.2), "behind a crabbing axle, downhill");
        else
            Assert.That(settled.Select(t => t.WorkOffPath).Mean(), Is.InRange(-0.3, -0.03), "ahead of a crabbing axle, uphill");
    }

    [Test]
    public void A_trailed_implements_steady_slip_on_a_side_hill_is_its_side_forces_against_its_grip()
    {
        // the moments about the pin balance: c F + o B = (b C_tyres + o C_openers) slip, with F the weight across the
        // sloping body (W sin roll); the simulator must come to exactly that
        var implement = ImplementSpec.DrawbarPlanter;
        var s = implement.Tool;
        var (_, rec) = Drive.Run(Courses.SideHill(8), implement, Units.Mph(6));
        var settled = rec.Between(200, 380);
        double roll = settled.Select(t => t.ImplementRollDeg).Mean() * Math.PI / 180;
        double w = s.Mass * SlidingRig.G;
        double expected = (s.ToCg * w * Math.Sin(roll) + s.ToOpeners * s.OpenerSidePull)
            / (s.ToAxle * s.Cornering * w * s.WheelShare + s.ToOpeners * s.OpenerStiffness);
        Assert.That(settled.Select(t => t.ImplementSlip).Mean(), Is.EqualTo(expected).Within(0.03 * expected));
    }

    [Test]
    public void Loose_ground_lets_the_implement_slide_further()
    {
        var firm = Drive.Run(Courses.SideHill(8), ImplementSpec.DrawbarPlanter, Units.Mph(10)).Rec.Between(150, 380);
        var sand = Drive.Run(Courses.SideHill(8, new SoilMap(grip: 0.6)), ImplementSpec.DrawbarPlanter, Units.Mph(10)).Rec.Between(150, 380);
        double ratio = sand.Select(t => t.ImplementSlip).Mean() / firm.Select(t => t.ImplementSlip).Mean();
        Assert.That(ratio, Is.EqualTo(1 / 0.6).Within(0.1));
    }

    [Test]
    public void A_sandy_strip_takes_about_a_fifth_off_the_tractors_turn()
    {
        // the plan's "sandy strip, steering slip 20 % lower": the same curve, firm and in sand
        static double Eta(SoilMap soil)
        {
            var path = GuidePath.From(0, 0, 0).Straight(60).Arc(25, 90).Straight(60);
            var c = new Course("curve", new PlaneGround(0, 90, soil), path);
            var rec = Drive.Run(c, ImplementSpec.ThreePointTool, Units.Mph(8)).Rec;
            return rec.Between(75, 90).Select(t => t.SteeringSlip).Where(double.IsFinite).Mean();
        }
        double firm = Eta(new SoilMap());
        double sand = Eta(new SoilMap(grip: 0.6));
        Assert.That(sand / firm, Is.InRange(0.70, 0.90));
    }

    [Test]
    public void The_hidden_soil_bias_pulls_the_implement_off_the_line_on_flat_ground()
    {
        // 1 % of the weight pulling east, the pass going north: the implement goes east (right)
        var soil = new SoilMap(biasEast: 0.01);
        var rec = Drive.Run(new Course("flat", PlaneGround.Flat(soil), GuidePath.From(0, 0, 0).Straight(400)),
            ImplementSpec.DrawbarPlanter, Units.Mph(10)).Rec.Between(150, 380);
        Assert.That(rec.Select(t => t.ImplementSlip).Mean() * Drive.Deg, Is.InRange(0.05, 0.5));
        Assert.That(rec.Select(t => t.WorkOffPath).Mean(), Is.GreaterThan(0.01));
    }

    [Test]
    public void The_wandering_bias_differs_from_place_to_place_and_is_the_same_for_one_seed()
    {
        var a = new SoilMap(wanderingBias: 0.01, seed: 7);
        var b = new SoilMap(wanderingBias: 0.01, seed: 7);
        var points = Enumerable.Range(0, 50).Select(i => a.At(i * 13.0, i * 7.0)).ToList();
        Assert.That(points.Select(p => p.BiasEast).Distinct().Count(), Is.GreaterThan(40));
        Assert.That(points.Select(p => Math.Abs(p.BiasEast)).Max(), Is.LessThan(0.02));
        Assert.That(b.At(13, 7), Is.EqualTo(a.At(13, 7)));
    }

    [Test]
    public void Openers_in_the_ground_hold_the_implement_and_a_side_pull_of_angled_openers_moves_it()
    {
        var inWork = Drive.Run(Courses.SideHill(8), ImplementSpec.DrawbarPlanter, Units.Mph(6)).Rec.Between(150, 380);
        var lifted = Drive.Run(Courses.SideHill(8), ImplementSpec.DrawbarPlanter, Units.Mph(6), inWork: false).Rec.Between(150, 380);
        Assert.That(lifted.Select(t => t.ImplementSlip).Mean(), Is.GreaterThan(1.15 * inWork.Select(t => t.ImplementSlip).Mean()));

        var pulling = ImplementSpec.DrawbarPlanter with { Tool = ImplementSpec.DrawbarPlanter.Tool with { OpenerSidePull = 2000 } };
        var flat = Drive.Run(Courses.Flat(), pulling, Units.Mph(6)).Rec.Between(150, 380);
        Assert.That(flat.Select(t => t.WorkOffPath).Mean(), Is.GreaterThan(0.02));
    }

    [Test]
    public void Going_down_a_grade_the_implement_pushes_the_tractor_and_going_up_it_pulls()
    {
        // lifted (no draft) on a 12 % grade: down it the implement's weight outruns its rolling resistance and the
        // drawbar pushes the tractor; up it the drawbar pulls
        static double Pull(double grade)
        {
            var path = GuidePath.From(0, 0, 0).Straight(300);
            var c = new Course("grade", new PathAlignedSlope(path, 3, grade), path);
            var (sim, _) = Drive.Run(c, ImplementSpec.DrawbarPlanter, Units.Mph(8), inWork: false, seconds: 30);
            return sim.Rig.DrawbarPull;
        }
        double down = Pull(12), up = Pull(-12), level = Pull(0);
        // 7500 kg: W·sin(6.8°) ≈ 8.7 kN, the rolling resistance 0.08 of 80 % on the wheels ≈ 4.7 kN
        Assert.That(down, Is.LessThan(-2000), "pushes going down");
        Assert.That(up, Is.GreaterThan(10000), "pulls going up");
        Assert.That(level, Is.InRange(2000, 8000), "rolling resistance alone on the level");
    }

    [Test]
    public void A_tow_between_slides_at_both_joints()
    {
        var (sim, rec) = Drive.Run(Courses.SideHill(8), ImplementSpec.TowBetweenSeeder, Units.Mph(10));
        Assert.That(sim.Rig.TrailedBodies, Is.EqualTo(2));
        Assert.That(sim.Rig.BodySlip(0) * Drive.Deg, Is.GreaterThan(0.5), "the tank");
        Assert.That(sim.Rig.BodySlip(1) * Drive.Deg, Is.GreaterThan(0.5), "the tool");
        var planter = Drive.Run(Courses.SideHill(8), ImplementSpec.DrawbarPlanter, Units.Mph(10)).Rec.Between(150, 380);
        Assert.That(rec.Between(150, 380).Select(t => t.WorkOffPath).Mean(),
            Is.GreaterThan(planter.Select(t => t.WorkOffPath).Mean()), "two joints, two slides");
    }

    [Test]
    public void In_a_curve_a_trailed_implement_cuts_inside_and_a_front_one_swings_outside()
    {
        // flat ground, a 40 m left turn of 120°: the outside is the right
        var path = GuidePath.From(0, 0, 0).Straight(60).Arc(40, -120).Straight(60);
        var c = new Course("curve", PlaneGround.Flat(), path);
        double mid = 60 + 40 * 2 * Math.PI / 3 * 0.75;
        var trailed = Drive.Run(c, ImplementSpec.DrawbarPlanter, Units.Mph(5)).Rec.Between(mid - 5, mid + 5);
        var front = Drive.Run(c, ImplementSpec.FrontBoom, Units.Mph(5)).Rec.Between(mid - 5, mid + 5);
        // the geometry: a point trailing L behind a pin on radius R runs on √(R² − L²); one h ahead of the rear axle on √(R² + h²)
        double pinR = Math.Sqrt(40 * 40 + 1.3 * 1.3);
        double cut = Math.Sqrt(pinR * pinR - 5.4 * 5.4) - 40;
        double h = 3.0 + 1.3 + 1.2;
        double swing = Math.Sqrt(40 * 40 + h * h) - 40;
        Assert.That(trailed.Select(t => t.WorkOffPath).Mean(), Is.EqualTo(cut).Within(0.08));
        Assert.That(front.Select(t => t.WorkOffPath).Mean(), Is.EqualTo(swing).Within(0.08));
    }

    [Test]
    public void A_mounted_implement_with_loose_check_chains_sways_downhill_within_its_play()
    {
        var swaying = ImplementSpec.ThreePointTool with { SwayPlay = 0.05 };
        var locked = Drive.Run(Courses.SideHill(8), ImplementSpec.ThreePointTool, Units.Mph(8)).Rec.Between(150, 380);
        var loose = Drive.Run(Courses.SideHill(8), swaying, Units.Mph(8)).Rec.Between(150, 380);
        double extra = loose.Select(t => t.WorkOffPath).Mean() - locked.Select(t => t.WorkOffPath).Mean();
        Assert.That(extra, Is.InRange(0.02, 0.051));
    }

    [Test]
    public void A_steering_that_misses_reaches_only_its_share_of_the_angle_asked()
    {
        var tractor = TractorSpec.RowCrop with { Steering = new SteeringSpec(Reach: 0.85) };
        var rig = new SlidingRig(tractor, ImplementSpec.ThreePointTool, PlaneGround.Flat());
        rig.Place(0, 0, 0, 3);
        for (int i = 0; i < 2000; i++) rig.Step(10);
        Assert.That(rig.WheelDeg, Is.EqualTo(8.5).Within(0.01));
    }
}
