// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

namespace AgOpenWeb.SlideSimulator.Tests;

/// <summary>
/// Phase 7b's gate: the ground the app's simulator drives on with *Add realistic roll, pitch and side draft* ticked
/// (<see cref="AverageField"/>, an ordinary field's gentle side hills, swells and bumps) gives a drawbar implement's slip
/// the same signature as the slide simulator's own side hill: the same machine, the same physics, so the same
/// centimetres of slide per degree of roll, and no more unexplained wander or second-to-second change than a field has.
/// </summary>
[TestFixture]
public class AverageFieldSignatureTests
{
    private static SlipSignature Signature(Course course, double seconds = 600)
    {
        var sim = Sim.On(course, ImplementSpec.DrawbarPlanter, Units.Mph(8), new SensorSpec());
        var w = new StringWriter();
        using (var log = new ImplementLogWriter(w, sim.Rig, sim.Path)) sim.Run(seconds, log);
        return SlipSignature.From(ImplementLogReader.Read(new StringReader(w.ToString())));
    }

    [TestCase(1)]
    [TestCase(2)]
    [TestCase(3)]
    public void The_average_fields_slip_resembles_the_slide_simulators_side_hill(int seed)
    {
        var field = Signature(new Course("average field", new AverageField(seed), GuidePath.From(0, 0, 0).Straight(2200)));
        var reference = Signature(Courses.SlopeChangesSides());
        TestContext.Out.WriteLine("average field: " + field.Describe() + "side hill:     " + reference.Describe());

        Assert.That(field.RollP95 - field.RollP5, Is.InRange(1.5, 9.0), "an ordinary field's roll, no big side hills");
        Assert.That(field.CmPerDegRoll, Is.EqualTo(reference.CmPerDegRoll).Within(Math.Max(0.5, 0.4 * Math.Abs(reference.CmPerDegRoll))),
            "the same machine slides as much per degree on either ground");
        Assert.That(field.JitterCm, Is.EqualTo(reference.JitterCm).Within(Math.Max(0.7, reference.JitterCm)), "change in a second");
        Assert.That(field.NoiseCm, Is.LessThan(reference.NoiseCm + Math.Max(1.0, reference.NoiseCm)), "unexplained wander");
    }
}
