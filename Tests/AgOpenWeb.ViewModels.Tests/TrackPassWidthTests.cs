// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using AgOpenWeb.Models.Base;
using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Models.Track;
using NSubstitute;

namespace AgOpenWeb.ViewModels.Tests;

/// <summary>
/// A track keeps the pass width its pass and nudge were counted in, so another implement reads no nudge nobody made
/// (fork only; <c>TrackPassPositionTests</c> in Models for the reading). A tester's track was saved on pass -16 with
/// an 8 m boom and opened with a 3 m drill: the pass label read "100 cm&gt;" and the whole day ran 1 m right of the
/// line (Eucaliptal, 3 Dec 2026).
/// </summary>
[TestFixture, NonParallelizable] // the static configuration store's implement
public class TrackPassWidthTests
{
    private int _sections;
    private double _section0, _overlap;

    [SetUp]
    public void SetUp()
    {
        var config = ConfigurationStore.Instance;
        _sections = config.NumSections;
        _section0 = config.Tool.GetSectionWidth(0);
        _overlap = config.Tool.Overlap;
    }

    [TearDown]
    public void TearDown()
    {
        var config = ConfigurationStore.Instance;
        config.NumSections = _sections;
        config.Tool.SetSectionWidth(0, _section0);
        config.Tool.Overlap = _overlap;
    }

    private static void UseImplement(double widthM)
    {
        var config = ConfigurationStore.Instance;
        config.NumSections = 1;
        config.Tool.SetSectionWidth(0, widthM * 100.0); // cm
        config.Tool.Overlap = 0;
    }

    private static Track AB(double nudgeDistance = 0, double passWidth = 0, string name = "A+ 15:45") => new()
    {
        Name = name,
        Points = new List<Vec3> { new(0, 0, 0), new(0, 100, 0) },
        NudgeDistance = nudgeDistance,
        PassWidth = passWidth,
    };

    [Test]
    public void A_track_saved_with_an_8_m_boom_opens_with_a_3_m_drill_without_a_nudge()
    {
        UseImplement(3);
        var builder = new MainViewModelBuilder();
        var vm = builder.Build();
        var track = AB(nudgeDistance: -128, passWidth: 8);

        vm.SelectedTrack = track;

        builder.GpsPipelineService.Received().SetActiveTrack(track, -42, Arg.Is<double>(d => Math.Abs(d) < 1e-9));
        builder.GpsPipelineService.DidNotReceive().SetActiveTrack(track, -43, Arg.Any<double>());
    }

    [Test]
    public void Saving_keeps_the_width_and_the_next_implement_keeps_the_nudge()
    {
        string dir = Path.Combine(Path.GetTempPath(), "aow-passwidth-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(dir);
        try
        {
            UseImplement(8);
            var builder = new MainViewModelBuilder();
            builder.FieldService.ActiveField.Returns(new AgOpenWeb.Models.Field { Name = "F", DirectoryPath = dir });
            var vm = builder.Build();
            var track = AB();
            vm.SavedTracks.Add(track);
            vm.SelectedTrack = track;
            // the cycle's mirror for this track: pass -16 and a nudge of 0.2 m right, with the 8 m boom
            vm.State.Guidance.ActiveTrack = track;
            vm.State.Guidance.HowManyPathsAway = -16;
            vm.State.Guidance.NudgeOffset = 0.2;

            vm.SaveTracksToFile();
            Assert.That(track.NudgeDistance, Is.EqualTo(-127.8).Within(1e-9));
            Assert.That(track.PassWidth, Is.EqualTo(8).Within(1e-9));

            // the next day, the 3 m drill: the 0.2 m stays the 0.2 m
            UseImplement(3);
            vm.SelectedTrack = null;
            builder.GpsPipelineService.ClearReceivedCalls();
            vm.SelectedTrack = track;
            builder.GpsPipelineService.Received().SetActiveTrack(track, -42, Arg.Is<double>(d => Math.Abs(d - 0.2) < 1e-9));
        }
        finally { try { Directory.Delete(dir, true); } catch (IOException) { } }
    }

    [Test]
    public void Swap_AB_mirrors_the_pass_in_the_width_it_was_counted_in()
    {
        UseImplement(3);
        var vm = new MainViewModelBuilder().Build();
        var selected = AB();
        var other = AB(nudgeDistance: 3 * 8 + 0.5, passWidth: 8);   // pass 3 of the boom, 0.5 m right
        vm.SavedTracks.Add(selected);
        vm.SavedTracks.Add(other);
        vm.SelectedTrack = selected;

        vm.SwapTrackABAt(1);   // the tracks manager's Swap A/B, on a track not being driven

        // pass 3 right of A->B, 0.5 m nudged, is pass -4 left of B->A with -0.5: still in passes of 8 m
        Assert.That(other.PassWidth, Is.EqualTo(8).Within(1e-9));
        Assert.That(other.NudgeDistance, Is.EqualTo(-4 * 8 - 0.5).Within(1e-9));
        var (pass, nudge) = TrackPassPosition.Read(other, 8);
        Assert.That(pass, Is.EqualTo(-4));
        Assert.That(nudge, Is.EqualTo(-0.5).Within(1e-9));
    }

    // A line chosen anew goes to the pipeline with its own pass and nudge, and keeps them until a cycle has taken it:
    // State.Guidance is the cycle's and holds the last line's until then. The cycle button pushed the line a second time
    // with the last line's pass and nudge: a tester's A+300 opened with the Boundary Curve's -0.656 m, and A+351 after it
    // (Couto da Ribeira, 5 Dec 2026).

    /// <summary>The last track, pass and nudge the view model gave the pipeline.</summary>
    private static (object? Track, int Pass, double Nudge) LastPush(MainViewModelBuilder builder)
    {
        var args = builder.GpsPipelineService.ReceivedCalls()
            .Last(c => c.GetMethodInfo().Name == "SetActiveTrack").GetArguments();
        return (args[0], (int)args[1]!, (double)args[2]!);
    }

    /// <summary>The Boundary Curve driven on pass 10, 0.6 m left, and a line left on pass 12, 0.4 m right, in 3 m passes.</summary>
    private static (MainViewModel Vm, Track Curve, Track Next) DrivingTheCurve(MainViewModelBuilder builder)
    {
        UseImplement(3);
        var vm = builder.Build();
        var curve = AB(nudgeDistance: 10 * 3 - 0.6, passWidth: 3, name: "Boundary Curve");
        var next = AB(nudgeDistance: 12 * 3 + 0.4, passWidth: 3, name: "A+300");
        vm.SavedTracks.Add(curve);
        vm.SavedTracks.Add(next);
        vm.SelectedTrack = curve;
        vm.State.Guidance.ActiveTrack = curve;   // the cycle has run on the curve
        vm.State.Guidance.HowManyPathsAway = 10;
        vm.State.Guidance.NudgeOffset = -0.6;
        builder.GpsPipelineService.ClearReceivedCalls();
        return (vm, curve, next);
    }

    [Test]
    public void The_cycle_button_gives_the_next_line_its_own_pass_and_nudge_not_the_last_lines()
    {
        var builder = new MainViewModelBuilder();
        var (vm, _, next) = DrivingTheCurve(builder);

        vm.CycleABLinesCommand!.Execute(null);

        Assert.That(vm.SelectedTrack, Is.SameAs(next));
        var (track, pass, nudge) = LastPush(builder);
        Assert.That(track, Is.SameAs(next));
        Assert.That(pass, Is.EqualTo(12));
        Assert.That(nudge, Is.EqualTo(0.4).Within(1e-9));
        builder.GpsPipelineService.DidNotReceive().SetActiveTrack(next, 10, Arg.Any<double>());
    }

    [Test]
    public void A_push_before_the_cycle_has_run_keeps_the_chosen_lines_own_pass_and_nudge_and_after_it_the_cycles()
    {
        var builder = new MainViewModelBuilder();
        var (vm, _, next) = DrivingTheCurve(builder);

        vm.SelectedTrack = next;                    // chosen from the list
        vm.OffsetFixZeroCommand!.Execute(null);    // the guidance pushed again before any cycle has run

        var (track, pass, nudge) = LastPush(builder);
        Assert.That(track, Is.SameAs(next));
        Assert.That(pass, Is.EqualTo(12));
        Assert.That(nudge, Is.EqualTo(0.4).Within(1e-9));

        // the cycle has run on it, and a lateral move took it to pass 13: that is what is pushed again
        vm.State.Guidance.ActiveTrack = next;
        vm.State.Guidance.HowManyPathsAway = 13;
        vm.State.Guidance.NudgeOffset = 0.4;
        vm.OffsetFixZeroCommand!.Execute(null);

        (track, pass, nudge) = LastPush(builder);
        Assert.That(track, Is.SameAs(next));
        Assert.That(pass, Is.EqualTo(13));
        Assert.That(nudge, Is.EqualTo(0.4).Within(1e-9));
    }

    [Test]
    public void Swap_AB_of_a_line_just_chosen_mirrors_its_own_pass_not_the_last_lines()
    {
        var builder = new MainViewModelBuilder();
        var (vm, _, next) = DrivingTheCurve(builder);
        vm.SelectedTrack = next;

        vm.SwapTrackABAt(1);   // before any cycle has run on it

        // pass 12 right of A->B, 0.4 m nudged, is pass -13 left of B->A with -0.4
        var (track, pass, nudge) = LastPush(builder);
        Assert.That(track, Is.SameAs(next));
        Assert.That(pass, Is.EqualTo(-13));
        Assert.That(nudge, Is.EqualTo(-0.4).Within(1e-9));
    }
}
