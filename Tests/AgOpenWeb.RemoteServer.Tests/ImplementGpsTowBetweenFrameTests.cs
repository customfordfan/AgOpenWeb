// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using System.IO;
using AgOpenWeb.Models;
using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Models.State;
using AgOpenWeb.Services;
using AgOpenWeb.Services.Interfaces;
using NSubstitute;
using NUnit.Framework;

namespace AgOpenWeb.RemoteServer.Tests;

/// <summary>
/// A GPS on a tow-between tool (fork only): the Status frame's tail ends with the tool being a tow-between one (u8) and
/// its antenna's place behind the cart's hitch (f32), and the Tick ends, after the implement part, with the cart's hitch
/// against the model's working centre (f32 across, f32 along; NaN otherwise). The Status frame's last byte after them is the
/// sim bar's realistic roll, pitch and side draft (phase 7b). A page reads each only when the frame has
/// it, so a page and a host of either side of the change still read each other.
/// </summary>
[TestFixture]
public class ImplementGpsTowBetweenFrameTests
{
    private static SceneProjector Projector()
    {
        var settings = Substitute.For<ISettingsService>();
        settings.Settings.Returns(new AppSettings { FieldsDirectory = "" });
        var autoSteer = Substitute.For<IAutoSteerService>();
        autoSteer.LastSteerData.Returns(new SteerModuleData(0, 0, 0, false, false, false, false, 0));
        var persist = Substitute.For<IPersistentStateService>();
        persist.State.Returns(new PersistentAppState());
        var udp = Substitute.For<IUdpCommunicationService>();
        udp.GetLocalIpAddresses().Returns(new[] { "192.168.5.10" });
        return new SceneProjector(new ApplicationState(), Substitute.For<ISectionControlService>(),
            Substitute.For<IToolPositionService>(), new ConfigurationStore(), Substitute.For<ICoverageMapService>(),
            Substitute.For<IJobService>(), Substitute.For<IConfigurationService>(), autoSteer,
            Substitute.For<ISmartWasCalibrationService>(), udp,
            Substitute.For<INtripProfileService>(), Substitute.For<IFieldService>(), settings,
            Substitute.For<IVehicleProfileService>(), persist);
    }

    private static ImplementGpsDto Gps(bool towBetween, double behindHitch) => new(
        true, "", "192.168.5.77", "PANDA", true, 10, 4, 20, 0.8, true, 0, 1.5, 0.3, 0.3,
        true, 0.12, 0.0, 1.0, 0.5, "", 0, "ImplementGps/x.csv", 10, 2.0, 0.4, false, 0, 0.9, !towBetween,
        TowBetween: towBetween, AntennaBehindHitch: behindHitch);

    [Test]
    public void The_status_frame_ends_with_the_tow_between_flag_and_the_antennas_place_behind_the_carts_hitch()
    {
        var status = Projector().BuildStatus();
        byte[] tbt = WireCodec.EncodeStatus(status with { ImplementGps = Gps(true, 1.6) });
        byte[] trailing = WireCodec.EncodeStatus(status with { ImplementGps = Gps(false, 0) });
        byte[] off = WireCodec.EncodeStatus(status);
        Assert.Multiple(() =>
        {
            Assert.That(tbt[^7], Is.EqualTo(1));
            Assert.That(BitConverter.ToSingle(tbt, tbt.Length - 6), Is.EqualTo(1.6f));
            Assert.That(trailing[^7], Is.EqualTo(0));
            Assert.That(off[^7], Is.EqualTo(0), "written with the implement GPS off too");
            Assert.That(BitConverter.ToSingle(off, off.Length - 6), Is.EqualTo(0f));
        });
    }

    [Test]
    public void The_status_frame_ends_with_the_sim_bars_realistic_roll_pitch_and_side_draft()
    {
        var status = Projector().BuildStatus();
        Assert.Multiple(() =>
        {
            Assert.That(WireCodec.EncodeStatus(status with { SimRealistic = true })[^2], Is.EqualTo(1));
            Assert.That(WireCodec.EncodeStatus(status)[^2], Is.EqualTo(0));
            Assert.That(WireCodec.EncodeStatus(status)[^1], Is.EqualTo(0), "then no implement steering (phase 8)");
            string js = File.ReadAllText(Path.Combine(WwwRoot(), "transport.js"));
            Assert.That(js, Does.Contain("const simRealistic = o < dv.byteLength && !!u8();"),
                "read only when the frame has it: a host from before it still works");
        });
    }

    [Test]
    public void The_tick_ends_with_the_carts_hitch_after_the_implement_part()
    {
        var tick = Projector().BuildTick(1);
        byte[] none = WireCodec.EncodeTick(tick);
        byte[] tbt = WireCodec.EncodeTick(tick with { ImplementPose = new ImplementPoseDto(1, 0.1, 0, 2, 0.3, 1.6, 0.1, -0.05, 0.9) });
        Assert.Multiple(() =>
        {
            Assert.That(BitConverter.ToSingle(none, none.Length - 8), Is.NaN, "no implement: NaN");
            Assert.That(BitConverter.ToSingle(tbt, tbt.Length - 8), Is.EqualTo(-0.05f));
            Assert.That(BitConverter.ToSingle(tbt, tbt.Length - 4), Is.EqualTo(0.9f));
            Assert.That(BitConverter.ToSingle(tbt, tbt.Length - 12), Is.EqualTo(0.1f), "the age just before them, as before");
        });
    }

    [Test]
    public void The_page_reads_them_only_when_the_frame_has_them()
    {
        string js = File.ReadAllText(Path.Combine(WwwRoot(), "transport.js"));
        Assert.Multiple(() =>
        {
            Assert.That(js, Does.Contain("if (o + 8 <= dv.byteLength) { ip.hitchAcross = f32(); ip.hitchAlong = f32(); }"));
            Assert.That(js, Does.Contain("if (o + 5 <= dv.byteLength) {\n            const towBetween = !!u8(), antennaBehindHitch = f32();")
                .Or.Contain("if (o + 5 <= dv.byteLength) {\r\n            const towBetween = !!u8(), antennaBehindHitch = f32();"));
            int times = js.IndexOf("const workS = f64(), sectionsOnS = f64();", StringComparison.Ordinal);
            int tbt = js.IndexOf("const towBetween = !!u8()", StringComparison.Ordinal);
            Assert.That(tbt, Is.GreaterThan(times), "after the two times, in WireCodec's order");
        });
    }

    private static string WwwRoot()
    {
        var dir = new DirectoryInfo(TestContext.CurrentContext.TestDirectory);
        while (dir != null && !Directory.Exists(Path.Combine(dir.FullName, "Shared", "AgOpenWeb.RemoteServer", "wwwroot")))
            dir = dir.Parent;
        Assert.That(dir, Is.Not.Null, "the repository root was not found above the test directory");
        return Path.Combine(dir!.FullName, "Shared", "AgOpenWeb.RemoteServer", "wwwroot");
    }

    [Test]
    public void The_status_frame_ends_with_the_implement_steering_as_the_page_reads_it()
    {
        var status = Projector().BuildStatus() with
        {
            ImplementSteer = new ImplementSteerDto(1 | 2 | 8, "", 0.021, 0.018, 0.9, 0.7, 1.1, 1.6,
                [10f, 11f], [20f, 21f], 0.013, 1.25),
        };
        byte[] frame = WireCodec.EncodeStatus(status);
        // from the end: f32 the borrowed roll, f32 the average, n pairs of f32 (16), i32 n, six f32 (24), the why-not string (empty), u8 flags, u8 there
        int rollAt = frame.Length - 4, avgAt = rollAt - 4, pathAt = avgAt - 16, nAt = pathAt - 4, floatsAt = nAt - 24;
        Assert.Multiple(() =>
        {
            Assert.That(BitConverter.ToInt32(frame, nAt), Is.EqualTo(2));
            Assert.That(BitConverter.ToSingle(frame, pathAt), Is.EqualTo(10f));
            Assert.That(BitConverter.ToSingle(frame, pathAt + 4), Is.EqualTo(20f), "east then north");
            Assert.That(BitConverter.ToSingle(frame, floatsAt), Is.EqualTo(0.021f), "the error now");
            Assert.That(BitConverter.ToSingle(frame, floatsAt + 20), Is.EqualTo(1.6f), "the plan's time");
            Assert.That(BitConverter.ToSingle(frame, avgAt), Is.EqualTo(0.013f), "the implement's average");
            Assert.That(BitConverter.ToSingle(frame, rollAt), Is.EqualTo(1.25f), "the roll borrowed for it, last");
            string js = File.ReadAllText(Path.Combine(WwwRoot(), "transport.js"));
            Assert.That(js, Does.Contain("if (o < dv.byteLength && u8()) {\n            const flags = u8(), whyNot = str();"),
                "read only when the frame has it");
            Assert.That(js, Does.Contain("const average = o + 4 <= dv.byteLength ? f32() : NaN;"),
                "the average read only when the frame has it: a host from before it sends none");
            Assert.That(js, Does.Contain("const borrowedRoll = o + 4 <= dv.byteLength ? f32() : NaN;"));
        });
    }
}
