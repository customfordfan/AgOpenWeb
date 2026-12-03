// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using AgOpenWeb.Models;
using AgOpenWeb.Models.Base;
using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Models.Headland;
using AgOpenWeb.Models.Track;
using AgOpenWeb.Services;
using AgOpenWeb.Services.Headland;
using AgOpenWeb.Services.Threading;
using Microsoft.Extensions.Logging.Abstractions;
using NSubstitute;

namespace AgOpenWeb.ViewModels.Tests;

/// <summary>
/// Each implement keeps its own headland in each field (fork only, <see cref="HeadlandPerImplementService"/>). A tester
/// sowed with his 3 m drill on the headland made with the 8 m sprayer (24 m at the ends, 8 m at the sides: 2 2/3 drill
/// passes at the sides), Eucaliptal, 3 Dec 2026. The whole chain runs here: the real field service on temporary field
/// folders, the view model's open and close, the tool profile changed in the store, the service joined as the backend
/// joins it (<c>WebBackend.StartServices</c>); a second view model stands for the app started again.
/// </summary>
[TestFixture]
[NonParallelizable] // ConfigurationStore is a singleton
public class HeadlandPerImplementTests
{
    private string _root = null!;
    private string _dir = null!;
    private FieldService _fields = null!;
    private MainViewModel _vm = null!;
    private HeadlandPerImplementService _service = null!;
    private readonly List<string> _notices = new();
    private readonly List<(string Title, string Message, string Use, string Keep, Action Take)> _asked = new();

    private static ConfigurationStore Store => ConfigurationStore.Instance;

    [SetUp]
    public void SetUp()
    {
        ConfigurationStore.SetInstance(new ConfigurationStore());
        _notices.Clear();
        _asked.Clear();
        _root = Path.Combine(Path.GetTempPath(), "aow-hlimpl-" + Guid.NewGuid().ToString("N"));
        _dir = Path.Combine(_root, "Eucaliptal");
        Directory.CreateDirectory(_dir);
        var outer = new BoundaryPolygon();
        foreach (var (e, n) in new[] { (0.0, 0.0), (100.0, 0.0), (100.0, 200.0), (0.0, 200.0) })
            outer.Points.Add(new BoundaryPoint(e, n, 0));
        outer.UpdateBounds();
        var field = new Field
        {
            Name = "Eucaliptal", DirectoryPath = _dir,
            Origin = new Position { Latitude = 39.5, Longitude = -8.2 },
            Boundary = new Boundary { OuterBoundary = outer },
        };
        var north = new Track
        {
            Name = "A+ 15:45", Type = TrackType.ABLine, IsVisible = true,
            Points = new() { new Vec3(50, 0, 0), new Vec3(50, 100, 0) },
        };
        Services.GeoJson.GeoJsonFieldService.Save(field, tracks: new List<Track> { north });
        Sprayer();
        NewApp();
    }

    [TearDown]
    public void TearDown()
    {
        _service.Stop();
        try { Directory.Delete(_root, true); } catch { }
        ConfigurationStore.SetInstance(new ConfigurationStore());
    }

    private void NewApp()
    {
        _service?.Stop();
        _fields = new FieldService();
        var b = new MainViewModelBuilder { FieldService = _fields };
        b.SettingsService.Settings.Returns(new AppSettings { FieldsDirectory = _root });
        _vm = b.Build();
        _vm.FailureReported += _notices.Add;
        _service = new HeadlandPerImplementService(_fields, Store, new InlineUiDispatcher(),
            NullLogger<HeadlandPerImplementService>.Instance);
        _service.Notice += _notices.Add;
        _service.Ask += (t, m, u, k, take) => _asked.Add((t, m, u, k, take));
        _service.HeadlandChanged += _vm.ReloadHeadland;
        _vm.FieldFullyLoaded += _service.OnFieldLoaded;
        _service.Start();
    }

    // The tool profiles: the profile's settings are loaded before its name is set, as ToolProfileJsonService does.
    private static void Tool(string name, double width, double radius, double distance)
    {
        Store.NumSections = 1;
        Store.Tool.SetSectionWidth(0, width * 100);
        Store.Tool.Width = width;
        Store.Tool.Overlap = 0;
        Store.Guidance.UTurnRadius = radius;
        Store.Guidance.UTurnDistanceFromBoundary = distance;
        Store.ActiveToolProfileName = name;
    }

    private static void Sprayer() => Tool("Sprayer 8 m", 8, 5.4, 1.5);
    private static void Drill() => Tool("Drill 3 m", 3, 8, 2);

    private async Task OpenAsync() => await _vm.OpenFieldAsync(_dir, "Eucaliptal");

    private (double Ends, double Sides) Headland()
    {
        var seg = _vm.HeadlandSegments.Single();
        Assert.That(seg.Type, Is.EqualTo(HeadlandSegmentType.AlongPasses));
        Assert.That(_vm.HasHeadland, Is.True);
        return (seg.Offset, seg.SideOffset);
    }

    private (double Ends, double Sides) HeadlandInTheFieldsFile()
    {
        var seg = HeadlandSegmentFileService.Load(_dir).Single();
        return (seg.Offset, seg.SideOffset);
    }

    private async Task SprayersHeadlandAsync()
    {
        await OpenAsync();
        _vm.SelectedTrack = _vm.SavedTracks.Single();
        _vm.RemoteCreateHeadlandAlongPasses(24, 8);
        Assume.That(Headland(), Is.EqualTo((24.0, 8.0)));
    }

    [Test]
    public async Task The_drill_on_the_sprayers_headland_is_offered_its_own_in_whole_passes_and_each_keeps_its_own()
    {
        await SprayersHeadlandAsync();

        Drill();

        Assert.That(_asked, Has.Count.EqualTo(1), "asked once");
        var q = _asked[0];
        Assert.Multiple(() =>
        {
            Assert.That(Headland(), Is.EqualTo((24.0, 8.0)), "kept until the offer is taken");
            Assert.That(q.Title, Is.EqualTo("Headland for Drill 3 m"));
            Assert.That(q.Use, Is.EqualTo("Use 18 m and 3 m"));
            Assert.That(q.Keep, Is.EqualTo("Keep 24 m and 8 m"));
            Assert.That(q.Message, Does.Contain("18 m at the pass ends (6 passes) and 3 m at the sides (1 pass)"));
        });

        q.Take();

        Assert.Multiple(() =>
        {
            Assert.That(Headland(), Is.EqualTo((18.0, 3.0)));
            Assert.That(HeadlandInTheFieldsFile(), Is.EqualTo((18.0, 3.0)), "the field's own files hold the one in use");
            Assert.That(_vm.CurrentHeadlandLine!.Min(p => p.Northing), Is.EqualTo(18).Within(0.3), "built on the boundary");
        });

        Sprayer();
        Assert.Multiple(() =>
        {
            Assert.That(Headland(), Is.EqualTo((24.0, 8.0)), "the sprayer's own again");
            Assert.That(_vm.CurrentHeadlandLine!.Min(p => p.Northing), Is.EqualTo(24).Within(0.3));
            Assert.That(_notices, Does.Contain("Headland of Sprayer 8 m in this field: 24 m at the pass ends, 8 m at the sides"));
        });

        Drill();
        Assert.Multiple(() =>
        {
            Assert.That(Headland(), Is.EqualTo((18.0, 3.0)), "the drill's own again");
            Assert.That(_asked, Has.Count.EqualTo(1), "nothing asked: it has its own");
        });
    }

    [Test]
    public async Task Each_implement_finds_its_own_headland_when_the_field_is_opened_again_after_a_new_start()
    {
        await SprayersHeadlandAsync();
        Drill();
        _asked.Single().Take();
        await _vm.CloseFieldAsync();

        NewApp();
        Sprayer();
        await OpenAsync();
        Assert.That(Headland(), Is.EqualTo((24.0, 8.0)));
        await _vm.CloseFieldAsync();

        Drill();
        await OpenAsync();
        Assert.Multiple(() =>
        {
            Assert.That(Headland(), Is.EqualTo((18.0, 3.0)));
            Assert.That(_asked, Has.Count.EqualTo(1), "asked only the first time");
        });
    }

    [Test]
    public async Task A_change_made_in_the_Field_Builder_is_kept_for_the_implement_in_use()
    {
        await SprayersHeadlandAsync();
        Drill();                                   // keeps 24 m and 8 m: the offer not taken
        _vm.RemoteCreateHeadlandAlongPasses(21, 6); // the drill's own, made by hand
        Sprayer();
        Assert.That(Headland(), Is.EqualTo((24.0, 8.0)));
        Drill();
        Assert.That(Headland(), Is.EqualTo((21.0, 6.0)));
    }

    [Test]
    public async Task An_implement_that_keeps_the_headland_in_use_is_not_asked_again()
    {
        await SprayersHeadlandAsync();
        Drill();                 // not answered: it keeps 24 m and 8 m
        Sprayer();
        Drill();
        Assert.Multiple(() =>
        {
            Assert.That(Headland(), Is.EqualTo((24.0, 8.0)));
            Assert.That(_asked, Has.Count.EqualTo(1));
        });
    }

    [Test]
    public async Task A_field_opened_with_the_drill_on_a_headland_from_before_is_offered_the_drills_once_loaded()
    {
        await SprayersHeadlandAsync();
        await _vm.CloseFieldAsync();
        File.Delete(Path.Combine(_dir, PerImplementFile.FileName)); // a field from before this build

        Drill();
        await OpenAsync();

        Assert.Multiple(() =>
        {
            Assert.That(Headland(), Is.EqualTo((24.0, 8.0)));
            Assert.That(_asked.Single().Use, Is.EqualTo("Use 18 m and 3 m"));
        });
    }

    [Test]
    public async Task Switched_off_the_field_has_one_headland_whatever_the_implement()
    {
        Store.ForkExtras.Off |= ForkExtra.PerImplement;
        await SprayersHeadlandAsync();

        Drill();
        Sprayer();

        Assert.Multiple(() =>
        {
            Assert.That(_asked, Is.Empty);
            Assert.That(Headland(), Is.EqualTo((24.0, 8.0)));
            Assert.That(File.Exists(Path.Combine(_dir, PerImplementFile.FileName)), Is.False);
        });
    }
}
