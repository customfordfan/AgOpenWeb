// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using System.Collections.Generic;
using System.IO;
using System.Globalization;
using System.Linq;
using AgOpenWeb.Models;
using AgOpenWeb.Models.Configuration;
using AgOpenWeb.Models.HandTests;
using AgOpenWeb.Models.State;
using AgOpenWeb.Services;
using AgOpenWeb.Services.HandTests;
using AgOpenWeb.Services.Interfaces;
using AgOpenWeb.ViewModels;

namespace AgOpenWeb.RemoteWiring;

/// <summary>
/// Prepares a hand test (fork only, pack version 2, <see cref="HandTestSetup"/>) when the operator says Prepare, by
/// the paths a screen uses: it checks what the test needs (the simulator, the real receiver, RTK; switched by the
/// operator, never by the app), loads the vehicle and tool profiles (<c>ProfilePicker</c>, as the profile picker),
/// makes the test's copy of the field (<see cref="HandTestFieldCopy"/>), opens the field (<c>field.openOnly</c>, as
/// Field Operations), chooses the track (<see cref="MainViewModel.SelectTrackAt"/>, as the tracks list) and puts the
/// simulator at the test's start, standing (<see cref="MainViewModel.SetSimulatorCoordinates"/>, as the simulator's
/// GPS dialog, then its heading, as the field move puts it back). Each is
/// told on the screen as it is done; the first that cannot be done stops it, and says why. When the test ends, the
/// profiles it loaded are put back.
/// <para>
/// It never turns on AutoSteer, the sections, Bench or Free Drive, never switches the simulator, writes no field but
/// the test's own copy and deletes nothing. It changes nothing while AutoSteer is on, nor with a real receiver while the
/// tractor moves.
/// </para>
/// <para>Thread: the host loop only (the web commands run there; its wait for the field is a host-loop timer).</para>
/// </summary>
internal sealed class HandTestSetupRunner
{
    /// <summary>How long a field may take to open before the setup stops.</summary>
    public static readonly TimeSpan OpenTimeout = TimeSpan.FromSeconds(20);

    /// <summary>The fastest a real tractor may go while the setup changes its field, line or profiles, km/h.</summary>
    public const double MaxSpeedKmh = 1.0;

    private readonly HandTestService _tests;
    private readonly MainViewModel _vm;
    private readonly ApplicationState _state;
    private readonly ConfigurationStore _store;
    private readonly IConfigurationService _config;
    private readonly IFieldService _fields;
    private readonly Func<string> _fieldsRoot;
    private readonly Action<string> _openField;
    private readonly Action<string> _toast;
    private readonly IUiTimer _wait;
    private readonly IGpsSimulationService _sim;

    private HandTestSetup? _setup;
    private int _testId;
    private string _done = "";
    private string _restoreVehicle = "", _restoreTool = "";
    private DateTimeOffset _openBy;

    public HandTestSetupRunner(HandTestService tests, MainViewModel vm, ConfigurationStore store, IConfigurationService config,
        IFieldService fields, Func<string> fieldsRoot, Action<string> openField, Action<string> toast, IUiTimerFactory timers,
        IGpsSimulationService sim)
    {
        _sim = sim;
        _tests = tests;
        _vm = vm;
        _state = vm.State;
        _store = store;
        _config = config;
        _fields = fields;
        _fieldsRoot = fieldsRoot;
        _openField = openField;
        _toast = toast;
        _wait = timers.Create();
        _wait.Interval = TimeSpan.FromMilliseconds(250);
        _wait.Tick += (_, _) => WaitForField();
        tests.Ended += PutBack;
    }

    /// <summary>The operator said Prepare: the test being done is prepared, or the screen says why not.</summary>
    public void Prepare()
    {
        if (_tests.Running is not { Setup: HandTestSetupStage.Planned or HandTestSetupStage.Failed } run
            || _tests.Pack?.Find(run.Id)?.Setup is not { } setup)
            return;
        _wait.Stop();
        _setup = setup;
        _testId = run.Id;
        _done = "";
        _restoreVehicle = _restoreTool = "";
        _tests.SetupBegun();

        if (WhyNotNow(setup) is { } notNow) { Fail(notNow); return; }

        // The profiles, the outgoing pair saved first (as the profile picker does).
        string vehicle = setup.Vehicle.Length > 0 ? setup.Vehicle : _store.ActiveVehicleProfileName;
        string tool = setup.Tool.Length > 0 ? setup.Tool : _store.ActiveToolProfileName;
        if (vehicle != _store.ActiveVehicleProfileName || tool != _store.ActiveToolProfileName)
        {
            _tests.SetupDoing($"Loading the profiles {vehicle} and {tool}");
            string wasVehicle = _store.ActiveVehicleProfileName, wasTool = _store.ActiveToolProfileName;
            if (AgOpenWeb.Services.Profile.ProfilePicker.Apply(_store, _config, "profile.load", vehicle + "\t" + tool) is { } why)
            {
                Fail(why);
                return;
            }
            _restoreVehicle = wasVehicle;
            _restoreTool = wasTool;
            Did($"profiles {vehicle} and {tool} loaded");
        }

        // The test's copy of the field, made once.
        if (setup.Copy.Length > 0)
        {
            _tests.SetupDoing($"Making the field {setup.Copy} from {setup.Field}");
            var (made, refusal) = HandTestFieldCopy.Ensure(_fields, _fieldsRoot(), setup, run.Id, DateTimeOffset.UtcNow);
            if (refusal is not null) { Fail(refusal); return; }
            if (made == HandTestFieldCopy.Outcome.Made) Did($"field {setup.Copy} made from {setup.Field}");
        }

        string field = setup.FieldToOpen;
        if (field.Length > 0 && OpenFieldName() != field)
        {
            _tests.SetupDoing($"Opening the field {field}");
            _openBy = DateTimeOffset.UtcNow + OpenTimeout;
            _openField(field);
            if (OpenFieldName() == field) { Opened(); return; }
            _wait.Start();
            return;
        }
        Opened();
    }

    /// <summary>The operator leaves the setup to himself, or the test ends: a wait for the field is dropped.</summary>
    public void Cancel()
    {
        _wait.Stop();
        _setup = null;
    }

    private void WaitForField()
    {
        if (_setup is null || _tests.Running is not { Setup: HandTestSetupStage.Preparing } run || run.Id != _testId)
        {
            _wait.Stop();
            return;
        }
        if (OpenFieldName() == _setup.FieldToOpen) { _wait.Stop(); Opened(); return; }
        if (DateTimeOffset.UtcNow < _openBy) return;
        _wait.Stop();
        Fail($"The field {_setup.FieldToOpen} did not open. If the screen asks something (a job to save), answer it, then Prepare again");
    }

    // The field is open (or none was asked for): the track, then done.
    private void Opened()
    {
        var setup = _setup!;
        if (setup.FieldToOpen.Length > 0 && OpenFieldName() == setup.FieldToOpen) Did($"field {setup.FieldToOpen} open");
        if (setup.Track.Length > 0)
        {
            int index = -1;
            for (int i = 0; i < _vm.SavedTracks.Count; i++)
                if (_vm.SavedTracks[i].Name == setup.Track) { index = i; break; }
            if (index < 0) { Fail($"The field {OpenFieldName()} has no track named {setup.Track}"); return; }
            if (_vm.SelectedTrack?.Name != setup.Track)
            {
                _vm.SelectTrackAt(index);
                if (_vm.SelectedTrack?.Name != setup.Track) { Fail($"The track {setup.Track} could not be chosen (is it hidden?)"); return; }
            }
            Did($"track {setup.Track} chosen");
        }
        if (setup.Start is { } start)
        {
            if (!_vm.IsSimulatorEnabled) { Fail("This test is done with the simulator: turn it on (app menu › Simulator), then Prepare again"); return; }
            // The field's own plane, as the field's points are kept (field.geojson) and the map's box is worked out.
            var plane = new LocalPlane(new Wgs84(_state.Field.OriginLatitude, _state.Field.OriginLongitude), new SharedFieldProperties());
            var at = plane.ConvertGeoCoordToWgs84(new GeoCoord(start.N, start.E));
            _vm.SetSimulatorCoordinates(at.Latitude, at.Longitude); // standing, the wheels straight
            _sim.SetHeading(start.Heading * Math.PI / 180.0);
            Did(string.Create(CultureInfo.InvariantCulture, $"simulator at the start, facing {start.Heading:0}°"));
        }
        _setup = null;
        _tests.SetupDone(_done.Length > 0 ? Capital(_done) : "Everything was already as the test needs it", _restoreVehicle, _restoreTool);
    }

    // What stops the setup before it changes anything: AutoSteer on, a real tractor moving, what the test needs.
    private string? WhyNotNow(HandTestSetup setup)
    {
        bool changes = !setup.OpensNothing || setup.Copy.Length > 0;
        if (changes && _vm.IsAutoSteerEngaged)
            return "Turn AutoSteer off first: the test's field, line and profiles are not changed while it steers";
        if (changes && !_vm.IsSimulatorEnabled && _vm.SpeedKmh > MaxSpeedKmh)
            return "Stop the tractor first: the test's field, line and profiles are changed only standing still";
        foreach (var need in setup.Needs)
        {
            switch (need)
            {
                case HandTestNeed.Simulator when !_vm.IsSimulatorEnabled:
                    return "This test is done with the simulator: turn it on (app menu › Simulator), then Prepare again";
                case HandTestNeed.RealGps or HandTestNeed.Rtk when _vm.IsSimulatorEnabled:
                    return "This test needs the real receiver: turn the simulator off, then Prepare again";
                case HandTestNeed.RealGps or HandTestNeed.Rtk when !_state.Connections.IsGpsDataOk:
                    return "No position from the receiver: check the GPS, then Prepare again";
                case HandTestNeed.Rtk when _state.Vehicle.FixQuality != 4:
                    return $"This test needs RTK fixed, the receiver has {_state.Vehicle.FixQualityText}: wait for RTK, then Prepare again";
            }
        }
        return null;
    }

    private void Did(string what) => _done = _done.Length == 0 ? what : _done + "; " + what;

    private void Fail(string why)
    {
        _wait.Stop();
        _setup = null;
        _tests.SetupFailed(_done.Length > 0 ? why + " (done before it: " + _done + ")" : why, _restoreVehicle, _restoreTool);
    }

    private string OpenFieldName() => _state.Field.ActiveField?.Name ?? "";

    // The test ended: the profiles it loaded are put back, unless AutoSteer is on (they change the steering).
    private void PutBack(HandTestRun run)
    {
        Cancel();
        if (run.RestoreVehicle.Length == 0 && run.RestoreTool.Length == 0) return;
        string vehicle = run.RestoreVehicle.Length > 0 ? run.RestoreVehicle : _store.ActiveVehicleProfileName;
        string tool = run.RestoreTool.Length > 0 ? run.RestoreTool : _store.ActiveToolProfileName;
        if (vehicle == _store.ActiveVehicleProfileName && tool == _store.ActiveToolProfileName) return;
        if (_vm.IsAutoSteerEngaged)
        {
            _toast($"Profiles not put back while AutoSteer is on: load {vehicle} and {tool} yourself");
            return;
        }
        var why = AgOpenWeb.Services.Profile.ProfilePicker.Apply(_store, _config, "profile.load", vehicle + "\t" + tool);
        _toast(why is null ? $"Profiles put back: {vehicle} and {tool}" : "Profiles not put back: " + why);
    }

    private static string Capital(string s) => s.Length == 0 ? s : char.ToUpperInvariant(s[0]) + s[1..];

    /// <summary>The folder the fields are in, as Field Operations reads it.</summary>
    public static string FieldsRoot(ISettingsService settings)
    {
        var dir = settings.Settings.FieldsDirectory;
        return string.IsNullOrWhiteSpace(dir) ? Path.Combine(AppDataRoot.Documents, "Fields") : dir;
    }
}
