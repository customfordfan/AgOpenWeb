// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using AgOpenWeb.Models.Pipeline;
using AgOpenWeb.Services;
using AgOpenWeb.Services.AutoSteer;
using AgOpenWeb.Services.Coverage;
using AgOpenWeb.Services.Geometry;
using AgOpenWeb.Services.Gps;
using AgOpenWeb.Services.Headland;
using AgOpenWeb.Services.Interfaces;
using AgOpenWeb.Services.Pipeline;
using AgOpenWeb.Services.Section;
using AgOpenWeb.Services.Threading;
using AgOpenWeb.Services.Tool;
using AgOpenWeb.Services.Track;
using AgOpenWeb.Services.Tram;
using AgOpenWeb.Services.YouTurn;
using AgOpenWeb.ViewModels;
using Microsoft.Extensions.DependencyInjection;

namespace AgOpenWeb.RemoteWiring;

/// <summary>
/// The services every head registers the same way, registered once here; each head's
/// <c>AddAgOpenWebServices</c> calls it and adds only what is its own (logging, the network
/// watcher and interfaces, the battery, the device report, the VT card). A new service goes
/// here, not in three places. <c>BackendServicesTests</c> builds this container with stand-ins
/// for the platform's and resolves the view model: the real graph, which the view model's unit
/// tests (a builder of stand-ins) never build.
/// </summary>
public static class BackendServices
{
    public static IServiceCollection AddBackendServices(this IServiceCollection services)
    {
        // Centralized application state (single source of truth)
        // The backend's state: the statics point to it while it runs, let go when it stops (BackendStateLease).
        services.AddSingleton<AgOpenWeb.Models.State.BackendStateLease>();
        services.AddSingleton(sp => sp.GetRequiredService<AgOpenWeb.Models.State.BackendStateLease>().State);
        services.AddSingleton(sp => sp.GetRequiredService<AgOpenWeb.Models.State.BackendStateLease>().Store);
        services.AddSingleton(sp => sp.GetRequiredService<AgOpenWeb.Models.State.BackendStateLease>().Persistent);

        // The host loop (dispatcher + timers) the VM and the pipeline run on. Each head's host
        // re-registers its own instance (last wins); these keep the container resolvable on
        // its own. See Plans/Completed/CONFIG_STATE_AUDIT.md §11.
        services.AddSingleton<HostLoopDispatcher>();
        services.AddSingleton<IUiDispatcher>(sp => sp.GetRequiredService<HostLoopDispatcher>());
        services.AddSingleton<IUiTimerFactory>(sp => sp.GetRequiredService<HostLoopDispatcher>());

        services.AddSingleton<MainViewModel>(); // one per backend: it subscribes to the singletons it shows
        services.AddTransient<ConfigurationViewModel>();

        // One watcher for network changes and the local network's interfaces are the
        // platform's (each head registers its own).
        services.AddSingleton<IUdpCommunicationService, UdpCommunicationService>();

        // Core services
        services.AddSingleton<IGpsService, GpsService>();
        services.AddSingleton<IDisplaySettingsService, DisplaySettingsService>();
        services.AddSingleton<IFieldStatisticsService, FieldStatisticsService>();
        services.AddSingleton<IGpsSimulationService, GpsSimulationService>();

        // Other services
        services.AddSingleton<IFieldService, FieldService>();
        services.AddSingleton<INtripClientService, NtripClientService>();
        services.AddSingleton<ISettingsService, SettingsService>();
        services.AddSingleton<IPersistentStateService, PersistentStateService>();

        // Per-session jobs (#349). Reads FieldsRoot through ISettingsService
        // so changes to the user's Documents path are picked up live.
        services.AddSingleton<IJobService>(sp =>
        {
            var settings = sp.GetRequiredService<ISettingsService>();
            return new JobService(() => settings.Settings.FieldsDirectory);
        });

        // Field file I/O services
        services.AddSingleton<FieldPlaneFileService>();

        // Boundary recording service
        services.AddSingleton<IBoundaryRecordingService, BoundaryRecordingService>();
        services.AddSingleton<IBoundaryBuilderService, BoundaryBuilderService>();

        // Headland builder services
        services.AddSingleton<IPolygonOffsetService, PolygonOffsetService>();
        services.AddSingleton<IHeadlandBuilderService, HeadlandBuilderService>();
        services.AddSingleton<ITurnAreaService, TurnAreaService>();

        // Guidance algorithm services
        services.AddSingleton<ITrackGuidanceService, TrackGuidanceService>();

        // AutoSteer pipeline service (zero-copy GPS→PGN path)
        services.AddSingleton<IAutoSteerService, AutoSteerService>();

        // ISOBUS task controller link: PGN 240 heartbeat in, PGN 241 section control out
        services.AddSingleton<IIsobusTaskControllerService, AgOpenWeb.Services.Isobus.IsobusTaskControllerService>();
        services.AddSingleton<ISprayerService, AgOpenWeb.Services.Sprayer.SprayerService>();
        // The ISOBUS virtual terminal (VT card) is registered by each head, which references it,
        // when switched on (FeatureSwitches).

        // Smart WAS calibration (statistical WAS zero analyzer)
        services.AddSingleton<ISmartWasCalibrationService, SmartWasCalibrationService>();

        // Track copying between fields (transforms via source plane → WGS84 → target plane)
        services.AddSingleton<ITrackCopierService, TrackCopierService>();

        // Chart data service (collects rolling time-series for diagnostic charts)
        services.AddSingleton<IChartDataService, ChartDataService>();

        // Audio service (cross-platform sound effects)
        services.AddSingleton<IAudioService, AgOpenWeb.Services.Audio.WebClientAudioService>();

        // The battery and the device for the bug report dump are the platform's (each head).

        // Module communication service (work switch, steer switch logic)
        services.AddSingleton<IModuleCommunicationService, ModuleCommunicationService>();

        // YouTurn services
        services.AddSingleton<AgOpenWeb.Services.Track.GoAroundPasses>(); // one bent pass for the pipeline and the planner
        services.AddSingleton<YouTurnCreationService>();
        services.AddSingleton<YouTurnGuidanceService>();
        services.AddSingleton<YouTurnPathingService>();
        services.AddSingleton<YouTurnStateMachine>();

        // Low obstacles (a ditch): an obstacle's level, and whether the implement passes over them (fork only)
        // It is given the open field only, not the whole application state (ThreadingModelTests).
        services.AddSingleton(sp => ActivatorUtilities.CreateInstance<AgOpenWeb.Services.Fields.LowObstacleService>(
            sp, sp.GetRequiredService<AgOpenWeb.Models.State.ApplicationState>().Field));

        // The ground ahead (fork only; phase 3 of the passive implement plan): the open field's ground slope map and the
        // tractor's track, given the open field only (ThreadingModelTests).
        services.AddSingleton(sp => ActivatorUtilities.CreateInstance<AgOpenWeb.Services.Fields.TerrainSurfaceService>(
            sp, sp.GetRequiredService<AgOpenWeb.Models.State.ApplicationState>().Field));

        // The ground left to paint and the job's pace (fork only): given the three parts of the state it reads, not the
        // whole application state (ThreadingModelTests).
        services.AddSingleton(sp => FieldProgress(sp));

        // Each implement's own headland in a field (fork only): the field's files hold the one in use
        services.AddSingleton<AgOpenWeb.Services.Headland.PerImplementService>();

        // Tool position service (for trailing implements)
        services.AddSingleton<IToolPositionService, ToolPositionService>();

        // Worked area calculation service
        services.AddSingleton<IWorkedAreaService, WorkedAreaService>();

        // Coverage map service (tracks worked area as triangle strips)
        services.AddSingleton<ICoverageMapService, CoverageMapService>();

        // Section control service (automatic section on/off based on coverage, boundaries, headlands)
        services.AddSingleton<ISectionControlService, SectionControlService>();

        // Tram line services (controlled traffic farming)
        services.AddSingleton<ITramLineOffsetService, TramLineOffsetService>();
        services.AddSingleton<ITramLineService, TramLineService>();

        // Vehicle profile service
        services.AddSingleton<IVehicleProfileService, VehicleProfileService>();
        services.AddSingleton<IToolProfileService, ToolProfileService>();

        // NTRIP profile service
        services.AddSingleton<INtripProfileService, NtripProfileService>();

        // Configuration service (single source of truth)
        services.AddSingleton<IConfigurationService, ConfigurationService>();

        // Elevation log service (#120)
        services.AddSingleton<IElevationLogService, ElevationLogService>();

        // GPS processing pipeline (background-thread orchestration)
        // Singleton: UI commands and the cycle worker must share one intent instance.
        services.AddSingleton<IPipelineIntents, PipelineIntents>();
        // Fusion service holds fix-to-fix state between cycles; singleton required.
        services.AddSingleton<IGpsHeadingFusionService, GpsHeadingFusionService>();
        // Position estimator: GPS-anchored snapshot bridge between the GPS
        // arrival path (10 Hz) and the host control loop (100 Hz). Singleton —
        // single shared snapshot.
        services.AddSingleton<IPositionEstimator, PositionEstimator>();
        // Host control loop (#313): runs at 100 Hz on its own thread, sends
        // PGN 254 + PGN 239 every tick to match the firmware autosteer cadence.
        services.AddSingleton<ISteerMachineLoopService>(_ => new SteerMachineLoopService(frequencyHz: 100.0));
        // The work of each control tick (WebBackend.WireCrossServices joins it to the loop).
        services.AddSingleton<ControlTick>();
        // The map's pose between fixes, on the host loop (started by WebBackend.StartServices).
        services.AddSingleton<RenderPose>();
        // A GPS on a trailed implement, UDP 9990 (fork only; started and stopped by WebBackend, the port only opened
        // with its setting on).
        services.AddSingleton<AgOpenWeb.Services.Implement.ImplementGpsService>();
        // Steering the tractor for the implement (fork only, phase 8 of the passive implement steering plan): joined to
        // the GPS cycle and the implement's GPS by WebBackend.WireCrossServices, started and stopped by WebBackend.
        services.AddSingleton(sp => new AgOpenWeb.Services.Implement.ImplementSteerService(
            sp.GetRequiredService<AgOpenWeb.Models.Configuration.ConfigurationStore>(),
            sp.GetRequiredService<IUiDispatcher>(), sp.GetRequiredService<IUiTimerFactory>(),
            sp.GetRequiredService<IGpsPipelineService>(),
            sp.GetService<Microsoft.Extensions.Logging.ILoggerFactory>()));
        // Its stronger learning's training, on a thread of its own below normal priority (fork only, phase 11): joined to
        // the steering's link by WebBackend.WireCrossServices, started and stopped by WebBackend.
        services.AddSingleton(sp => new AgOpenWeb.Services.Implement.ImplementModelTrainer(
            sp.GetService<Microsoft.Extensions.Logging.ILoggerFactory>()));
        services.AddSingleton<IGpsPipelineService, GpsPipelineService>();

        // No native map control in the web build — the browser/CanvasKit client renders the map.
        services.AddSingleton<IMapService, NullMapService>();

        // Guided hand tests: the tester's pack of tests, the test being done and the results (fork only).
        services.AddSingleton(sp => new AgOpenWeb.Services.HandTests.HandTestService(
            sp.GetRequiredService<IUiDispatcher>(),
            sp.GetService<Microsoft.Extensions.Logging.ILoggerFactory>()));

        // The Fork Extras page's switches: saved per computer, put in force at the start (fork only).
        services.AddSingleton<AgOpenWeb.Services.Extras.ForkExtrasService>();

        // Each vehicle profile's calibration history: every value a calibration measured, with the date (fork only).
        services.AddSingleton(sp => new AgOpenWeb.Services.Calibration.CalibrationHistoryService(
            sp.GetRequiredService<AgOpenWeb.Models.Configuration.ConfigurationStore>(),
            sp.GetRequiredService<IUiDispatcher>(),
            sp.GetService<IConfigurationService>(),
            sp.GetService<Microsoft.Extensions.Logging.ILoggerFactory>()));

        return services;
    }

    /// <summary>The field progress service, given the parts of the application's state it reads (the field, the
    /// vehicle, the area selected on the map), not the whole state: a service takes none (ThreadingModelTests).</summary>
    public static AgOpenWeb.Services.Fields.FieldProgressService FieldProgress(System.IServiceProvider sp)
    {
        var state = sp.GetRequiredService<AgOpenWeb.Models.State.ApplicationState>();
        return ActivatorUtilities.CreateInstance<AgOpenWeb.Services.Fields.FieldProgressService>(
            sp, state.Field, state.Vehicle, state.FieldTools);
    }
}
