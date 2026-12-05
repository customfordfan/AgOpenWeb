// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using System.Collections.Generic;
using System.Linq;

namespace AgOpenWeb.Models;

/// <summary>
/// The fork's extras that can be switched off from the app menu's *Fork Extras* page (fork only). On is
/// what the fork does; off is the official app's way at that point. Every extra is on by default but those
/// marked <see cref="ForkExtraInfo.OffByDefault"/>, and a settings file names only the ones switched away from
/// that (<see cref="AppSettings.ForkExtrasOff"/>, <see cref="AppSettings.ForkExtrasOn"/>), so an extra added
/// later starts as it is by default. The first three are the official <see cref="FeatureSwitches"/> (the same bits).
/// </summary>
[Flags]
public enum ForkExtra : uint
{
    None = 0,
    /// <summary>The ISOBUS virtual terminal (VT cards), with the gateway browsing. Changes at the next start.</summary>
    VirtualTerminal = 1,
    /// <summary>Web cards, and with them the card pane (the sprayer and seed drill modules' pages).</summary>
    WebCards = 2,
    /// <summary>AgShare upload and download.</summary>
    AgShare = 4,
    /// <summary>The field data card opens beside the right-hand buttons; official: under the fix readout, over the map.</summary>
    FieldCardBesideButtons = 8,
    /// <summary>The field card's and the Stats line's Rate counts the sections that are on; official: the whole implement.</summary>
    RateBySectionsOn = 16,
    /// <summary>
    /// The ground left to paint and the time left at the job's pace, counted by the host on the coverage map, the
    /// Pace row, and the Work time and Sections on rows (the job's <c>JobPace</c>); official: the boundary less the area
    /// worked, the time at the speed times the whole implement, no work time.
    /// </summary>
    FieldLeftAndTimeLeft = 32,
    /// <summary>The warning to slow down before a bend round a Go around obstacle; official: no such warning.</summary>
    GoAroundSlowDownWarning = 64,
    /// <summary>Speeds read "km/h"; official: "kph".</summary>
    KmPerHour = 128,
    /// <summary>The warning to slow down before an automatic U-turn the steering would go wide on; official: no such warning.</summary>
    UTurnSlowDownWarning = 256,
    /// <summary>
    /// A front implement round a bend: the pivot steers inside the bend so the implement runs on the pass
    /// (<c>FrontToolLine</c>), and near the line the wheels follow its own bend (<c>FrontToolFollower</c>); official: the
    /// pivot steers the pass itself, by Pure Pursuit or Stanley. Changes only with AutoSteer off.
    /// </summary>
    FrontImplementBends = 512,
    /// <summary>
    /// AutoSteer joining a line sideways beside a hard fence drives an S that keeps the implement inside, or goes off
    /// when none fits (<c>SideStep</c>); official: the line is joined as anywhere else. Changes only with AutoSteer off.
    /// </summary>
    SideStepBesideHardFence = 1024,
    /// <summary>
    /// The simulator's 10x runs time ten times faster at the speed shown (<c>MotionClock</c>, <c>SimulatorTimeLapse</c>);
    /// official: the simulated tractor drives at ten times the speed set. Changes only with the 10x off.
    /// </summary>
    SimulatorTimeLapse = 2048,
    /// <summary>
    /// The U-turn skip button's mode and rows are the field's own (<c>UTurnSkip.json</c>), read when it opens and written
    /// at each change; official: kept in memory only, the last field's choice carried to the next field opened.
    /// </summary>
    UTurnSkipPerField = 4096,
    /// <summary>
    /// The diagnostics line under the status bar (FPS, LINK, CTRL) shown from the page; official: only with the
    /// <c>.show_dev_overlay</c> marker file, read when AgOpenWeb starts (<c>DevOverlayMarker</c>), which still works.
    /// Off by default, as official.
    /// </summary>
    DiagnosticsLine = 8192,
    /// <summary>
    /// Obstacles chosen as Go around (the pass bent round them), obstacles marked Low (a ditch an implement's profile may
    /// pass over) and the boundary list's obstacle tools (circles, an obstacle drawn on the map, Round all, Size all,
    /// ticked to delete together). Off, the choice and the level are kept but not used, as official reads the fork's
    /// file: a Go around obstacle gets a U-turn before it and a low one is hard (the GPS cycle's door:
    /// <c>ObstaclesAsOfficial</c>), and the page hides the Go around column, Low, the tools and their settings.
    /// </summary>
    Obstacles = 16384,
    /// <summary>
    /// The U-turn tab's settings of the fork: driving across a headland gap (<c>UTurnCrossGap</c>), joining a new line
    /// at the start of the pass (<c>LineEntryMode</c>), the way through the headland at a dead end (<c>DeadEndWay</c>),
    /// U-turns planned for a front or trailed implement (<c>UTurnForFrontTool</c>, <c>UTurnForTrailedTool</c>), the
    /// teardrop U-turn (<c>UTurnTeardrop</c>) and U-turns near the crop (<c>UTurnNearCrop</c>). Off, the settings are
    /// kept but not used, as official has none of them: turned at the first crossing, the nearest point of the line,
    /// AutoSteer off at a dead end, turns planned for the tractor, no teardrop, turns at the turn line; the page hides them.
    /// </summary>
    UTurnExtras = 32768,
    /// <summary>
    /// The field tools of the fork: Offset Fix › Move the field instead (<c>field.move</c>), Field Builder › Headland ›
    /// Along the Passes (<c>headland.alongPasses</c>) and the field card's Unpainted in an area (<c>area.select</c>).
    /// Off, as official has none of them: the page hides them, the host takes none of their commands and an area being
    /// looked at is cleared. A headland already made along the passes stays the field's headland.
    /// </summary>
    FieldTools = 65536,
    /// <summary>
    /// The fork's steering tests: the Steer Wizard's Tune steering step (<c>TuneSteeringStepViewModel</c>), the AutoSteer
    /// page's Tune on Line (<c>linetune.*</c>) and the sim bar's Bench (<c>sim.driveSteering</c>: the simulator moves the
    /// real steering). Off, as official has none of them: the step is left out of the wizard, the page hides the two
    /// buttons, the host takes no start of either, and a line tune running stops and Bench goes off. Switched only with
    /// AutoSteer off.
    /// </summary>
    SteerTests = 131072,
    /// <summary>
    /// The fork's map drawings: the implement's picture (<c>ToolConfig.Picture</c>) and its colour, the painted area's
    /// texture (<c>ToolConfig.PaintedArea</c>), the vehicle's colour (<c>VehicleConfig.Color</c>), dual wheels
    /// (<c>VehicleConfig.DualWheels</c>), rolling wheels (<c>DisplayConfig.RollingWheels</c>), the tractor's tail and
    /// brake lights on its mudguards and the 3-point links drawn to an implement's pins. Off, as official draws the map:
    /// the section bars, the plain coverage colour and the vehicle pictures as they are. The page only (nothing the host
    /// does changes); the settings are hidden and kept.
    /// </summary>
    MapDrawings = 262144,
    /// <summary>
    /// The fork's bug report: Take Screenshot, the choice to leave the field's background image out (off by default)
    /// and who the report goes to (Renato, by his version's own report service, or the official maintainers). Off, as
    /// official: no screenshot button, the background image always in, and Send Report to the official maintainers'
    /// service. The page only; the choice of who it goes to is kept in the browser.
    /// </summary>
    BugReport = 524288,
    /// <summary>
    /// The map's SIM button (the simulator bar's launcher, shown while the bar is closed) shows only while the simulator
    /// is on, so a simulator left running is still seen and one tap from its Stop; the bar is opened from the app menu's
    /// Simulator. Off, as official: the SIM button shows whenever the bar is closed. The page only.
    /// </summary>
    SimButtonOnlyWhileSimulatorOn = 1048576,
    /// <summary>
    /// The map's camera pad folded: zoom − and + always there, with a view button between them that opens the tilt
    /// (▲ ▼) and the camera mode (H / N / M / C) for 10 s after the last press on the pad; open while the camera is moved
    /// by hand, so its mode button brings the map back to the tractor. The roll gauge sits lower, in the room freed. Off,
    /// as official: the whole pad always shown. The page only.
    /// </summary>
    CameraPadFolded = 2097152,
    /// <summary>
    /// The buttons hidden on the *Bar Buttons* page (<see cref="BarButtons"/>) are hidden from the map's bars. Off, as
    /// official: every button shows; the choice is kept. The page only.
    /// </summary>
    BarButtonsHidden = 4194304,
    /// <summary>
    /// Each implement (tool profile) keeps its own headland, U-turn skip choice and chosen line in each field
    /// (<c>PerImplement.json</c>, <c>PerImplementService</c>): loading another tool profile, or opening the field with
    /// it, puts that implement's in the field, and one with no headland of its own yet is offered one in whole passes of
    /// its width. Off, as official: the field has one headland, one skip choice and one line, whatever the implement.
    /// </summary>
    PerImplement = 8388608,
    /// <summary>
    /// The field data card see-through and compact: its background as solid as Screen &amp; Alerts › Field Card
    /// Background sets (<see cref="Configuration.DisplayConfig.FieldCardOpacity"/>), its words with a halo so they still
    /// read over the map, and its rows and buttons closer together, for a screen at UI size 115 % or 150 %. Off, as
    /// official: a solid card spaced as before; the setting is hidden and kept. The page only.
    /// </summary>
    FieldCardSeeThrough = 16777216,
}

/// <summary>One extra on the page: its bit, the key it is saved and sent under, and its name.</summary>
/// <param name="AtNextStart">A change takes effect only when AgOpenWeb starts again.</param>
/// <param name="OnlyWithAutoSteerOff">It changes the steering: switched on or off only while AutoSteer is off.</param>
/// <param name="OnlyWithSimulator10xOff">It changes what the simulator's 10x does: switched only while the 10x is off.</param>
/// <param name="OffByDefault">Off until switched on (the official app's way), where every other extra starts on.</param>
public sealed record ForkExtraInfo(ForkExtra Extra, string Key, string Name, bool AtNextStart = false,
    bool OnlyWithAutoSteerOff = false, bool OnlyWithSimulator10xOff = false, bool OffByDefault = false);

/// <summary>The list of the fork's extras that can be switched off, and their saved form (fork only).</summary>
public static class ForkExtras
{
    /// <summary>Every switchable extra, in the page's order. The page's own list (<c>js/fork-extras.js</c>) has the same keys.</summary>
    public static IReadOnlyList<ForkExtraInfo> All { get; } = new[]
    {
        new ForkExtraInfo(ForkExtra.FieldCardBesideButtons, "fieldCard", "Field card beside the buttons"),
        new ForkExtraInfo(ForkExtra.FieldCardSeeThrough, "fieldCardLook", "Field card see-through and compact"),
        new ForkExtraInfo(ForkExtra.RateBySectionsOn, "rate", "Rate counts the sections on"),
        new ForkExtraInfo(ForkExtra.FieldLeftAndTimeLeft, "fieldLeft", "Ground left, time left and work time"),
        new ForkExtraInfo(ForkExtra.GoAroundSlowDownWarning, "goAroundSlowDown", "Slow down before a Go around bend"),
        new ForkExtraInfo(ForkExtra.UTurnSlowDownWarning, "uTurnSlowDown", "Slow down before a U-turn"),
        new ForkExtraInfo(ForkExtra.FrontImplementBends, "frontBends", "A front implement round bends",
            OnlyWithAutoSteerOff: true),
        new ForkExtraInfo(ForkExtra.SideStepBesideHardFence, "sideStep", "An S onto a line beside a hard fence",
            OnlyWithAutoSteerOff: true),
        new ForkExtraInfo(ForkExtra.Obstacles, "obstacles", "Go around, low obstacles and the obstacle tools",
            OnlyWithAutoSteerOff: true),
        new ForkExtraInfo(ForkExtra.UTurnExtras, "uTurnExtras", "The U-turn tab's extras", OnlyWithAutoSteerOff: true),
        new ForkExtraInfo(ForkExtra.FieldTools, "fieldTools", "Field tools: move the field, Along the Passes, unpainted in an area"),
        new ForkExtraInfo(ForkExtra.SteerTests, "steerTests", "Steering tests: Tune steering, Tune on Line, Bench",
            OnlyWithAutoSteerOff: true),
        new ForkExtraInfo(ForkExtra.MapDrawings, "mapDrawings", "Map drawings: implement pictures, colours, texture, wheels and lights"),
        new ForkExtraInfo(ForkExtra.BugReport, "bugReport", "Bug report: screenshot, field image, send to Renato"),
        new ForkExtraInfo(ForkExtra.UTurnSkipPerField, "uTurnSkipPerField", "U-turn skip kept per field"),
        new ForkExtraInfo(ForkExtra.PerImplement, "perImplement", "Headland, U-turn skip and line kept per implement"),
        new ForkExtraInfo(ForkExtra.SimButtonOnlyWhileSimulatorOn, "simButton", "SIM button on the map only while the simulator is on"),
        new ForkExtraInfo(ForkExtra.CameraPadFolded, "cameraPad", "Tilt and view buttons folded away until asked for"),
        new ForkExtraInfo(ForkExtra.BarButtonsHidden, "barButtons", "Buttons hidden on the Bar Buttons page"),
        new ForkExtraInfo(ForkExtra.SimulatorTimeLapse, "timeLapse", "The simulator's 10x is a time-lapse",
            OnlyWithSimulator10xOff: true),
        new ForkExtraInfo(ForkExtra.KmPerHour, "kmh", "Speeds in km/h"),
        new ForkExtraInfo(ForkExtra.DiagnosticsLine, "diagLine", "Diagnostics line (FPS, LINK, CTRL)", OffByDefault: true),
        new ForkExtraInfo(ForkExtra.WebCards, "webCards", "Web cards"),
        new ForkExtraInfo(ForkExtra.AgShare, "agShare", "AgShare"),
        new ForkExtraInfo(ForkExtra.VirtualTerminal, "vt", "ISOBUS virtual terminal", AtNextStart: true),
    };

    /// <summary>The extras that are off until switched on: what a new settings file has off.</summary>
    public static ForkExtra OffByDefault { get; } =
        All.Where(x => x.OffByDefault).Aggregate(ForkExtra.None, (set, x) => set | x.Extra);

    /// <summary>
    /// The extra a web command belongs to, or <see cref="ForkExtra.None"/>: the command of an extra switched off is not
    /// taken (its controls are hidden, and an old page or a second screen can't reach it), as
    /// <see cref="FeatureSwitches.Allows"/> does for the official features. <paramref name="arg"/> is the command's
    /// argument: the obstacle list's commands carry the official choices too, and only the fork's (Go around, Low) are
    /// the extra's.
    /// </summary>
    public static ForkExtra OwnerOf(string cmd, string? arg = null) => cmd switch
    {
        "field.move" or "headland.alongPasses" or "area.select" => ForkExtra.FieldTools,
        "linetune.start" or "linetune.accept" or "sim.driveSteering" => ForkExtra.SteerTests,
        // Send Report to Renato's version's own service: with the extra off the page sends to the official one.
        "app.bugReport.sendFork" => ForkExtra.BugReport,
        // The obstacle tools (round obstacles, one drawn on the map) and the fork's two choices. U-turn, drive through,
        // hard, soft and deleting are the official app's and are taken with the extra off.
        "boundary.circle.add" or "boundary.circle.diameter" or "boundary.circle.diameterAll" or "boundary.circle.move"
            or "boundary.circle.round" or "boundary.circle.roundAll" or "boundary.obstacle.fromMapPoints" => ForkExtra.Obstacles,
        "boundary.atObstacle" when ChoiceOf(arg) == ObstacleActionNames.GoRound => ForkExtra.Obstacles,
        "boundary.atObstacleAll" when arg == ObstacleActionNames.GoRound => ForkExtra.Obstacles,
        "boundary.level" when ChoiceOf(arg) == ObstacleLevelNames.Low => ForkExtra.Obstacles,
        _ => ForkExtra.None,
    };

    /// <summary>The choice in a list row's <c>index:choice</c>, read as the wiring reads it (after the first colon).</summary>
    private static string? ChoiceOf(string? arg) => arg?[(arg.IndexOf(':') + 1)..];

    /// <summary>Whether the host takes <paramref name="cmd"/> (with <paramref name="arg"/>) with the extras
    /// <paramref name="off"/> switched off.</summary>
    public static bool Takes(string cmd, ForkExtra off, string? arg = null) => (OwnerOf(cmd, arg) & off) == 0;

    /// <summary>The extra saved and sent under <paramref name="key"/>, or null for a key no extra has.</summary>
    public static ForkExtraInfo? Find(string key) => All.FirstOrDefault(x => x.Key == key);

    /// <summary>The extras the saved keys name; a key no extra has (one taken out since) is left out.</summary>
    public static ForkExtra FromKeys(IEnumerable<string>? keys)
    {
        var set = ForkExtra.None;
        foreach (var k in keys ?? Array.Empty<string>())
            if (Find(k) is { } x) set |= x.Extra;
        return set;
    }

    /// <summary>The keys of the extras in <paramref name="set"/>, in the page's order, to be saved.</summary>
    public static List<string> ToKeys(ForkExtra set) => All.Where(x => (set & x.Extra) != 0).Select(x => x.Key).ToList();

    /// <summary>
    /// The extras off, as a settings file keeps them: the ones named off, and the ones off by default unless named
    /// on. A settings file from before an extra off by default has it off.
    /// </summary>
    public static ForkExtra FromSaved(IEnumerable<string>? off, IEnumerable<string>? on) =>
        FromKeys(off) | (OffByDefault & ~FromKeys(on));

    /// <summary>What a settings file names off: the extras on by default that are off in <paramref name="off"/>.</summary>
    public static List<string> ToSavedOff(ForkExtra off) => ToKeys(off & ~OffByDefault);

    /// <summary>What a settings file names on: the extras off by default that are on (not in <paramref name="off"/>).</summary>
    public static List<string> ToSavedOn(ForkExtra off) => ToKeys(OffByDefault & ~off);

    /// <summary>The official app's switched features that <paramref name="off"/> switches off.</summary>
    public static SwitchedFeature FeaturesOff(ForkExtra off) =>
        (SwitchedFeature)((uint)off & (uint)SwitchedFeature.All);

    /// <summary>
    /// One line for the log and the bug report: "as by default" (every extra on, those off by default off), or the
    /// names of those switched off, and of those off by default switched on.
    /// </summary>
    public static string Describe(ForkExtra off)
    {
        var names = (ForkExtra set) => string.Join(", ", All.Where(x => (set & x.Extra) != 0).Select(x => x.Name));
        var switchedOff = off & ~OffByDefault;
        var switchedOn = OffByDefault & ~off;
        if (switchedOff == ForkExtra.None && switchedOn == ForkExtra.None) return "as by default";
        var parts = new List<string>();
        if (switchedOff != ForkExtra.None) parts.Add("off: " + names(switchedOff));
        if (switchedOn != ForkExtra.None) parts.Add("on: " + names(switchedOn));
        return string.Join("; ", parts);
    }
}
