# Slide simulator (phase 2 of the passive implement steering plan)

A standalone simulator of a tractor and its implement on ground that makes them slide, written to
produce implement GPS logs in the app's own format before the app is asked to steer by them. It is
not part of the app: nothing in `Shared/` uses it, and it changes nothing the app does.

## What slides

A quasi-static lateral force balance at 2 ms steps (`SlidingRig`): tyre cornering stiffness from
axle load and soil grip, gravity across the slope, the implement's openers (stiffness and a side
pull of their own), draft and rolling resistance, a downhill push through the drawbar, tyre
relaxation. Roll and pitch come from the terrain under each body's wheels.

| Linkage | Preset |
|---|---|
| Rear 3-point | `ImplementSpec.ThreePointTool` (with optional sway in the check chains) |
| Front mounted | `ImplementSpec.FrontBoom` |
| Drawbar | `ImplementSpec.DrawbarPlanter` (its own GPS) |
| Semi-mounted | `ImplementSpec.SemiMountedDrill` (a pin at the 3-point) |
| Tow-between | `ImplementSpec.TowBetweenSeeder` (two joints, its own GPS) |

Ground (`Terrain.cs`): flat, a side hill, slopes laid along a path, loose (sandy) strips, a hidden
soil bias that is steady or wanders, and `TerraceField`, a SW Iowa field of terraces 36.6 m apart on
an 8° slope with a contour pass round a terrace's nose; the same field with its hillside steepening and easing
along the contour (coves and spurs, 6 to 12°, no sand: `Courses.IowaTerracesCoves`, phase 6's terraces).

## Receivers

`SensorSpec`: tractor and implement receivers at 10, 20 or 50 Hz each (a period must be a whole
number of 2 ms steps), dual or single on the tractor, implement roll on or off, RTK noise (white plus
a slow wander), outages. `Sentences` writes the `$PAOGI` / `$PANDA` the boards send.

## The log and the comparison

`ImplementLogWriter` writes rows with the column names of the app's `ImplementGps_*.csv`, `across_cm`
solved by the app's own `ImplementGpsGeometry.Solve` against a no-slip model, plus `truth_*` columns.
A tow-between's rows are solved by `ImplementGpsGeometry.SolveTowBetween` (the cart's length and the antenna's place
behind the tool's hitch, against a no-slip model of the cart and the tool), as the app solves them. Mounted rows have
`no_pose` = `not_trailing` and the slide is in the truth columns only.

`SlipSignature` reads any such file (the app's or the simulator's) and measures how the implement
sits beside the model: cm per degree of roll, its lag behind the roll (read only where the roll
changes fast enough), cm per m/s² in curves, the unexplained part and its change in a second.
`SlipSignature.Compare` judges two signatures within stated bands.

## Running it

```bash
dotnet run --project Simulators/AgOpenWeb.SlideSimulator -- --course iowa --implement planter --mph 6 --hz 10 --csv run.csv
dotnet run --project Simulators/AgOpenWeb.SlideSimulator -- --compare run.csv ~/AgOpenWeb/ImplementGps/ImplementGps_2027-05-02.csv
```

`--pace 100` runs at 100× real time (0 or left out: as fast as it can, several hundred times).

## The gate: "simulated slip resembles recorded implement GPS logs"

It needs real logs from a tractor with *Implement GPS* switched on (Network IO). Put the day files in
a folder and run:

```bash
AGOPENWEB_IMPLEMENT_LOGS=/path/to/folder dotnet test Tests/AgOpenWeb.SlideSimulator.Tests/ --filter Simulated_slip_resembles_recorded_implement_GPS_logs
```

Without the variable the test is skipped. Until then the tests hold the physics to closed-form
answers and the simulator's own logs to each other.

## Phase 3: the ground ahead

The app keeps a map of the open field's ground slope and the tractor's track behind it
(`TerrainSurfaceService` in `Services/Fields`, the maths in `Models/ImplementSteer`). It steers nothing yet.

- **The map** (`TerrainSurfaceBuilder`): 1 m cells, each a plane fitted over 3 m (6 m where the points are
  sparse, 1.5 m where 3 m fits poorly) to the ground points of the field's `elevation.csv` (RTK fixed rows
  only) and, 20 s after they are driven, to the tractor's own fixes. The tractor's roll and pitch go into the
  fit as slope readings, so one pass gives the slope across it. Each run of the log (a session) has its own
  height offset, so a day's RTK height shift is not read as a slope. A cell whose points disagree (a
  terrace's ridge) has no slope.
- **Borrowed roll** (`BorrowedRoll`, `TractorTrack`): an implement antenna with no roll sensor takes the roll
  the tractor had where the implement is now, turned to the implement's heading. The track keeps 50 m, or
  twice the antenna-to-antenna distance.
- **The live check** (`TerrainMapCheck`): where the IMU and the map differ by more than 2° for 3 s, the cells
  within 3 m of where that happened are taken out of the map (a ridge built since, a map that is wrong).
- **Cost**, measured (`TerrainSurfaceServiceTests.Timing`, Release, the cloud's PC): a fix 0.5 µs with
  nothing allocated (a test holds it), a field's map about 11 µs a cell (200 ha: about 20 s in the
  background), a build of 10 s driven 14 ms. The budget agreed for the whole plan is 1 ms of GPS-cycle
  work a fix on a PC, about 12 ms on the slowest host chriskinal tests on (an Arduino Uno Q). Nothing is
  switched off on a slow host; a build over 2 s is written in the log. Run the timing on the host itself:
  `dotnet test Tests/AgOpenWeb.Services.Tests/ -c Release --filter Name=Timing`.

The gate (`GroundAheadGateTests`): on the simulator's terrace field, mapped from four seasons of logs, the map's
slope is within 1° of the IMU on 93 % of the fixes where the map has data (the gate asks 90 %), and the
borrowed roll's extra error at the implement is what the lean error predicts from the roll borrowed, fix by fix within 5 mm (on a side hill it adds under 2 cm; on a terrace ridge 23 cm, which is what the warning says). All
tuned values (radii, the poor-fit limits, the 2° and 3 s of the live check, the 20 s wait) are
simulator-only until real logs check them.

## Phase 4: the estimator

`EstimatorGateTests` runs the estimator (`ChainEstimator`, `ChainPredictor` and `SteeringSlipEstimator` in
`Models/ImplementSteer`) on the simulated receivers, IMU and wheel angle sensor, noise and all; the truth is used
for the score only. A single run's 95th percentile moves 1.4 to 3.4 cm with the receivers' wander alone, so every
case is five seeds pooled. "On straights" is the path straight from 30 m behind the tractor to 20 m ahead.

- **1 s ahead within 3 cm**: every course (flat, an 8° side hill, a slope that changes sides, the terrace curve in
  sand, the sandy strip), every implement (3-point tool, drawbar planter, tow-between seeder), 6, 10 and 12 mph,
  10, 20 and 50 Hz.
- **η within 5 % in sand**: on `SandCurve` (the terrace curve, 40 m radius, all in sand of grip 0.6; the sandy
  strip's arc is too short to read at 12 mph), once it has read for 2 s.
- **The careless operator**: no wheel angle sensor, no implement roll sensor, no implement heading: still 3 cm.
  An implement antenna height typed as 0 puts the implement 0.3 m off on the side hill: the estimator cannot tell,
  so a later phase's setup check must.
- **Outages**: the implement is lost 0.3 s into an outage; one missing fix is bridged.

The slip coefficients (`SlipCoefficients`, fitted by the explicit `FitSlip`) and the filter's noises (`ChainTuning`,
chosen with the explicit `Sweep`) are simulator-only values. `Report`, `Pooled`, `EtaLook` and `Look` are explicit
looks at the numbers.

## Phase 5: the planner on lines

`ImplementSteerers.cs` holds the two steerers compared: `TractorOnlySteerer` (the operator's Pure Pursuit on the
line, the baseline) and `ImplementLineSteerer` (the estimator on every fix, the tractor's track keeping its roll, the
line read ahead with that roll, `ImplementLinePlanner` planning the tractor's path and the same Pure Pursuit
following it; a solve that fails is bridged by the last plan once, a second in a row is counted as a stop).
`MachineChain` gives the chain and the steering as the profiles and the Steer Wizard would. Both read only the
simulated receivers, IMU and wheel angle sensor.

`ImplementLineGateTests`:

- **Beats tractor-only**: on the side hill, terrace curve, S-curve, slope that changes sides, sandy strip and the
  SW Iowa terraces, three implements, 6, 10 and 12 mph, 10, 20 and 50 Hz, the implement's mean and 95th percentile
  are both lower in every run, and no run stops.
- **Never worse on level ground**: `Flat` (no slip) and `FlatField` (a small side pull that wanders along the pass,
  0.4 % of the weight, simulator-only), three implements, 6 and 12 mph, 10, 20 and 50 Hz: the implement's mean and
  95th percentile both lower than tractor-only's, each case pooled over 16 seeds (8 left a case 5 % either side by
  chance).
- **The solve's cost**: five of the slowest runs (a flat field at 2 mph too, where the plan's slips settle longest),
  p99 of the chain model's steps a solve runs (the same on any machine; about 2 ms here). `A_solve_takes_under_2_ms`
  (explicit) times it on the machine at hand: run it on the device the app runs on.

The receivers (`SensorSpec`): both take their corrections from one source, so their slow wander (`PositionWander`, 8 mm)
is mostly common to both, each with its own part on top (`OwnWander`, 3 mm, simulator-only).

The weights (`PlannerWeights`) were chosen with the explicit `Sweep` (`SWEEP="R=1e-3;R=5e-4,B=2"`, `HZ`, `ONLY`):
the wheels' rate weight is what keeps a trailed implement from swinging at 12 mph. `Trace` prints a run beside
tractor-only (`COURSE`, `IMPL`, `MPH`). Every weight is simulator-only. `Eval` (explicit; `HZ`, `SEEDS`, `ONLY`,
`MPHS`) compares the two over every course pooled over seeds, and `BiasLook` (explicit) prints the slip biases as
estimated and as planned with.

## Phase 6: the map preview

`ImplementLineSteerer` takes a terrain map (`Map`) and reads its slopes along the line at every fix; the planner runs
the chain model ahead on them (`Docs/GPS_RECEIVERS.md`, *The map preview*). The steerer runs phase 3's live check and
the map's trust (`MapPreviewTrust`) on the tractor's fixes, as the app will. `ElevationMaps` makes the maps the way the
elevation log logs a field (passes 3 m apart, a row every 2.9 m, four seasons' tillage, a receiver's height and
attitude noise) and the wrong ones: the field's plane set up 15 m off, tilted 3° as a whole, another field's (mirrored
across the path), a stretch regraded since it was logged.

`MapPreviewGateTests` (category `MapPreview`, about an hour, run by `slide-hardening.yml`):

- **Beats phase 5 on the terraces**: on the coves and spurs, three implements, 6 and 12 mph, 4 seeds pooled, on both
  worlds: the mean and 95th percentile under 0.97 of phase 5's (geometric mean), and no case worse.
- **Never worse than tractor-only with a right map**: every course of phase 5's gate and the coves, level ground on
  16 seeds; against phase 5 a case may be at most 2.5 mm worse on its mean and 1 cm on its 95th percentile (T's
  allowance, 8 Dec 2026).
- **No worse with a wrong map**: each wrong map on the sloped courses: never worse than tractor-only, and within 2 %
  of phase 5 on the whole.

`Look` (`MAP`, `ANCHOR`, `FT` a fixed trust, `ONLY`, `MPHS`, `SEEDS`), `Where` (where along a course the error comes
from) and `LevelLook` are explicit looks.
