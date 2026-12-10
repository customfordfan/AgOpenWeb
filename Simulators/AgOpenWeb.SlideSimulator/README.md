# Slide simulator (phase 2 of the passive implement steering plan)

A standalone simulator of a tractor and its implement on ground that makes them slide, written to
produce implement GPS logs in the app's own format before the app is asked to steer by them. It is
not part of the app. Its physics (`IRig`, `DynamicRig`, `SlidingRig`, the machine, the terrain and the guide path)
live in `Shared/AgOpenWeb.Models/SlideWorld` since phase 7b, so the app's own simulator drives the same machine when
the sim bar's *Add realistic roll, pitch and side draft* is ticked (`RealisticSimulation`, on `AverageField`); the rest
(the scenarios, the sensors, the logs, the command line) stays here.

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
  p99 of the chain model's steps a solve runs (the same on any machine): 7360 since phase 5b's plan for a softer and a
  stiffer machine (budget 8000; 2560 before). `A_solve_takes_under_10_ms` (explicit) times it on the machine at hand:
  run it on the device the app runs on.

The receivers (`SensorSpec`): both take their corrections from one source, so their slow wander (`PositionWander`, 8 mm)
is mostly common to both, each with its own part on top (`OwnWander`, 3 mm, simulator-only).

The weights (`PlannerWeights`) were chosen with the explicit `Sweep` (`SWEEP="R=1e-3;R=5e-4,B=2"`, `HZ`, `ONLY`):
the wheels' rate weight is what keeps a trailed implement from swinging at 12 mph. `Trace` prints a run beside
tractor-only (`COURSE`, `IMPL`, `MPH`). Every weight is simulator-only. `Eval` (explicit; `HZ`, `SEEDS`, `ONLY`,
`MPHS`) compares the two over every course pooled over seeds, and `BiasLook` (explicit) prints the slip biases as
estimated and as planned with.

## Phase 5b: precision hardening

**The second world** (`DynamicRig`, `DynamicWorld`, `WORLD=dyn` in the looks): written apart from the planner's
equations, from rigid-body dynamics. The tractor and each trailed body have mass and yaw inertia; each axle's side
force is the magic formula per wheel on its own load (moved across by the slope and the turn, along by the drawbar's
pull; a loaded tyre grips less per newton), slip angles build over the tyres' relaxation length; the steering has dead
time, lag, a rate limit and backlash; the drawbar pin has free play; the openers saturate; the soil's grip wanders;
the implement's wheels can drop into old ruts (`RutField`). Nothing in it was fitted to the planner, nor the planner
to it. Step 2 ms.

**The physics off** (`OFF`, `PhysicsOff`): every slip stiffness, mass and the steering's speed and lateness 40 %
softer and heavier (`OFF=0.4`) or 30 % stiffer and lighter (`OFF=-0.3`) than the planner assumes. The planner is given
the steering as the Steer Wizard measures it on the machine; `KSE` makes that measure 15 % wrong (the oil cold or warm,
the engine's revs). `LAT`, `JIT`: fixes that reach the steering late and unevenly (50 ms plus up to 30 ms).

**What the planner does about it** (each Simulator-only):
- **The plan is made for a softer and a stiffer machine too** (`PlannerMachine.RobustShare`, 0.4): every try is rolled
  out three times, the slips, the steering's speed and its lateness as assumed, 40 % softer and slower, and 40 %
  stiffer and quicker, and the plan is the one that does best over the three. Without it the 3-point cultivator on the
  sandy strip at 12 mph, on the second world 40 % off, was 2.5 times worse than tractor-only (mean 138 cm against 54);
  with it 0.65 of tractor-only's. It costs three times the model's steps.
- **Level ground is handed back** (`BiasDamping.LevelHandsBack`, `ShownDeadZone` 0.25): where no slope or bend ahead
  shows a slip, the plan is followed only as far as one shows, so on a level straight the tractor is steered as
  tractor-only steers it (equal to the millimetre on 8 seeds, both worlds).
- **A mounted implement's slips smoothed over 5 s** where they show (`MountedShownSeconds`, was 20 s).
- **On a slope with a straight line ahead every slip is smoothed over 2.5 s** (`BiasDamping.SlopeSeconds`): the soil's
  grip wanders along the pass and the 20 s mean lagged it (the tow-between on the second world's side hill drifted 10 cm
  either side over 100 m). Round bends it chased the slips (the S-curve's tow-between 4 cm worse), so not there.
- **A late fix is moved on to now** (`ImplementLineSteerer.MovesOnByAge`): the state is carried forward by the fix's
  age with the commands sent since (`ChainPredictor.Ahead`), before planning. Without it the late-fix runs had the
  3-point cultivator on the sandy strip 2.2 times worse than tractor-only; with it 0.80.

Tried and not kept (no gain, or worse somewhere): a trust monitor that handed the plan back when its predictions
missed; the plan followed partly on level ground; slips taken as estimated (0 s) for a mounted implement; an integral
trim on the line; the planner sending wheel angles directly instead of Pure Pursuit following its plan (about the same,
worse at 12 mph on the S-curve); a bias that follows the roll (tried by the phase 6 work: worse); the slope's quick
mean by distance instead of time (the same). The compute sweep at 12 mph (4 seeds, the side hill and the terrace curve's
3-point): 8 iterations instead of 4 and a 0.025 s model step instead of 0.05 change under 0.5 cm; a horizon of 40 m / 9 s
instead of 25 m / 6 s helps the first world (the side hill's tow-between 6.3 to 2.7 cm) and is worse on the second world
40 % off (the drawbar 7.9 to 9.4 cm), so not kept: the further the plan looks, the more a wrong model costs. A
moving-horizon estimator is not tried.

`HardeningGateTests` (category `Hardening`, run by `slide-hardening.yml`, not in PR CI: about 3 hours): every course
and implement at 12 mph, 4 seeds pooled and paired, the planner's mean and p95 no higher than tractor-only's, on the
second world as assumed, 40 % off and 30 % off; on the first world 40 % and 30 % off; with the steering measured 15 %
wrong; with late fixes; with ruts. A case where tractor-only itself loses the machine (p95 past 3 m,
`LostMachine`: the 3-point cultivator on the Iowa terraces at 12 mph on the second world 30 % off, the front tyres past
their grip on the terrace nose) is listed, not judged. Geometric mean of the planner over tractor-only (mean): 0.26 to
0.35 across the conditions. `EstimatorGateTests` runs phase 4's gate on the second world too, with the same rule for a
tractor that lost the line (the terrace curve in sand: 20 to 45 m wide at full lock).

Where it stands (8 Dec 2026): never worse than tractor-only in every condition above. The targets at 12 mph (p95, 8
seeds; first world / second world / second world 40 % off): side hill 3-point 4.0 / 3.9 / 6.9 cm, drawbar 2.1 / 3.8 /
5.0, tow-between 4.1 / 6.7 / 7.2 (target 5); terrace curve on the curve, 3-point 14.4 / 19.7 / 15.3, drawbar 8.5 /
5.7 / 7.9, tow-between 5.2 / 4.0 / 5.8 (target 10); at its entry and exit 18.2 / 20.4 / 19.5, 10.5 / 8.8 / 12.0,
13.9 / 7.9 / 9.1 (target 15). Met: the side hill on the first world by every implement, on the second by the 3-point
and the drawbar; the terrace curve, its entry and exit by the drawbar and the tow-between everywhere. Missed: the
side hill with the tow-between on the second world and the 3-point 40 % off; the 3-point cultivator on the terrace
curve, where the working point sits inside the curve and its bias settles slowly (5 to 17 cm over 60 m). That one is
accepted (T, 9 Dec 2026): a 3-point implement is almost never used on more than a gentle curve, so no more work goes
into the 3-point on sharp curves. The second
world's prediction gate misses one case: the tow-between in sand at 10 mph after a 1.9 m slide, 3.7 to 4.3 cm a second
ahead against 3. At 6 mph the slope's quick mean costs the trailed implements 2 to 4 mm p95 on the side hill and gains
3.6 cm on the Iowa terraces (T: a few millimetres on an easy case for centimetres on a hard one is fine).

## Phase 6: the map preview

`ImplementLineSteerer` takes a terrain map (`Map`) and reads its slopes along the line at every fix; the planner runs
the chain model ahead on them (`Docs/GPS_RECEIVERS.md`, *The map preview*). The steerer runs phase 3's live check and
the map's trust (`MapPreviewTrust`) on the tractor's fixes, as the app will. `ElevationMaps` makes the maps the way the
elevation log logs a field (passes 3 m apart, a row every 2.9 m, four seasons' tillage, a receiver's height and
attitude noise) and the wrong ones: the field's plane set up 15 m off, tilted 3° as a whole, another field's (mirrored
across the path), a stretch regraded since it was logged.

`MapPreviewGateTests` (category `MapPreview`, about an hour, run by `slide-hardening.yml`):

- **Beats phase 5 on the terraces**: on the coves and spurs, three implements, 6 and 12 mph, 4 seeds pooled, on both
  worlds: the mean under 0.97 of phase 5's and the 95th percentile under 0.98 (geometric mean), and no case worse past
  T's allowance (below; since phase 5b's quicker slope smoothing the tow-between at 6 mph is 7 to 9 mm worse at its p95).
- **Never worse than tractor-only with a right map**: every course of phase 5's gate and the coves, level ground on
  16 seeds; against phase 5 a case may be at most 2.5 mm worse on its mean and 1 cm on its 95th percentile (T's
  allowance, 8 Dec 2026).
- **No worse with a wrong map**: each wrong map on the sloped courses: never worse than tractor-only, and within 2 %
  of phase 5 on the whole (the regraded stretch within 3 % on its mean and 11 % at its 95th percentile: a wrong stretch ahead is only found when
  the tractor gets there).

`Look` (`MAP`, `ANCHOR`, `FT` a fixed trust, `ONLY`, `MPHS`, `SEEDS`), `Where` (where along a course the error comes
from) and `LevelLook` are explicit looks.

## Phase 7: learning on the job

`ImplementLineSteerer.Ground` (a `GroundLearning`, on by default; null turns it off) reads the tractor's rear slip a
moment after each place it drives (`TractorSlipReader`: its travel over a second against its heading), keeps what
physics does not explain as a push on the field (`SlipMemory`), gives the estimator and the planner's rollouts the push
under each trailed body, and learns how much of it the implement feels (`MemoryGainLearner`). The steerer passes
`OracleMemory` (for looks only) to write the memory from the simulator's truth instead.

What was found on the way (9 Dec 2026, the Iowa terraces at 12 mph, the first world):
- **Looseness as a share of physics** (the soil's grip, multiplying every slip) was the first idea and gained next to
  nothing even from the truth (the drawbar 17.4 to 16.0 cm p95): what the implement feels in the sand is not the
  physics scaled. The extra slip itself, as a push, gains 17.4 to 12.4 from the truth with a gain of 2.
- **A gain per implement**: the fit of the true extra slip against the memory is 2.7 for the drawbar planter, 1.2 for
  the tow-between on the Iowa terraces, and near 0 or below on the side hill and the S-curve, where a fixed gain of 1
  made the tow-between worse (3.1 to 4.3 cm p95 on the side hill). So it is learned, from 0.
- **The replays start from the biases as planned with** (smoothed, `PlannedSlipBiases`), not the estimator's: from the
  estimator's the 2 s predictions favoured 0 everywhere while the drives favoured 2 on the Iowa field; from the planned
  ones they agree (the planner sees a slip coming only from the memory).
- **No first second of a turn by the wheels**: wheels moving faster than 2°/s refused nine readings in ten on the
  terraces; it is the path's curvature changing faster than 0.05 /m per second.
- **A noise floor** (0.15°): under it the memory reads nothing.

`LearningGateTests` (category `Learning`, about four minutes, run by `slide-hardening.yml`):
- **Closes most of the gap**: the Iowa field's passes 28, 40 and 52 m from the ridge, the learner's state carried from
  pass to pass, 2 seeds: on passes 2 and 3 the learned gain closes at least half the 95th percentile's gap between phase
  6 and the gain set to the truth (2), its mean no worse than phase 6's by more than 2.5 mm. Found: the drawbar 55 %
  (20.6 / 17.4 / 14.7 cm), the tow-between 81 % (23.8 / 16.5 / 14.8).
- **A badly steering tractor**: the steering's speed twice wrong, the gain learned within 0.5 of the good tractor's
  (found: the same, or 1 against 1.5 once).
- **Never worse than tractor-only** on every pass of the field, the 3-point cultivator too.

## Phase 8: the same core in the app

What `ImplementLineSteerer` did on each fix (the estimator, the tractor's track, the map preview, the ground's memory,
the plan and its follower, the late fix moved on to now) is now `ImplementSteerCore` in `Models/ImplementSteer`, and the
app's GPS cycle runs that same object (`ImplementSteerStep`). `ImplementLineSteerer` is a thin wrapper round it that
feeds it the simulator's sensors; every gate gives the numbers it gave before, to the last digit (checked on all 334 lines
of the gates' output when the core was moved). A change to the steering is made once, in the core, and is what both the
gates and the app run.

`AgOpenGpsElevationGateTests` builds the map preview's map through the field's files and the app's own import and
reading (`ElevationFileMaps`): the same seasons logged by this app, by AgOpenGPS with an IMU, and by AgOpenGPS with no
roll, so a file written by AgOpenGPS is held to cost no precision against one written by this app (phase 8's gate).

## Phase 10: field trials

A day of trials is one implement GPS file (`<data folder>/ImplementGps/ImplementGps_yyyy-MM-dd.csv`): its last columns
say how far the implement's working centre was from its own pass, how it was steered (`impl_steer`: `off` tractor-only,
`steering` for the implement), the profiles, why AutoSteer went off and what the operator was told (`Docs/GPS_RECEIVERS.md`).
`FieldTrial.From` (`FieldTrial.cs`) cuts the day into stretches: AutoSteer on, one pass, one way of steering, moving,
no gap over 1 s, at least 50 m after the first 30 m (the settling). For each it measures the implement's error (mean,
95th percentile, worst, the side it leans) and the tractor's, the speed, the roll, and whether it curved. A stretch is
then driven again (`TrialReplay`): its line rebuilt from the points the implement was measured against (a straight
fitted, or arcs that follow the smoothed headings and are pulled back onto the measured points), the ground across it
from the tractor's roll, the same speed and fix rate, on the second world (`DynamicRig`), three seeds. `TrialJudge`:
- **Matches the simulator**: the field's 95th percentile and mean within half the simulator's (never under 2 cm) plus
  the spread of the seeds. Much better in the field than the simulator is a failure too: a measure in the profiles is
  likely wrong.
- **Never worse than tractor-only** (T's first rule): a pass driven both ways of steering, the same way along it, the
  implement's 95th percentile and mean no worse when steered for it, with no allowance.
- **No stop without a clear reason**: every time AutoSteer went off while steering for the implement, the file must
  say why within 2 s (the app's reason or what it told the operator). The operator's own button leaves no reason:
  the report says to check the notes.

`--trial day.csv [more.csv ...] --implement planter|tbt|semi|...` prints the report and exits 1 when a check fails;
`FieldTrialTests` hold it on days the simulator drove itself. Turns and contour wait for phase 9. Only trailed and
tow-between implements are driven again; a tool offset to the side is not.
