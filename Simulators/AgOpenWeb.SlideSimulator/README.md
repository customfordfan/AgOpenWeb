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
an 8° slope with a contour pass round a terrace's nose.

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
