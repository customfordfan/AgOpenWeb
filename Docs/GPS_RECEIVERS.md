# GPS receivers

How a receiver's position reaches AgOpenWeb, what the app decodes, and how to set a
receiver up. The design and its reasons are in `Plans/GPS_RECEIVER_SENTENCES_PLAN.md`.

## One transport: UDP

The app does not open serial ports on any head. A receiver either has a network port of
its own (Bynav T1-FD, Septentrio mosaic, UB9A0) or sits behind a serial-to-Ethernet
bridge: the AiO board (building `$PANDA` / `$PAOGI`, or in passthrough), a Teensy or ESP32
doing nothing but serial-to-UDP, or the HAT daemon. The app side is the same for all of
them.

The app listens on three UDP ports:

| Port | Use |
|---|---|
| 9999 | The module port: everything an AiO board sends, and a receiver with its own network port |
| 2211 | GPS1 (Ace's convention), for a bridge that keeps two receivers apart |
| 2222 | GPS2 |
| 9990 | Fork only, when switched on: a GPS on a trailed implement ([below](#a-gps-on-a-trailed-implement-fork-only)); steers only by moving the line a little, when that option is on |

The System Data card (Network IO → GPS → More) names the source as `address · port`.

### Bridge contract

For HAT, Teensy and ESP32 firmware that forwards a receiver's serial output:

1. **Receiver → app.** Send to UDP 9999 (or 2211 / 2222) on the app's subnet, broadcast or
   unicast. Each datagram holds one or more **whole** lines, `$…*hh\r\n` (or a `#…*crc`
   log), never a partial line. Preferred: one line per datagram, sent as soon as the line is
   complete, which is what the AiO passthrough does.
2. **App → receiver.** Listen on UDP 2233 and write every datagram's bytes to the receiver's
   serial port unchanged. These are the RTCM corrections: datagrams of at most 512 bytes,
   at least 10 ms apart (`Plans/RTCM_FORWARDING_PLAN.md`), so a 1 KB buffer and a
   460800 baud link are enough.

A bridge that batches an epoch's burst into one datagram is fine. A bridge that cuts a line
across two datagrams is tolerated (the app joins the pieces) but it is a bug in the bridge;
the card's "Lines joined" counter points at it.

## What the app decodes

Every accepted sentence or sentence set yields one fix per receiver epoch. The app only
decides *when* a fix is used, never *what* is in it: nothing is paired across sentences
from different devices on the host (that is AgIO's GGA + IMU-PGN problem, which no
non-real-time host can do deterministically).

| Family | Sentences | From | Heading | Roll | HDOP / age |
|---|---|---|---|---|---|
| AiO | `$PANDA` (single antenna + IMU), `$PAOGI` (dual antenna) | AiO board, Ace Nav | IMU, or dual antenna | IMU, or antenna baseline | yes |
| KSXT | `$KSXT` | Bynav T1-FD, Unicore UM982 (direct or via passthrough) | dual antenna | baseline pitch, when fixed | no: both read "—" |
| Standard set | `GGA` or `GNS`, plus `VTG`, `HPR`, `HDT`, `THS` in any combination | UM982, Septentrio, F9P via a bridge | `HPR`/`HDT`/`THS` from the receiver (`GP`, `GN`…); from an IMU talker (`IN`, `HE`) it is the IMU heading | `HPR` pitch, when fixed | from `GGA`/`GNS` |
| INSPVAX | `#INSPVAXA`, `#INSPVAA` (long header) or `%INSPVAXSA`, `%INSPVASA` (short header) | Unicore UM981 (RTK + INS, single antenna) via a bridge | the INS azimuth | the INS roll | no: both read "—" |

### The standard set: epochs

A receiver printing `GGA`+`VTG`+`HPR` spreads one fix over three sentences. The app groups
them by the receiver's epoch: sentences carrying a UTC (`GGA`, `GNS`, `HPR`) belong to the
epoch with that UTC; sentences without one (`VTG`, `HDT`, `THS`) attach to the open epoch.

- **Warm-up.** For the first three epochs the fix is emitted when the next epoch starts
  (one epoch of lag), while the app learns which sentences the receiver prints per epoch.
- **Learned.** From then on the fix is emitted the moment the last sentence of the set
  arrives: no timer, no lag. The status bar shows the family as the receiver prints it,
  e.g. `GGA+VTG+HPR`.
- **A lost sentence.** If a member never comes, the next epoch's start closes the epoch
  with that member absent: heading invalid, roll 0, speed 0 for that fix (never a value
  carried over from the previous epoch). The card counts it under "Incomplete epochs".
- **Reconfigured.** If the receiver's set changes, it is relearned after three alike epochs.

`VTG`'s true track is only used through the fix-to-fix heading, like a single-antenna
`$PANDA` without an IMU. `HPR`'s pitch is the vehicle's roll with the antennas across the
cab (the AgOpenGPS convention); it is taken only when the heading solution is RTK fixed.

### INSPVAX

The UM981 fuses GNSS and its own IMU and prints one `#INSPVAXA` per epoch: position,
velocity, roll, pitch and azimuth. The app takes it as one fix: azimuth as the heading (no
IMU fusion on the host), speed from the north and east velocities, roll and pitch from the
INS. The fix quality follows the position type (`INS_RTKFIXED` 4, `INS_RTKFLOAT` 5,
`INS_PSRDIFF` 2, `INS_PSRSP` 1), and is none while the INS status is `INS_INACTIVE`. The
frame's CRC-32 is checked; a mismatch counts as a bad checksum.

### What the System Data card shows

| Row | Meaning |
|---|---|
| GPS rate | Fixes per second |
| Missed sentences | Fixes that did not come, judged from the learned rate |
| Not accepted | Lines the parser refused, with how many failed the checksum (a corrupted or mis-split line: look at the bridge) and how many are sentences this build does not decode (look at the receiver's output set) |
| Lines joined | Lines a bridge cut across datagrams and the app joined |
| Bytes dropped | Bytes in GPS text that belonged to no line |
| Incomplete epochs | Standard-set epochs closed with a learned member missing |
| Source | The sender's address and the port |

## When RTK is lost (fork only)

When a receiver leaves RTK fixed (the corrections stopped, or it lost the fix under trees), its
position steps half a metre to two metres sideways at once, and AutoSteer used to pull the tractor
across to it. With *Hold the line when RTK is lost* (Vehicle › GPS › RTK; on by default, saved with
the vehicle) the step is measured against where the tractor would be from its own travel (the last
two fixes, per epoch of the receiver) and taken out of the position (`RtkLossHold`, in
`GpsPipelineService` before the heading fusion), so the tractor stays on its pass. Each further change
of fix quality while held (float to DGPS) is taken out the same way; a position that wanders with no
change of quality is followed. The receiver's own error grows with the minutes, so the hold lasts
3 minutes at most (then the RTK lost sound, if the alarm is on); then, and when RTK fixed is back (its
own step taken out too, so no jump either way), the offset goes to 0 at 5 cm/s. The operator is told
each time in a message, and the fix label says how far the position is held. Steps over 5 m and
fixes more than 1 s apart are followed, not held; the simulator is never held.

## A GPS on a trailed implement (fork only)

The app **models** a trailed implement: it follows the tractor's drawbar pin and never slides sideways. On a slope a
trailed drill slides downhill, and the model cannot know. A second GPS on the implement shows where it really is.

**What it does, and does not.** With Network IO › *Implement GPS* on, the app listens on **UDP 9990**, draws the real
implement beside the model's (a dashed magenta line where it works, its centre line to the pin, a dot for the antenna)
and writes every fix to a file. It changes nothing else: sections, coverage and turns still use the model. Two things
more only when asked: the board's WORK input as the work switch, and the tractor's line moved so the implement works
on the pass (both below).

**The sender.** An AiO board on the implement, on the tractor's network cable, set to *Settings › Module role ›
Implement* (renatorgr/Boards, firmware README "Implement mode"): one `$PANDA` (F9P / X20P) or `$PAOGI` (UM982, dual F9P)
per fix to UDP 9990, nothing to 9999. Anything else that sends those sentences there works too; a sentence with a wrong
checksum, or of another kind, is counted as refused. For its receiver to get RTK corrections, turn on Network IO ›
*Broadcast corrections*.

**One board only.** The sentences carry no signature (nothing in this protocol does), so the app cannot tell a board
from anything else on the tractor's network that sends them. It follows **one sender at a time**: the first it hears,
until that one is silent for 5 s. A second one (another board left in the Implement role) is not used, and Network IO
says so with its address. The same position arriving twice is taken once, and more than 50 a second are not taken.
If another program already has the port, the app says so and tries again every 5 s.

**The measures** (Network IO › Implement GPS):

| Setting | What |
|---|---|
| Antenna height (m) | The position antenna over the ground |
| Antenna right of centre (m) | How far right of the implement's centre line it is; left is a minus. A dual's first antenna is on the right |
| Antenna behind the tool's hitch (m) | A tow-between tool only: from the tool's hitch on the cart back to the antenna, along the tool's centre line. 0 (not measured) draws nothing |
| Invert roll | When the roll shown is to the wrong side on a slope |
| Zero roll | Press on level ground: the roll read then is "level" |

The pin and the working centre are the tool's own (Vehicle › Hitch, Tool › Hitch): a **trailing** or a **tow-between**
tool is solved; a fixed one is not.

**How the place is worked out.** Each implement fix is put beside the tractor's fix of the same receiver time (both
receivers send on the GNSS second; it waits up to 0.5 s for it, else the nearest one is used and said). The implement
is **not drawn** when that cannot be trusted: its receiver has no fix, or the tractor's fix of that instant is missing
and the nearest is more than 0.3 s away (the tractor's GPS silent). Network IO says which; the fix is still written. A trailed
implement's centre line runs through the pin, so its heading is from the antenna to the pin, once the antenna's height
through the roll and its place on the implement are taken out. Its working centre is the model's distance behind the
pin along that heading. A **tow-between** tool (a cart on the pin, the tool on the cart's rear hitch) has two joints, so
the antenna alone does not give the tool's heading: the cart's rear hitch is the place that is the cart's length (Tool ›
Hitch, the tank's hitch length) from the pin and *Antenna behind the tool's hitch* from the antenna's point on the
tool's centre line. Of the two places where those circles meet, the one nearer the model's hitch is taken; the tool's
heading is from the antenna to that hitch, the cart's from the hitch to the pin, and the working centre the tool's
distance behind its hitch. When the two lengths cannot reach (more than 0.5 m short or over, a measure wrong) nothing
is drawn (`chain_apart`); with the antenna's place not set, `antenna_not_placed`. The map draws the line from the pin
to the cart's hitch and on to the tool. Shown: that centre against the model's, across (+ right) and along, and the
heading difference.

**The file.** `<data folder>/ImplementGps/ImplementGps_yyyy-MM-dd.csv`, one row per fix, numbers with a point. It holds
what the implement's GPS sent (`impl_*`: time, fix, position, roll as sent and as used), what was worked out
(`antenna_*`, `centre_*`, `work_*`, `across_cm`, `along_cm`, `heading_diff`), the model's implement (`model_*`), the
tractor (`pin_*`, `pivot_*`, heading, speed, roll, steer angle, `xte_cm`, AutoSteer, the pass), whether the two fixes
were of the same instant (`paired`, `time_diff_s`), the measures used, so it can be worked out again with others, the
tractor's own fix (`tractor_fix`, and `tractor_rtk_hold_m`: how far its position was held when RTK was lost) and, on a
row with nothing worked out, why (`no_pose`: `no_fix`, `no_tractor_fix`, `tractor_fix_missing`, `no_plane`,
`not_trailing`, `antenna_on_pin`, `antenna_not_placed`, `chain_apart`), and after the WORK input a tow-between's
measures and the cart's hitch (`tow_between`, `tank_to_hitch`, `antenna_behind_hitch`, `hitch_e`, `hitch_n`,
`tank_heading`; empty for a trailing tool), and last, for the field trials of steering the tractor for the implement
(phase 10 of the plan), the working centre's distance from its own pass (`impl_xte_cm`, + right of the way driven: the
pass the tool runs on, as the cycle had it, `PassLateral.RightOf`; empty with no line), how it was steered (`impl_steer`:
`off`, `on` while the setting is on and the planner is not steering, `steering`), the planner's estimate and prediction
of the implement's error (`impl_steer_est_cm`, `impl_steer_pred_cm`), the vehicle and tool profiles (`profiles`,
`vehicle+tool`), why AutoSteer went off (`autosteer_off`, on the first row after it did) and what the operator was told
(`told`: the `[Screen]` lines since the last row, joined by ` | `). Every position heard gets a row; one that could not be written is counted, and
Network IO shows the count. It grows by about 10 MB an hour while the implement's GPS sends, and the app never deletes
these files: turn the setting off when the measuring is done, and delete the old ones by hand. A day's file stops at
512 MB (two days without a stop), and Network IO says so.

**In work or lifted: the board's WORK input.** A trailed drill does not follow the tractor the same way in work (its
wheels off the ground, the discs holding it sideways) and lifted (rolling on its wheels). A sensor on the implement,
wired to the WORK input of the implement's own board (AmpSeal pin 9; an NPN, normally open proximity sensor or a switch
to ground: the firmware README has the wiring), tells which, and the board sends it with each position as one more
field at the end of the sentence: `W1` closed to ground, `W0` open. Network IO shows it and the file has it
(`impl_work_input`: 1, 0, or empty from a board whose firmware does not send it). The board sends its sentences with
no position in them too (no antenna on a bench, the sky lost under trees): nothing is drawn or written then, and the
WORK input is read all the same, so Network IO says *Heard, with no position* with the input under it.

*Its WORK input is the work switch* (Network IO › Implement GPS, off by default) puts that input in the place of the
tractor module's work switch: **Tool › Switches › Work switch** then acts on it (on or off, *Active low (closed)* or
*Active high (open)*, the Auto or the manual sections), so the sections go on when the implement goes into work and off
when it is lifted. While it is on, the tractor module's own work switch is not used. As with any work switch, the app
acts when the input **changes**: the section buttons stay the operator's in between. An input that is not known is
never "in work": with the board silent for 2 s (its power, its cable) or a firmware that does not send the input, it
reads as lifted, the sections go off, and the operator is told once; they come back on when the board is heard in work
again, or by hand. The implement's receiver losing its position is not the board silent: its sentences still come,
and the sections stay with the input (they are placed by the tractor's GPS, not the implement's). Like the tractor
module's switch, it is taken from the network as it comes: with the option on, whatever sends its sentences to UDP
9990 first can switch the sections.

**Checking the measures.** With the implement on flat ground and driven straight both ways, Network IO should read
about 0 across; a constant reading there is a measure to put right (*Antenna right of centre*, *Zero roll*, Tool ›
Offset), not a slope.

A day's file begun by a build with other columns is left as it is: the rows go to `ImplementGps_yyyy-MM-dd_2.csv`.

## The ground ahead (fork only)

Phase 3 of the passive implement steering plan
([Plans/PASSIVE_IMPLEMENT_STEERING_PLAN.md](../Plans/PASSIVE_IMPLEMENT_STEERING_PLAN.md)). With a field open,
`TerrainSurfaceService` (`Services/Fields`) keeps three things from the tractor's receiver and IMU. **It steers
nothing, switches nothing off and shows nothing yet**: later phases read it. There is no setting for it.

- **A map of the ground's slope**: 1 m cells, each a plane fitted to the ground points of the field's
  `elevation.csv` (RTK fixed rows only; [FIELD_FILE_FORMATS.md](FIELD_FILE_FORMATS.md)) and, 20 s after they
  are driven, to the tractor's own RTK fixes. The tractor's roll and pitch go into the fit as slope readings, so
  a single pass gives the slope across it; each run of the log has its own height offset, so a day's RTK height
  shift is not read as a slope; a cell whose points disagree (a terrace ridge) has none. The field's map is
  built on a worker thread when it opens, and dropped when it closes.
- **The tractor's track**: its last 50 m (or twice the antenna-to-antenna distance) with roll and pitch. An
  implement antenna with no roll sensor borrows the roll the tractor had where the implement is now, read at
  the implement's heading. Where the ground's twist changes between the two (a terrace ridge) the borrowed
  roll is wrong by what the tractor saw change; the error it puts on the implement is the antenna height times
  its sine (2.2 m and 7°: 27 cm).
- **A live check of the map**: where the IMU and the map differ by more than 2° for 3 s at walking pace or
  faster, the cells within 3 m of where it happened are taken out of the map, and a fix that disagrees is not
  put in it. A `[Terrain]` line in the log says where.

Its work on each fix is about half a microsecond on a PC with nothing allocated; a 200 ha field's map takes
about 20 s in the background. On a slow host nothing is switched off: a build over 2 s is written in the log.
The values (radii, limits, the 2° and 3 s, the 20 s wait) are tuned on the slide simulator only, until real logs
check them (`Simulators/AgOpenWeb.SlideSimulator/README.md`).

## The estimator (fork only)

Phase 4 of the passive implement steering plan
([Plans/PASSIVE_IMPLEMENT_STEERING_PLAN.md](../Plans/PASSIVE_IMPLEMENT_STEERING_PLAN.md)): where the implement is
now and where it will be in a second, from the two receivers alone (no hitch sensor). It is the maths only, in
`Models/ImplementSteer`, with no service, setting or screen yet: it is wired into the GPS cycle in phase 8, after
the controller that uses it (phases 5 to 7). **It steers nothing.**

- **The chain** (`ChainModel`): the tractor's rear axle and heading, and each trailed body's heading (a trailed
  implement one, a tow-between two: tank, then tool), as the kinematic chain with slip angles (Cariou et al.
  2010). A mounted implement moves with the tractor. Each body's slip is physics from the ground and the motion
  (`SlipCoefficients`: the cross slope, the pull in a curve, the push downhill, the body's own turn) plus a live
  bias the filter learns. The tractor also has a curve bias: on a side hill its wheels hold a straight line turned
  a little uphill.
- **The filter** (`ChainEstimator`): an extended Kalman filter run on every fix of either receiver, timed by the
  receivers' own clocks, its Jacobians taken on the chain model itself. It reads the tractor's antenna (its lean
  taken out through roll and pitch), heading and yaw rate, and the implement's antenna (its lean taken out through
  its roll; with no roll sensor, the tractor's roll) and the implement board's heading when it sends one (with a
  slowly drifting offset, so an IMU heading that wanders off north still helps). Faster fixes are each trusted
  less, so 50 Hz is not over-trusted. An implement fix missing 0.3 s is a lost implement (`ImplementLost`); one
  missing fix is bridged by the model.
- **The steering slip η** (`SteeringSlipEstimator`): the yaw rate against what the wheel angle sensor says (never
  the angle asked), the wheels' yaw taken late by the tyres' relaxation length (0.6 m of travel), so a turn being
  steered into or out of reads as a steady one and a tractor that is steered all the time (the planner's, below) is
  read too; a regression over 1.5 s with the tractor turning at 1.5°/s or more; held on straights. It first read
  only with the wheels held still for 1.5 s, and on the sandy strip under the planner it never read (phase 5).
- **The prediction** (`ChainPredictor`): the chain run on through the model with the angles that will be asked,
  the wheels following them as the vehicle's calibrated steering does (speed, lag, dead time).

The gate (`EstimatorGateTests`, the slide simulator): the implement predicted 1 s ahead within 3 cm on straights
(the path straight from 30 m behind the tractor to 20 m ahead), five runs pooled, on flat ground, an 8° side hill,
a slope that changes sides, a terrace curve in sand and a sandy strip, with a 3-point tool, a drawbar planter and a
tow-between seeder, at 6, 10 and 12 mph and 10, 20 and 50 Hz; and η within 5 % in sand (4.3 % at worst since it
reads moving wheels, 3 % before). A machine with no wheel
angle sensor, no implement roll sensor or no implement heading still holds 3 cm. Known limits: the tow-between's
tool just after a curve in sand at 12 mph (the stretch 15 to 30 m past it) is 4 to 5 cm off; and an implement
antenna height typed wrong puts the implement off by its lean (typed 0 with 2 m: 0.3 m on an 8° hill), which the
filter cannot see: a setup check must (phase 8). Every value (slip coefficients, noises) is simulator-only until
real logs check it. Cost: about 25 µs a fix on a PC for the estimate and a 1 s prediction, nothing allocated
(`ChainEstimatorTests`; the timing: `dotnet test Tests/AgOpenWeb.Models.Tests/ -c Release --filter
FullyQualifiedName~ChainEstimatorTests.Timing`).

## The planner on lines (fork only)

Phase 5 of the passive implement steering plan
([Plans/PASSIVE_IMPLEMENT_STEERING_PLAN.md](../Plans/PASSIVE_IMPLEMENT_STEERING_PLAN.md)): the tractor steered so the
implement's working centre stays on the line, on slopes, curves and loose ground, by planning the tractor's path
from what the estimator (above) says. Like the estimator it is the maths only, in `Models/ImplementSteer`, with no
service, setting or screen: it is wired into the GPS cycle in phase 8, off by default. **It steers nothing yet.**

- **What is planned** (`ImplementLinePlanner`, `LinePlan`): the tractor's path, as its offset to the right of the
  line at 8 knots from the look-ahead on, over a horizon of 3 to 6 s (25 m of travel). The operator's own Pure
  Pursuit follows that path, so what the operator tuned is what steers. A plan is made at any speed forward,
  standing too (T, 8 Dec 2026: no fall back to plain line guidance); none reversing, with the line too short, or two
  solves failed running, and then Pure Pursuit follows the line itself. The plan is made on the estimator's pose and
  Pure Pursuit steers from the tractor's own fix, so the plan is moved by the fix's error from the estimate before it
  is followed (`ImplementLinePlanner.FollowerShift`): the receiver's noise is not corrected twice. There is no limit on how far the path may be off
  the line (T, 7 Dec 2026: the app has none).
- **How** (Gauss-Newton with a Levenberg damping, at most 4 steps, warm-started from the last plan): each try is
  the chain model (phase 4) run forward 0.05 s at a time with the wheels as the Steer Wizard measured them (dead
  time, lag, rate) and a model of the app's Pure Pursuit on the path (`PurePursuitModel`, the same look-ahead as
  `GoalLookAheadDistance` through `PurePursuitTuning`), the implement on the ground the tractor read: its roll from
  the tractor's track (`LinePreview.TakeRollFrom`). The cost: the implement off the line (most of it), the tractor
  off the line, the wheels' rate, a joint near its stop, the implement and both headings at the horizon's end, and
  the path's offset, bend and change from the last plan (`PlannerWeights`, every one simulator-only). The wheels it
  starts from are the steering's own answer to the angles asked, pulled a tenth of the way to the wheel angle sensor
  at each fix (`PlannerMachine.WheelTrust`): the sensor's tenth of a degree of noise turned the plan at every fix.
- **The slips it plans with** (`PlannedSlipBiases`, `BiasDamping`, simulator-only values): the estimator's live slip
  biases, each a mean over 20 s, and each taken only as far as it stands out of what its estimate does on its own.
  On level, straight ground the receivers' wander is read as small slips (a tow-between's tank and implement trade a
  few thousandths of a radian against each other, their net next to nothing); planned with, they made the implement
  weave and the planner was worse than the tractor steered alone on a flat straight (T, 7 Dec 2026: unacceptable).
  The curve and the rear slip are each taken by how far they stand out of their own quick noise (twice it, and at
  least 0.0005 1/m and 0.001 rad); the trailed bodies' biases together by how far they move the working point where
  it settles behind a straight on level ground (3 cm), unless a bend ahead (1/100 m) or a slope (2°) shows them,
  where they hold the implement on the line however small; a single trailed body's also by its own noise. Over every
  course the implement's error is 10 % lower than with the biases as estimated, and flat is better than tractor-only.
- **Planned for a machine that is not quite as assumed** (phase 5b, 8 Dec 2026; `PlannerMachine.RobustShare`): every
  try is rolled out three times, with the slips, the steering's speed and its lateness as assumed, 40 % softer and
  slower, and 40 % stiffer and quicker, and the plan is the best over the three. The steering is the one the Steer
  Wizard measures on the machine. Where no slope or bend shows a slip the plan is handed back to the line
  (`BiasDamping.LevelHandsBack`, `ShownDeadZone`): on level ground the tractor is steered as tractor-only steers it. A
  mounted implement's slips are smoothed over 5 s where they show (`MountedShownSeconds`), and every slip over 2.5 s on
  a slope with the line ahead straight (`SlopeSeconds`: the soil's grip wanders along a side hill). A fix that reaches the
  steering late is carried forward to now by its age with the commands sent since, before the plan is made.
- **What it costs**: three times phase 5's: p99 7360 steps of the chain model a solve (budget 8000; 2560 before the
  three rollouts), about 5 ms on the cloud's PC, nothing allocated (`ImplementLinePlannerTests`). The wall-clock check
  (`A_solve_takes_under_10_ms`) is run on the device the app runs on.

The gate (`ImplementLineGateTests`, the slide simulator; the planner reads only the simulated receivers, IMU and
wheel angle sensor): against tractor-only guidance (the same Pure Pursuit on the line) on an 8° side hill, the
terrace curve, an S-curve, a slope that changes sides, the sandy strip and the SW Iowa terraces' contour pass, with
the 3-point tool, the drawbar planter and the tow-between seeder, at 6, 10 and 12 mph and 10, 20 and 50 Hz, the
implement's error is lower in every one of the 162 runs, mean and 95th percentile: the 95th percentile is 0.22 to
0.23 of tractor-only's (geometric mean). Both receivers take their corrections from one source (T, 8 Dec 2026: the
only set-up supported), so the simulated receivers' wander is mostly common (8 mm, 3 mm of it each receiver's own)
and moves both runs alike. On level ground (a flat straight with no slip, and a flat field's straight with a small
wandering side pull) the planner is never worse than tractor-only: every implement at 6 and 12 mph and 10, 20 and
50 Hz, mean and 95th percentile both lower, 16 seeds pooled (a run's difference there is a millimetre or two, under
the receivers' wander): 0.87 to 1.00 of tractor-only's mean at 10 Hz.

Phase 5b (`HardeningGateTests`, nightly by hand: `slide-hardening.yml`): a second simulated world written apart from the
planner's equations (tyres that saturate, mass and yaw inertia, load transfer, hitch and steering play, ruts), the
machine's physics 40 % softer or 30 % stiffer than the planner assumes, the steering measured 15 % wrong, fixes 50 ms
late with 30 ms of jitter: every course and implement at 12 mph, 4 seeds paired, the planner never worse than
tractor-only (mean and 95th percentile); 0.26 to 0.35 of its mean (geometric mean). A run where tractor-only itself
slides off past 3 m (the tractor's grip gone) is listed, not judged. The simulator README's *Phase 5b* has the targets
met and missed.

## The map preview (fork only)

Phase 6 of the passive implement steering plan: the planner (above) reads the ground ahead from the field's terrain
map (*The ground ahead*), not only from the tractor's track and what it feels now. Phase 5 runs the chain model ahead
with the tractor's roll and pitch held as they are; with the map the planner sees a terrace nose, a cove or a slope
that changes sides before the tractor gets there. Like the planner it is the maths only, in `Models/ImplementSteer`,
wired into the GPS cycle in phase 8; **it steers nothing yet**. Without a map, or with no trust in it, the planner is
phase 5's to the bit (`Solve`'s `mapTrust` 0).

- **What is read** (`LinePreview.TakeGroundFrom`, `GroundAt`): the map's slope (east and north) at every half metre of
  the line ahead. In each step of a rollout the tractor's roll and pitch are the map's half a wheelbase ahead of the
  pivot, at the heading the rollout has there; the implement's roll is the tractor's track first (where the tractor
  drove), then the map, then held; a tow-between's tank reads its own place (`ChainState.TankRollShift`: it was the mean
  of the tractor's and the implement's). A slope the map shows ahead counts as a slope under the tractor for the slips
  planned with (`PlannedSlipBiases.Apply`'s `slopeAheadDeg`). All three of the robust plan's machines read it alike.
- **The map put right by what the tractor feels**: the difference between what the IMU reads now and what the map says
  under the tractor, as a slope on the ground (east and north, not roll and pitch), is added to the map everywhere
  ahead (`PlannerMachine.MapAnchorMetres`, all the way by definition). A map tilted as a whole (its survey, its datum,
  another year's tillage) is then right ahead whichever way the line turns: with a map tilted 3°, the slope that
  changes sides and the two terraced fields went from 22 % worse than phase 5 on their mean (the difference taken as
  roll and pitch, faded over 15 m) to 4 % better.
- **How far it is trusted** (`MapPreviewTrust`, every value simulator-only): the same difference, measured fix by fix
  under the tractor over the last 20 m of travel. None until 10 m are checked; full while its spread is at most 0.6°,
  none from 1.2°, none while it is over 3° (a map that far off is not this ground). The planner blends from the ground
  held to the map's by the trust. Another field's map is never trusted; a map set up 15 m off is trusted about two
  thirds of the time and is still 3 % better than phase 5 on the whole. A stretch regraded since the map was logged is
  only found when the tractor gets there: that is the cost of a wrong map, paid where the tractor first meets it
  (the next paragraph), and phase 3's live check then takes those cells out.

The gate (`MapPreviewGateTests`, category `MapPreview`, run by `slide-hardening.yml`, about an hour; the planner reads
only the simulated receivers, IMU, wheel angle sensor and a map logged as the elevation log logs it: passes 3 m apart,
four seasons' tillage, a receiver's noise): on a terraced field whose hillside steepens and eases along the contour
(`Courses.IowaTerracesCoves`, coves and spurs, 6 to 12°), the map preview beats phase 5 on both simulated worlds, every
implement at 6 and 12 mph, 4 seeds pooled: 0.91 and 0.95 of phase 5's mean, 0.97 and 0.95 of its 95th percentile
(with phase 5b's quicker slope smoothing, which made phase 5 itself better there; before it 0.90 / 0.94 and 0.95 / 0.92).
The tow-between at 6 mph is 7 to 9 mm worse than phase 5 at its 95th percentile there, its mean no worse (T accepted it,
9 Dec 2026).
On every course (level ground on 16 seeds) it is never worse than tractor-only, and against phase 5 a case may be
at most 2.5 mm worse on its mean and 1 cm on its 95th percentile (T, 8 Dec 2026: "If we lose a couple mm on an easy
scenario, but gain a cm or two on a more difficult scenario that's ok"). The tow-between at 6 mph where the slope changes sides, on the
first world, uses it: 1.1 mm worse on its mean and 4 mm on its 95th percentile (2.4 and 6 mm before phase 5b's quicker
slope smoothing; the slips learnt on one side of the hill planned with across the change, as the plan now sees it
coming). The SW Iowa terraces' contour pass gains only 1 to 3 %: its roll hardly changes along the pass, and its
error is the sandy strip, which no map of slopes shows (phase 7). Wrong maps (`With_a_wrong_map_the_preview_is_no_worse`):
on the side hill, the terrace curve, the slope that changes sides and both terraced fields, never worse than
tractor-only; against phase 5 (mean / 95th percentile, geometric mean) set up 15 m off 0.97 / 0.96, tilted 3° as a whole
1.01 / 0.99, another field's 1.00 / 1.00 (never trusted). Regraded over 200 m since it was logged (the map level where
the ground is not) 1.03 / 1.10 (1.02 / 1.07 before phase 5b's quicker slope smoothing; T: regraded ground is an edge
case, 8 and 9 Dec 2026): the tractor coming to the stretch plans for the level ground the map promises, the
worst single case on 8 Dec the 3-point cultivator on the side hill at 12 mph, 3.9 cm at its 95th percentile with phase 5, 6.5
with the map, 13.7 with tractor-only.

## Learning on the job (fork only)

Phase 7 of the passive implement steering plan: the planner learns the ground as the tractor works it. Maths only, in
`Models/ImplementSteer`, wired into the GPS cycle in phase 8; **it steers nothing yet**.

- **The ground's memory** (`GroundLearning`, `SlipMemory`): every fix the tractor's rear axle's slip is read over the
  last second (`TractorSlipReader`: its travel against its heading, from its own fixes), less what physics gives and
  less its slow part (a 30 s mean: a side pull, a bias of the model), and kept where it was as a push on the field (1 m
  cells; read by a pass the other way with its own right, so a push downhill stays downhill). Readings are taken only
  with a good fix, the wheels off their lock, forward above 1 m/s and not in the first second of a turn. Soil changes:
  a reading's weight halves every 6 hours and it is not read after 20 (T, 8 Dec 2026: "It could rain overnight, and the
  next day conditions would be completely different"; one setting, `SlipMemory.HalfLifeHours`, to give it more weight
  if field testing shows it pays). The estimator and the planner's rollouts get the push under each trailed body (the
  implement, a tow-between's tank); ahead of the tractor only from earlier passes (cells first read 15 s ago or more).
  It is learned from what the tractor felt, never from the line or a map: a tractor steering badly still slid as it slid.
- **How much the implement feels it** (`MemoryGainLearner`): a gain per tractor and implement, from 0 (physics with the
  live bias). Every half second the estimator's state is kept, and 2 s later seven gains (0 to 3) are replayed from it
  along the tractor's actual path and scored against where the estimator, with the implement's GPS, puts the working
  point. A gain replaces the one in use only after beating it by 10 % for 30 s of replays (simulator-only values).
  `MemoryGainState` is what phase 8 keeps with the pair.
- **The trust gate**: what the memory adds to a body's slip is held to 3° (`ChainModel.MaxMemorySlip`); a gain is only
  taken after it beats physics; mounted implements learn nothing yet.

The gate (`LearningGateTests`, category `Learning`, run by `slide-hardening.yml`): on the SW Iowa terraces with their
sandy strip, three passes in a row at 12 mph, the gain carried over, the learning closes 55 % (drawbar planter) and
81 % (tow-between) of the gap between phase 6 and the gain set to the truth at the 95th percentile on passes 2 and 3
(20.6 to 17.4 cm, and 23.8 to 16.5 cm); a tractor whose steering is twice as slow as the planner is told learns the
same gain within 0.5; never worse than tractor-only.

## The stronger learning (fork only)

Phase 11 of the passive implement steering plan: a second model, learned in the background, used only where it makes
the implement steer better than phase 7's linear model. `Models/ImplementSteer` (`SparseGp`, `LearnedSlip`,
`SlipFeatures`), trained by `ImplementModelTrainer` (`Services/Implement`).

- **What it learns from**: phase 7's replays (`MemoryGainLearner`, every half second, 2 s along the tractor's actual
  path). For each it keeps the working point's miss with the linear model, how much a little more slip in each quarter
  of the replay moves that miss, and the conditions at the start and in each quarter: the implement's cross slope, the
  grade, the pull in a curve (v² κ), the curve, the speed and η. The joint angle is left out on purpose: in loose ground
  it is the slide's own result.
- **The model** (`SparseGp`): a sparse Gaussian process (48 points at most, squared-exponential kernel), fitted so that
  its change from the conditions now to the conditions ahead, added to the implement's live bias, takes the misses
  away; its length, noise and signal are chosen on the newest quarter of the replays held back. Trained after a minute
  of replays, then every two minutes on the last 4000 (about half an hour), on a thread of its own below normal
  priority; with no pattern left it gives no model. Far from what it was trained on it is not sure and changes
  nothing; it never moves a slip by more than the trust gate's 3°. The planner reads it 2.5 s of travel ahead
  (`LinePreview.TakeLearnedFrom`), what it was trained over.
- **Adopted only when better**, twice over (`LearnedSlip`). Every model is scored on the replays against the linear
  model in each part of the field (straight or curve, level or side hill). Beating it by 10 % for a minute of replays in
  a part earns a **trial** there: the model steers 10 s, then not for 10 s, in turn, coming in and going out over 2 s,
  and the implement's distance from its line is measured in each (the first 4 s of a turn left out). With it 10 %
  closer over a minute each way, it is used there; otherwise, or as soon as a turn with it takes the implement twice as
  far off as without (0.5 s), not. A part where a trial was lost is tried again only for a model forecasting far better
  (0.6 of the linear model's score), and never after two lost. In use, it stops being used in a part as soon as it
  stops beating the linear model there for 10 s of replays. A newer model replaces the one in use only after beating
  it by 5 % for two minutes of replays, and then has its own trials. Why the trial: on the slide simulator a model
  whose 2 s forecasts were twice as good as the linear model's steered worse on the S-curve, as often as it steered
  better elsewhere.
- **Kept per vehicle and tool pair** with phase 7's state (`MemoryGainState.Slip`: the model, where it is used, its
  scores, the trials lost), in `<data folder>/ImplementSteer/<vehicle>+<tool>.json`.

The gate (`StrongerLearningGateTests`, category `StrongerLearning`, run by `slide-hardening.yml`): each of 16 cases (the
first world and the second with the machine 40 % off, S-curve, terrace curve, sandy strip, side hill, the drawbar
planter and the tow-between) driven 30 times at 12 mph: never worse than tractor-only on any pass; over the last 15
passes no case worse than phase 7 by more than 5 mm at the 95th percentile (the worst, the tow-between on the second
world's terrace, 8.83 to 9.13 cm, the trials' cost), and the drawbar planter on the terrace curves 10.26 to 8.85 cm and
9.09 to 8.76 cm. All its values are Simulator-only until real logs (phase 10) check them.

## Steering the tractor for the implement (fork only)

Phase 8 of the passive implement steering plan: what phases 3 to 7 built now steers the tractor, on lines. Network IO ›
Implement GPS › *Steer the tractor for the implement* (`Connections.ImplementSteerEnabled`, `implementSteer.set|1|0`, in
AppSettings, **off by default**). On, with AutoSteer on an AB line or a curve, going forward, the tractor's wheel angle is
the planner's (the implement's working point held on its pass) instead of Pure Pursuit's for the tractor. Since phase 9
the rest is steered for the implement too: U-turns, the way onto a pass, the S beside a fence, contour and recorded paths
(below, *Everywhere else*).

- **One core, the simulator's.** `ImplementSteerCore` (`Models/ImplementSteer`) is the estimator, the planner, the map
  preview, the ground's memory and the follower the slide simulator's gates passed; the simulator's steerers are thin
  wrappers round it now, and its gates give the same numbers to the last digit. The GPS cycle runs it in
  `ImplementSteerStep` (`Services/Pipeline/Cycle`), before the guidance step; `GuidanceStep` takes its wheel angle for
  the line (`IImplementLineSteering.TrySteer`). The line steered is the pass as the cycle has it (offset, nudged, bent
  round Go around obstacles), read round the tractor by `LineWindow`.
- **The machine is the operator's profiles** (`ProfileChain`): the wheelbase, the antenna, the drawbar pin, the
  implement's hitch lengths (a tow-between's cart too), a mounted implement's place, Network IO's implement antenna,
  Max Steer Angle, the wheels' speed (Tune steering's, 15°/s when not measured) and its reaction (Tune steering's
  `reactionS`, at most 0.4 s), Pure Pursuit's look-ahead settings. A measure it needs and does not have is a reason, said
  on the card; nothing is guessed. **Pure Pursuit only**: with Stanley chosen it does not steer (the card says so).
- **Switching it on is refused** (a toast) with AutoSteer on (either way: the steering never changes under the tractor),
  with a measure missing, without a tractor fix in the last 2 s, without the tractor's roll (a dual antenna or an IMU)
  or without RTK fixed (`ImplementSteerService.Set`). Before it goes on the page says what borrowed roll costs (an
  implement with no roll sensor of its own) and reminds that the elevation log feeds the map preview.
- **Every stop takes AutoSteer off**, with the alarm, a toast in words and an `[Implement steer]` block of the last 10 s
  in the log (`SteerSupervisor`, `SteerStops`): the implement's fix lost, the implement or the tractor no longer RTK
  fixed, the tractor's roll lost, a roll sensor on the implement gone silent (never swapped for borrowed roll), the
  planner failing twice running, and the wheels not following the angle asked for 2 s (`WheelFollowWatch`: a steering
  fault). It never falls back to plain line guidance by itself. Each stop is triggered in `ImplementSteerStepTests`.
  **No stop for the implement's distance off its line** (T, 11 Dec 2026): the original program never takes AutoSteer
  off for how far the tractor or the implement is from the line, and a stop for an error that kept growing took it off
  round ordinary bends; the operator watches the distance, and the wheels' own runaway check (`SteerRunawayDetector`)
  still runs.
- **The frame it works in** is the receivers' own: the tractor's fix less the Offset Fix and the RTK hold, so both
  receivers are compared as they were measured. Their times are the receivers' centiseconds when both sentences carry
  them (across midnight too), else the motion clock (the simulator).
- **What a pair learned is kept** (T's note on phase 8): the ground's memory gain (`MemoryGainState`) of each vehicle and
  tool profile pair in `<data folder>/ImplementSteer/<vehicle>+<tool>.json` (each name with `%XX` for a character a file
  can't hold, `%` and `+`), saved every 30 s and at the stop, read back when the pair is used again
  (`ImplementSteerService`, host loop, its own 5 Hz timer). With the simulator as the GPS source the pair learns into
  a file of its own, `<vehicle>+<tool>+simulator.json` (`ImplementSteerService.SimulatorPairName`; no profile name can
  make it, a `+` in a name being `%2B`): the simulated implement slides as the model says, so its lessons are not the
  machine's and never reach the field, and the simulator does not start from the field's (T, 12 Dec 2026).
- **The screen**: the card's line under the switch (steering, settled, map and learning in use, borrowed roll, the
  error now and the one the plan expects, the planner's time) from the Status frame's last field (`ImplementSteerDto`),
  and the working point's predicted path drawn on the map in cyan (`implementSteerPathSk` in `js/map-layers.js`).
  Under the light bar's readout (which stays the tractor's real distance from the line, off it on purpose where the
  implement needs it) the implement's own distance, and beside it its average in the tractor's "avg" yellow
  (`ImplementSteerView.AverageErrorM`: averaged by `ImplementSteerStep` on every fix as the light bar's avg, 98 % of the
  last and 2 % of this fix's, on a line only, not on a planned path; the Status frame's last f32, read only when there).

**AgOpenGPS's elevation files** (T, 9 Dec 2026: "make sure that elevation files logged with AgOpenGPS aren't causing us
any issues accuracy-wise"). AgOpenGPS (`Position.designer.cs`) writes its fix already moved sideways by its roll, the
antenna's altitude less the antenna height straight down, the heading in **radians** and 88888 for no roll, its easting
and northing with thousands separators. They were read as this app's older rows: the place moved sideways a second time
(0.45 m on an 8° side hill with a 3.2 m antenna), the roll laid across a heading read as degrees (every pass taken to
point north), a receiver with no tilt sensor read as level everywhere, and every row more than 999.99 m from the field's
origin left out. The import now marks its rows (`agopengps` in the pitch cell, `Docs/FIELD_FILE_FORMATS.md`) and reads
them as written; older rows imported before the mark are told by their headings (`ElevationLogService.LooksLikeAgOpenGps`).
The gate (`AgOpenGpsElevationGateTests`, category `MapPreview`) builds the same seasons' map through the files and the
app's own import and reading three ways, this app's log, AgOpenGPS's with an IMU, AgOpenGPS's with no roll, and holds
AgOpenGPS's to this app's and to no map (9 Dec 2026, 4 sloped courses, 3 implements, 6 and 12 mph, 4 seeds): with roll
1.001 of this app's own file on the mean and the 95th percentile and never worse than no map (before the fix, up to 1.6 cm
worse than no map on the terrace curve); with no roll the file holds no side slope (each pass is a run of its own), so the
map is not made from it and the implement steers exactly as with no map.

**The full rig** (`ImplementSteerFullRigTests`): the app's realistic simulator (phase 7b's physics, a trailed 6 m drill
on an ordinary field) through the real GPS cycle and the implement receiver's parser, 500 m of pass: the drill 2.4 cm
from its pass on average and 4.0 cm at the 95th percentile, against 5.8 and 8.9 cm with tractor-only guidance.

**Everywhere else** (phase 9, 10 Dec 2026). The contour pass and a recorded route are the working point's own line,
steered as a pass is. A path planned for the tractor (a U-turn, the way onto a pass, the way to a recorded route) is not
where the implement goes: a trailed implement cuts inside every bend. So the path the working point draws behind the
tractor driving it is worked out once (`PlannedPathTarget`) and the planner holds the implement on that, the path's own
guidance still deciding where it ends and the guards reading the angle steered. On a straight that path is the path
itself, and the planner reads it exactly as a line. The S onto a line beside a hard fence keeps the app's own steering:
held to the working point's path behind it, the drill went further over the fence (11 cm against 3). On a planned path
(and for 30 m after it) the estimator stops learning the receivers' wander and its biases, taken back to just before the
path: the turn's error is the model's, and learned as wander it was carried onto the next pass. Lines and curves are never
held, and give phase 8's numbers to the last digit. On the rigs (`ImplementSteerTurnRigTests`, the 6 m drill): a keyhole
U-turn 34 cm mean from the planned path against tractor-only's 37, the next pass 4.0 cm at the 95th percentile against
7.8; joining a pass from the headland, the first 40 m of crop 6.8 cm mean against 10.4.

**Round a bend** (11 Dec 2026; T: "the implement always drags to the inside" of his boundary curve in the realistic
simulator at 12 mph). Three changes, measured in `ImplementSteerFullRigTests`' loop (two 200 m straights and two half
circles, the app's real cycle):
- **The tractor's heading the model is given is the body's where the line bends.** With Dual GPS off the app's fused
  heading is the IMU's held to the antenna's course, and on a bend the antenna ahead of the rear axle goes round outside
  the body: 2.7° on a 25 m bend with the antenna 1.2 m ahead. The model took that for the body's heading and put the rear
  axle 4 cm and the implement 2 to 5 cm off where they were. `BodyHeading` (`Models/ImplementSteer`, run by
  `ImplementSteerStep.OnFix`) gives the fused heading as it is going straight and, round a bend, the IMU's turned by the
  offset held from the last straight (the antenna's course read over a 2 m chord, its own sideways swing
  atan2(ω·ahead, v − ω·right) taken off, says which); an IMU heading that does not turn with the tractor is dropped at its
  first turn. The step gives it to the model only while a line steered for the implement bends near the implement
  (`ImplementSteerCore.BendNear`, sharper than a 400 m radius from 20 m behind to 30 m ahead), eased over 2 s, never on a
  planned path: on a straight the model gets the fused heading, so lines steer exactly as before. With Dual GPS the dual
  antennas' own heading (`PoseStep.SentenceHeading` plus its offset) is the body's and is given everywhere.
- **The slips are planned as estimated where the line ahead bends** (`BiasDamping.BendSeconds`, 0): their 20 s mean held
  a drill 5 cm outside a 22 m bend.
- **The steady miss left round a bend is learned** as a gain on the line's curvature (`AimTrim`: the estimator's working
  point against its line, only on a line and round a steady bend; the planner aims `LinePreview.TrimAt`, gain × curvature,
  so nothing on a straight).

The loop at 9 to 19 km/h, 25 to 100 m bends, the rig's drill and a tester's (discs 1.6 m ahead of the wheels): the
implement nearer its pass than tractor-only, mean and 95th percentile, in every case, with no lasting drag either way
(under 4 cm); before, 2 to 5 cm to one side, and worse than tractor-only with the tester's drill. The slide simulator's
solve budget is 8800 model steps (p99 8080, from 7360). Tests: `BodyHeadingTests` (Models), `ImplementSteerFullRigTests`
(`Round_a_boundary_curves_bends_...`, `At_twelve_mph_...`).

## Setting up a receiver

### Bynav T1-FD / Unicore UM982, dual antenna

Reviewed against the Unicore N4 reference manual R1.4 on a T1-FD (2026-10-09):

```
CONFIG HEADING FIXLENGTH
CONFIG HEADING LENGTH 160 20     # baseline in cm, then the tolerance in cm; measure it
CONFIG HEADING OFFSET 90         # antennas across the cab: the receiver applies this itself
CONFIG RTK TIMEOUT 60            # the only stale-corrections guard on $KSXT, which has no age field
KSXT 0.1                         # one sentence per epoch, or:
GPGGA 0.1
GPVTG 0.1
GPHPR 0.1
```

With `HEADING OFFSET` set on the receiver, the app's Dual Heading Offset stays 0. The
receiver's `SMOOTH` settings do their own filtering; the app adds none.

`RTK TIMEOUT` is also how long the receiver keeps RTK fixed on the last corrections when they
stop (a valley with no mobile network): a few minutes takes a tractor through a short gap with
no step at all, the accuracy fading slowly; past it, the receiver falls to a plain fix.

The app holds the dual heading against the way the antenna moves (`GpsHeadingFusionService`,
every 2 m above 2 km/h). An offset 90° out (antennas across the cab with neither offset
set) reads as a tractor driving sideways: AutoSteer won't engage and, if engaged, stops with
the reason. One 180° out (both offsets set, or the antennas swapped) reads as reversing while
the tractor drives forward: AutoSteer won't engage while the dual antenna reads reversing.

### Unicore UM981, single antenna with INS

```
INSPVAXA 0.1
```

Through the AiO passthrough or any bridge; the `#` frame passes unchanged.

### A receiver on a USB or serial port, no board

`Tools/serial-to-udp.py` is the reference bridge: it reads the port, sends each whole line
as one datagram to the app's GPS port, and writes what arrives on 2233 back to the port.
With the app on the same machine:

```
pip install pyserial
Tools/serial-to-udp.py /dev/tty.usbserial-1420 --baud 115200
```

Add `--to 192.168.5.255:9999` when the app runs on another host. `Tools/nmea-capture.py`
beside it records what the receiver prints, which is what a bug report or a new receiver
family needs.

### An AiO board

Nothing to set up: the board builds `$PANDA` (with its IMU) or `$PAOGI` (dual antenna) and
sends one per epoch to 9999. With "GPS-UDP passthrough" on, the board forwards the
receiver's own sentences instead, and the app decodes those as above.

## Captures and replay

`Tools/nmea-capture.py` records what arrives on the GPS ports, one datagram per line with
its arrival time, which is what a bug report or a new receiver family needs.
`Tools/nmea-replay.py` sends a capture back onto the network, each datagram at the moment
it arrived in the original, so the app sees the reporter's stream with its chunking and
gaps intact. The test fixtures are captures in the same format:

```
Tools/nmea-replay.py Tests/AgOpenWeb.Services.Tests/Fixtures/nmea/um982-gga-vtg-hpr.txt --loop
```

`--to host:port` aims it at another host, `--speed 4` runs it faster, `--speed 0` sends
without pauses. The Source row shows the replaying machine, and the age column shows the
capture's correction ages, not today's.

A receiver family is supported from a capture, not from its manual alone: the manual gives
the field table, the capture gives the output order, the chunking, the empty-field habits
and what the receiver prints without a fix. Families with no capture yet wait for one.
