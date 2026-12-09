# Predictive passive implement steering

**Status:** in progress (fork only): phases 1 to 5 built (clear the ground, the slide simulator, the ground
ahead, the estimator, MPC on lines); phase 5b, precision hardening, partly met (8 Dec 2026), and phase 6, map
preview, built beside it (T, 8 Dec 2026: "Can we start on phase 6 while phase 5 is finishing testing?"); phase 7,
learning on the job, built (9 Dec 2026). Phase 7b,
disturbances in the app's simulator, added (T, 8 Dec 2026). No Fork Extras switch (decided 7 Dec 2026).

**Goal.** Steer the tractor so the implement's working point stays on the target path, for any implement and
everywhere AutoSteer steers, by looking at the path and the ground ahead and learning the machine on the job.
The whole plan, with its targets and requirements, is T's "Predictive passive implement steering plan of
action" (6 Dec 2026); this file keeps its phases and where each stands.

**Precision first** (T, 8 Dec 2026). The goal is the best precision this system can reach; build time, research
and compute are not limits. It is never worse than tractor-only guidance (the same Pure Pursuit on the line) on
implement error in any scenario, flat straights included: even a flat field has varying soil, old ruts and uneven
downforce across a planter, so the flat courses carry a small slip of their own.

**Hosts.** The budget kept so far (1 ms of GPS-cycle work a fix on a PC, background work on a low-priority thread
under 10 % of a core, under 100 MB for 200 ha, nothing allocated per fix) is measured, not a limit: more compute,
or a faster host than the official app is tested on (a Raspberry Pi 4B, an Arduino Uno Q, an x86 mini PC, a Galaxy
Tab Active3), is used where it buys a substantial gain in precision, and the host it needs is stated. A slow host
is told in the log; nothing is switched off for it (T, 7 Dec 2026).

**Rules added after the plan** (T, 7 and 8 Dec 2026; they stand beside the plan's requirements):
- No off-line limit: the app has none. The plan's stop for it is dropped; the stop when the implement's error keeps
  growing stays.
- The tractor's and the implement's receivers use one correction source (one base or NTRIP mount); two sources
  is not a supported setup.
- A plan is made at any speed AgOpenWeb steers at; there is no fall back to plain line guidance.
- A wrong implement antenna height is the operator's to fix; nothing corrects it.
- Elevation is logged from the tractor's receiver only.
- A tow-between's pose comes from its implement GPS (Network IO › antenna behind the tool's hitch).
- No Fork Extras switch; the work follows `Docs/UPSTREAM_GUIDELINES.md`.
- Every phase ends with a review of the project against every rule, including ones added since, before the next
  starts (the first: after phase 5, 8 Dec 2026).
- Against the phase before, a couple of millimetres lost on an easy case is acceptable where a harder one gains a
  centimetre or two (T, 8 Dec 2026); against tractor-only nothing is.
- A tractor sliding off its line on ground too steep for its speed (the 3-point cultivator on the Iowa terrace nose
  at 12 mph on the second world, its front tyres past their grip) is the machine losing grip, not the steering: such
  a case is listed as too fast for that ground and not graded (T, 8 Dec 2026).

Each phase must pass its gate before the next starts. Phases 1 to 8 need no tractor time.

| # | Phase | Builds | Gate | Where it stands |
|---|---|---|---|---|
| 1 | Clear the ground | Remove the move-the-line option; ground-level elevation logging with pitch | Tests pass; no trace of the move-the-line option; simulated side-hill points land under the wheels within 2 cm | Built |
| 2 | Simulator that slides | Every implement type sliding; receivers at 10, 20, 50 Hz; with and without implement roll; a SW Iowa terrace field; a 100× real-time loop | Simulated slip resembles recorded implement GPS logs | Built; the gate waits for real logs (`Simulators/AgOpenWeb.SlideSimulator/README.md`) |
| 3 | Ground ahead | Terrain surface, tractor-track memory, live map check, borrowed roll | Map slope within 1° of the IMU on 90 % of a mapped field; borrowed-roll error matches the simulator | Built: 93 %, borrowed roll's error fix by fix within 5 mm of the predicted (`GroundAheadGateTests`; `Docs/GPS_RECEIVERS.md`, *The ground ahead*) |
| 4 | Estimator | Kalman filter, joint angles from receivers, steering slip | Implement 1 s ahead within 3 cm on straights; η within 5 % in sand | Built: 1 s ahead within 3 cm on every course, implement, speed and fix rate, five runs pooled; η within 5 % in sand (4.3 % since phase 5 reads it with the wheels moving) (`EstimatorGateTests`; `Docs/GPS_RECEIVERS.md`, *The estimator*). Wired into the app in phase 8 |
| 5 | MPC on lines | Solver, cost, Pure Pursuit model, curvature and tractor-track preview | Under 2 ms per solve; beats tractor-only guidance on implement error in every scenario and fix rate | Built: lower mean and 95th percentile in all 162 runs (6 courses, 3 implements, 6/10/12 mph, 10/20/50 Hz), the 95th percentile 0.22 to 0.23 of tractor-only's with the receivers' wander shared (0.16 to 0.18 when it was each receiver's own); never worse than tractor-only on level ground (flat and a flat field with a small slip, 16 seeds pooled, all 36 cases), the slip biases planned with only where they stand out (`PlannedSlipBiases`); a plan at any speed forward; p99 1.6 ms a solve (2560 chain-model steps, the gate's count), nothing allocated; no off-line limit (T) (`ImplementLineGateTests`; `Docs/GPS_RECEIVERS.md`, *The planner on lines*). Wired into the app in phase 8 |
| 5b | Precision hardening | A second simulated world written apart from the planner's equations (nonlinear tyres that saturate, mass and yaw inertia, load transfer, hitch play, implement wheels pulled into old tracks, varying soil, receiver latency and jitter); the receivers' errors mostly shared (one correction source); flat courses with a small slip; the planner sending wheel angles directly, compared with Pure Pursuit following the plan; more compute tried where it may pay (solver steps, model step, horizon, a moving-horizon estimator) | Phases 4 and 5 pass on both worlds and with the physics 30 to 50 % off what the planner assumes; never worse than tractor-only in any case on many seeds, paired, flat included; the plan's targets met: 5 cm on the 8° side hill, 10 cm on the terrace curve, 15 cm at its entry and exit (95th percentile, 12 mph); extra compute kept only for a substantial gain | Partly met (8 Dec 2026): the second world built (`DynamicRig`); never worse than tractor-only on every course and implement at 12 mph on both worlds, with the physics 40 % and 30 % off, the steering measured 15 % wrong, late fixes and ruts, 4 seeds paired (a tractor that loses its grip, tractor-only past 3 m, listed, not judged: T); level ground equal to tractor-only. What did it: the plan made for a softer and a stiffer machine too (3 times the compute, about 5 ms a solve on a PC), level ground handed back, mounted slips smoothed over 5 s, every slip over 2.5 s on a slope with the line ahead straight, late fixes moved on to now. Direct wheel angles and a longer horizon tried, no gain on the harder world. Targets: the side hill met by every implement on the first world and by the 3-point and drawbar on the second; the terrace curve by the drawbar and tow-between. Missed: the tow-between on the second world's side hill (6.7 to 7.2 cm), the 3-point 40 % off (6.9), the 3-point on the terrace curve (14 to 20 cm; accepted, T 9 Dec 2026: a 3-point implement is almost never used on more than a gentle curve). Phase 4's gate on the second world: one case 4 cm against 3 after a 1.9 m slide. Still to try: a moving-horizon estimator (slide simulator README, *Phase 5b*) |
| 6 | Map preview | Map slopes in the prediction | Beats phase 5 on terraces; no worse with a wrong map | Built (8 Dec 2026): on a terraced field whose hillside steepens and eases along the contour (coves and spurs, a map logged as the elevation log logs it), 0.91 and 0.95 of phase 5's mean on the two worlds, 0.97 and 0.95 of its 95th percentile with phase 5b's quicker slope smoothing (0.90 / 0.94 and 0.95 / 0.92 before it, no case worse; since, the tow-between at 6 mph 7 to 9 mm worse at its 95th percentile, accepted by T 9 Dec 2026); never worse than tractor-only on any course; against phase 5 within T's allowance (one case, the tow-between at 6 mph where the slope changes sides, 1.1 mm worse on its mean, 2.4 before 5b's smoothing); wrong maps (15 m off, tilted 3°, another field's, a stretch regraded) never worse than tractor-only, within 2 % of phase 5 on the whole but the regraded stretch (3 % on its mean, 10 % at its 95th percentile, accepted by T: a wrong stretch ahead is only found when the tractor gets there); the map's tilt is taken out by what the tractor feels, and a map that disagrees with it is not trusted (`MapPreviewGateTests`; `Docs/GPS_RECEIVERS.md`, *The map preview*). The SW Iowa contour pass gains 1 to 3 %: its error is the sandy strip (phase 7). Run again on 5b's final work (7cc6326, merged as #10) |
| 7 | Learning on the job | Online linear model, trust gate, scoring | Closes most of the gap to the hidden truth in one simulated field; a badly steering tractor leaves the implement model unchanged | Built (9 Dec 2026). What is learned is the ground's memory: where the tractor's rear axle slid more than physics says (read a second late from its own fixes, `TractorSlipReader`), kept as a push on the field (`SlipMemory`, 1 m cells; faded by half every 6 hours and gone after 20, T: "it could rain overnight"), and the gain of each implement on it (`MemoryGainLearner`: seven gains from 0 to 3 replayed every half second along the tractor's actual path and scored 2 s on against the estimator; one replaces the gain in use only after beating it by 10 % for 30 s of replays; 0, physics with the live bias, until then). The trust gate holds what the memory adds to a body's slip to 3°. On the SW Iowa terraces, passes 28, 40 and 52 m from the ridge with the gain carried from pass to pass, passes 2 and 3 (95th percentile): the drawbar planter 20.6 to 17.4 cm against 14.7 with the true gain (55 % of the gap closed), the tow-between 23.8 to 16.5 against 14.8 (81 %); a tractor steering with its steering's speed twice wrong learns the same gain within 0.5; never worse than tractor-only (`LearningGateTests`, category `Learning`). Mounted implements learn nothing (the tractor's own memory of earlier passes is kept at gain 0: nothing scores it yet). Not yet: saving the gain per tractor and implement (phase 8) |
| 7b | Disturbances in the app's simulator | One tick box on the simulator's bar, *Add realistic roll, pitch and side draft*, and nothing else: no settings, levels or seeds (T, 8 Dec 2026: keep it very simple). Off, the simulator is as before. On, average conditions only, no steep side hills and no heavy slip: gentle slopes and average side hills giving roll and pitch, tied to the field's place, the fix's height following the ground; average tyre slip (a little downhill and outward in turns); a simulated implement pulled sideways by average side draft (soil that varies along the pass, the slope), sending its own fix to *Implement GPS* as a board on UDP 9990 would. Random but realistic, changing smoothly. The physics are phase 5b's second world, not new ones, so what is seen on the screen is what was tested | Off, every test passes unchanged; on, roll, pitch and slip within an average field's range (no steep side hill, no heavy slip), and the app's own implement GPS log reads (`SlipSignature`) within the bands of the slide simulator's on the same ground; the roll correction, the ground map (phase 3) and the Implement GPS card all see it; runs at the simulator's 10x; nothing allocated per fix | Not started (asked by T, 8 Dec 2026) |
| 8 | Integration on lines | Supervisor, every stop, setting, screen, full rig with the real GPS cycle and implement port | All simulator targets met; every stop triggered in a test | Not started |
| 9 | Everywhere else | U-turns, way onto a pass, S beside a fence, recorded paths, contour | Turn targets met; existing guards still fire | Not started |
| 10 | Field trials | Flat, side hill at 5 mph, planting speed, then turns and contour | Matches the simulator; no stop without a clear reason | Not started |

**Why 7b sits before phase 8** (T asked for it on 8 Dec 2026, "wherever it fits"). The app's simulator today never
rolls, pitches or slides, and has no implement GPS, so the planner wired in at phase 8 would have nothing to correct
when it is watched on the screen. With 7b, phases 8 and 9 can be watched by hand in the app (and in the hand tests)
on ground that behaves like a field, and phase 10's trials have a simulator to be compared with. It needs phase 5b's
second world, so it comes after 5b; it does not hold up phases 6 and 7.

Every value tuned on the simulator is marked "Simulator-only" in the code until real logs check it.
