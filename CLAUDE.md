# SapphireLib: notes for Claude

PROS V5 library (`include/sapphirelib`, `src/sapphirelib`) plus the team's robot program
(`include/robot`, `src/robot`). Public repo: nothing personal in here.

## Working rules
- No user docs, to save tokens: don't write READMEs or a docs/ folder. Keep notes here, short. The old docs (ROADMAP, TELEMETRY_FORMAT, TUNING, NEW_CHASSIS,
  QUICKSTART, LOCALIZATION, TRAJECTORIES, TOOLS) are in history: `git show eabf99a:docs/<NAME>.md`.
- The user usually commits through GitHub Desktop: end a body of work with a commit plan (summary,
  description, files per commit). Commit/push only when asked. They work from two machines, so
  `git fetch` first and merge origin/master before pushing.
- No full field (one or two walls): on-robot procedures must work from a corner or one wall.
- Change the C++ and its JS port in tools/sim together; the sim tests pin both.

## Build and test (Windows)
- Pin the PROS toolchain (14.3.1) before `make`: a bare `make` may pick another arm-none-eabi-g++
  (GCC 15), mix ABIs and black-screen the brain.
  `PROS_TOOLCHAIN=$APPDATA/Code/User/globalStorage/sigbots.pros/install/pros-toolchain-windows/usr`,
  prepend `$PROS_TOOLCHAIN/bin` to PATH. In a sandboxed shell pass `TMP=<win path> TEMP=<win path>`
  as make arguments (Windows form, e.g. `cygpath -w`). Then `make check-examples`.
- Linking needs `firmware/hitlib.a` (HitLib 1.6.1, gitignored): `pros c apply`, or copy a HitLib
  checkout's `bin/hitlib.a` in for the build and delete it after.
- Host tests: `g++ -std=c++20 -Wall -pthread -Iinclude tests/<m>/<x>_test.cpp src/sapphirelib/<m>/<x>.cpp`
  plus the extras listed per test in `.github/workflows/build.yml` (which runs everything).
- `node --test tools/sim/test/*.test.js` and `tools/analyzer/test/*.test.js` (the glob matters);
  `python tools/telemetry/slt_read.py --selftest` (and `motion_digest.py`, `size_digest.py`);
  `python tools/telemetry/check_sd_access.py`.
- CI checks clang-format with Ubuntu's older version; locally format only your lines
  (`clang-format -i --lines=a:b`).
- Browser pane: serve `tools/` (`.claude/launch.json` "sapphire-sim", port 8765; "sapphire-sim-alt",
  8781, when another session holds 8765), open `/sim/index.html` (the MCL sim) or
  `/sim/planner.html` (the path planner, split out 2026-12-06); file:// breaks the pages and
  requestAnimationFrame never fires there. `tools/sim/build.js` bundles both.
- core.autocrlf=true: never `git stash` to inspect HEAD (it rewrites files CRLF), use
  `git show HEAD:path`. Write Python edit scripts to a file rather than heredocs (escaping).

## The robot (2026-11-27)
- Tank since 2026-11-21: six 2.75in wheels (omni corners, traction middle), 4 blue motors,
  600:450 to the wheels (~65 in/s free), vertical and horizontal tracking wheels, IMU, distance
  sensors for MCL. Ports are config.hpp's (team list 2026-11-28; lift signs unchecked; the
  horizontal wheel's sign flipped 2026-12-09 from the logs, see Planner runs). Claw piston on A since 2026-12-04. Lift heights re-measured 2026-12-04: every goal
  starts at L1 (setLiftLevel() takes the L number; sim/js/macros.js copies the table). Side
  toggles, their opticals, the alliance picker and the AI Vision sensor were removed 2026-11-28
  (in git history).
- Axis models and the drive/turn/tracking PIDs are the tank's Auto-Tune (2026-11-28);
  minTurnVolts 2.5 checked (creeps 65-70 deg/s, no stall or overshoot), minForwardVolts 1.5
  unchecked. autons.cpp routines were tuned on the holonomic drive: recheck them on the tank.
- Y (half_turn.cpp, 2026-11-28): port 4's motor 180 deg per press, nonstop once held
  kHalfTurnHoldDelayMs, finishing its half turn on release; every press adds a half turn, even
  mid-turn (user 2026-12-10: two quick taps = two half turns). Not in the sim; its
  cartridge (kHalfTurnCartridgeRpm 200) and direction are unchecked on the robot. The planner's
  half turns at the start get halfturn::waitForTurn(500 per half turn + 500 ms) before driving
  (user 2026-12-09); elsewhere the robot drives on while they turn.
- autoClaw kGrabMm / kClawLeadMs are guesses (tools/sim/claw.html fits them from a filmed grab).
- TUNE.CFG rejects unknown keys, so old holonomic files are rejected whole. The analyzer's
  tunefile.js ROBOT_SCHEMA is tune.cpp's schema() (its test reads tune.cpp).
- Find Start (findStartPose) is untested on the robot; a wide beam cone is the likely error.

## Bench-run tuning (2026-11-28, SL000117-123: Trajectory and Path Example, gains unchanged)
- At 12V the tank speeds up about half as fast as Auto-Tune's models say (both axes; likely the
  motors' current limit), so a voltage-budget plan is infeasible: 4in lag, stops at ~1g rocking it
  5-7 deg. Tank trajectories get forward maxAcceleration 120 (autons.cpp; Paths tab Fwd max accel).
- Tank moveToPoint (and followPath's final approach) holds its heading within 6in
  (holdsHeadingAtPoint()); steering at the point spun it at 12V during the settle.
- turnToHeading's push floor pushes to half its threshold (kTurnFloorReach): it stopped 1.2-1.8
  deg short of 2 deg.
- Judge rocking from the gyro (gx here), not pitch/roll: the IMU's fused tilt drifts under steady
  acceleration, so the digest's "tilt" overstates it.
- Off the field MCL corrected onto the room's walls: 11in and 28in jumps mid-moveToPoint in
  SL000121/123, driving the robot well past its point. Skip point motions with corrections
  (why: see Stop jitter and MCL jumps below).

## Planner runs (2026-12-09, SL000154-157: planner's Triple Pin, battery 3-7%, debris on x > 0)
- The horizontal tracking wheel read backward: in-place turns put 6.5in/rad of sideways travel in
  the pose (SL121-138: ~0.4), the robot ended leg 1 12in past its point (+x) and was 12-18in off
  all run. Re-integrated with the sign flipped, odometry alone fits the wall readings to 0.8in
  median (6.6in as logged). Hardware changed between 11-28 and 12-09; the code didn't. Fixed in
  config.hpp (kHorizontalTracking 10, offset 3.05 from the in-place turns); push test unchecked.
  MCL had it right all run (it matched the walls); the 6in correction cap held it off.
- The planner's sections were voltageBudget 12, no accel cap: plans ask ~200 in/s^2 from rest,
  the robot did 65-100. Fwd accel 120 + budget 10 plans 6.49s of driving instead of 4.64.
- SL154/157 ended after leg 2: stuck 2.2s at 12V on one side (on the goal it overshot), leg 2
  timed out short of waypoint 2 and the routine returned.
- Leg 1 (SL164-172): 4in behind at 12V on its tight curve, overshooting 6-9in and 30-50 deg; now
  turn 120 deg/s / 300 deg/s^2 and fwd 22 in/s (autons.cpp). The models' 10V is ~33 in/s on the
  robot, not 45.
- Beam cone 15 -> 3 deg (BeamModel::coneHalfAngleDeg, mcl.js, field.js, tunefile.js; user
  2026-12-09): at the Triple Pin's start the side sensors read the walls 66.5in out, the 15 deg cone
  expected the loaders' corners 4.8 deg off, and MCL moved the pose ~5in in 4 of 5 runs (under the
  6in cap). SL021-073 read a loader 64% within 2 deg, 30% at 2-4, chance past 4. The sim doesn't
  model the cone (center ray both sides), so its suite can't judge it; unchecked on the robot.
- SL173-179 (3 deg from SL175): the start jump is gone. Of ~17s, ~7s was end holds: scoring legs
  pushed the goal 2-3in short at 6-9V (turn stuck up to 21 deg) for the whole 1.5s overtime, leg 2
  crept 0.1 in/s at 1.2V. TrajectoryFollowConfig::stallMs 300 (tank): the hold gives up once the
  robot stops closing in (no error 0.3in / 1 deg below its best; by speed it never fired on a goal,
  odometry rocks 4-6 in/s there, SL224). The planner gives legs onto a scored goal stallMs 100. SL173/177 hung at leg 2's cusp: paused there, RAMSETE's
  gain (the reference's speed) is 0, 0.6V for 2.5s; the tank's plan now waits only while its
  reference moves >= 6 in/s. Turns a leg drives on from are chained (planner Copy C++; ~0.3s each).
  Sim-checked only. A planner turn can set its least volts ("at least V", points field
  turnMinVolts -> turnTo's Options::minVolts); Triple Pin's last turn has 5 (user 2026-12-09). Legs that end
  in a turn are chained into it (TrajectoryFollowConfig::chain: ends within chainErrorIn 3in at the
  plan's end, any heading, motors left on; user 2026-12-09; the planner adds it). A turning point's
  lift can wait for the turn ("Lift after", liftAfterTurn). A point can wait (waitMs -> pros::delay(), at the
  start after the half turns; Triple Pin's 500 ms). A point can loop back to an earlier
  one (loop {from, count, liftPerLoop}: a for loop over its legs, its ends cut legs; every lift in it
  above the bottom climbs liftPerLoop levels each time round, level + i, default 1, the bottom
  stays); the
  planner warns when the loop's last point isn't on its first. Triple Pin's points line matches its
  routine again (user's hand edits: L0 at points 2 and 6, 2V last turn, L3 after it). Chaining broke
  it on the robot (SL191-192, ended after the first grab): a chained leg reaches its last point and
  ends on one tick, and auton.cpp's waitWhileRunning() stopped polling before seeing it; it checks
  once more after the motion ends now (the sim's auton.js already did).
- SL193-196: each score waited out waitForLift(1500): carrying a stack the lift stalls ~15.5 deg
  short (kP 0.1, no kI, 2.5V), just past kLiftToleranceDeg 15. waitForLift() now also ends once
  the lift stands still 150ms within 30 deg (event lift_still), and kLiftGravityVolts 1.08 -> 2.0 (-> 3.0 2026-12-10)
  (user: 3 if it needs over 2.5V to hold, else 2); sim mirrors both. Unchecked on the robot. Leg 4 still takes a 4-5in -y correction (SL175/178/179), unexplained.
- Refine on SL173-179: PIDs no change (turn's unsettled steps are goal pushes; 1 drive step). MCL
  tuner (calibrated world, 40 evals) no change (holdout "none"). Calibration: noise 0.33x the sim's,
  outliers 0.8%, dropouts 31%, right sensor (rightIn 3.6) reads 0.97in short (n 203, others ~0).

## Skills back-ups (2026-12-10, SL216-220 Skills, SL208-218 Triple Pin)
- "Skills" is skillsNew(). Its back-ups off the first goal to the loader line (kSkillsNew6 to y
  -57.5, kSkillsNew8 to -55.5, 98 deg reverse curves) planned ~40 in/s and ~170 deg/s: one side
  saturated (11.5V vs ~2V), the robot lagged 5-7in, then skidded ~3in sideways toward the end
  wall. Every one of 12 ended at y -60.5..-62 (left sensor 2.6-5.6in off the wall, so the pose was
  right); the swing put a corner within ~1in of it. 2026-12-10 rewrite (user: too slow at 22 in/s):
  straight back to (-48, -56), turnTo(270), then the run-in via (-55, -57.5) as leg 14 does; planned
  0.95s per back-up vs 1.87s, 21.5s vs 23.7s whole (logged models). Unchecked on the robot.
- Lift on grab (SL221-222: each level went up 0.4-1.2s after its grab): macros::liftOnGrab(goal,
  level, clearIn) after setAutoClaw(true); the planner's lift point "Lift on grab, after N in"
  (liftOnGrab, grabClearIn; a loop's grab lifts for the next time round, `if (i + 1 < n)`). Stack
  grabs lift at once, loader grabs hold 85 until 6in out (clearIn by the vertical wheel; 6 a guess).
- Grab lift 75 -> 85 (user) and kLiftGravityVolts 2 -> 3 (user's rule): loaded, the 75 stalled at
  55-65 on 3.0-3.3V. The sim's lift carries no Pin weight, so there 3V rides ~17 deg high; the sim's
  ALLIANCE table (150/282/540...) isn't the C++'s (175/305/490...). The planner's sim scores only
  2 of Skills (old routine too). SL219 missed the stack and leg 4 hung
  27in short.
- SL224 (new Skills): the first 5 loader visits never grabbed (the robot ran in 3in high: the
  chained back-up ends ~1.3in short, a turn shifted it up to 2.4in, and the plan's S onto the line
  swung 19 deg), so autoClaw shut on the goal's stack and scored at the bottom. 2026-12-10: loader
  line y -59 (user: 1.5in lower), back-up to y -58.06 and turnTo(266), then a straight slant in
  (heading 266, no S). Points 3, 7, 9 stopped for no reason (stopAtEnd); off now, onto the floor
  stacks capped 30 in/s (grabs closed at 28-32). Goal holds stood 0.45-0.65s past the plan (the
  stall fix above). liftOnGrab's clearIn counts from the furthest the wheel got after the grab (it
  rolls on ~1.5in). 20.51s planned (was 21.51). Unchecked on the robot.
- SL227: both floor stacks were 2.3-2.5in left of the robot at the claw close (robot right, the
  user saw ~1.5): it came off the curved back-ups 11-12 deg clockwise of the plan, still turning
  back at the stack. The points were already on the stacks (field.js (-T,-T), (-2T,-2T)). Now
  straight back off the goal, turnTo() aimed at the stack (chained, ends within 5 deg), straight
  through it. Opening score: the goal stopped it 2.2in short while the plan braked from 22 in/s,
  so it met the goal at ~0; point 1 is 2.5in deeper (still 22 in/s at contact, no accel change).
  First stack point moved +1in x and y (user, 2026-12-11). scoreOnGoal() now ends with
  macros::lowerAfterBackOff(): the lift goes down once the robot has backed 3in off (R2's
  kScoreBackOffIn), not at the back-up's end (0.9-1.1s after the release in SL227).
  Then (user): loader line back up to y -58.25, 6 half turns on the way to the wall toggle (was
  4), goal 2's loop 3 times (L2-L4), point 19 1in lower (it clipped the goal going over).
- SL234: the lift reached every target (within 8 deg; 2.5A per motor, L6 in 1.6s); the "short"
  one was goal 2's second trip, whose loader grab missed, so it scored at the bottom. The toggle
  run never reached the wall (left side ~4.5in off, the robot 2-3.5in above the plan all the way):
  point 20 now y -66 (contact ~-63.5), 19 at -61, 19->20 its own section at 20 in/s. "Skills" is
  skillsRoutine(): kSkillsMcl false runs it without MCL corrections (user), though MCL fit the
  walls to 0.1-0.4in while raw odometry drifted 6-7in in x.
- autoClaw's 5V cap (auton::setSpeedLimit()) never reaches followTrajectory(), and a routine turns
  autoClaw on mid-leg anyway; SL234's loader grabs came in at 17-42 in/s. Skills' loader run-ins
  (sections into 13, 18, 24 from 23, 29) are capped 23 in/s, 5V on the logged models (user).
  First stack point back on (-T, -T). Triple Pin SL208-218: all 10 complete, ~11s.

## Stop jitter and MCL jumps (2026-11-28, SL000121-138; fixes sim-checked, not on the robot)
- Tank driveDistance() measures by the tracking wheels (odometry's raw pose, RawTravel in
  tank_drivetrain.cpp; encoders only without odometry): at the stop the motor encoders rocked
  +-0.15in at 14Hz through the gears' backlash while the chassis glided, and the drive D chased
  it at +-8-11V. Its start event says by=odometry|encoders.
- withPushFloor() eases braking under the floor off instead of leaving it alone: the old step at
  0 switched the floor (2.5V turns, 1.5V drives) on and off at ~7Hz at every stop. Sim Tuning
  Test (tank models): turn chatter 10-55% lower, settles 10-100ms sooner.
- MCL jumps off the field (8 of 13 Path Example/Tuning Test runs since 121, 8-28in): a room wall
  or object read by one sensor is matched to a field wall or goal elsewhere (the sensor-reset
  recovery jumps there), a sensor on a real wall "agrees", and the gate passes it. SL000135 had
  two sensors on one axis agree (room width = a wall-to-goal gap), so per-axis counts won't fix
  it. The on-field logs (SL021-070) jump too.
- Correction cap (2026-12-06, sim and log replay only): LocalizerConfig::maxCorrectionJumpIn 6 +
  correctionJumpPerIn 2% of raw travel since the last correction taken (user chose 6, worried 2
  would refuse real drift; drift comes out a little every update). Replayed on SL121-136 it
  refuses all 10 false jumps (8.2-27.9in; 5% lets SL127's 8.2 through). Sim, 10 seeds, both
  drives: clean/worn/noisy/crowded/tank trajectory unchanged; an unseen 7in bump takes ~4s instead
  of 0.5s, 10in isn't fixed in 6s. Off from relocalizeGlobally() to its first correction.
- Object size (pros::Distance::get_object_size(), 0-400; ~constant with range for a wall, shrinks
  for a Pin) is logged in "mcl.size" with raw mm and confidence; `size_digest.py SL*.CSV` sums it
  by range and map fit. Measured 2026-12-06 (SL139-153; which log is which inferred): field wall,
  front sensor 57-96 (square 14-32in, slanted 30-45 deg 23-41in), left sensor (also a field wall,
  user 2026-12-08) 106-138 square at 36-67in, 64-86 slanted at 17-33in: the same wall type reads
  up to 2x apart, so no upper bound. Goal+Pin and Cup+Pin at ~21-27in 32-39; a lone Pin not seen.
  No room walls measured. Size -1 comes with confidence 6-9; conf 11-19 field-wall readings were
  steady (+-0.2in) but minConfidence 20 drops them (mcl.minConfidence=10 untried).
- LocalizerConfig::minObjectSize 45 (2026-12-08): update()'s readings only, not wall resets or
  calibrateMounts(); -1 passes. Sim: world.js reports wall 90, a Goal with a Pin 35 (field.js),
  unmeasured -1, half the outliers 35; calibrated worlds set outlierElementShare 0 (a log shows
  only what got past). Suite, 10 seeds: no change beyond noise; its gain is the robot's elements.
- Sensors are two corner pairs (user 2026-12-08): front+right on the right side, back+left on the
  left, near mid-length. The sim's mounts are the edge midpoints, 7in out. Sim with the pairs:
  worst error ~0.5in higher (noisy end max 1.6 vs 0.7) but bumps recover faster (7in 2.7 vs 3.8s).
  Front/back look along the robot past 6-10in of it: back read 7.2in at conf 63 in SL139-140.

## Tank trajectories (2026-11-27, sim; the Trajectory Example ran on the robot 2026-11-28)
- motion/tank_path.cpp (quintic Hermite, heading = tangent, curvature 0 at stops),
  generateTrajectory(sections, TankAxisModels) (shares the holonomic speed planner: |F|+|T| <=
  budget is the per-side limit; maxLateralAccelInPerS2 off by default), motion/tank_tracking.cpp
  (RAMSETE default, LTV unicycle via setTrajectoryTracking(); hold at the end = drivePID along the
  heading + turnPID). TrajectorySection::direction: a run between stops leads with one end;
  automatic backs up when the run's first point is behind.
- Defaults from the sim: RAMSETE b = 20/m^2 (WPILib's 2 left 2.5in), LTV lateral 2.46in, velocity
  kP 0.1 V/(in/s) and 0.01 V/(deg/s). Not in TUNE.CFG. The planner's Sections tab sets direction
  (Leads with Auto/Front/Back, tank only; Reverse flips it).
- strafe() stays holonomic only. Sim: "Tank trajectory tour" routine; planner.html plans for its
  Robot tab's chassis and models (or a dropped TUNE.CFG or SL*.CSV's).
- The planner draws and checks the robot with its goal aligner (field.js robotShape(): a notch
  in the front's middle, 5in across x 2.5 deep by default, user 2026-12-08; front edge offset from
  the tracking center). Seat in aligner moves a point so the nearest Goal/Pin/Cup rests in it; a
  5.61in Goal rests on a 5in notch's corners, its middle 1.89in past the front edge. Point x3/x6
  zoom. autons.cpp's kFrontIn 8.35 and routines.js's 17in length are the old robot's.
- Autonomous's bottom lift matches driver control's (2026-12-08, user): an autoClaw grab lifts to
  85 deg (75 before 2026-12-10) kGrabLiftDelayMs later, setClawClosed(false) at the bottom sends it
  down from there, and setLiftLevel(goal, 0) with the claw shut stops there. Before, the lift stayed up after
  grabPreload(), so autoClaw (which needs it down) never grabbed after opening the claw. The sim
  mirrors it; its macros have grabPreload(), which the planner's Run calls first.
- Planner points can also turn autoClaw on/off (setAutoClaw; needs the claw open and empty, and
  autonomous() shuts it on the preload first, so the planner warns until a point opens or scores;
  followTrajectory ignores autoClaw's 5V cap, so slow the section onto the Pin, and give it a
  straight run-in: off a curve the robot swings a few degrees and the claw passes beside it),
  set the lift (setLiftLevel), run half turns (halfturn::turn(), added for
  autonomous 2026-12-08; not in the sim), turn in place (turnTo) and score (autons.cpp's
  scoreOnGoal()). A turn or score is a hold: it ends a section that stops, and the path is one
  trajectory per leg between holds (kName, kName2, ...), the next leg starting from the turn's
  heading. Copy C++ adds a "Sapphire Paths points" JSON line Paste C++ reads legs and actions from.

## MCL for the tank (2026-11-28, sim only, untested on the robot)
- The tank's real problem was heading, not turning: it reads walls at a slant, where an IMU heading
  error moves a reading by range * tan(slant). headingBlurIn() (wall_reset.cpp) widens such
  readings' noise (LocalizerConfig::headingSigmaDeg 0.5, turnJitterMs 10). Plus wheel-scale
  particles (Particle::scale, WheelScaleConfig), sensor resetting (RecoveryConfig::fromSensors,
  only once <=1 reading agrees within 1.5 sigma: else unmapped elements threw it 29in), adaptive
  correction rate (gap / 0.25s within 4..18 in/s; tune.cpp's 18 override is now the default),
  robot period 30ms. Bare ParticleFilterConfig keeps them off (golden run unchanged).
- Sim bars now tank 1.0 / 2.5 (holonomic's). 10 seeds: tank end <=1.03in, worn worst 2.2 avg / 2.8
  max (was 2.8 / 3.6), bump back in 0.65s (was 1.7s). Leftover: Square laps ends ~1in off after
  1080 deg of turning on the sim IMU's 0.3% scale error; calibrate the IMU scale on the robot.
- Sim fix: the localizer ran when timeMs % period == 0 on 10ms ticks, so 33ms meant every 330ms.
- Judge MCL changes over 10 seeds x {tour, laps, sprints, tankTrajectory} x both drives, plus the
  worn-wheel tour and a 7in bump: seed 7 alone (the tests') hides the tails.

## Bench-run logs and the IMU (2026-11-28, untested on the robot)
- Off the field, each X+UP auton and PID page Run Test gets its own SL file: robot::recordRun() ->
  Logger::startRoutineRecording() (rec reason "routine", closes routineTailMs 1s after the run).
  A match, or a Start log already on, keeps its own file.
- "imu": ax/ay/az (g), gx/gy/gz (deg/s), pitch/roll (deg), 100Hz, in the sensor's axes (mount
  unknown). "traj"/"traj.plan" are logged again (the holonomic schema the analyzer reads).
- User's goal: fix chatter and hard stops/wheelies at the end of motions. Read
  `python tools/telemetry/motion_digest.py SL*.CSV` (finds gravity/forward axes from the data),
  not the CSVs.

## Plan
1. Done: tank trajectories. No MPC; no Kalman filter on top of MCL.
2. Done: MCL for the tank (above). Tuner tests stay on holonomic logs.
3. Offline log-replay MCL tuner that prints a short digest; read the digest, not SL*.CSV files.
   mclcal's calibration reads the estimate's drift as wheel error, so wheel-scale particles make a
   2.5% wheel read ~3.2% and hide part of the delay: its tests record with them off. Log the
   learned scale (Estimate::wheelScale) and calibrate from that instead.

## Notebook (notebook/build -> SapphireLib_Section_G.pptx, preview/G-*.png)
- Rebuild: `node notebook/build/experiments.js`, then `python notebook/build/build_section.py`.
- For judges who don't program. Never mention AI. Sim/desktop data only, labelled as such. Sources
  in the red box. G-1 to G-16 wording is the user's: don't rewrite it. Ask whether they edited the
  Google Slides copy before regenerating.

## V5RC Override (2026-27)
R18: no 3D-printed parts. R24: at most 12 custom plastic pieces, each up to 4x8x0.070in. Check
the live rule pages before answering legality questions.
