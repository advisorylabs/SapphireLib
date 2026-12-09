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
  sensors for MCL. Ports are config.hpp's (team list 2026-11-28; vertical wheel and lift signs
  unchecked). Claw piston on A since 2026-12-04. Lift heights re-measured 2026-12-04: every goal
  starts at L1 (setLiftLevel() takes the L number; sim/js/macros.js copies the table). Side
  toggles, their opticals, the alliance picker and the AI Vision sensor were removed 2026-11-28
  (in git history).
- Axis models and the drive/turn/tracking PIDs are the tank's Auto-Tune (2026-11-28);
  minTurnVolts 2.5 checked (creeps 65-70 deg/s, no stall or overshoot), minForwardVolts 1.5
  unchecked. autons.cpp routines were tuned on the holonomic drive: recheck them on the tank.
- Y (half_turn.cpp, 2026-11-28): port 4's motor 180 deg per press, nonstop once held
  kHalfTurnHoldDelayMs, finishing its half turn on release; presses before a half turn ends
  (kHalfTurnDoneDeg) are ignored, so nothing queues. Driver only, not in the sim; its
  cartridge (kHalfTurnCartridgeRpm 200) and direction are unchecked on the robot.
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
  by range and map fit. Measured 2026-12-06 (SL139-153, one field wall, front sensor; which log is
  which inferred, not confirmed): field wall 57-96 (96 at 14in, 58-71 slanted 30-45 deg), nothing
  or conf 6 / size -1 past ~45in slanted or ~57in square; goal+Pin and Cup+Pin at ~21-27in 32-39;
  a lone Pin not seen; what looks like room walls 106-138 at 36-67in (left sensor). Past 200mm,
  minConfidence 20 dropped 27% of the 45-100 readings but 0.1% of the >100 ones: it keeps room
  walls and drops distant field wall. Proposed gate: keep 45-100 (upper only past ~20in), -1 kept.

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
