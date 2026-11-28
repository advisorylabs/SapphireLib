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
  `python tools/telemetry/slt_read.py --selftest`; `python tools/telemetry/check_sd_access.py`.
- CI checks clang-format with Ubuntu's older version; locally format only your lines
  (`clang-format -i --lines=a:b`).
- Browser pane: serve `tools/` (`.claude/launch.json` "sapphire-sim", port 8765), open
  `/sim/index.html`; file:// breaks the pages and requestAnimationFrame never fires there.
- core.autocrlf=true: never `git stash` to inspect HEAD (it rewrites files CRLF), use
  `git show HEAD:path`. Write Python edit scripts to a file rather than heredocs (escaping).

## The robot (2026-11-27)
- Tank since 2026-11-21: six 2.75in wheels (omni corners, traction middle), 4 blue motors,
  600:450 to the wheels (~65 in/s free), vertical and horizontal tracking wheels, IMU, distance
  sensors for MCL. Ports are config.hpp's (team list 2026-11-28; vertical wheel and lift signs
  unchecked). Claw piston and claw distance sensor not plugged in yet. Side toggles, their
  opticals, the alliance picker and the AI Vision sensor were removed 2026-11-28 (in git history).
- Drive/turn PIDs and axis models are the old holonomic placeholders: run Auto-Tune (Fwd, Turn)
  first. autons.cpp routines were tuned on the holonomic drive: recheck them on the tank.
- autoClaw kGrabMm / kClawLeadMs are guesses (tools/sim/claw.html fits them from a filmed grab).
- TUNE.CFG rejects unknown keys, so old holonomic files are rejected whole. The analyzer's
  tunefile.js ROBOT_SCHEMA is tune.cpp's schema() (its test reads tune.cpp).
- Find Start (findStartPose) is untested on the robot; a wide beam cone is the likely error.

## Tank trajectories (2026-11-27, sim only, untested on the robot)
- motion/tank_path.cpp (quintic Hermite, heading = tangent, curvature 0 at stops),
  generateTrajectory(sections, TankAxisModels) (shares the holonomic speed planner: |F|+|T| <=
  budget is the per-side limit; maxLateralAccelInPerS2 off by default), motion/tank_tracking.cpp
  (RAMSETE default, LTV unicycle via setTrajectoryTracking(); hold at the end = drivePID along the
  heading + turnPID). TrajectorySection::direction: a run between stops leads with one end;
  automatic backs up when the run's first point is behind.
- Defaults from the sim: RAMSETE b = 20/m^2 (WPILib's 2 left 2.5in), LTV lateral 2.46in, velocity
  kP 0.1 V/(in/s) and 0.01 V/(deg/s). Not in TUNE.CFG; no Paths-tab UI for direction.
- strafe() stays holonomic only. Sim: "Tank trajectory tour" routine; the Paths tab plans for the
  Robot tab's chassis.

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
