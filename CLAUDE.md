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
- Tank since 2026-11-21: six 2.75in wheels (omni corners, traction middle), 4 blue motors
  (FL 9, BL 2, FR -19, BR -20; signs unchecked), 600:450 to the wheels (~65 in/s free), vertical
  and horizontal tracking wheels, IMU, distance sensors for MCL.
- Drive/turn PIDs and axis models are the old holonomic placeholders: run Auto-Tune (Fwd, Turn)
  first. autons.cpp routines were tuned on the holonomic drive: recheck them on the tank.
- autoClaw kGrabMm / kClawLeadMs are guesses (tools/sim/claw.html fits them from a filmed grab).
- TUNE.CFG rejects unknown keys, so old holonomic files are rejected whole. TODO: the analyzer's
  tunefile.js still writes the holonomic keys (pid.hold, pid.trackStrafe, model.strafe).
- Find Start (findStartPose) is untested on the robot; a wide beam cone is the likely error.

## Plan
1. Tank trajectory generator (quintic Hermite, heading = tangent, per-side voltage budget,
   lateral-accel cap off by default) and a RAMSETE follower (feedback law swappable for LTV
   unicycle). followTrajectory/strafe are holonomic-only until then. No MPC; no Kalman filter on
   top of MCL.
2. MCL for the tank. A tank turns while driving: 46% of its beam readings come above 30 deg/s
   (9% holonomic), and mid-turn readings are stale (latency compensation works only along the
   beam). Sim bars: tank 1.25in end / 3.25in worn wheels (holonomic 1.0 / 2.5); tuner tests stay
   on holonomic logs. Won in sim (2026-10-27): wheel-scale bias particles, sensor resetting, 30ms
   updates, correction rate max(4, remaining/0.5s) capped at 12 in/s.
3. Offline log-replay MCL tuner that prints a short digest; read the digest, not SL*.CSV files.

## Notebook (notebook/build -> SapphireLib_Section_G.pptx, preview/G-*.png)
- Rebuild: `node notebook/build/experiments.js`, then `python notebook/build/build_section.py`.
- For judges who don't program. Never mention AI. Sim/desktop data only, labelled as such. Sources
  in the red box. G-1 to G-16 wording is the user's: don't rewrite it. Ask whether they edited the
  Google Slides copy before regenerating.

## V5RC Override (2026-27)
R18: no 3D-printed parts. R24: at most 12 custom plastic pieces, each up to 4x8x0.070in. Check
the live rule pages before answering legality questions.
