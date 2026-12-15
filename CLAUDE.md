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
- A (2026-12-15, user): a tap grabs the toggles with the same motor: full reverse until its current
  stays at kToggleStallFraction 0.9 of its limit kToggleStallMs 60 (kToggleReverseTimeoutMs 1500),
  then 20% reverse until the vertical wheel reads 4in forward of where the hold began (or A again),
  then forward to the next rest (a multiple of 180 ahead). Y cancels it (rest ahead, then Y's own
  half turn). Events halfturn grab_reverse/grab_hold/grab_release. The auto cycle moved from A to
  B. Not in the sim; the stall fraction, reverse direction and wheel sign are unchecked.
- LEDs (2026-12-12, user): Toggle+Brace chained per side on the expander on 17 (left ADI 4+5, right
  7+8), underglow 9 LEDs a side on the brain (right C, left D). leds.cpp builds the strands from
  config.hpp (HITLIB_STUDIO_NO_AUTOWIRE; only the design's animations used). The underglow shows
  every mode the toggles do, but its Idle is MotorHeat (front/back drive motor, 5 C bands blue ->
  red at 55). Chain order, reversed strips and the underglow's front end are unchecked.
  Last 10s of driver control (user): orange x3 flash over everything (underglow too), then solid
  orange over Idle only, last 3s red/blue each second over everything incl. Dark; the underglow
  keeps heat. The brain has no field clock: opcontrol() counts 105s from its start, only with a
  field/switch connected (matches only, user: skills is disabled at 60s, before it shows). Unchecked on the robot.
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
- 2026-12-11 (user), all unchecked on the robot: goal 2's loop score (point 26) 1in lower; its
  loop 2 times (L2-L3), the last loader grab backs to (-50, -57.75) (old skills()'s line, ~3in
  clear of goal 2), turns to the center, CENTER L2, back 6in. Grab check (macros::countScore(),
  every routine's scoreOnGoal()): 6in from each autoClaw grab the claw sensor says held or empty;
  an empty score (or open claw) drops the goal's later levels one until its L1 or another goal.
  Planner point "Wait for lift" (waitLift, a hold: macros::waitForLift(1500) after the turn):
  goal 1's loop at its back-out's end (leg 9 split there), goal 2's after its turn. scoreOnGoal()
  above L3 settles 350ms from the stop (waitForLift counts). The planner sim still stops at point
  20 (old routine too), so goal 2 and the center aren't sim-checked; goal 1's loader trips there
  score an open claw, so its sim levels drop.
- SL240 (that routine, 57s, through the center): every goal-1 grab held; all 3 goal-2-side loader
  trips (2 loop + center) never grabbed, ending at y -54.3/-55.0/-55.9 heading 255-258 (goal 1's
  -56.3..-57.0, ~263): the back-out off goal 2 to (-44, -57.06) ended 3-5in high. The grab check
  saw it (carried=0, levels held). Now (user): straight back off goal 2 along 58.5 to (-41.34, -59),
  that side's loader points 2in lower (line -60.25); the far toggle (point 25) waits for its 6 half
  turns (planner "wait for them", waitHalfTurns, a hold: halfturn::waitForTurn(3500)); goal 1's
  loop unrolled, L4 as before, L5-L6 onto the goal capped 24 in/s (half the leg's 47 planned).
- SL242: L6's loader trip never fired though the robot was as deep as L4/L5 (front sensor 7.87in
  vs 7.7-8.1; odometry x drifted 1.2in), lift down, armed in time; likely no Pin in the claw's line
  (unprovable: "mech" logged only in driver control). autoClaw stayed on and shut on goal 1's own
  stack (score_check by=sensor). Now: autoClaw's task logs "mech" every 10ms while on (phase -1),
  and the mode gives up after 3in in then 3in back with no grab (auto_claw_missed; its liftOnGrab
  dropped, so the score counts empty). Not for a floor stack it drives past (no back-up).
- SL244: the first score (point 1 past the goal, to keep speed) stopped 4.6in short, 4in behind
  the plan: paused (maxLagIn), it never reached its hold, so stallMs never ran, and it pushed 1.7V
  for 1.5s to the timeout. stallMs now also runs while the plan is paused (tank_tracking.cpp,
  robot.js). Goal 2's loop trips 2 and 3 missed: the score met the goal at 70-72 deg (its leg runs
  straight from the turn at 69.7; the plan bent it to 58.5), the back-out along 58.5 ended 3in high,
  the run-in curved back at 255 deg, the claw sensor missed the Pin until the loader squared the
  robot, then it stood with the Pin at 53-64mm (kGrabMm 27). The score's heading is now 69.69, and
  it backs straight along it to (-50.67, -59.53) on the run-in's 266 line. The user's 4 half turns at
  the far toggle are in the points (wait 2500). Unchecked on the robot.
  Goal 2 skips L2 (user): L1, then its loop L3, then 600 deg instead of L4 (stacks go on inverted
  until that has its own table): macros::liftOnGrabDeg() (counts as the level at or above it, so
  L4's settle; the dip goes from 600 toward L3). A hand edit in skillsNew()'s loop: the planner's
  points still say L3 + 1 a loop, so its Copy C++ puts L4 back. The sim's kScoreExtraDipDeg is 30,
  the C++'s 60 (not mirrored; predates this).
- SL246: pose matched the walls at every loader stop (left sensor within 0.4in of expected). Goal 1's
  grabs arrived at y -56.6/-57.3; goal 2's three trips at -58.2..-58.8 (the robot's left; the first
  grabbed and lost it, the others missed), as did goal 1's one miss (-58.1). Goal 2's loader points
  1.5in higher (line -58.75; back-out to (-45.67, -57.68) on its 266 line). Unchecked on the robot.
- SL248: off goal 2's L1 score the reverse to (-6, -58.5) ended 3.6in short at 281-284 deg, drove west
  nose 14-17 deg toward goal 2, caught it at (-20.6, -59.4) and the routine ended (stall, then return).
  Now (user: keep the nose straight through the alley): turnTo(270) at point 27 (chained), then a
  point (-32, -58.5) heading 270 past goal 2 (plan 269-271 deg there), then on to the loader.
- SL249: L6's loader trip never armed: setAutoClaw(true) turned on with the loader's Pin already at
  102mm (< kPieceDetectMm 125, L5's read 129), so it waited to see the claw empty 400ms, which never
  came; the Pin sat at 18-22mm 250ms. Now turning on kAutoClawArmTravelIn 6in (wheel, net) from where
  the claw opened arms with a Pin in view too (sim: straight-line). The turn at point 27 ended at once
  (chained: 266.5 within 5 of 270) and the robot drifted 2in toward the wall in the alley (y -61.45,
  left side ~2in off it), then reached the loader at 258 deg and missed. Planner point option
  "Settle" (turnSettle: the turn settles within 2 deg, not chained); point 27 has it. Alley y stays
  -58.5 then (superseded below).
- SL251: at point 27's turn the robot sat 3s hung on the cup/Pin/cup (user), 6 deg off. Through the alley the robot ran y -57.1..-59.1, into the cup/Pin/cup on the wall at
  (-26.7/-23.5/-20.4, -68.67) (user). Alley now y -57.0 (user: 1.5-2in higher). field.js: goal 2's
  flat edge at y -49.9, so a 13.75in robot at -57.0 clears it by ~0.25in in the model. Goal 2's
  loader trips came in at y ~-58.6, heading 261-263 (left sensor 6.1-6.3 vs goal 1's 7.5-7.8; Pin
  108-118mm beside the claw). They now use goal 1's own points: back-out to (-48, -57.31) (heading
  73.08, straight off the score), turnTo(266), run-in (-55, -57.8) -> (-61.5, -58.25); the first trip
  from the alley comes onto the same line (point 29 (-50, -57.45)).
- SL252: goal 1's loader grabs held at y -56.1..-57.1, heading 263-268; the two lost (held=0) came in
  at y -58.3, heading 268-272. Why the offset (user): the claw is wider than the loader, so square on
  it closes on the loader's outside. Alley +0.25 (y -56.75, user); every run-in carrying a Pin to goal
  2 (points 22-23, 29-30, 33-35) 0.25in to the robot's right (+y): line -58.0 at the loader.
- SL255: the opening score stops on the goal at (-45.3, -14.2) 197 deg every time (SL244 the same),
  not the plan's (-47.33, -18.99) 176; the chained back-up never corrects sideways, so it ended 4.2in
  off point 2 and the robot swung to 133 deg on the stack leg (plan 124.6): the claw shut 10in out at
  29 in/s with the stack on its left (grab_check empty, level held). Point 2 now (-44, -7.7), where it
  gets to, and the stack leg straight from there (127.75 deg). Goal 2's trip from the alley came in
  1.65in high at full speed (the alley section is uncapped; 0.8in high and 5 deg off at the run-in's
  start) and stood with the Pin at 49-55mm: it now stops on goal 2's turn point (-48, -57.06),
  turnTo(266), and runs goal 1's run-in. Center: CENTER L2 = 485 deg, reached exactly; now CENTER L1
  (user: nothing is scored on the center before this, it should always have been L1; the earlier
  "center starts with a Pin" here was wrong). Loader (field.js): center y -58.81, -60.82..-56.80.
  Every turnTo(266) point is 1.5-1.75in above its center and every run-in ends 0.56-0.81 above; on
  the robot the turns ended at y -53.7..-57.9, all above. The chained turns end at 270-272 (5 deg
  short, turning counterclockwise), so the run-in starts nearly square and swings to 266 on the way. Now every
  turnTo(266) settles (turnSettle, user): within 2 deg before the run-in, ~0.3s more a trip (the plan's
  time doesn't count turns).
- SL260: goal 2's loop grabs all held. Its loop scores stopped 2.2-3.3in short at 76-83 deg: the
  back-out from the loader ended 1.8in short of point 32 and the turn moved it 0.6in up, so the score
  leg started 2.4in off its line and swung onto it into the goal. Point 32 now (-45.9, -56.2), where it
  turns, and the leg straight from there (74.58 deg). macros::grabNow() (planner point "Grab at end",
  grabAtEnd, a hold): the claw shut at the point if still open, as autoClaw's grab (liftOnGrab and the
  grab check go on). On every run-in carrying a Pin to goal 2 (points 23, 31, 36; user: close it no
  matter what before pulling out, autoClaw may fire first). An empty grab check (6in after any autonomous
  grab, autoClaw's or grabNow()'s) opens the claw again and sends the lift to L0 (user: a shut claw
  raised on nothing knocks the stack over); the score then counts empty (event claw,empty_grab).
- 2026-12-11 (user): the back-up off goal 1's first score 3in longer, along the 17 deg it really backs
  (point 2 (-43.12, -4.83); turning to the stack from ~14in out swept a corner over the goal), stack
  leg 133.7 deg. Skills runs RAMSETE b 60/m^2 (kSkillsRamseteBPerM2 in skillsRoutine(), restored
  after; user: follow harder, run-ins came in low). Sim, a 13.5in run-in from 1.5in off its line: b 20
  ends 1.0in off, 40 0.47, 60 0.11; the long chain stays stable to 80. The planner's sim and Run use
  the library's 20. Unchecked on the robot (it saturates, unlike the sim's tank: watch for wobble).
- SL264-266: both floor stacks passed on the claw's left (stack 2 missed in all three, stack 1 in 266).
  Odometry matched the walls (0.5in at 2.3s and 6s); the legs started off their lines: the chained
  back-ups stopped ~1.5in short of points 2/6 (chainErrorIn 3) and the chained turns 5 deg short, so
  stack 2's leg began 1.7in right at 228 deg, swung to 213 and pointed the claw ~1in left of the stack.
  Now points 2 and 6 settle, and the legs into them hand over within 0.5in (planner "Reach", turnReach
  -> .chainErrorIn = 0.5; on every settled turn it cost ~2s, SL268). Goal 2's first
  score turned late: the toggle run stops on the toggle at (-1, -60.5) (SL260-265), 6in short of (-2.5,
  -66), so the score leg started 6in off its line, steered down toward it, then turned up late; point 25
  now (-1.3, -62). SL264 ran 58.1s. Unchecked on the robot.
- SL268 (62.6s: past 60, the center score at 61.65s): every grab held. Motions +2.9s on SL264, most of
  it the 0.5in hand-overs on the loader turn points (goal 2's back-outs +0.65s each), so only points
  2 and 6 Reach now. Stack 2 left again though odometry put it centered (walls: the robot 0.6in lower
  at the leg's start); its line now aims 1in to the robot's right (224.94 deg). The toggle run's plan
  dropped to y -61 over the cup/Pin/cup and the robot backed into them at 280-286 deg: point 24 now
  (-15, -57) (planned clearance >= 2.4in, cups r 2), 25 (-1.3, -60.5). Goal 2's loader trips (user: 1in
  higher, steeper): turn points (-48, -55.1) turnTo(262), run-in (-55, -56.09) -> (-61.5, -57.0); the
  low ones were the loop trips, at y -58 heading 271-273. Unchecked on the robot.
- Legs start from the robot (2026-12-11, user): TrajectoryFollowConfig::startFromRobotIn (auton::
  followTrajectory() only; auton.js mirrors it): within that of the leg's first point, the first point
  becomes the robot's pose and heading and the leg is planned again on the brain (event traj_start
  robot/kept/planned ms=); kept as planned past it, past half way to the next point, or turned > 30
  deg. A planner document's fromRobot ("fromRobot": true in the points line, no UI yet) puts
  .startFromRobotIn = 6 on every leg; Skills has it. Points 2/6 no longer Reach (0.85s); the
  per-point "where it really ends up" moves above still stand. Planning time on the brain unmeasured
  (read traj_start planned ms in the next log). Unchecked on the robot.
- SL269 (legs from the robot): 31 legs re-planned in 1.4-8.6ms, one kept (6.4in off). Moving only the
  first point bent loader run-ins into an S through their middle point (plan heading 266 -> 252 ->
  266; the settled turns leave the robot ~1.3in off the turn point): the offset now fades along the
  leg's points to none at its end (7 deg instead of 15 on that run-in). First stack missed: autoClaw
  fired at 168mm doing 39in/s, shut at 103mm, the robot knocked the stack aside (73, 92, 177, 1640mm)
  and the grab check caught 92mm: held. Now held needs the Pin in view kGrabHeldMs 150 past
  kGrabCheckIn (macros.cpp, macros.js); kClawLeadMs 125 -> 110 (user: grabbing early; the sim's 75 is
  its own). The toggle run settled at (-1.7, -60.2) short of the toggle: point 25 y -63.
- Toggle run wall-rides (user, 2026-12-11): backing out of the loader onto the wall at point 24
  (-36, -63.5), then straight along it (270.41 deg) to the toggle at 25 (-1.3, -63.75), the back
  plowing the cup/Pin/cup; the wall section 26 in/s (was 20). Touching is center y -63.4. The plan's
  curve onto the wall ripples on through the junction: entered further west, the ride bowed 1-6in off
  the wall at the cups; from -36 the wall-side edge stays within 0.4in of the wall from x -32. The
  entry swings to ~292 deg at ~40 in/s, its rear corner meeting the wall at ~20 deg. Unchecked on the
  robot.
- On goal 2's toggle (point 25) the robot pivots 20 deg clockwise against the wall, turnTo(290.41,
  4V floor), for the toggle's traction (user). The planner now puts a point's turn before its
  waitHalfTurns, so it runs while the half turns do. It settles within 2 deg (not chained: no leg
  follows directly); if the wall stops it short it can sit up to turnTo's 3s timeout. Unchecked.
- Goal 2's first score (point 26) is scoreOnGoal(10) (user; 20 before): the dip 10 deg deeper,
  the claw shut until the lift is within kDipReachDeg 5 of it (kDipWaitMs 1000 at most; event
  auton score_dip). Planner point field scoreDipDeg ("dip N deeper" by Score); routines.js mirrors it.
- The last score (center, point 38) is scoreOnGoal(10, false) (user): 10 deg deeper and it never lets
  go (planner "keep hold", scoreHold). The 6in back-up after it (old point 39) is gone, since backing
  with the claw shut would drag the stack off: Skills ends holding it on the center.
- SL277 (older build: center released): every goal-2 loader grab held, but the loop run-ins wiggled
  (plan 262 -> 270 -> 262): the back-outs stopped ~(+0.7, -1.75) off point 34 and the 170 deg turn
  slid the robot ~(+2.5, +0.55) east (walls agree: a real slide, not odometry), so legs from the robot
  started 3-4in off the line and the fade bent them back. Point 34 now (-51.2, -53.9) (back-out
  heading 84.06), where the turn should land it on the 262 line, and the loop run-in is straight
  (middle point gone; autoClaw on at the back-out's end). Stack 1 missed: by odometry the leg was on
  its line (start pose matches SL266-269 to 0.2in), but the front sensor read something 6.3in out
  ~3.5in right of the line at the stack; earlier misses were on the left, so placement/contact
  variance, not moved.
- SL278: goal 2's third trip never lifted (it held the Pin, 28mm): autoClaw's liftOnGrabDeg(600) came
  before the point's setLiftLevel(alliance, 0), which cancels a waiting grab lift (event
  lift_on_grab,cancel,lift; SL277's change put both on point 34). The planner now emits a point's lift
  before its autoClaw/liftOnGrab. The claw's piece range was not the problem: kPieceDetectMm is 125
  (held grabs read 28-75mm), so 70 would narrow it; unchanged.
- SL283: both floor stacks knocked aside at the claw. Each leg started 2-3in off its first point
  (after the settled turn), and fading the offset kept the end's heading, so the re-planned leg was an
  S (stack 1 plan 134 -> 125 -> 134; robot 114 -> 126, stack 2 214 -> 233) swinging in at the stack.
  Now a straight leg (points within 0.5in of first->last, headings within 3 deg of it) is re-planned
  straight from the robot to its last point, headings along that line (back-led legs face against
  it); event traj_start robot,straight=1. Curved legs still fade. auton.js mirrors it. Sim-checked
  only.
- A missed grab still lifts (user 2026-12-12: what gets under the claw clears out): autoClaw turned
  off with no grab (the floor stacks' leg end), autoClaw giving up (auto_claw_missed) or an empty grab
  check all send liftOnGrab's lift up with the claw open (macros::liftOpenOnMiss(), event
  lift_on_grab,lift_open,<why>); the empty check no longer drops the lift to L0. The claw stays open,
  so the score counts empty and the goal's later levels drop one (countScore()). grabNow() still shuts
  the claw at the loader; its check reopens it if empty. macros.js mirrors it. Unchecked on the robot.
- SL286: goal 1's loader trips swung ~30 deg up at the loader and missed (2 of 4): their leg runs in
  and backs out along one line, so the straight-leg check took it as straight and planned to the
  back-out's end, behind the robot. Straight now also needs every point further along than the last
  (none past the end). First stack ~1in left every run (user): point 4 1in to the robot's right
  (-24.23, -24.26), point 3 on the new line, turn and headings 135.81; 2026-12-12 (user) 0.5in to the robot's left:
  (-23.87, -23.91), point 3 (-34.96, -12.92), 134.75 (Triple Pin too); then 0.75in to the robot's right
  (user): (-24.40, -24.44), point 3 (-35.19, -13.14), 136.33; then 1in more: (-25.12, -25.13), point 3
  (-35.50, -13.43), 138.44; then 0.8in left: (-24.52, -24.60), point 3 (-35.25, -13.20), 136.75;
  then 0.5in left: (-24.16, -24.26), point 3 (-35.09, -13.05), 135.69; then 0.4in left: (-23.87, -23.98),
  point 3 (-34.97, -12.94), 134.86.

- Triple Pin (2026-12-12, user): triplePinSkills(), Skills' opening (points 0-11, L1-L3 on goal 1)
  ending on turnTo(266) toward the loader; it drives kSkillsNew..8 (actions copied: change both),
  under Skills' tracking (withSkillsTracking()). The planner's "triple pin2" is in git history.
  Goal 2's loop turns (points 32, 34, ~175 deg) minVolts 2 -> 4 (user: slow to turn round);
  below the push floor's 2.5V, 2 did nothing. Unchecked: read their turnToHeading times next log.

## Planned turns (2026-12-15, sim only, unchecked on the robot)
- Tank turnTo()/turnToPoint() run a TurnProfile (motion/turn_profile.cpp, trajectory.js): fastest
  under auton Settings::turnProfile's volts and caps on the turn model, its feedforward led by
  feedforwardLeadS (the motor delay) plus the turn PID on the off-plan error (wrapped: a 178 deg
  turn knocked past 180 took 1.3s unwrapped, 0.87s now), then the usual PID hold. devices.cpp:
  10V, 360 deg/s, 1500 deg/s^2 both ways, lead 21ms; sim 90 deg 0.63s (PID 0.72), 175 0.87
  (0.91), 45 0.48 (0.57). turnToHeading's start event logs profile_ms: compare with its end's ms.
  auton.js uses the same (kRobotTurnProfile) unless settings say otherwise; the PID page and
  Auto-Tune still turn on the PID.
- setSpeedLimit() (autoClaw's 5V) no longer caps turns in place.
- AxisLimits::maxDeceleration (planner Sections "top brake"): a leg brakes harder than it speeds
  up; 0 brakes at maxAcceleration. No routine sets it yet.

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

## V5RC Override (2026-27)
R18: no 3D-printed parts. R24: at most 12 custom plastic pieces, each up to 4x8x0.070in. Check
the live rule pages before answering legality questions.
