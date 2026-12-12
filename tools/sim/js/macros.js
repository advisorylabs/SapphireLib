/*
 * SapphireLib simulator: macros.js
 *
 * The robot's lift and claw for autonomous routines: the calls
 * src/robot/autons.cpp makes from include/robot/macros.hpp, against a
 * simulated lift and Override's Pins, so a routine in routines.js can score
 * the way the robot does.
 *
 *   C++ (autons.cpp)                                    simulator (routines.js)
 *   macros::setLiftLevel(macros::Goal::alliance, 2);    m.setLiftLevel(m.Goal.alliance, 2);
 *   macros::setLiftDeg(macros::liftScoreDeg());         m.setLiftDeg(m.liftScoreDeg());
 *   macros::waitForLift(1000);                          yield* m.waitForLift(1000);
 *   macros::setClawClosed(false);                       m.setClawClosed(false);
 *   macros::setAutoClaw(true);                          m.setAutoClaw(true);
 *   if (!macros::clawClosed()) return;                  if (!m.clawClosed()) return;
 *
 * What's ported from src/robot/macros.cpp, constant for constant: the lift's
 * ladder (ALLIANCE, MEDIUM, CENTER), its loop (kP 0.1 V/deg, kLiftGravityVolts
 * up, never more than kLiftMaxDownVolts down, the seat at the bottom, a 20ms
 * task), liftScoreDeg() (kScoreExtraDipDeg past halfway to the level below),
 * waitForLift() (within kLiftToleranceDeg), and autoClaw (its own 10ms task:
 * armed once the claw's sensor has seen the claw empty for kAutoClawClearMs,
 * a grab once the reading, less odometry's speed toward the claw times
 * kClawLeadMs, its own 10ms tick and the reading's age, is at kGrabMm, with
 * the lift down at the bottom; the speed limit at kClawSpeedVolts until
 * kClawSpeedOffDelayMs after the grab). The lead rule itself is
 * clawtiming.js's ruleFires(), which the claw timing page (claw.html)
 * simulates.
 *
 * What's made up, since no file measures it, so change it here when the
 * robot is measured: the lift's model is Auto-Tune's (kS 0.71, kV 0.0096, kA
 * 0.0004, kG 1.08, from the comment on kLiftGains), but without the motors'
 * current limits; the pistons take kPistonMs to move; the claw holds a
 * Pin kClawReachIn ahead of the tracking center with the lift down, a Pin
 * seated in the goal aligner (the front edge 8.35in ahead, the aligner's back
 * 3.5in behind that, and the Pin's middle 0.8in past it), and
 * kClawReachUpIn ahead with it up, over a Goal seated in the aligner (its
 * middle 2.8in past the aligner's back), with nothing in between; and its
 * distance sensor looks forward from kClawSensorForwardIn ahead of the
 * tracking center (moved with the claw, from 1.9in at 5.3in), where a Pin a little
 * behind the jaws' middle reads kGrabMm, measuring every kClawSensorPeriodMs
 * and kClawSensorDelayMs late, as world.js's distance sensors do.
 *
 * The Pins: every standing Pin of field.override(), the ones standing in the
 * neutral and center Goals counting as those Goals' first, and the preload in
 * the claw. The claw closing with a Pin between its jaws picks it up; opening
 * puts it down where the claw is: on a Goal if it's within kGoalCatchIn of
 * the Goal's middle with the lift above the bottom, at the next level of that
 * Goal's stack, and standing on the floor otherwise. scored() says what went
 * where, and whether each went on at the level the lift was at (a stack's
 * n-th Pin is its Ln).
 *
 * The lift runs whether or not anything drives the chassis: create() adds it
 * to the robot's tasks (robot.tasks, run every 10ms tick).
 *
 * Plain script: window.SIM.macros in a browser, require('./macros.js') in Node.
 *
 * Team 96671H: Hitmen
 */
(function (factory) {
  if (typeof module === 'object' && module.exports) {
    module.exports = factory(require('./mcl.js'), require('./field.js'), require('./clawtiming.js'));
  } else {
    const root = typeof self !== 'undefined' ? self : this;
    root.SIM = root.SIM || {};
    root.SIM.macros = factory(root.SIM.mcl, root.SIM.field, root.SIM.clawtiming);
  }
})(function (L, F, CT) {
  'use strict';

  // --- src/robot/macros.cpp ---
  const kPieceDetectMm = 125;
  const kGrabMm = 60;
  const kClawLeadMs = 75.0;
  // macros.cpp's: a grab counts as held once its Pin has stayed in view this long past kGrabCheckIn
  const kGrabHeldMs = 150;
  const kGrabMaxMm = 250;
  const kClawReadingMaxAgeMs = 50;
  const kMaxGrabMm = 2000;
  const kAutoClawClearMs = 400;
  const kScoreExtraDipDeg = 30.0;
  const kLiftKp = 0.1;
  const kLiftOutputLimit = 12.7;
  const kLiftMaxVolts = 12.0;
  const kLiftMaxDownVolts = 9.0;
  const kLiftGravityVolts = 3.0; // macros.cpp's (Auto-Tune's kG 1.08 raised for a stack's weight)
  const kLiftRestDeg = 2.0;
  const kLiftToleranceDeg = 15.0;
  // waitForLift() also ends once the lift stands still near its target (macros.cpp's kLiftStill*)
  const kLiftStillReachDeg = 30.0;
  const kLiftStillDeg = 1.0;
  const kLiftStillMs = 150;
  const kLiftPeriodMs = 20;
  const kClawSpeedVolts = 5.0;
  const kClawSpeedOffDelayMs = 350;
  const kAutonClawPollMs = 10;
  // the ladder, in motor degrees: each goal's bottom, then its levels (firstLevel is the L number
  // of its entry 1)
  const LADDER = {
    alliance: { name: 'ALLIANCE', deg: [0, 150, 282, 540, 730, 940, 1105], firstLevel: 1 },
    medium: { name: 'MEDIUM', deg: [0, 280, 360, 560, 775, 990], firstLevel: 1 },
    center: { name: 'CENTER', deg: [0, 330, 480, 680, 890, 1095], firstLevel: 1 },
  };
  const Goal = { alliance: 'alliance', medium: 'medium', center: 'center' };

  // --- the simulated mechanisms (made up: see the file comment) ---
  // Auto-Tune's lift model, volts per motor degree (/s, /s^2), and gravity's pull in volts
  const kLiftModel = { kS: 0.71, kV: 0.0096, kA: 0.0004, kG: 1.08 };
  const kLiftTopDeg = 1550.0;
  const kPistonMs = 60;
  const kClawReachIn = 5.65;
  const kClawReachUpIn = 7.65;
  const kClawSensorForwardIn = 2.25;
  const kClawSensorPeriodMs = 33;
  const kClawSensorDelayMs = 15;
  // autoClaw's rule, in clawtiming.js's terms
  const kClawRule = { rule: 'leadAge', grabMm: kGrabMm, leadMs: kClawLeadMs, loopMs: kAutonClawPollMs,
    maxReachMm: kGrabMaxMm, maxAgeMs: kClawReadingMaxAgeMs };
  // how far off the claw's middle a Pin can be and still be between its jaws: either side, short of
  // it, and past it, where the back of the claw stops it
  const kJawHalfWidthIn = 1.2;
  const kJawFrontIn = 1.0;
  const kJawBackIn = 1.5;
  // how far off a Goal's middle a Pin let go of still lands on it
  const kGoalCatchIn = 1.25;
  // the lift above this counts as up, for landing on a Goal rather than dropping on the floor: under
  // the lowest score's dip (ALLIANCE's L1 dips to 45 since the 2026-12-04 heights)
  const kLiftUpDeg = 30.0;
  // macros.cpp's Bottom lift: at the bottom level the lift holds the pin off the floor here with the
  // claw shut, kGrabLiftDelayMs after a grab
  const kBottomClosedLiftDeg = 85.0;
  const kGrabLiftDelayMs = 45;
  // macros.cpp's: lowerAfterBackOff() waits for the robot to back this far off the goal
  const kScoreBackOffIn = 3.0;
  // macros.cpp's kGrabCheckIn: a grab's check, once the robot has driven this far from it
  const kGrabCheckIn = 6.0;
  // macros.cpp's kAutoClawMissForwardIn / kAutoClawMissBackIn: autoClaw gives up on a grab that never
  // came once the robot has driven in this far and backed out this far
  const kAutoClawMissForwardIn = 3.0;
  const kAutoClawMissBackIn = 3.0;
  // macros.cpp's kAutoClawArmTravelIn: setAutoClaw() this far from where the claw opened arms with a Pin
  // in view (straight-line here, the vertical tracking wheel's net travel there)
  const kAutoClawArmTravelIn = 6.0;

  /** sapphirelib::TimedFlag: a value, and since when it's been that. */
  class TimedFlag {
    constructor(value, nowMs) {
      this.value = value;
      this.sinceMs = nowMs;
    }

    set(value, nowMs) {
      if (value !== this.value) {
        this.value = value;
        this.sinceMs = nowMs;
      }
    }

    falseFor(ms, nowMs) {
      return !this.value && nowMs - this.sinceMs >= ms;
    }
  }

  /** The Pins on `field` (field.override()): standing on the floor, or already in a Goal. */
  function startingPins(field) {
    const pins = [];
    for (const o of field.objects) {
      if (o.kind !== 'pin') continue;
      const goal = field.goals.find((g) => Math.hypot(g.xIn - o.xIn, g.yIn - o.yIn) < 0.5);
      pins.push({ color: o.color, xIn: o.xIn, yIn: o.yIn, state: goal ? 'scored' : 'standing',
        goal: goal ? goal.name : null, level: goal ? 1 : 0, byRoutine: false });
    }
    return pins;
  }

  /**
   * One robot's macros. `auton` is its auton functions (auton.js's create()), for setSpeedLimit()
   * and for waiting with the background motions running. `options.field` is the field (Override's
   * at the world's size by default); `options.preload` false starts with the claw empty and open;
   * `options.clawRule` changes autoClaw's rule, in clawtiming.js's terms, for trying another (the
   * old one: { rule: 'fixed', fixedMm: 125 }).
   */
  function create(robot, auton, options = {}) {
    const world = robot.world;
    const field = options.field || F.override(world.settings.fieldSizeIn);
    const now = () => world.timeMs;
    const preload = options.preload !== false;
    const clawRule = { ...kClawRule, ...(options.clawRule || {}) };

    const pins = startingPins(field);
    // the preload, in the alliance color of the side the robot starts on
    if (preload) {
      pins.push({ color: F.sideOf(world.truth.xIn, world.truth.yIn), xIn: 0, yIn: 0, state: 'held', goal: null, level: 0,
        byRoutine: false });
    }
    // how many Pins each Goal's stack has
    const stacks = new Map(field.goals.map((g) => [g.name, pins.filter((p) => p.goal === g.name).length]));

    const state = {
      table: 'alliance',
      level: 0, // the ladder's entry, 0 the bottom
      target: 0.0,
      commandGen: 0,
      // the lift, as the motors' encoders read it, and how fast it's going
      liftDeg: 0.0,
      liftDegPerS: 0.0,
      liftVolts: 0.0,
      lastLiftStepMs: -kLiftPeriodMs,
      settled: false,
      settledGen: -1,
      // the pistons: what they were told, and when they get there
      clawClosed: preload,
      clawMovedAtMs: -kPistonMs,
      jawsClosed: preload,
      autoClawArmed: false,
      // when the claw last opened, for setAutoClaw() turning on long after (macros.cpp)
      clawOpenedMs: 0,
      clawOpenedAt: null, // where the claw last opened, for kAutoClawArmTravelIn
      // fixedMm: setAutoClaw()'s distance, or null for the lead
      autoClaw: { on: false, grabMs: null, fixedMm: null },
      // liftOnGrab(): { goal, level, clearIn, grabMs, grabAt } or null (macros.cpp's GrabLift)
      grabLift: null,
      // the latest grab's check (macros.cpp's GrabCheck): { pending, held, at } or null
      grabCheck: null,
      // empty scores on levelDropGoal since a level of 1 was asked of it (countScore())
      levelDrop: 0,
      levelDropGoal: null,
      customLiftDeg: null, // liftOnGrabDeg()'s height while the ladder stands on the level above it
      lastClawPollMs: -kAutonClawPollMs,
      // the claw sensor's latest sample (when it measured, what it read), and readClawSensor()'s
      // last reading and when it changed
      clawSample: { atMs: null, mm: 9999 },
      clawReading: { mm: -1, changedMs: 0 },
    };
    const clawLoaded = new TimedFlag(false, now());
    // what the C++ would print on the terminal, or log as a "macro" event
    const log = (text) => robot.log('macros', text);

    const ladder = () => LADDER[state.table];
    const levelDeg = (entry = state.level) => ladder().deg[entry];
    const levelNumber = (entry = state.level) => (entry === 0 ? 0 : ladder().firstLevel + entry - 1);

    // where the claw holds a Pin, and the robot's forward and right, from where the robot really is
    // (or was: `t` a pose from world.pastTruth()): further out with the lift up
    function clawFrame(t = world.truth) {
      const a = t.headingDeg * L.kDegToRad;
      const forward = [Math.sin(a), Math.cos(a)];
      const right = [Math.cos(a), -Math.sin(a)];
      const reach = state.liftDeg > kLiftUpDeg ? kClawReachUpIn : kClawReachIn;
      return { t, forward, right, xIn: t.xIn + reach * forward[0], yIn: t.yIn + reach * forward[1] };
    }

    const held = () => pins.find((p) => p.state === 'held') || null;

    /**
     * The claw's distance sensor, in mm: its latest sample, taken every kClawSensorPeriodMs of where
     * the robot was kClawSensorDelayMs before.
     */
    function clawSensorMm() {
      const nowMs = now();
      const atMs = Math.floor(nowMs / kClawSensorPeriodMs) * kClawSensorPeriodMs;
      if (atMs !== state.clawSample.atMs) {
        const pose = world.pastTruth(nowMs - atMs + kClawSensorDelayMs) || world.truth;
        state.clawSample = { atMs, mm: measureClaw(pose) };
      }
      return state.clawSample.mm;
    }

    /** What the claw's sensor reads with the robot at `pose`: the nearest Pin in front, or the one held. */
    function measureClaw(pose) {
      const pinRadius = field.pinIn / 2;
      if (held()) return Math.round((kClawReachIn - kClawSensorForwardIn - pinRadius) * 25.4);
      const f = clawFrame(pose);
      let best = Infinity;
      for (const p of pins) {
        // a Pin on a Goal is as visible as one on the floor
        if (p.state === 'held') continue;
        const dx = p.xIn - f.t.xIn;
        const dy = p.yIn - f.t.yIn;
        const along = dx * f.forward[0] + dy * f.forward[1] - kClawSensorForwardIn;
        const across = dx * f.right[0] + dy * f.right[1];
        if (along <= 0 || Math.abs(across) > kJawHalfWidthIn) continue;
        best = Math.min(best, along - pinRadius);
      }
      return Number.isFinite(best) && best * 25.4 <= 2000 ? Math.max(0, Math.round(best * 25.4)) : 9999;
    }

    const pieceInClaw = (mm) => mm <= kPieceDetectMm;
    const liftDown = () => state.liftDeg <= levelDeg(0) + kLiftToleranceDeg;

    // readClawSensor(): the reading, noting when it last changed
    function readClawSensor(nowMs) {
      const mm = clawSensorMm();
      if (mm !== state.clawReading.mm) state.clawReading = { mm, changedMs: nowMs };
      return mm;
    }

    // clawApproachMmPerMs(): odometry's speed along the way the robot faces, never below 0
    function clawApproachMmPerMs() {
      const s = robot.odometry.snapshot();
      const a = s.rawPose.headingDeg * L.kDegToRad;
      const inPerS = s.rawVelocity.xInPerS * Math.sin(a) + s.rawVelocity.yInPerS * Math.cos(a);
      return Math.max(0, (inPerS * 25.4) / 1000);
    }

    // autoClawAim(): where the Pin will be as the jaws shut if the claw fires now, and whether to
    function autoClawAim(mm, nowMs) {
      const ageMs = Math.min(nowMs - state.clawReading.changedMs, kClawReadingMaxAgeMs);
      const approachMmPerMs = clawApproachMmPerMs();
      const r = CT.ruleFires(clawRule, mm, ageMs, approachMmPerMs);
      // a routine that said where to grab gets just that, at any speed
      if (state.autoClaw.fixedMm !== null) r.fires = mm <= state.autoClaw.fixedMm;
      return { readingMm: mm, ageMs, approachMmPerMs, aimMm: r.predictedMm, fires: r.fires };
    }

    // --- the claw ---

    // the jaws shutting on whatever's between them, or letting go of what they held
    function jawsClose() {
      state.jawsClosed = true;
      if (held()) return;
      const f = clawFrame();
      for (const p of pins) {
        if (p.state !== 'standing') continue;
        const dx = p.xIn - f.xIn;
        const dy = p.yIn - f.yIn;
        const along = dx * f.forward[0] + dy * f.forward[1];
        const across = dx * f.right[0] + dy * f.right[1];
        if (along >= -kJawBackIn && along <= kJawFrontIn && Math.abs(across) <= kJawHalfWidthIn) {
          p.state = 'held';
          log(`claw closed on the ${p.color} pin at (${p.xIn.toFixed(1)}, ${p.yIn.toFixed(1)})`);
          return;
        }
      }
      log('claw closed on nothing');
    }

    function jawsOpen() {
      state.jawsClosed = false;
      const p = held();
      if (!p) return;
      const f = clawFrame();
      p.xIn = f.xIn;
      p.yIn = f.yIn;
      p.byRoutine = true;
      const goal = field.goals.find((g) => Math.hypot(g.xIn - f.xIn, g.yIn - f.yIn) <= kGoalCatchIn);
      if (goal && state.liftDeg > kLiftUpDeg) {
        const level = stacks.get(goal.name) + 1;
        stacks.set(goal.name, level);
        Object.assign(p, { state: 'scored', goal: goal.name, level, xIn: goal.xIn, yIn: goal.yIn,
          liftLevel: levelNumber(), offIn: Math.hypot(goal.xIn - f.xIn, goal.yIn - f.yIn), atMs: now() });
        log(`scored on the ${goal.name}: its L${level}, ${p.offIn.toFixed(2)}in off its middle` +
          (p.liftLevel !== level ? ` (the lift was at L${p.liftLevel})` : ''));
      } else {
        p.state = 'standing';
        log(`let go of a pin on the floor at (${f.xIn.toFixed(1)}, ${f.yIn.toFixed(1)})`);
      }
    }

    // --- the lift ---

    function sendLift(deg) {
      if (Number.isNaN(deg)) return;
      state.target = deg;
      state.commandGen++;
    }

    // the lift's loop, as computePositionCommand() runs it with the lift's config
    function liftCommand() {
      const target = state.target;
      const position = state.liftDeg;
      let volts;
      if (target > 0.0) {
        volts = Math.min(Math.max(kLiftKp * (target - position), -kLiftOutputLimit), kLiftOutputLimit) + kLiftGravityVolts;
      } else if (position > kLiftRestDeg) {
        volts = Math.min(Math.min(Math.max(kLiftKp * (target - position), -kLiftOutputLimit), kLiftOutputLimit), -0.0);
      } else {
        volts = 0.0;
      }
      return Math.min(Math.max(volts, -kLiftMaxDownVolts), kLiftMaxVolts);
    }

    // one millisecond of the lift's physics: the motors' volts against friction, back-EMF and gravity
    function liftPhysicsMs() {
      const m = kLiftModel;
      const dt = 0.001;
      const v = state.liftDegPerS;
      const push = state.liftVolts - m.kG;
      const moving = Math.abs(v) > 1e-6;
      if (!moving && Math.abs(push) <= m.kS) {
        // stuck: static friction holds it
        state.liftDegPerS = 0.0;
      } else {
        const friction = Math.sign(moving ? v : push) * m.kS;
        const next = v + ((push - friction - m.kV * v) / m.kA) * dt;
        // through zero, it stops for this step, and static friction decides the next
        state.liftDegPerS = moving && Math.sign(next) !== Math.sign(v) ? 0.0 : next;
      }
      state.liftDeg += state.liftDegPerS * dt;
      if (state.liftDeg <= 0.0) {
        state.liftDeg = 0.0;
        state.liftDegPerS = Math.max(0.0, state.liftDegPerS);
      } else if (state.liftDeg >= kLiftTopDeg) {
        state.liftDeg = kLiftTopDeg;
        state.liftDegPerS = Math.min(0.0, state.liftDegPerS);
      }
    }

    function liftStep(nowMs) {
      state.liftVolts = liftCommand();
      // settleTimeMs 0: settled the first step it's within tolerance of this command's target
      state.settled = Math.abs(state.liftDeg - state.target) <= kLiftToleranceDeg;
      state.settledGen = state.commandGen;
      state.lastLiftStepMs = nowMs;
    }

    // --- autoClaw (autonClawStep()) ---

    function endAutoClaw(why) {
      if (!state.autoClaw.on) return;
      state.autoClaw.on = false;
      state.autoClaw.grabMs = null;
      state.autoClaw.liftPending = false;
      auton.setSpeedLimit(12.0);
      log(`autoClaw off (${why})`);
    }

    function grabReady(aim) {
      return !state.clawClosed && state.autoClawArmed && state.level === 0 && liftDown() && aim.fires;
    }

    // macros.cpp's missedGrab(): driven in and backed out again with no grab, autoClaw gives up and a
    // liftOnGrab() waiting on it goes. Forward travel is summed along the heading here (the C++ reads
    // the vertical tracking wheel)
    function missedGrab() {
      const c = state.autoClaw;
      const t = world.truth;
      if (c.lastAt) {
        const a = t.headingDeg * L.kDegToRad;
        c.travelIn += (t.xIn - c.lastAt.xIn) * Math.sin(a) + (t.yIn - c.lastAt.yIn) * Math.cos(a);
      }
      c.lastAt = { xIn: t.xIn, yIn: t.yIn };
      c.maxIn = Math.max(c.maxIn, c.travelIn);
      if (c.maxIn < kAutoClawMissForwardIn || c.maxIn - c.travelIn < kAutoClawMissBackIn) return false;
      log(`autoClaw missed: in ${c.maxIn.toFixed(1)} in, back ${(c.maxIn - c.travelIn).toFixed(1)} in`);
      endAutoClaw('missed');
      liftOpenOnMiss('missed');
      return true;
    }

    // macros.cpp's closeOnPin(): autoClaw's grab
    function closeOnPin(nowMs) {
      setPiston(true, nowMs);
      state.autoClaw.grabMs = nowMs;
      state.autoClaw.liftPending = true;
      if (state.grabLift) state.grabLift.grabMs = nowMs;
      state.grabCheck = { pending: true, held: null, at: null };
    }

    function autoClawStep(nowMs) {
      if (!state.autoClaw.on) return;
      const mm = readClawSensor(nowMs);
      clawLoaded.set(pieceInClaw(mm), nowMs);
      if (clawLoaded.falseFor(kAutoClawClearMs, nowMs)) state.autoClawArmed = true;
      const aim = autoClawAim(mm, nowMs);
      if (state.autoClaw.grabMs === null && missedGrab()) return;
      if (state.autoClaw.grabMs === null && grabReady(aim)) {
        closeOnPin(nowMs);
        state.lastGrab = aim;
        log(`autoClaw grabbed (sensor ${mm} mm, ${(aim.approachMmPerMs * 1000 / 25.4).toFixed(1)} in/s, ` +
          `aimed at ${Math.round(aim.aimMm)} mm)`);
      }
      // macros.cpp's liftOffFloor(): the jaws shut on the pin before it leaves the floor, then up off it
      if (state.autoClaw.liftPending && state.autoClaw.grabMs !== null && nowMs - state.autoClaw.grabMs >= kGrabLiftDelayMs) {
        state.autoClaw.liftPending = false;
        if (state.clawClosed && state.level === 0 && state.target <= levelDeg(0) + kLiftToleranceDeg) {
          sendLift(kBottomClosedLiftDeg);
          log('grab lift');
        }
      }
      if (state.autoClaw.grabMs !== null && nowMs - state.autoClaw.grabMs >= kClawSpeedOffDelayMs) endAutoClaw('grabbed');
    }

    function cancelGrabLift(why) {
      if (!state.grabLift) return;
      state.grabLift = null;
      log(`liftOnGrab cancelled (${why})`);
    }

    // macros.cpp's liftOpenOnMiss(): a missed grab still lifts, the claw open
    function liftOpenOnMiss(why) {
      const g = state.grabLift;
      if (!g || g.lowering) return;
      state.grabLift = null;
      log(`liftOnGrab: missed (${why}), lift up open`);
      if (g.deg !== undefined) applyLiftDeg(g.goal, g.deg);
      else applyLiftLevel(g.goal, droppedLevel(g.level));
    }

    // macros.cpp's grabLiftStep(): once the jaws are shut, up to its level as soon as the robot has
    // driven clearIn from the grab (straight-line here, the vertical tracking wheel there)
    function grabLiftStep(nowMs) {
      const g = state.grabLift;
      if (!g) return;
      if (g.lowering && g.grabMs === null) g.grabMs = nowMs;
      if (g.grabMs === null) return;
      if (!state.clawClosed && !g.lowering) {
        cancelGrabLift('open');
        return;
      }
      if (nowMs - g.grabMs < kGrabLiftDelayMs) return;
      // driven clearIn back from the furthest it got either way, along the grab's heading (the C++
      // reads the vertical tracking wheel)
      if (!g.grabAt) {
        const a = world.truth.headingDeg * L.kDegToRad;
        g.grabAt = { xIn: world.truth.xIn, yIn: world.truth.yIn, fx: Math.sin(a), fy: Math.cos(a), min: 0, max: 0 };
      }
      const along = (world.truth.xIn - g.grabAt.xIn) * g.grabAt.fx + (world.truth.yIn - g.grabAt.yIn) * g.grabAt.fy;
      g.grabAt.min = Math.min(g.grabAt.min, along);
      g.grabAt.max = Math.max(g.grabAt.max, along);
      if (g.clearIn > 0 && !(g.grabAt.max - along >= g.clearIn || along - g.grabAt.min >= g.clearIn)) return;
      state.grabLift = null;
      log(`liftOnGrab: lift ${nowMs - g.grabMs} ms after the grab`);
      if (g.deg !== undefined) applyLiftDeg(g.goal, g.deg);
      else applyLiftLevel(g.goal, g.lowering ? g.level : droppedLevel(g.level));
    }

    // a level asked of a goal: its first (L1), or another goal, starts countScore()'s count again
    function noteLevelAsked(goal, level) {
      if (level !== 1 && state.levelDropGoal === goal) return;
      state.levelDrop = 0;
      state.levelDropGoal = goal;
    }

    // a level above L1 less the empty scores since (macros.cpp's droppedLevel())
    function droppedLevel(level) {
      if (level <= 1 || state.levelDrop === 0) return level;
      const dropped = Math.max(1, level - state.levelDrop);
      log(`level drop: L${level} asked, L${dropped}`);
      return dropped;
    }

    // macros.cpp's grabCheckStep(): once driven kGrabCheckIn from the grab, is the Pin still in the
    // claw (straight-line along the grab's heading here, the vertical tracking wheel there)
    function grabCheckStep() {
      const c = state.grabCheck;
      if (!c || !c.pending) return;
      if (!c.at) {
        const a = world.truth.headingDeg * L.kDegToRad;
        c.at = { xIn: world.truth.xIn, yIn: world.truth.yIn, fx: Math.sin(a), fy: Math.cos(a), min: 0, max: 0 };
      }
      const along = (world.truth.xIn - c.at.xIn) * c.at.fx + (world.truth.yIn - c.at.yIn) * c.at.fy;
      c.at.min = Math.min(c.at.min, along);
      c.at.max = Math.max(c.at.max, along);
      if (!(c.at.max - along >= kGrabCheckIn || along - c.at.min >= kGrabCheckIn)) return;
      // macros.cpp's kGrabHeldMs: the Pin has to stay in view that long to count as held
      const seen = state.clawClosed && pieceInClaw(clawSensorMm());
      const t = now();
      if (seen && c.seenSince == null) c.seenSince = t;
      if (seen && t - c.seenSince < kGrabHeldMs) return;
      c.pending = false;
      c.held = seen;
      log(`grab check: ${c.held ? 'held' : 'empty'}`);
      // macros.cpp: empty, the claw open again (a shut claw on nothing knocks the stack over), the lift up open
      if (!c.held && state.clawClosed) {
        endAutoClaw('empty');
        liftOpenOnMiss('empty');
        state.autoClaw.grabMs = null;
        state.autoClaw.liftPending = false;
        state.autoClawArmed = false;
        state.clawOpenedMs = now();
        state.clawOpenedAt = { xIn: world.truth.xIn, yIn: world.truth.yIn };
        setPiston(false, now());
        log('empty grab: claw open');
      }
    }

    // macros.cpp's applyLiftDeg(): the ladder on the goal's first level at or above deg (the top past
    // it), the lift to deg, which the score's dip then starts from
    function applyLiftDeg(goal, deg) {
      state.table = goal;
      const top = ladder().deg.length - 1;
      let entry = 1;
      while (entry < top && levelDeg(entry) < deg) ++entry;
      applyLiftLevel(goal, levelNumber(entry));
      state.customLiftDeg = deg;
      sendLift(deg);
      log(`lift to ${deg} deg (L${levelNumber()})`);
    }

    function applyLiftLevel(goal, level) {
      if (!LADDER[goal]) throw new Error(`setLiftLevel(): no goal "${goal}"`);
      state.customLiftDeg = null;
      state.table = goal;
      const t = ladder();
      const top = t.deg.length - 1;
      let entry = level <= 0 ? 0 : level - t.firstLevel + 1;
      entry = Math.min(Math.max(entry, level > 0 ? 1 : 0), top);
      if (levelNumber(entry) !== level) log(`setLiftLevel(): ${t.name} has no L${level}, so L${levelNumber(entry)}`);
      state.level = entry;
      // macros.cpp: at the bottom with the claw shut, it stops off the floor
      sendLift(entry === 0 && state.clawClosed ? kBottomClosedLiftDeg : levelDeg());
    }

    function setPiston(closed, nowMs) {
      if (closed !== state.clawClosed) state.clawMovedAtMs = nowMs;
      state.clawClosed = closed;
    }

    // every 10ms tick, after the world has moved
    function task(nowMs) {
      for (let i = 0; i < 10; ++i) liftPhysicsMs();
      if (nowMs - state.lastLiftStepMs >= kLiftPeriodMs) liftStep(nowMs);
      if (nowMs - state.lastClawPollMs >= kAutonClawPollMs) {
        state.lastClawPollMs = nowMs;
        autoClawStep(nowMs);
        grabLiftStep(nowMs);
        grabCheckStep();
      }
      if (state.clawClosed !== state.jawsClosed && nowMs - state.clawMovedAtMs >= kPistonMs) {
        if (state.clawClosed) jawsClose();
        else jawsOpen();
      }
      // a held Pin rides in the claw
      const p = held();
      if (p) {
        const f = clawFrame();
        p.xIn = f.xIn;
        p.yIn = f.yIn;
      }
    }
    robot.tasks.push(task);

    const m = {
      Goal,

      setClawClosed(closed) {
        cancelGrabLift('claw');
        if (state.clawClosed && !closed) {
          state.autoClawArmed = false;
          state.clawOpenedMs = now();
          state.clawOpenedAt = { xIn: world.truth.xIn, yIn: world.truth.yIn };
          clawLoaded.set(pieceInClaw(clawSensorMm()), now());
          state.autoClaw.grabMs = null;
          // macros.cpp: opening it at the bottom sends the lift down from where a grab holds it
          if (state.level === 0 && Math.abs(state.target - kBottomClosedLiftDeg) < 1.0) sendLift(levelDeg(0));
        }
        setPiston(closed, now());
        log(`setClawClosed(${closed})`);
      },

      clawClosed: () => state.clawClosed,

      /** setAutoClaw(on, grabMm): grabMm, if given, a fixed reading to grab at instead of the lead. */
      setAutoClaw(on, grabMm = null) {
        if (!on) {
          const missed = state.autoClaw.on && !(state.grabLift && state.grabLift.grabMs !== null);
          endAutoClaw('off');
          if (missed) liftOpenOnMiss('off');
          return;
        }
        // ahead of the return, so a call while it's on moves it, and one without goes back to the lead
        state.autoClaw.fixedMm = grabMm === null || grabMm === undefined ? null : Math.min(grabMm, kMaxGrabMm);
        if (state.autoClaw.on) return;
        state.autoClaw.on = true;
        state.autoClaw.grabMs = null;
        Object.assign(state.autoClaw, { travelIn: 0, maxIn: 0, lastAt: null });
        // armed at once if the claw opened kAutoClawClearMs or more ago and reads empty now, as
        // macros.cpp's: nothing watched the sensor while the mode was off
        const nowMs = now();
        const loaded = pieceInClaw(readClawSensor(nowMs));
        clawLoaded.set(loaded, nowMs);
        const at = state.clawOpenedAt;
        const away = !!at && Math.hypot(world.truth.xIn - at.xIn, world.truth.yIn - at.yIn) >= kAutoClawArmTravelIn;
        if (!state.clawClosed && (!loaded || away) && nowMs - state.clawOpenedMs >= kAutoClawClearMs) state.autoClawArmed = true;
        auton.setSpeedLimit(kClawSpeedVolts);
        log('autoClaw on');
      },

      autoClaw: () => state.autoClaw.on,

      /** lowerAfterBackOff(): down to the bottom once backed kScoreBackOffIn off the goal (macros.cpp's). */
      lowerAfterBackOff() {
        state.grabLift = { goal: 'alliance', level: 0, clearIn: kScoreBackOffIn, grabMs: null, grabAt: null, lowering: true };
        log('lowerAfterBackOff()');
      },

      /** liftOnGrab(goal, level, clearIn): the next grab's Pin up to the level, once clearIn from it. */
      liftOnGrab(goal, level, clearIn = 0) {
        if (!LADDER[goal]) throw new Error(`liftOnGrab(): no goal "${goal}"`);
        noteLevelAsked(goal, level);
        state.grabLift = { goal, level, clearIn: Math.max(0, clearIn), grabMs: null, grabAt: null };
        log(`liftOnGrab(${goal}, ${level}, ${clearIn})`);
      },

      /** liftOnGrabDeg(goal, deg, clearIn): liftOnGrab() to a height between levels (macros.cpp's). */
      liftOnGrabDeg(goal, deg, clearIn = 0) {
        if (!LADDER[goal]) throw new Error(`liftOnGrabDeg(): no goal "${goal}"`);
        if (!Number.isFinite(deg)) return;
        state.grabLift = { goal, level: 0, deg, clearIn: Math.max(0, clearIn), grabMs: null, grabAt: null };
        log(`liftOnGrabDeg(${goal}, ${deg}, ${clearIn})`);
      },

      setLiftLevel(goal, level) {
        cancelGrabLift('lift');
        noteLevelAsked(goal, level);
        applyLiftLevel(goal, droppedLevel(level));
      },

      /** grabNow(): the claw shut now if open, as autoClaw's grab (macros.cpp's). */
      grabNow() {
        if (state.clawClosed) return false;
        if (!state.autoClaw.on) {
          state.autoClaw.on = true;
          state.autoClaw.fixedMm = null;
          Object.assign(state.autoClaw, { travelIn: 0, maxIn: 0, lastAt: null });
        }
        closeOnPin(now());
        log('autoClaw forced: claw shut');
        return true;
      },

      /** countScore(): whether the coming score carries a Pin, by the grab's check (macros.cpp's). */
      countScore() {
        let carried = true;
        let by = 'unchecked';
        const c = state.grabCheck;
        if (!state.clawClosed) {
          carried = false;
          by = 'open';
        } else if (c && !c.pending) {
          carried = c.held;
          by = 'check';
        } else if (c && c.pending) {
          carried = pieceInClaw(clawSensorMm());
          by = 'sensor';
        }
        state.grabCheck = null;
        // on the goal the lift is set for
        noteLevelAsked(state.table, -1);
        if (!carried) state.levelDrop++;
        log(`score check: ${carried ? 'carried' : 'empty'} (${by}), level drop ${state.levelDrop}`);
        return carried;
      },

      /** liftLevel(): the level the last setLiftLevel() or liftOnGrab()'s lift picked, 0 the bottom. */
      liftLevel: () => levelNumber(),

      /**
       * macros.cpp's grabPreload(), which autonomous() runs ahead of the routine: the claw shut on
       * the preload, and kGrabLiftDelayMs later, at the bottom, up off the floor.
       */
      *grabPreload() {
        setPiston(true, now());
        state.grabCheck = null;
        state.levelDrop = 0;
        state.levelDropGoal = null;
        yield* auton.delay(kGrabLiftDelayMs);
        if (state.level === 0) sendLift(kBottomClosedLiftDeg);
        log('grabPreload()');
      },

      setLiftDeg(deg) {
        cancelGrabLift('lift');
        sendLift(deg);
      },

      liftScoreDeg() {
        if (state.level === 0) return levelDeg(0);
        const below = levelDeg(state.level - 1);
        const from = state.customLiftDeg !== null && state.customLiftDeg !== undefined ? state.customLiftDeg : levelDeg();
        return Math.max((from + below) / 2 - kScoreExtraDipDeg, below);
      },

      /** waitForLift(timeoutMs), with the background motions running meanwhile. */
      *waitForLift(timeoutMs) {
        const gen = state.commandGen;
        let stillAt = state.liftDeg;
        let stillSinceMs = now();
        return yield* auton.waitUntil(() => {
          if (state.settledGen === gen && gen === state.commandGen && state.settled) return true;
          if (!(Math.abs(state.liftDeg - stillAt) <= kLiftStillDeg)) {
            stillAt = state.liftDeg;
            stillSinceMs = now();
            return false;
          }
          return now() - stillSinceMs >= kLiftStillMs && Math.abs(state.target - state.liftDeg) <= kLiftStillReachDeg;
        }, timeoutMs);
      },

      // only R2's scores count, and update() never runs in autonomous
      scoreCount: () => 0,
      pinInClaw: () => pieceInClaw(clawSensorMm()),
      liftAtBottom: () => state.liftDeg <= 0.5,

      // --- for the page and the tests ---

      /** The lift, the claw and the goal and level: what the field draws by the robot. */
      /** liftPositionDeg(): where the lift is now (macros.cpp's). */
      liftPositionDeg() { return state.liftDeg; },

      status() {
        return {
          liftDeg: state.liftDeg, targetDeg: state.target, goal: ladder().name, level: levelNumber(),
          clawClosed: state.clawClosed, autoClaw: state.autoClaw.on,
          sensorMm: clawSensorMm(), claw: clawFrame(), lastGrab: state.lastGrab || null,
        };
      },

      pins: () => pins,

      /** The Pins the routine put on a Goal, in the order it did: { goal, level, liftLevel, offIn, atMs }. */
      scored: () => pins.filter((p) => p.state === 'scored' && p.byRoutine)
        .sort((a, b) => a.atMs - b.atMs)
        .map((p) => ({ goal: p.goal, level: p.level, liftLevel: p.liftLevel, offIn: p.offIn, atMs: p.atMs })),
    };
    robot.macros = m;
    return m;
  }

  return {
    create,
    Goal,
    LADDER,
    startingPins,
    kClawReachIn,
    kClawReachUpIn,
    kClawSensorForwardIn,
    kPieceDetectMm,
    kGrabMm,
    kClawLeadMs,
    kAutonClawPollMs,
    kClawSpeedVolts,
    kPistonMs,
  };
});
