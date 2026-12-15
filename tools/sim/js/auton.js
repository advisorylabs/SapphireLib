/*
 * SapphireLib simulator: auton.js
 *
 * The auton functions (include/sapphirelib/auton/auton.hpp, src/sapphirelib/auton/auton.cpp)
 * for a simulated robot, so a routine in routines.js reads like one in src/robot/autons.cpp.
 * create(robot) gives one robot's set. Anything that takes time is a generator: `yield*` it
 * where the C++ just calls it.
 *
 *   C++ (autons.cpp)                          simulator (routines.js)
 *   setPose(-48, -60, 0);                     a.setPose(-48, -60, 0);
 *   moveToPoint(-48, -24, {.maxVolts = 8});   yield* a.moveToPoint(-48, -24, { maxVolts: 8 });
 *   turnTo(180, clockwise);                   yield* a.turnTo(180, a.clockwise);
 *   runAsync([] { moveToPoint(0, 48); });     a.runAsync(function* () { yield* a.moveToPoint(0, 48); });
 *   waitUntilTraveled(12);                    yield* a.waitUntilTraveled(12);
 *   pros::delay(250);                         yield* a.delay(250);
 *
 * Background motions (runAsync()) take turns with the routine a tick at a time, inside the auton
 * calls the routine waits in: wait with these (a.delay(), a.waitUntil()), never a bare `yield`,
 * or the background motion stands still meanwhile.
 *
 * Plain script: window.SIM.auton in a browser, require('./auton.js') in Node.
 *
 * Team 96671H: Hitmen
 */
(function (factory) {
  if (typeof module === 'object' && module.exports) {
    module.exports = factory(require('./mcl.js'), require('./trajectory.js'));
  } else {
    const root = typeof self !== 'undefined' ? self : this;
    root.SIM = root.SIM || {};
    root.SIM.auton = factory(root.SIM.mcl, root.SIM.trajectory);
  }
})(function (L, T) {
  'use strict';

  const kLoopMs = 10;
  // how close counts as there, by default and when chaining (Options::exitError)
  const kExitIn = 1.0;
  const kChainExitIn = 3.0;
  const kExitDeg = 2.0;
  const kChainExitDeg = 5.0;
  // a sensor counts as facing a side within this many degrees of it
  const kFacingToleranceDeg = 45.0;
  // devices.cpp's auton::Settings::turnProfile, which create() takes unless told otherwise, so the
  // simulator's routines turn as the robot's do. { enabled: false } is the library's default
  const kRobotTurnProfile = { enabled: true, voltageBudget: 10.0, maxVelocityDegPerS: 360.0,
    maxAccelDegPerS2: 1500.0, maxDecelDegPerS2: 1500.0, feedforwardLeadS: 0.021 };

  /** auton.hpp's Options: { timeoutMs, maxVolts, chain, exitError, minVolts, reverse }, all optional. */
  function exitFor(options, error, chainError) {
    const exit = {
      errorThreshold: options.exitError > 0 ? options.exitError : (options.chain ? chainError : error),
      maxVolts: options.maxVolts === undefined ? 12.0 : options.maxVolts,
      chain: options.chain === true,
    };
    if (options.timeoutMs > 0) exit.timeoutMs = options.timeoutMs;
    return exit;
  }

  /** followPath()'s points as auton.hpp takes them, {{x, y}, ...}: [[x, y], ...] or [{ xIn, yIn }, ...]. */
  function waypoints(points) {
    return points.map((p) => (Array.isArray(p) ? { xIn: p[0], yIn: p[1] } : { xIn: p.xIn, yIn: p.yIn }));
  }

  /**
   * One robot's auton functions. `settings` is auton::Settings: { wallReset, turnProfile }
   * (WallResetConfig's fields, e.g. { cornerMarginIn: 18 }; TurnProfileConfig's, devices.cpp's
   * kRobotTurnProfile when left out).
   */
  function create(robot, settings = {}) {
    const dt = robot.drivetrain;
    const odometry = robot.odometry;
    const localizer = robot.localizer;
    const wallReset = L.wallResetConfig(settings.wallReset || {});
    const turnProfile = T.turnProfileConfig(settings.turnProfile === undefined ? kRobotTurnProfile : settings.turnProfile);
    // auton.cpp's turnTo(): a tank turns on the plan (Settings::turnProfile), a holonomic drive on its PID
    const turnOn = (headingDeg, exit, direction) => (dt.isTank
      ? dt.turnToHeading(headingDeg, exit, direction, turnProfile)
      : dt.turnToHeading(headingDeg, exit, direction));

    // runAsync()'s blocks, in order: the running one, and the ones waiting their turn
    let current = null;
    const waiting = [];
    let inBackground = false;
    // every motion takes the next number as it starts; the running block's first motion gets
    // blockFirst, so the waits never look at the motion before it
    let motionCount = 0;
    let blockFirst = 1;
    let start = { travelledIn: 0, turnedDeg: 0 };
    // the latest motion's trajectory, if it's one, and its number on trajectoryProgress()
    let plan = null;
    let planMotion = 0;
    // followTrajectory()'s plans, by the sections they're for
    const plans = new Map();
    // setSpeedLimit()'s, read as each motion starts
    let speedLimitVolts = 12.0;

    // a motion's top volts: its own, held to setSpeedLimit()'s
    const limitedVolts = (volts) => Math.min(volts, speedLimitVolts);
    // a motion's least volts (Options::minVolts), held to its top volts. Unset or negative is none
    const floorVolts = (volts, maxVolts) => (volts > 0.0 ? Math.min(volts, Math.max(maxVolts, 0.0)) : 0.0);

    // auton.cpp's directionFor(): Options::reverse as a tank's direction. A holonomic drive holds
    // its heading and slides any way, so it has none
    const directionFor = (options) => (options.reverse ? 'reverse' : 'automatic');

    // auton.cpp's holonomicOnly(): a holonomic-only call on a tank says so and does nothing
    function holonomicOnly(kind) {
      if (robot.log) robot.log('auton', `${kind}: needs a holonomic drivetrain`);
      return { reason: 'aborted', finalError: 0, elapsedMs: 0 };
    }

    // exitFor(), with the speed limit (not for a turn in place: speedLimited false), and
    // Options::minVolts held to it
    function limitedExit(options, error, chainError, speedLimited = true) {
      const exit = exitFor(options, error, chainError);
      if (speedLimited) exit.maxVolts = limitedVolts(exit.maxVolts);
      exit.minVolts = floorVolts(options.minVolts, exit.maxVolts);
      return exit;
    }

    const isMotionRunning = () => current !== null || waiting.length > 0;

    // one tick of the background motions, if there are any
    function stepBackground() {
      if (!current && waiting.length) {
        current = waiting.shift();
        blockFirst = motionCount + 1;
      }
      if (!current) return;
      inBackground = true;
      try {
        if (current.next().done) current = null;
      } finally {
        inBackground = false;
      }
    }

    // a motion getting ready: waits out the background motions if it isn't one of them
    function* begin() {
      if (!inBackground) {
        while (isMotionRunning()) {
          stepBackground();
          if (isMotionRunning()) yield;
        }
      }
      const snapshot = odometry.snapshot();
      start = { travelledIn: snapshot.travelledIn, turnedDeg: snapshot.turnedDeg };
      plan = null;
      motionCount++;
    }

    // waits, while background motions run, for done() once the running block's first motion has started
    function* waitWhileRunning(done) {
      if (inBackground || !isMotionRunning()) return false;
      for (;;) {
        stepBackground();
        if (motionCount >= blockFirst && done()) return true;
        if (!isMotionRunning()) return false;
        yield;
      }
    }

    // auton.cpp's fromRobot(): the sections from the robot's pose, or null to keep them as planned
    function fromRobot(sections, maxIn) {
      if (!sections.length || !sections[0].waypoints.length) return null;
      const first = sections[0].waypoints[0];
      const next = sections[0].waypoints.length > 1 ? sections[0].waypoints[1]
        : sections.length > 1 && sections[1].waypoints.length ? sections[1].waypoints[0] : null;
      if (!next || !Number.isFinite(first.headingDeg)) return null;
      const at = odometry.getPose();
      const dx = at.xIn - first.xIn;
      const dy = at.yIn - first.yIn;
      const offIn = Math.hypot(dx, dy);
      const legX = next.xIn - first.xIn;
      const legY = next.yIn - first.yIn;
      const legIn = Math.hypot(legX, legY);
      const alongIn = legIn > 0 ? (dx * legX + dy * legY) / legIn : 0;
      const turnedDeg = Math.abs(L.wrapDegrees180(at.headingDeg - first.headingDeg));
      if (offIn < 0.1 || offIn > maxIn || alongIn > 0.5 * legIn || turnedDeg > 30) return null;
      const all = sections.flatMap((s) => s.waypoints);
      // auton.cpp's: a straight leg stays straight, from the robot to its last point
      const last = all[all.length - 1];
      const cx = last.xIn - first.xIn;
      const cy = last.yIn - first.yIn;
      const chordIn = Math.hypot(cx, cy);
      const chordDeg = (Math.atan2(cx, cy) * 180) / Math.PI;
      const offLine = (h) => { const d = Math.abs(h - chordDeg) % 180; return Math.min(d, 180 - d); };
      // ... and one way along it: a run-in that backs out the way it came in isn't (SL000286)
      let lastT = 0;
      const straight = chordIn > 1 && all.every((w) => {
        const t = ((w.xIn - first.xIn) * cx + (w.yIn - first.yIn) * cy) / (chordIn * chordIn);
        const ok = Math.abs(((w.xIn - first.xIn) * cy - (w.yIn - first.yIn) * cx) / chordIn) <= 0.5 &&
          !(Number.isFinite(w.headingDeg) && offLine(w.headingDeg) > 3) && t >= lastT - 1e-6 && t <= 1 + 1e-6;
        lastT = t;
        return ok;
      });
      const nx = last.xIn - at.xIn;
      const ny = last.yIn - at.yIn;
      if (straight && Math.hypot(nx, ny) > 1) {
        const newDeg = (Math.atan2(nx, ny) * 180) / Math.PI;
        const moved = sections.map((s) => Object.assign({}, s, { waypoints: s.waypoints.map((w) => {
          const t = ((w.xIn - first.xIn) * cx + (w.yIn - first.yIn) * cy) / (chordIn * chordIn);
          const out = Object.assign({}, w, { xIn: at.xIn + nx * t, yIn: at.yIn + ny * t });
          if (Number.isFinite(w.headingDeg)) {
            const d = Math.abs(L.wrapDegrees180(w.headingDeg - chordDeg));
            out.headingDeg = d > 90 ? newDeg + 180 : newDeg;
          }
          return out;
        }) }));
        moved[0].waypoints[0] = { xIn: at.xIn, yIn: at.yIn, headingDeg: at.headingDeg };
        return moved;
      }
      // auton.cpp's: the offset fades out along the leg's points, none at its end
      let totalIn = 0;
      all.reduce((p, w) => { totalIn += Math.hypot(w.xIn - p.xIn, w.yIn - p.yIn); return w; }, first);
      let runIn = 0;
      let p = first;
      const moved = sections.map((s) => Object.assign({}, s, { waypoints: s.waypoints.map((w) => {
        runIn += Math.hypot(w.xIn - p.xIn, w.yIn - p.yIn);
        p = w;
        const keep = totalIn > 0 ? Math.max(0, 1 - runIn / totalIn) : 0;
        return Object.assign({}, w, { xIn: w.xIn + dx * keep, yIn: w.yIn + dy * keep });
      }) }));
      moved[0].waypoints[0] = { xIn: at.xIn, yIn: at.yIn, headingDeg: at.headingDeg };
      return moved;
    }

    function planFor(sections) {
      const models = dt.axisModels;
      const known = plans.get(sections);
      if (known && known.models === models) return known.result;
      const result = dt.isTank ? T.generateTankTrajectory(sections, models) : T.generateTrajectory(sections, models);
      plans.set(sections, { models, result });
      return result;
    }

    // the reset, and what auton.cpp's resetFacing() prints about it; each also goes in resets
    const resets = [];
    function resetFacing(facingDeg, kind) {
      const mounts = localizer.filter.sensors;
      let sensor = -1;
      let closest = kFacingToleranceDeg;
      mounts.forEach((m, i) => {
        const off = Math.abs(L.wrapDegrees180(m.facingDeg - facingDeg));
        if (off <= closest) {
          closest = off;
          sensor = i;
        }
      });
      const fix = sensor >= 0 ? localizer.resetFromWall(sensor, wallReset) : { ok: false, why: 'no distance sensor faces that way' };
      resets.push(Object.assign({ kind, tMs: robot.clock ? robot.clock() : 0 }, fix));
      if (robot.log) {
        robot.log('auton', fix.ok ? `${kind}: ${fix.axis} = ${fix.valueIn.toFixed(1)} (moved ${fix.shiftIn.toFixed(1)}in)`
          : `${kind}: skipped, ${fix.why}`);
      }
      return fix.ok;
    }

    const a = {
      clockwise: 'clockwise',
      counterclockwise: 'counterclockwise',

      setPose(xIn, yIn, headingDeg) {
        odometry.setPose({ xIn, yIn, headingDeg });
      },

      pose() {
        return odometry.getPose();
      },

      /** setSpeedLimit(volts): every motion from the next one on, but trajectories. 12 is none. */
      setSpeedLimit(volts) {
        if (Number.isNaN(volts)) return;
        speedLimitVolts = Math.min(Math.max(volts, 0.0), 12.0);
      },

      speedLimit: () => speedLimitVolts,

      *drive(inches, options = {}) {
        yield* begin();
        return yield* dt.driveDistance(inches, limitedExit(options, kExitIn, kChainExitIn));
      },

      /** turnTo(heading, options), or turnTo(heading, a.clockwise / a.counterclockwise, options). */
      *turnTo(headingDeg, direction = 'shortest', options = {}) {
        if (typeof direction === 'object') return yield* a.turnTo(headingDeg, 'shortest', direction);
        yield* begin();
        return yield* turnOn(headingDeg, limitedExit(options, kExitDeg, kChainExitDeg, false), direction);
      },

      *turnToPoint(xIn, yIn, options = {}) {
        yield* begin();
        const now = odometry.getPose();
        const bearingDeg = L.wrapDegrees360(Math.atan2(xIn - now.xIn, yIn - now.yIn) * 180.0 / Math.PI);
        return yield* turnOn(bearingDeg, limitedExit(options, kExitDeg, kChainExitDeg, false), 'shortest');
      },

      /** On a tank it faces the point as it drives; options.reverse backs onto it. */
      *moveToPoint(xIn, yIn, options = {}) {
        yield* begin();
        const exit = limitedExit(options, kExitIn, kChainExitIn);
        if (dt.isTank) return yield* dt.moveToPoint(xIn, yIn, exit, directionFor(options));
        return yield* dt.moveToPoint(xIn, yIn, exit);
      },

      *moveToPose(xIn, yIn, headingDeg, options = {}) {
        yield* begin();
        const exit = {
          positionErrorThresholdIn: options.exitError > 0 ? options.exitError
            : (options.chain ? kChainExitIn : kExitIn),
          headingErrorThresholdDeg: options.chain ? kChainExitDeg : kExitDeg,
          maxVolts: limitedVolts(options.maxVolts === undefined ? 12.0 : options.maxVolts),
          chain: options.chain === true,
        };
        exit.minVolts = floorVolts(options.minVolts, exit.maxVolts);
        if (options.timeoutMs > 0) exit.timeoutMs = options.timeoutMs;
        if (dt.isTank) return yield* dt.moveToPose(xIn, yIn, headingDeg, exit, directionFor(options));
        return yield* dt.moveToPose(xIn, yIn, headingDeg, exit);
      },

      /** Holonomic only. */
      *strafe(inches, options = {}) {
        if (dt.isTank) return holonomicOnly('strafe');
        yield* begin();
        const now = odometry.getPose();
        const headingRad = now.headingDeg * Math.PI / 180.0;
        return yield* dt.moveToPoint(now.xIn + inches * Math.cos(headingRad), now.yIn - inches * Math.sin(headingRad),
          limitedExit(options, kExitIn, kChainExitIn));
      },

      /** followPath(points, { timeoutMs, maxVolts, lookaheadIn, chain, minVolts }): PathOptions. */
      *followPath(points, options = {}) {
        yield* begin();
        const maxVolts = limitedVolts(options.maxVolts === undefined ? 8.0 : options.maxVolts);
        return yield* dt.followPath(waypoints(points), {
          lookaheadIn: options.lookaheadIn === undefined ? 10.0 : options.lookaheadIn,
          cruiseVoltage: maxVolts,
          timeoutMs: options.timeoutMs === undefined ? 10000 : options.timeoutMs,
          finalExit: { errorThreshold: options.chain ? kChainExitIn : kExitIn, maxVolts, chain: options.chain === true,
            minVolts: floorVolts(options.minVolts, maxVolts) },
        });
      },

      /** On a tank, the tank's plan (generateTankTrajectory()) and follower (RAMSETE or LTV). */
      *followTrajectory(sections, config = {}) {
        yield* begin();
        // auton.cpp's startFromRobotIn: planned again from the robot's pose when it's near the first point
        const moved = config.startFromRobotIn > 0 ? fromRobot(sections, config.startFromRobotIn) : null;
        const fresh = moved && (dt.isTank ? T.generateTankTrajectory(moved, dt.axisModels) : T.generateTrajectory(moved, dt.axisModels));
        const result = fresh && fresh.ok ? fresh : planFor(sections);
        if (!result.ok) return { reason: 'aborted', finalError: 0, elapsedMs: 0 };
        planMotion = dt.trajectoryProgress().motion + 1;
        plan = result;
        return yield* dt.followTrajectory(result.trajectory, config);
      },

      planTrajectory(sections) {
        return planFor(sections).ok;
      },

      /**
       * approach(x, y, config, refine): auton::approach(). Onto the target facing it, from the speed
       * the robot has (put it after a followTrajectory() that handed off with `until`); refine(pose,
       * target) may move the target every tick. Held to setSpeedLimit()'s volts as it starts.
       */
      *approach(xIn, yIn, config = {}, refine = null) {
        yield* begin();
        const limited = Object.assign({}, config, {
          maxVolts: limitedVolts(config.maxVolts === undefined ? 12.0 : config.maxVolts),
        });
        return yield* dt.approach({ xIn, yIn }, limited, refine);
      },

      /** runAsync(function* () { yield* a.moveToPoint(0, 48); }): its blocks run one after another. */
      runAsync(motions) {
        if (inBackground) throw new Error('runAsync() inside runAsync(): yield* the motions instead');
        waiting.push(motions());
      },

      isMotionRunning,

      *waitForMotion() {
        if (inBackground) return;
        while (isMotionRunning()) {
          stepBackground();
          if (isMotionRunning()) yield;
        }
      },

      cancelMotion() {
        waiting.length = 0;
        if (current) {
          current.return();
          current = null;
          dt.stop();
        }
      },

      *waitUntilTraveled(inches) {
        return yield* waitWhileRunning(() => odometry.snapshot().travelledIn - start.travelledIn >= inches);
      },

      *waitUntilTurned(degrees) {
        return yield* waitWhileRunning(() => odometry.snapshot().turnedDeg - start.turnedDeg >= degrees);
      },

      *waitUntilNear(xIn, yIn, radiusIn) {
        return yield* waitWhileRunning(() => {
          const now = odometry.getPose();
          return Math.hypot(xIn - now.xIn, yIn - now.yIn) <= radiusIn;
        });
      },

      *waitUntilWaypoint(waypoint) {
        return yield* waitWhileRunning(() => {
          if (!plan || waypoint >= plan.waypointIn.length) return false;
          const progress = dt.trajectoryProgress();
          return progress.motion === planMotion && progress.distanceIn >= plan.waypointIn[waypoint] - 1e-6;
        });
      },

      resetFront: () => resetFacing(0.0, 'resetFront'),
      resetBack: () => resetFacing(180.0, 'resetBack'),
      resetLeft: () => resetFacing(270.0, 'resetLeft'),
      resetRight: () => resetFacing(90.0, 'resetRight'),

      /** Every reset so far, for the page and the tests: { kind, tMs, ok, axis, valueIn, shiftIn, why }. */
      resets: () => resets,

      setMcl(on) {
        localizer.setCorrectionEnabled(on);
      },

      /** auton.cpp's setMclFromHere(): corrections on, the particles started over on odometry. */
      setMclFromHere() {
        localizer.restartHere();
        localizer.setCorrectionEnabled(true);
      },

      /** pros::delay(), with the background motions running meanwhile. */
      *delay(ms) {
        for (let t = 0; t < ms; t += kLoopMs) {
          stepBackground();
          yield;
        }
      },

      /** sapphirelib::waitUntil(done, timeoutMs), with the background motions running meanwhile. */
      *waitUntil(done, timeoutMs) {
        for (let t = 0; ; t += kLoopMs) {
          if (done()) return true;
          if (timeoutMs > 0 && t >= timeoutMs) return false;
          stepBackground();
          yield;
        }
      },
    };
    return a;
  }

  return { create, exitFor, waypoints, kRobotTurnProfile };
});
