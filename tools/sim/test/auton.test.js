// Tests for auton.js, the simulator's port of the auton functions (sapphirelib/auton/auton.hpp):
// what a routine in autons.cpp can count on, checked against the simulated robot. Run:
// node --test tools/sim/test/*.test.js
'use strict';

const test = require('node:test');
const assert = require('node:assert/strict');
const SIM = require('../js/sim.js');
const A = require('../js/auton.js');
const R = require('../js/robot.js');
const { TOUR_CHAIN } = require('../js/routines.js');

// Runs routine(a, sim) as an autonomous routine with the robot really at `start`, calling
// during(sim) before every tick, and returns the finished simulation
function run(start, routine, { during = () => {}, tweak = () => {}, settings = {} } = {}) {
  const options = SIM.defaultOptions();
  tweak(options);
  const sim = new SIM.Simulation(options);
  sim.runRoutine({ name: 'test', start, *run(robot) {
    yield* routine(A.create(robot, settings), sim);
  } });
  while (sim.program && sim.world.timeMs < 60000) {
    during(sim);
    sim.tick();
  }
  assert.ok(!sim.program, 'the routine finished');
  return sim;
}

const START = { xIn: 0, yIn: -40, headingDeg: 0 };

// The world is the robot's tank by default; strafe() and the trajectory calls are holonomic only
const HOLONOMIC = (o) => { o.world.drive = 'holonomic'; };

test('runAsync(): the routine carries on while the motion drives, and waitUntilTraveled() catches it on the way', () => {
  let caughtAtIn = null;
  let stillDriving = null;
  const sim = run(START, function* (a, s) {
    a.setPose(0, -40, 0);
    a.runAsync(function* () { yield* a.moveToPoint(0, 0); });
    assert.ok(a.isMotionRunning());
    assert.ok(yield* a.waitUntilTraveled(12));
    caughtAtIn = s.world.truth.yIn + 40;
    stillDriving = a.isMotionRunning();
    yield* a.waitForMotion();
    // nothing running: the waits say so instead of waiting forever
    assert.equal(yield* a.waitUntilTraveled(1), false);
  });
  assert.ok(caughtAtIn >= 11 && caughtAtIn < 14, `caught ${caughtAtIn.toFixed(2)}in in`);
  assert.ok(stillDriving, 'still driving when caught');
  assert.ok(Math.abs(sim.world.truth.yIn) < 1, `ended at y ${sim.world.truth.yIn.toFixed(2)}`);
});

test('cancelMotion() stops the running motion where it is, and skips the rest of its block', () => {
  let cancelledAtIn = null;
  const sim = run(START, function* (a, s) {
    a.setPose(0, -40, 0);
    a.runAsync(function* () {
      yield* a.moveToPoint(0, 20);
      yield* a.turnTo(90);
    });
    assert.ok(yield* a.waitUntilNear(0, -20, 1));
    cancelledAtIn = s.world.truth.yIn;
    a.cancelMotion();
    assert.ok(!a.isMotionRunning());
    yield* a.delay(1000);
  });
  assert.ok(Math.abs(cancelledAtIn + 20) < 2, `cancelled at y ${cancelledAtIn.toFixed(2)}`);
  // braked to a stop a few inches on, far short of y = 20, and never turned
  assert.ok(sim.world.truth.yIn < -8, `stopped at y ${sim.world.truth.yIn.toFixed(2)}`);
  assert.ok(Math.abs(sim.world.truth.headingDeg) < 5, `heading ${sim.world.truth.headingDeg.toFixed(1)}`);
});

test('a motion called while one runs in the background waits for it', () => {
  const order = [];
  run(START, function* (a, s) {
    a.setPose(0, -40, 0);
    a.runAsync(function* () {
      yield* a.moveToPoint(0, -16);
      order.push(['background', s.world.timeMs]);
    });
    yield* a.turnTo(90);
    order.push(['routine', s.world.timeMs]);
  });
  assert.deepEqual(order.map(([who]) => who), ['background', 'routine']);
});

test('chaining ends a motion still moving, and the next starts from speed', () => {
  const square = (chain) => function* (a) {
    a.setPose(0, -40, 0);
    yield* a.moveToPoint(0, -16, { chain });
    yield* a.moveToPoint(24, -16);
  };
  const stopped = run(START, square(false));
  const chained = run(START, square(true));
  assert.ok(chained.world.timeMs < stopped.world.timeMs - 150,
    `chained ${chained.world.timeMs}ms vs ${stopped.world.timeMs}ms`);
  // and still lands
  assert.ok(Math.hypot(chained.world.truth.xIn - 24, chained.world.truth.yIn + 16) < 1);
});

test('minVolts: a chained motion reaches its exit at that speed, and hands it to the next', () => {
  // on the holonomic drive: a tank's moveToPoint() scales its drive by how well it faces the
  // point, so it dips under minVolts while it steers in
  // the robot's speed just after the chained move ends, the least it drove with on the way in,
  // and the volts it left running for the next motion
  const square = (minVolts) => {
    let speedInPerS = null;
    let lowest = Infinity;
    let leftRunning = null;
    let first = false;
    const sim = run(START, function* (a, s) {
      a.setPose(0, -40, 0);
      first = true;
      yield* a.moveToPoint(0, -16, { chain: true, minVolts });
      first = false;
      leftRunning = Math.hypot(s.robot.drivetrain.applied.forward, s.robot.drivetrain.applied.strafe);
      const from = Object.assign({}, s.world.truth);
      const fromMs = s.world.timeMs;
      yield* a.delay(10);
      speedInPerS = Math.hypot(s.world.truth.xIn - from.xIn, s.world.truth.yIn - from.yIn) /
        ((s.world.timeMs - fromMs) / 1000);
      yield* a.moveToPoint(24, -16);
    }, { during: (s) => {
      // minVolts is the translation's: forward, and the little sideways that steers it in
      const v = s.robot.drivetrain.applied;
      if (first) lowest = Math.min(lowest, Math.hypot(v.forward, v.strafe));
    }, tweak: HOLONOMIC });
    return { sim, speedInPerS, lowest, leftRunning };
  };
  const bare = square(0);
  const kept = square(8);
  assert.ok(kept.lowest >= 8 - 1e-9, `drove in at ${kept.lowest.toFixed(2)}V`);
  assert.ok(kept.leftRunning >= 8 - 1e-9, `left ${kept.leftRunning.toFixed(2)}V running`);
  assert.ok(bare.leftRunning < 8, `without it, the PID had slowed to ${bare.leftRunning.toFixed(2)}V`);
  assert.ok(kept.speedInPerS > bare.speedInPerS + 5,
    `${kept.speedInPerS.toFixed(1)} in/s with it vs ${bare.speedInPerS.toFixed(1)} without`);
  // and the next motion still lands
  assert.ok(Math.hypot(kept.sim.world.truth.xIn - 24, kept.sim.world.truth.yIn + 16) < 1);
});

test('minVolts is held to maxVolts and the speed limit, and an unchained motion still settles', () => {
  let worst = 0;
  const sim = run(START, function* (a) {
    a.setPose(0, -40, 0);
    a.setSpeedLimit(5);
    yield* a.moveToPoint(0, -20, { minVolts: 8, timeoutMs: 8000 });
    a.setSpeedLimit(12);
    // a turn isn't speed limited (see setSpeedLimit()), but its own maxVolts holds it
    yield* a.turnTo(90, { maxVolts: 5, minVolts: 8 });
  }, { during: (s) => {
    const v = s.robot.drivetrain.applied;
    worst = Math.max(worst, Math.abs(v.forward) + Math.abs(v.strafe) + Math.abs(v.turn));
  } });
  assert.ok(worst <= 5 + 1e-9, `a wheel got ${worst.toFixed(2)}V`);
  // overshot at speed, then the PID brought it back
  assert.ok(Math.hypot(sim.world.truth.xIn, sim.world.truth.yIn + 20) < 1,
    `ended at (${sim.world.truth.xIn.toFixed(2)}, ${sim.world.truth.yIn.toFixed(2)})`);
  assert.ok(Math.abs(sim.world.truth.headingDeg - 90) < 3, `heading ${sim.world.truth.headingDeg.toFixed(1)}`);
});

test('minVolts on turnTo() and drive(): each pushes with at least it until there', () => {
  // the PID's turn: a planned one holds minVolts back to the plan's end (see the planned turns)
  const lowest = { turn: Infinity, forward: Infinity };
  let leg = null;
  const sim = run(START, function* (a) {
    a.setPose(0, -40, 0);
    leg = 'turn';
    yield* a.turnTo(90, { chain: true, minVolts: 6 });
    leg = 'forward';
    yield* a.drive(20, { chain: true, minVolts: 6 });
    leg = null;
    yield* a.drive(0);
  }, { during: (s) => {
    const v = s.robot.drivetrain.applied;
    if (leg === 'turn') lowest.turn = Math.min(lowest.turn, Math.abs(v.turn));
    if (leg === 'forward') lowest.forward = Math.min(lowest.forward, v.forward);
  }, settings: { turnProfile: { enabled: false } } });
  assert.ok(lowest.turn >= 6 - 1e-9, `turned at ${lowest.turn.toFixed(2)}V`);
  assert.ok(lowest.forward >= 6 - 1e-9, `drove at ${lowest.forward.toFixed(2)}V`);
  assert.ok(sim.world.truth.xIn > 15, `drove on to x ${sim.world.truth.xIn.toFixed(2)}`);
});

test('turnTo() goes the way it\'s told', () => {
  const turn = (direction) => run(START, function* (a) {
    a.setPose(0, -40, 0);
    if (direction) yield* a.turnTo(270, direction);
    else yield* a.turnTo(270);
  }).world.truth.headingDeg;
  // the world's heading isn't wrapped: left is -90, right all the way round is +270
  assert.ok(Math.abs(turn(null) + 90) < 3, `the short way: ${turn(null)}`);
  assert.ok(Math.abs(turn('clockwise') - 270) < 3, `clockwise: ${turn('clockwise')}`);
  assert.ok(Math.abs(turn('counterclockwise') + 90) < 3, 'counterclockwise is already the short way');
});

test('maxVolts caps every wheel, and the move still lands', () => {
  let worst = 0;
  const sim = run(START, function* (a) {
    a.setPose(0, -40, 0);
    // slower, so longer than the 3s default to get there
    yield* a.moveToPoint(12, -10, { maxVolts: 4, timeoutMs: 8000 });
  }, { during: (s) => {
    const v = s.robot.drivetrain.applied;
    worst = Math.max(worst, Math.abs(v.forward) + Math.abs(v.strafe) + Math.abs(v.turn));
  } });
  assert.ok(worst <= 4 + 1e-9, `a wheel got ${worst.toFixed(2)}V`);
  assert.ok(worst > 3.5, 'and it used what it had');
  assert.ok(Math.hypot(sim.world.truth.xIn - 12, sim.world.truth.yIn + 10) < 1);
});

test('setSpeedLimit() caps the motions after it, below their own maxVolts, until it\'s lifted', () => {
  const worst = [0, 0];
  let leg = 0;
  const sim = run(START, function* (a) {
    a.setPose(0, -40, 0);
    a.setSpeedLimit(4);
    assert.equal(a.speedLimit(), 4);
    yield* a.moveToPose(12, -10, 0, { maxVolts: 8, timeoutMs: 8000 });
    a.setSpeedLimit(12);
    leg = 1;
    yield* a.moveToPoint(0, -40);
  }, { during: (s) => {
    const v = s.robot.drivetrain.applied;
    worst[leg] = Math.max(worst[leg], Math.abs(v.forward) + Math.abs(v.strafe) + Math.abs(v.turn));
  } });
  assert.ok(worst[0] <= 4 + 1e-9, `a wheel got ${worst[0].toFixed(2)}V under the limit`);
  assert.ok(worst[1] > 6, `and ${worst[1].toFixed(2)}V once it was lifted`);
  assert.ok(Math.hypot(sim.world.truth.xIn, sim.world.truth.yIn + 40) < 1);
});

test('setSpeedLimit() leaves turns in place alone: autoClaw\'s 5V had a loader turn taking its time', () => {
  const worst = [0, 0];
  let leg = 0;
  run(START, function* (a) {
    a.setPose(0, -40, 0);
    a.setSpeedLimit(5);
    yield* a.turnTo(175);
    leg = 1;
    yield* a.moveToPoint(0, -50);
    a.setSpeedLimit(12);
  }, { during: (s) => {
    const v = s.robot.drivetrain.applied;
    worst[leg] = Math.max(worst[leg], Math.abs(v.forward) + Math.abs(v.strafe) + Math.abs(v.turn));
  } });
  assert.ok(worst[0] > 8, `the turn got ${worst[0].toFixed(2)}V`);
  assert.ok(worst[1] <= 5 + 1e-9, `and the drive after it ${worst[1].toFixed(2)}V`);
});

test('drive() and strafe() go straight, robot-relative', () => {
  const sim = run({ xIn: 0, yIn: -40, headingDeg: 90 }, function* (a) {
    a.setPose(0, -40, 90);
    yield* a.drive(24);   // facing +x
    yield* a.strafe(-12); // to its left: +y
  }, { tweak: HOLONOMIC });
  assert.ok(Math.abs(sim.world.truth.xIn - 24) < 1, `x ${sim.world.truth.xIn.toFixed(2)}`);
  assert.ok(Math.abs(sim.world.truth.yIn + 28) < 1, `y ${sim.world.truth.yIn.toFixed(2)}`);
});

test('a wall reset puts odometry back on the wall the sensor sees', () => {
  // really 12in off the near wall, but told 3in further up the field
  const truth = { xIn: 0, yIn: -51.25, headingDeg: 0 };
  let before = null;
  let after = null;
  let ok = null;
  run(truth, function* (a) {
    a.setPose(0, -48.25, 0);
    yield* a.delay(100); // the sensors' first readings
    before = a.pose().yIn;
    ok = a.resetBack();
    after = a.pose().yIn;
  }, { tweak: (o) => { o.correctOdometry = false; } });
  assert.ok(ok, 'reset');
  assert.ok(Math.abs(before + 48.25) < 0.2);
  assert.ok(Math.abs(after - truth.yIn) < 0.5, `after the reset, y ${after.toFixed(2)}`);

  // near a corner, with Override's margin: skipped, nothing moved
  const corner = { xIn: 60, yIn: -51.25, headingDeg: 0 };
  run(corner, function* (a) {
    a.setPose(60, -48.25, 0);
    yield* a.delay(100);
    assert.equal(a.resetBack(), false);
    assert.ok(Math.abs(a.pose().yIn + 48.25) < 0.2);
  }, { tweak: (o) => { o.correctOdometry = false; }, settings: { wallReset: { cornerMarginIn: 18 } } });
});

test('waitUntilWaypoint() catches a background trajectory at its point, without it stopping', () => {
  // the Trajectory tour's point 4 is the stop facing the far wall, at (30, 24)
  let at = null;
  run(TOUR_CHAIN[0].waypoints[0], function* (a, s) {
    a.setPose(-48, -60, 0);
    a.runAsync(function* () { yield* a.followTrajectory(TOUR_CHAIN); });
    assert.ok(yield* a.waitUntilWaypoint(1));
    assert.ok(yield* a.waitUntilWaypoint(4));
    at = Object.assign({}, s.world.truth);
    assert.ok(a.isMotionRunning(), 'still driving the rest of it');
    yield* a.waitForMotion();
    // a point the path doesn't have
    a.runAsync(function* () { yield* a.followTrajectory(TOUR_CHAIN); });
    assert.equal(yield* a.waitUntilWaypoint(99), false);
  }, { tweak: HOLONOMIC });
  assert.ok(Math.hypot(at.xIn - 30, at.yIn - 24) < 3, `at (${at.xIn.toFixed(1)}, ${at.yIn.toFixed(1)})`);
});

// --- the tank (tank_drivetrain.cpp), the robot's drive since 2026-11-21 ---

// how far a heading is from another, either way round, in degrees
const headingOff = (headingDeg, wantDeg) => Math.abs(((headingDeg - wantDeg) % 360 + 540) % 360 - 180);

test('on a tank, moveToPoint() turns onto a point beside it instead of circling it, and reverse backs onto one', () => {
  let beside = null;
  let backed = null;
  run(START, function* (a, s) {
    a.setPose(0, -40, 0);
    // 24in straight out to the right: driven at full while turning, it circled the point and
    // arrived facing 155 degrees
    yield* a.moveToPoint(24, -40);
    beside = Object.assign({}, s.world.truth);
    // 12in straight behind it, as it now faces: backed onto, not turned round to
    yield* a.moveToPoint(24, -52, { reverse: true });
    backed = Object.assign({}, s.world.truth);
  });
  assert.ok(Math.hypot(beside.xIn - 24, beside.yIn + 40) < 1, `at (${beside.xIn.toFixed(2)}, ${beside.yIn.toFixed(2)})`);
  // no promise about the end heading, but near the way it drove: the bearing to a point swings
  // in the last inch, so not exactly
  assert.ok(headingOff(beside.headingDeg, 90) < 25, `facing ${beside.headingDeg.toFixed(1)}`);
  assert.ok(Math.hypot(backed.xIn - 24, backed.yIn + 52) < 1, `at (${backed.xIn.toFixed(2)}, ${backed.yIn.toFixed(2)})`);
  // its back toward -y: its front still up the field
  assert.ok(headingOff(backed.headingDeg, 0) < 25, `facing ${backed.headingDeg.toFixed(1)}`);
});

test('on a tank, moveToPoint() drives the last inches straight on instead of steering after the point', () => {
  // half an inch to the side, 24in out. Steering after the point's bearing to the end, the robot
  // spun at full turn as it passed it (SL000120-123: 12V of turn in the settle, 200 deg/s into the
  // next motion)
  let worstTurnV = 0;
  let headingAtHoldDeg = null;
  const sim = run(START, function* (a) {
    a.setPose(0, -40, 0);
    yield* a.moveToPoint(0.5, -16);
  }, {
    during: (s) => {
      const t = s.world.truth;
      const distanceIn = Math.hypot(0.5 - t.xIn, -16 - t.yIn);
      if (distanceIn > 3) return;
      if (headingAtHoldDeg === null) headingAtHoldDeg = t.headingDeg;
      worstTurnV = Math.max(worstTurnV, Math.abs(s.robot.drivetrain.applied.turn));
    },
  });
  const t = sim.world.truth;
  assert.ok(Math.hypot(t.xIn - 0.5, t.yIn + 16) < 1, `at (${t.xIn.toFixed(2)}, ${t.yIn.toFixed(2)})`);
  assert.ok(worstTurnV < 1.5, `${worstTurnV.toFixed(2)}V of turn in the last 3in`);
  assert.ok(headingOff(t.headingDeg, headingAtHoldDeg) < 1, `turned ${headingOff(t.headingDeg, headingAtHoldDeg).toFixed(2)} degrees in the last 3in`);
});

test('holdsHeadingAtPoint() matches boomerang_math_test.cpp', () => {
  const { holdsHeadingAtPoint, kPointHoldRadiusIn } = R;
  assert.equal(kPointHoldRadiusIn, 6.0);
  // within the radius, 2 degrees off at 5in: straight on passes 0.17in from it
  assert.equal(holdsHeadingAtPoint(false, 5.0, 2.0, 1.0), true);
  // too far out yet
  assert.equal(holdsHeadingAtPoint(false, 6.5, 0.0, 1.0), false);
  // aimed to pass 0.87in off (10 degrees at 5in): more than half the threshold, so it steers on
  assert.equal(holdsHeadingAtPoint(false, 5.0, 10.0, 1.0), false);
  // a 3in threshold (chaining) takes 1.5in of that
  assert.equal(holdsHeadingAtPoint(false, 5.0, 10.0, 3.0), true);
  // the point behind the end it leads with (a forced direction): never straight on to it
  assert.equal(holdsHeadingAtPoint(false, 4.0, 179.0, 1.0), false);
  // once holding, until twice the radius
  assert.equal(holdsHeadingAtPoint(true, 11.9, 60.0, 1.0), true);
  assert.equal(holdsHeadingAtPoint(true, 12.1, 0.0, 1.0), false);
});

test('on a tank, turnTo() pushes on into its threshold, and ends nearer than the threshold', () => {
  // the push floor cut at the 2 degree threshold, the tank stopped 1.2 to 1.8 degrees short
  // (SL000120-123), and this ladder (autons.cpp's tuningTest()) up to 1.54; it pushes on to 1
  // degree now (push_floor.hpp's kTurnFloorReach). On the tank's measured turn, which Auto-Tune
  // designs devices.cpp's turn gains from. The PID's turn: a planned one arrives on its own
  const ends = [];
  run(START, function* (a, s) {
    a.setPose(0, -40, 0);
    for (const heading of [90, 135, 150, 160, 165, 0]) {
      const result = yield* a.turnTo(heading);
      ends.push({ heading, reason: result.reason, offDeg: headingOff(s.robot.imu.getHeadingDeg(), heading) });
    }
  }, { tweak: (o) => { o.world.models.turn = { kS: 1.207, kV: 0.01855, kA: 0.00271 }; },
    settings: { turnProfile: { enabled: false } } });
  for (const e of ends) {
    assert.equal(e.reason, 'settled', `turnTo(${e.heading})`);
    assert.ok(e.offDeg <= 0.75, `turnTo(${e.heading}) ended ${e.offDeg.toFixed(2)} degrees off`);
  }
});

test('on a tank, moveToPose() curves into the pose', () => {
  const sim = run(START, function* (a) {
    a.setPose(0, -40, 0);
    yield* a.moveToPose(24, -10, 90);
  });
  const t = sim.world.truth;
  assert.ok(Math.hypot(t.xIn - 24, t.yIn + 10) < 1, `at (${t.xIn.toFixed(2)}, ${t.yIn.toFixed(2)})`);
  assert.ok(headingOff(t.headingDeg, 90) < 3, `facing ${t.headingDeg.toFixed(1)}`);
});

test('on a tank, drive() turns back onto its heading after a knock', () => {
  // knocked spinning right 0.3s in: the heading correction must turn it back left, not on round
  // (tank_drivetrain.cpp had that sign backward until 2026-11-22)
  let knocked = 0;
  const sim = run(START, function* (a) {
    a.setPose(0, -40, 0);
    yield* a.drive(48);
  }, {
    during: (s) => {
      if (s.world.timeMs === 300) s.world.plants.turn.v = 120;
      knocked = Math.max(knocked, headingOff(s.world.truth.headingDeg, 0));
    },
  });
  assert.ok(knocked > 5, `knocked ${knocked.toFixed(1)} degrees`);
  assert.ok(headingOff(sim.world.truth.headingDeg, 0) < 1.5, `ended facing ${sim.world.truth.headingDeg.toFixed(2)}`);
});

test('on a tank, drive() measures by the tracking wheels, and a setPose() part way leaves its end where it was', () => {
  // the drive encoders also count the gears' backlash, which the PID chased at the stop
  // (SL000133-136), so it goes by odometry's raw pose (tank_drivetrain.cpp's RawTravel). A
  // setPose() 0.5s in, into a frame turned 90 degrees, keeps what it had driven
  let result = null;
  let moved = false;
  const sim = run(START, function* (a) {
    a.setPose(0, -40, 0);
    result = yield* a.drive(36);
  }, {
    during: (s) => {
      if (s.world.timeMs === 500) {
        moved = s.world.truth.yIn > -36;
        s.robot.odometry.setPose({ xIn: 50, yIn: 50, headingDeg: 90 });
      }
    },
  });
  assert.ok(moved, 'it was under way when the pose was set');
  assert.equal(result.reason, 'settled');
  const drovenIn = sim.world.truth.yIn + 40;
  assert.ok(Math.abs(drovenIn - 36) < 1.5, `drove ${drovenIn.toFixed(2)}in`);
  assert.ok(Math.abs(sim.world.truth.xIn) < 1.5, `ended ${sim.world.truth.xIn.toFixed(2)}in to the side`);
});

test('on a tank, strafe() says so and leaves the robot where it is', () => {
  const results = {};
  const sim = run(START, function* (a) {
    a.setPose(0, -40, 0);
    results.strafe = yield* a.strafe(12);
  });
  assert.equal(results.strafe.reason, 'aborted');
  assert.ok(Math.hypot(sim.world.truth.xIn, sim.world.truth.yIn + 40) < 0.01, 'never moved');
  const said = sim.robot.events.map((e) => e.text);
  assert.ok(said.includes('strafe: needs a holonomic drivetrain'), JSON.stringify(said));
});

test('on a tank, followTrajectory() drives out and backs home, and waitUntilWaypoint() catches the stop', () => {
  // out 24in with a stop, then back to the start: the second section backs up, since its point is
  // behind the robot where it stops (autons.cpp's trajectoryExample())
  const chain = [
    { waypoints: [{ xIn: 0, yIn: -40, headingDeg: 0 }, { xIn: 0, yIn: -28 }, { xIn: 0, yIn: -16 }], stopAtEnd: true },
    { waypoints: [{ xIn: 0, yIn: -40 }] },
  ];
  let atStop = null;
  let result = null;
  const sim = run(START, function* (a, s) {
    a.setPose(0, -40, 0);
    assert.ok(a.planTrajectory(chain));
    a.runAsync(function* () { result = yield* a.followTrajectory(chain); });
    assert.ok(yield* a.waitUntilWaypoint(2));
    atStop = s.world.truth.yIn;
    yield* a.waitForMotion();
  });
  assert.equal(result.reason, 'settled');
  assert.ok(Math.abs(atStop + 16) < 2.5, `the stop caught at y ${atStop.toFixed(2)}`);
  const t = sim.world.truth;
  assert.ok(Math.hypot(t.xIn, t.yIn + 40) < 1.5, `ended at (${t.xIn.toFixed(2)}, ${t.yIn.toFixed(2)})`);
  // backed up the whole way home: still facing out
  assert.ok(headingOff(t.headingDeg, 0) < 3, `ended facing ${t.headingDeg.toFixed(1)}`);
});

test('startFromRobotIn: a leg starting 2in beside the robot is planned from the robot', () => {
  // the robot stands 2in to the right of the leg's first point (as after a chained back-up)
  const chain = [{ waypoints: [{ xIn: 0, yIn: -40, headingDeg: 0 }, { xIn: 0, yIn: -10, headingDeg: 0 }] }];
  const drive = (config) => {
    let worstHeading = 0;
    let firstX = null;
    const sim = run(START, function* (a, s) {
      s.robot.drivetrain.setTrajectoryObserver({ onTrajectoryStart(t) { if (firstX === null) firstX = t.samples[0].xIn; },
        onTrackingTick() {} });
      a.setPose(2, -40, 0);
      yield* a.followTrajectory(chain, config);
    }, { during: (s) => { worstHeading = Math.max(worstHeading, headingOff(s.world.truth.headingDeg, 0)); } });
    return { worstHeading, firstX, end: sim.world.truth };
  };
  const planned = drive({});
  const fromRobot = drive({ startFromRobotIn: 6 });
  assert.ok(Math.abs(fromRobot.firstX - 2) < 0.05, `starts under the robot: x ${fromRobot.firstX}`);
  // straight from the robot to the point (3.8 deg off the old line), not swinging back onto it
  assert.ok(fromRobot.worstHeading < 4.5 && planned.worstHeading > 0,
    `heading within the robot-to-point line: ${fromRobot.worstHeading.toFixed(1)} deg`);
  assert.ok(Math.hypot(fromRobot.end.xIn, fromRobot.end.yIn + 10) < 1.5, 'ends on the leg\'s last point');
  // too far off: kept as planned
  const far = drive({ startFromRobotIn: 1 });
  assert.ok(Math.abs(far.firstX) < 0.05, 'kept as planned past the cap');
});

test('startFromRobotIn: a straight leg stays straight from the robot, no swing back at its end (SL000283)', () => {
  // 2.5in beside a straight 30in leg, facing along it: the plan runs robot -> last point
  const leg = [{ waypoints: [{ xIn: 0, yIn: -40, headingDeg: 0 }, { xIn: 0, yIn: -25 }, { xIn: 0, yIn: -10, headingDeg: 0 }] }];
  let samples = null;
  run(START, function* (a, s) {
    s.robot.drivetrain.setTrajectoryObserver({ onTrajectoryStart(t) { if (!samples) samples = t.samples; }, onTrackingTick() {} });
    a.setPose(2.5, -40, 0);
    yield* a.followTrajectory(leg, { startFromRobotIn: 6 });
  });
  const chordDeg = (Math.atan2(-2.5, 30) * 180) / Math.PI;
  const endDeg = samples[samples.length - 1].headingDeg;
  assert.ok(headingOff(endDeg, chordDeg) < 0.5, `ends along robot -> point: ${endDeg.toFixed(2)} vs ${chordDeg.toFixed(2)}`);
  // from the robot's heading onto the line, then on it: its second half straight, no bend back
  const late = samples.filter((p) => p.yIn > -25);
  assert.ok(late.every((p) => headingOff(p.headingDeg, chordDeg) < 1),
    `straight: worst ${Math.max(...late.map((p) => headingOff(p.headingDeg, chordDeg))).toFixed(2)} deg off`);
});

test('startFromRobotIn: a run-in that backs out the way it came isn\'t taken as straight (SL000286)', () => {
  // in to y -10 and back out to y -30 on one line, the robot 2in beside its start: the plan still
  // goes in to the far end first (not straight at the back-out's end, behind the robot)
  const leg = [
    { waypoints: [{ xIn: 0, yIn: -40, headingDeg: 0 }, { xIn: 0, yIn: -10, headingDeg: 0 }], stopAtEnd: true, direction: 'forward' },
    { waypoints: [{ xIn: 0, yIn: -30, headingDeg: 0 }], direction: 'reverse' },
  ];
  let samples = null;
  run(START, function* (a, s) {
    s.robot.drivetrain.setTrajectoryObserver({ onTrajectoryStart(t) { if (!samples) samples = t.samples; }, onTrackingTick() {} });
    a.setPose(2, -40, 0);
    yield* a.followTrajectory(leg, { startFromRobotIn: 6 });
  });
  const furthest = Math.max(...samples.map((p) => p.yIn));
  assert.ok(furthest > -11, `goes in to the far end: y ${furthest.toFixed(2)}`);
  // on the way in (the back-out's samples report their travel, 180)
  const inward = samples.slice(0, samples.findIndex((p) => p.yIn === furthest) + 1);
  const worst = Math.max(...inward.map((p) => headingOff(p.headingDeg, 0)));
  assert.ok(worst < 10, `heads in, no swing: worst ${worst.toFixed(1)} deg`);
});

// --- turns on a plan (auton::Settings::turnProfile, devices.cpp's by default here) ---

// turns from 0 with the robot's turn model in the world, timing each: [{ ms, past, reason }]
function timeTurns(turnProfile, targets) {
  const out = [];
  let target = null;
  let past = 0;
  run(START, function* (a, s) {
    a.setPose(0, -40, 0);
    for (const t of targets) {
      target = t;
      past = 0;
      const t0 = s.world.timeMs;
      const r = yield* a.turnTo(t.deg, t.options || {});
      out.push({ ms: s.world.timeMs - t0, past, reason: r.reason, error: r.finalError });
    }
  }, {
    settings: { turnProfile },
    tweak: (o) => { o.world.models = Object.assign({}, o.world.models, { turn: { kS: 1.207, kV: 0.01855, kA: 0.00271 } }); },
    during: (s) => {
      if (!target) return;
      // past the target, the way the turn went
      const left = ((target.deg - s.world.truth.headingDeg + 540) % 360) - 180;
      past = Math.max(past, target.way * -left);
    },
  });
  return out;
}

test('turns on a plan settle sooner than on the PID, hardly past the target', () => {
  const targets = [{ deg: 90, way: 1 }, { deg: 0, way: -1 }, { deg: 175, way: 1 }, { deg: 0, way: -1 },
    { deg: 45, way: 1 }];
  const pid = timeTurns({ enabled: false }, targets);
  const planned = timeTurns(undefined, targets);
  planned.forEach((p, k) => {
    assert.equal(p.reason, 'settled', `turn ${k}`);
    assert.ok(p.ms < pid[k].ms, `turn ${k}: ${p.ms}ms planned vs ${pid[k].ms}ms on the PID`);
    assert.ok(p.past < 1.5, `turn ${k} went ${p.past.toFixed(2)} deg past`);
    // and ends where the push floor would have taken it: within half the threshold
    assert.ok(p.error <= 1.0, `turn ${k} ended ${p.error.toFixed(2)} deg off`);
  });
  const total = (list) => list.reduce((sum, p) => sum + p.ms, 0);
  assert.ok(total(planned) < 0.92 * total(pid), `${total(planned)}ms planned vs ${total(pid)}ms`);
});

test('a planned turn of about 180 degrees knocked the other way stays on its plan', () => {
  // a 178 degree turn right, knocked spinning left just after it starts: its error crosses +-180
  // on the way, which unwrapped read as 355 degrees off the plan and took 2s (a chained turn left
  // it turning the wrong way in a routine)
  let t0 = null;
  let result = null;
  let ms = 0;
  run(START, function* (a, s) {
    a.setPose(0, -40, 0);
    t0 = s.world.timeMs;
    result = yield* a.turnTo(178);
    ms = s.world.timeMs - t0;
  }, {
    tweak: (o) => { o.world.models = Object.assign({}, o.world.models, { turn: { kS: 1.207, kV: 0.01855, kA: 0.00271 } }); },
    during: (s) => { if (t0 !== null && s.world.timeMs === t0 + 20) s.world.plants.turn.v = -150; },
  });
  assert.equal(result.reason, 'settled');
  assert.ok(ms < 1100, `${ms}ms (870 planned and wrapped; 1310 unwrapped)`);
  assert.ok(result.finalError <= 1.0, `ended ${result.finalError.toFixed(2)} deg off`);
});

test('a planned turn: a chained one hands over on the way, minVolts waits for the plan\'s end', () => {
  const [chained, pushed] = timeTurns(undefined, [{ deg: 60, way: 1, options: { chain: true } },
    { deg: 0, way: -1, options: { minVolts: 4 } }]);
  assert.equal(chained.reason, 'settled');
  assert.ok(chained.error > 2 && chained.error <= 5, `ended ${chained.error.toFixed(2)} deg out`);
  // minVolts' push is held back until the plan has stopped, so it doesn't overshoot by it
  assert.equal(pushed.reason, 'settled');
  assert.ok(pushed.past < 1.5, `went ${pushed.past.toFixed(2)} deg past`);
});
