// Tests for auton.js, the simulator's port of the auton functions (sapphirelib/auton/auton.hpp):
// what a routine in autons.cpp can count on, checked against the simulated robot. Run:
// node --test tools/sim/test/*.test.js
'use strict';

const test = require('node:test');
const assert = require('node:assert/strict');
const SIM = require('../js/sim.js');
const A = require('../js/auton.js');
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

test('on a tank, strafe() and the trajectory calls say so and leave the robot where it is', () => {
  const results = {};
  const sim = run(START, function* (a) {
    a.setPose(0, -40, 0);
    results.strafe = yield* a.strafe(12);
    const leg = [{ waypoints: [{ xIn: 0, yIn: -40, headingDeg: 0 }, { xIn: 0, yIn: -20 }] }];
    results.planned = a.planTrajectory(leg);
    results.followed = yield* a.followTrajectory(leg);
  });
  assert.equal(results.strafe.reason, 'aborted');
  assert.equal(results.planned, false);
  assert.equal(results.followed.reason, 'aborted');
  assert.ok(Math.hypot(sim.world.truth.xIn, sim.world.truth.yIn + 40) < 0.01, 'never moved');
  const said = sim.robot.events.map((e) => e.text);
  for (const kind of ['strafe', 'planTrajectory', 'followTrajectory']) {
    assert.ok(said.includes(`${kind}: needs a holonomic drivetrain`), `${kind}: ${JSON.stringify(said)}`);
  }
});
