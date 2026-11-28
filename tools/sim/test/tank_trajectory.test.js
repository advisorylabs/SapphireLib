// Tests for the tank's trajectories in js/trajectory.js and js/robot.js: the simulator's port of
// tank_path.cpp, the TankAxisModels generateTrajectory(), and tank_tracking.cpp.
// Run: node --test tools/sim/test/*.test.js
//
// The golden cases are the ones in tests/motion/tank_trajectory_test.cpp: the same chain and
// models must plan the same trajectory, and the laws give the same commands.
'use strict';

const test = require('node:test');
const assert = require('node:assert/strict');
const T = require('../js/trajectory.js');
const SIM = require('../js/sim.js');

// the simulator's tank (js/world.js), forward and turn
const MODELS = {
  forward: { kS: 1.0, kV: 0.2, kA: 0.045 },
  turn: { kS: 0.6, kV: 0.045, kA: 0.0065 },
};
const FEEDFORWARD_MODELS = { forward: MODELS.forward, strafe: { kS: 0, kV: 0, kA: 0 }, turn: MODELS.turn };

// fast, a slower stop, then back up to a point behind
const CHAIN = [
  { waypoints: [{ xIn: -48, yIn: -60, headingDeg: 0 }, { xIn: -40, yIn: -30 }, { xIn: -20, yIn: -10, headingDeg: 90 }] },
  { waypoints: [{ xIn: 10, yIn: -4 }], constraints: { voltageBudget: 7.0, maxLateralAccelInPerS2: 60 }, stopAtEnd: true },
  { waypoints: [{ xIn: -10, yIn: -20, headingDeg: 45 }] },
];

function close(actual, expected, tolerance, label) {
  assert.ok(Math.abs(actual - expected) <= tolerance, `${label}: got ${actual}, expected ${expected} ± ${tolerance}`);
}

const golden = (actual, expected, label) => close(actual, expected, 1e-8 * Math.max(1, Math.abs(expected)), label);
const wrap = (deg) => ((deg % 360) + 540) % 360 - 180;

function plan(sections, options) {
  const result = T.generateTankTrajectory(sections, MODELS, options);
  assert.ok(result.ok, result.error);
  return result;
}

function goldenRows(samples, rows) {
  for (const [k, tS, sIn, x, y, h, v, a, f, w, wa] of rows) {
    const g = samples[k];
    golden(g.tS, tS, `t[${k}]`);
    golden(g.sIn, sIn, `s[${k}]`);
    golden(g.xIn, x, `x[${k}]`);
    golden(g.yIn, y, `y[${k}]`);
    golden(g.headingDeg, h, `heading[${k}]`);
    golden(g.speedInPerS, v, `speed[${k}]`);
    golden(g.accelInPerS2, a, `accel[${k}]`);
    golden(g.forwardInPerS, f, `forward[${k}]`);
    golden(g.omegaDegPerS, w, `turn rate[${k}]`);
    golden(g.turnAccelDegPerS2, wa, `turn accel[${k}]`);
  }
}

test('tank golden case matches tests/motion/tank_trajectory_test.cpp', () => {
  const result = plan(CHAIN);
  const t = result.trajectory;
  assert.equal(t.samples.length, 240);
  golden(t.durationS(), 4.47274039057, 'duration');
  golden(t.lengthIn(), 118.386187465, 'length');
  golden(t.sectionStart(1).tS, 2.06909475075, 'section 1 start');
  golden(t.sectionStart(2).tS, 3.45875643397, 'section 2 start');
  [0, 31.5360069546, 61.4199697771, 92.5019701097, 118.386187465]
    .forEach((s, i) => golden(result.waypointIn[i], s, `waypoint ${i}`));
  goldenRows(t.samples, [
    [30, 0.601318242541, 14.9196725983, -46.5647363432, -45.1912147365, 13.7662367464, 33.0976548878,
      7.35436535487, 33.0976548878, 40.8003325964, 12.4987928199],
    [90, 1.41966303873, 44.759017795, -33.2488442434, -18.6313986141, 32.9949033581, 35.9133396331,
      -38.0066081849, 35.9133396331, 37.85243627, 256.715895917],
    [150, 2.64510817936, 74.5983629917, -6.85075454967, -9.91485548099, 80.8267941707, 20.685477018,
      1.24720110243, 20.685477018, -38.2827517867, 10.3908731904],
    [220, 4.14759791805, 108.928492662, -3.4138833536, -13.2128836698, 44.225155078, 36.0094410793,
      20.749282076, -36.0094410793, -17.3105580083, 247.222934862],
  ]);
  // the last section backs up: its point is behind the robot where it stops
  assert.equal(t.samples.filter((s) => s.forwardPerIn < 0).length, 53);
  assert.equal(t.samples.findIndex((s) => s.forwardPerIn < 0), 187);
});

test('tank golden branch matches tests/motion/tank_trajectory_test.cpp', () => {
  const trunk = plan([CHAIN[0]], { endSpeedInPerS: 25 }).trajectory;
  const branch = plan([{ waypoints: [{ xIn: 10, yIn: 0 }, { xIn: 20, yIn: 24, headingDeg: 0 }],
    constraints: { voltageBudget: 8 } }], { from: trunk }).trajectory;
  assert.equal(trunk.samples.length, 125);
  assert.equal(branch.samples.length, 120);
  golden(trunk.durationS(), 2.1209682481, 'trunk duration');
  golden(branch.durationS(), 2.43131775797, 'branch duration');
  golden(branch.lengthIn(), 59.2832335341, 'branch length');
  goldenRows(branch.samples, [
    [0, 0, 0, -20, -10, 90, 25, 18.5525348615, 25, 0, -162.501676125],
    [1, 0.0197819359126, 0.498178433059, -19.501821612, -9.99990775914, 89.9683215235, 25.3670050556,
      14.2029429717, 25.3670050556, -3.19590600185, -159.874174758],
    [20, 0.381631344875, 9.96356866119, -10.061039724, -9.45844566453, 81.6945716041, 26.1776452748,
      -0.852740011897, 26.1776452748, -33.6998660441, -24.8852100827],
    [60, 1.1684085397, 29.8907059836, 8.0623794117, -1.78886841884, 50.0037141544, 23.7284258186,
      -3.78499911781, 23.7284258186, -48.2928053838, -14.5044306943],
  ]);
  assert.ok(T.endsMoving(trunk) && T.continuesFrom(branch, trunk));
});

test('the tank laws give tests/motion/tank_trajectory_test.cpp\'s commands', () => {
  const c = T.tankTrackingConfig();
  const errors = { forwardIn: 1.5, strafeIn: -0.8, headingDeg: 6 };
  const ahead = { forwardInPerS: 30, omegaDegPerS: 40 };
  const back = { forwardInPerS: -20, omegaDegPerS: -30 };
  const expect = (command, v, w, label) => {
    golden(command.forwardInPerS, v, `${label} speed`);
    golden(command.turnDegPerS, w, `${label} turn`);
  };
  expect(T.ramseteCommand(ahead, errors, c.ramseteB, c.ramseteZeta), 37.1406131351, 51.5089921018, 'ramsete');
  expect(T.ltvUnicycleCommand(ahead, errors, c), 54.006097561, 45.0664084211, 'ltv');
  expect(T.ramseteCommand(back, errors, c.ramseteB, c.ramseteZeta), -14.9944842327, 1.3910366949, 'ramsete back');
  expect(T.ltvUnicycleCommand(back, errors, c), 4.00609756098, 42.0075780101, 'ltv back');
  // no error: the reference itself
  for (const law of ['ramsete', 'ltvUnicycle']) {
    const command = T.unicycleCommand(ahead, { forwardIn: 0, strafeIn: 0, headingDeg: 0 }, T.tankTrackingConfig({ feedback: law }));
    close(command.forwardInPerS, 30, 1e-12, law);
    close(command.turnDegPerS, 40, 1e-12, law);
  }
  // at rest RAMSETE has no gain; the LTV law still corrects ahead and the heading, not sideways
  const rest = { forwardInPerS: 0, omegaDegPerS: 0 };
  const r = T.ramseteCommand(rest, errors, c.ramseteB, c.ramseteZeta);
  close(r.forwardInPerS, 0, 1e-12, 'ramsete at rest');
  close(r.turnDegPerS, 0, 1e-12, 'ramsete at rest');
  const l = T.ltvUnicycleCommand(rest, { forwardIn: 1, strafeIn: 5, headingDeg: 0 }, c);
  assert.ok(l.forwardInPerS > 10);
  close(l.turnDegPerS, 0, 1e-12, 'ltv sideways at rest');
});

test('a tank faces along its path, passes each heading, and never strafes or exceeds the budget', () => {
  const t = plan(CHAIN).trajectory;
  for (const s of t.samples) {
    assert.equal(s.strafeInPerS, 0);
    assert.ok(Math.abs(Math.abs(s.forwardPerIn) - 1) < 1e-12);
    if (s.speedInPerS > 0.5) {
      const travel = Math.atan2(s.vxInPerS, s.vyInPerS) * 180 / Math.PI;
      const facing = s.forwardPerIn > 0 ? travel : travel + 180;
      assert.ok(Math.abs(wrap(s.headingDeg - facing)) < 1e-6, `heading ${s.headingDeg} travel ${travel}`);
    }
    const v = T.trajectoryFeedforward(FEEDFORWARD_MODELS, s);
    // the faster side: |forward| + |turn|
    const budget = s.section === 1 ? 7.0 : 10.0;
    assert.ok(Math.abs(v.forward) + Math.abs(v.turn) <= budget + 0.05, `side volts ${Math.abs(v.forward) + Math.abs(v.turn)}`);
  }
  const at = (sIn) => t.samples.reduce((best, s) => (Math.abs(s.sIn - sIn) < Math.abs(best.sIn - sIn) ? s : best));
  const path = T.sampleTankPath(CHAIN.map(T.trajectorySection));
  close(wrap(at(path.waypointIn[2]).headingDeg - 90), 0, 1, 'heading at point 2');
  // the last point, backed onto: facing its heading
  close(wrap(t.samples[t.samples.length - 1].headingDeg - 45), 0, 1e-6, 'final heading');
  close(t.samples[0].headingDeg, 0, 1e-9, 'start heading');
});

test('a tank path\'s curvature is continuous through its waypoints, and 0 where it stops', () => {
  const path = T.sampleTankPath([{ waypoints: [{ xIn: 0, yIn: 0, headingDeg: 0 }, { xIn: 10, yIn: 30 },
    { xIn: 30, yIn: 40 }, { xIn: 40, yIn: 70, headingDeg: 0 }] }]);
  assert.ok(path.ok, path.error);
  for (let k = 1; k < path.samples.length; ++k) {
    const jump = Math.abs(path.samples[k].headingRateDegPerIn - path.samples[k - 1].headingRateDegPerIn);
    assert.ok(jump < 0.3, `curvature jumps ${jump} deg/in at ${path.samples[k].sIn}`);
  }
  close(path.samples[0].curvatureRadPerIn, 0, 1e-12, 'start');
  close(path.samples[path.samples.length - 1].curvatureRadPerIn, 0, 1e-12, 'end');
  // the curvature's derivative, against the curvature's own change, away from the knots
  for (let k = 1; k + 1 < path.samples.length; ++k) {
    const s = path.samples[k];
    if (path.waypointIn.some((w) => Math.abs(w - s.sIn) < 1.0)) continue;
    const a = path.samples[k - 1];
    const b = path.samples[k + 1];
    const numeric = (b.headingRateDegPerIn - a.headingRateDegPerIn) / (b.sIn - a.sIn);
    close(s.headingAccelDegPerIn2, numeric, 0.005, `dk/ds at ${s.sIn}`);
  }
  // it goes through every waypoint
  for (const [i, w] of [[1, [10, 30]], [2, [30, 40]], [3, [40, 70]]]) {
    const s = path.samples.reduce((best, x) => (Math.abs(x.sIn - path.waypointIn[i]) < Math.abs(best.sIn - path.waypointIn[i]) ? x : best));
    assert.ok(Math.hypot(s.xIn - w[0], s.yIn - w[1]) < 0.5, `point ${i}`);
  }
});

test('the lateral acceleration cap slows a tank on curves, and only there', () => {
  const leg = [{ waypoints: [{ xIn: 0, yIn: 0, headingDeg: 0 }, { xIn: 24, yIn: 24, headingDeg: 90 }, { xIn: 60, yIn: 24 }] }];
  const lateral = (s) => s.speedInPerS * s.speedInPerS * Math.abs(s.turnDegPerIn) * Math.PI / 180;
  const free = plan(leg).trajectory;
  const freeMost = Math.max(...free.samples.map(lateral));
  const cap = freeMost / 2;
  const capped = plan([{ ...leg[0], constraints: { maxLateralAccelInPerS2: cap } }]).trajectory;
  assert.ok(capped.durationS() > free.durationS());
  for (const s of capped.samples) assert.ok(lateral(s) <= cap + 1e-6, `lateral ${lateral(s)}`);
  // the straight at the end isn't held back: it reaches the same top speed
  const top = (t) => Math.max(...t.samples.filter((s) => s.xIn > 45).map((s) => s.speedInPerS));
  close(top(capped), top(free), 0.5, 'top speed on the straight');
});

test('a tank changes ends only where it stops', () => {
  const twoWays = T.generateTankTrajectory([
    { waypoints: [{ xIn: 0, yIn: 0, headingDeg: 0 }, { xIn: 0, yIn: 24 }], direction: 'forward' },
    { waypoints: [{ xIn: 0, yIn: 48 }], direction: 'reverse' },
  ], MODELS);
  assert.equal(twoWays.ok, false);
  assert.match(twoWays.error, /without a stop/);
  // an automatic section goes along with the rest of its run: this one backs up the whole way
  const along = plan([
    { waypoints: [{ xIn: 0, yIn: 0, headingDeg: 0 }, { xIn: 0, yIn: -24 }] },
    { waypoints: [{ xIn: 0, yIn: -48 }], direction: 'reverse' },
  ]).trajectory;
  assert.ok(along.samples.every((s) => s.forwardPerIn === -1));
  // forced to back up: a point ahead is reached by backing round a loop... or straight back, here
  const forced = plan([{ waypoints: [{ xIn: 0, yIn: 0, headingDeg: 0 }, { xIn: 0, yIn: -24 }], direction: 'reverse' }]).trajectory;
  assert.ok(forced.samples.every((s) => s.forwardPerIn === -1));
  close(wrap(forced.samples[forced.samples.length - 1].headingDeg), 0, 1e-6, 'still facing 0');
  // carrying on at speed can't change ends
  const trunk = plan([{ waypoints: [{ xIn: 0, yIn: 0, headingDeg: 0 }, { xIn: 0, yIn: 24 }] }], { endSpeedInPerS: 20 }).trajectory;
  const back = T.generateTankTrajectory([{ waypoints: [{ xIn: 0, yIn: 0 }], direction: 'reverse' }], MODELS, { from: trunk });
  assert.equal(back.ok, false);
  assert.match(back.error, /still moving/);
  // and needs both models
  assert.equal(T.generateTankTrajectory(CHAIN, { forward: MODELS.forward }).ok, false);
});

// the simulated tank following CHAIN: where it ends, and its worst error from the path
function followInSim(tracking, { seed = 7, during = () => {} } = {}) {
  const options = SIM.defaultOptions();
  options.world.seed = seed;
  const sim = new SIM.Simulation(options);
  const start = CHAIN[0].waypoints[0];
  let result = null;
  let worstCrossIn = 0;
  sim.runRoutine({ name: 'tank trajectory', start, *run(robot) {
    const dt = robot.drivetrain;
    robot.odometry.setPose(start);
    const planned = T.generateTankTrajectory(CHAIN, dt.axisModels);
    assert.ok(planned.ok, planned.error);
    dt.setTrajectoryTracking(tracking);
    dt.setTrajectoryObserver({ onTrajectoryStart() {}, onTrackingTick(tick) {
      if (!tick.holding) worstCrossIn = Math.max(worstCrossIn, Math.abs(tick.errors.crossTrackIn));
    } });
    result = yield* dt.followTrajectory(planned.trajectory);
  } });
  while (sim.program && sim.world.timeMs < 20000) {
    during(sim);
    sim.tick();
  }
  const t = sim.world.truth;
  return { result, worstCrossIn, endIn: Math.hypot(t.xIn + 10, t.yIn + 20), headingDeg: t.headingDeg };
}

test('the simulated tank follows the chain on either law and settles on its last point', () => {
  for (const feedback of ['ramsete', 'ltvUnicycle']) {
    for (const seed of [7, 11]) {
      const run = followInSim({ feedback }, { seed });
      assert.equal(run.result.reason, 'settled', `${feedback} ${seed}`);
      assert.ok(run.endIn < 1.25, `${feedback} ${seed}: ended ${run.endIn.toFixed(2)}in off`);
      assert.ok(run.worstCrossIn < 1.5, `${feedback} ${seed}: ${run.worstCrossIn.toFixed(2)}in off the path`);
      assert.ok(Math.abs(wrap(run.headingDeg - 45)) < 3, `${feedback} ${seed}: facing ${run.headingDeg.toFixed(1)}`);
    }
  }
});

test('the Tank trajectory tour routine backs home along its arc and ends where it started', () => {
  const { ROUTINES, TANK_TOUR, BRANCH, planBranch } = require('../js/routines.js');
  const routine = ROUTINES.find((r) => r.id === 'tankTrajectory');
  const sim = new SIM.Simulation(SIM.defaultOptions());
  sim.runRoutine(routine);
  while (sim.program && sim.world.timeMs < 30000) sim.tick();
  assert.ok(!sim.program, 'the routine finished');
  const t = sim.world.truth;
  assert.ok(Math.hypot(t.xIn + 48, t.yIn + 60) < 1.5, `ended at (${t.xIn.toFixed(2)}, ${t.yIn.toFixed(2)})`);
  assert.ok(Math.abs(wrap(t.headingDeg)) < 3, `facing ${t.headingDeg.toFixed(1)}`);
  // the last section backs up, the rest drive forward (the stop's two samples: arriving, leaving)
  const tour = plan(TANK_TOUR).trajectory;
  const stopIn = tour.sectionStart(2).sIn;
  for (const s of tour.samples) {
    if (s.sIn !== stopIn) assert.equal(s.forwardPerIn, s.sIn > stopIn ? -1 : 1, `at ${s.sIn}in`);
  }
  // and the branch plans on a tank too, each way home backing up
  const branch = planBranch(MODELS, true);
  assert.ok(branch.ok, branch.error);
  assert.ok(branch.homeFromStraight.samples.every((s) => s.forwardPerIn === -1));
  assert.ok(T.continuesFrom(branch.swerve, branch.trunk));
  assert.ok(BRANCH.junctionSpeedInPerS > 0);
});

test('knocked sideways mid-path, the simulated tank turns back onto it', () => {
  for (const feedback of ['ramsete', 'ltvUnicycle']) {
    let knocked = false;
    const run = followInSim({ feedback }, { during: (sim) => {
      if (!knocked && sim.world.timeMs >= 1000) {
        knocked = true;
        sim.world.bump(3, 0, 0);
      }
    } });
    assert.ok(knocked);
    assert.equal(run.result.reason, 'settled', feedback);
    assert.ok(run.endIn < 1.5, `${feedback}: ended ${run.endIn.toFixed(2)}in off`);
  }
});
