// Tests for js/macros.js, the simulator's port of the lift and claw calls autonomous
// routines make (include/robot/macros.hpp): the numbers src/robot/macros.cpp would give, and the
// Pins going where the claw puts them. Run: node --test tools/sim/test/*.test.js
'use strict';

const test = require('node:test');
const assert = require('node:assert/strict');
const SIM = require('../js/sim.js');
const A = require('../js/auton.js');
const M = require('../js/macros.js');
const F = require('../js/field.js');

const T = F.kTilePitchIn;

// Runs routine(a, m, sim) with the robot really at `start`, and returns the finished simulation
function run(start, routine, { preload = true, clawRule = null } = {}) {
  const sim = new SIM.Simulation(SIM.defaultOptions());
  sim.runRoutine({ name: 'test', start, *run(robot) {
    const a = A.create(robot);
    const m = M.create(robot, a, { preload, clawRule });
    a.setPose(start.xIn, start.yIn, start.headingDeg);
    yield* routine(a, m, sim);
  } });
  while (sim.program && sim.world.timeMs < 30000) sim.tick();
  assert.ok(!sim.program, 'the routine finished');
  return sim;
}

const kClear = { xIn: 0, yIn: -40, headingDeg: 0 };

test('liftScoreDeg() dips 30 degrees past halfway to the level below, as macros.cpp\'s scoreDipDeg()', () => {
  const dips = [];
  run(kClear, function* (a, m) {
    for (const level of [0, 1, 2, 3, 6]) {
      m.setLiftLevel(m.Goal.alliance, level);
      dips.push(m.liftScoreDeg());
    }
    // MEDIUM's L1, 280 degrees, dips toward the bottom
    m.setLiftLevel(m.Goal.medium, 1);
    dips.push(m.liftScoreDeg());
    yield* a.delay(10);
  });
  // ALLIANCE's ladder is 0, 150, 282, 540, 730, 940, 1105
  assert.deepEqual(dips, [0, 45, 186, 381, 992.5, 110]);
});

test('the lift climbs to its level on its own loop, and waitForLift() says when it\'s there', () => {
  let arrived = null;
  let atMs = null;
  let early = null;
  const sim = run(kClear, function* (a, m, s) {
    m.setLiftLevel(m.Goal.alliance, 3); // 540 degrees
    early = yield* m.waitForLift(100);
    arrived = yield* m.waitForLift(1500);
    atMs = s.world.timeMs;
  });
  const st = sim.robot.macros.status();
  assert.equal(early, false);
  assert.equal(arrived, true);
  assert.ok(Math.abs(st.liftDeg - 540) <= 15, `${st.liftDeg}`);
  // full power up most of the way: well under a second
  assert.ok(atMs > 200 && atMs < 800, `there at ${atMs} ms`);
  assert.equal(st.level, 3);
});

test('down at the bottom, the lift rests on its stop with the claw open, and holds a Pin off the floor shut', () => {
  let held = null;
  const sim = run(kClear, function* (a, m) {
    m.setLiftLevel(m.Goal.alliance, 2);
    yield* m.waitForLift(1500);
    // the preload still in the claw: macros.cpp's Bottom lift stops it at 85 degrees
    m.setLiftLevel(m.Goal.alliance, 0);
    yield* a.delay(1500);
    held = m.status().liftDeg;
    // opening the claw there sends it the rest of the way down
    m.setClawClosed(false);
    yield* a.delay(1500);
  });
  // kLiftGravityVolts 3.0 is for a Pin's weight, which the sim's lift doesn't carry: it rides above
  assert.ok(held >= 75 && held <= 110, `held at ${held}`);
  assert.ok(sim.robot.macros.liftAtBottom());
});

test('an autonomous autoClaw grab lifts the Pin off the floor, as driver control\'s does', () => {
  // facing the yellow Pin standing at (-23.55, -23.55), its claw reaching it 19in on, empty and down
  let before = null;
  const sim = run({ xIn: -48, yIn: -23.55, headingDeg: 90 }, function* (a, m) {
    yield* a.delay(500);
    m.setAutoClaw(true);
    before = m.status().liftDeg;
    yield* a.drive(22, { timeoutMs: 3000 });
    yield* a.delay(600);
  }, { preload: false });
  const st = sim.robot.macros.status();
  assert.ok(st.clawClosed && sim.robot.macros.pinInClaw(), 'grabbed');
  assert.ok(before < 5, `down before the grab: ${before}`);
  assert.ok(st.liftDeg >= 75 && st.liftDeg <= 110, `lifted to ${st.liftDeg}`);
});

test('opening the claw over a Goal with the lift up stacks the Pin at the Goal\'s next level', () => {
  // the claw holds its Pin kClawReachUpIn ahead with the lift up: stopped that far east of the left
  // red Goal, facing it
  const onGoal = { xIn: -2 * T + M.kClawReachUpIn, yIn: -T, headingDeg: 270 };
  const sim = run(onGoal, function* (a, m) {
    m.setLiftLevel(m.Goal.alliance, 1);
    yield* m.waitForLift(1500);
    m.setLiftDeg(m.liftScoreDeg());
    yield* m.waitForLift(1000);
    m.setClawClosed(false);
    yield* a.delay(200);
  });
  const scored = sim.robot.macros.scored();
  assert.equal(scored.length, 1);
  assert.equal(scored[0].goal, 'red goal (left)');
  assert.equal(scored[0].level, 1);
  assert.equal(scored[0].liftLevel, 1);
  assert.ok(scored[0].offIn < 0.05, `${scored[0].offIn}`);
});

test('a neutral Goal starts with its Pin, so the first one scored on it is its L2', () => {
  const onGoal = { xIn: -T, yIn: 2 * T - M.kClawReachUpIn, headingDeg: 0 };
  const sim = run(onGoal, function* (a, m) {
    m.setLiftLevel(m.Goal.medium, 2);
    yield* m.waitForLift(1500);
    m.setClawClosed(false);
    yield* a.delay(200);
  });
  const [p] = sim.robot.macros.scored();
  assert.equal(p.goal, 'neutral goal (top)');
  assert.equal(p.level, 2);
});

test('opening the claw with the lift down, or away from a Goal, leaves the Pin standing on the floor', () => {
  const sim = run(kClear, function* (a, m) {
    m.setClawClosed(false);
    yield* a.delay(200);
    yield* a.drive(-6);
  });
  assert.equal(sim.robot.macros.scored().length, 0);
  const dropped = sim.robot.macros.pins().find((p) => p.byRoutine);
  assert.equal(dropped.state, 'standing');
  assert.ok(Math.abs(dropped.yIn - (-40 + M.kClawReachIn)) < 0.2, `${dropped.yIn}`);
});

test('autoClaw: slow, and the claw fires early enough to shut on a Pin, then full speed again', () => {
  // facing the yellow Pin at (-T, -T) from 11in north, the claw open and empty
  const start = { xIn: -T, yIn: -T + 11, headingDeg: 180 };
  let limitDuring = null;
  const sim = run(start, function* (a, m) {
    m.setAutoClaw(true);
    limitDuring = a.speedLimit();
    // armed once the sensor has seen the claw empty for 400ms
    yield* a.delay(500);
    a.runAsync(function* () { yield* a.drive(7); });
    yield* a.waitUntil(() => m.clawClosed(), 3000);
    yield* a.waitForMotion();
    yield* a.delay(400);
  }, { preload: false });
  const m = sim.robot.macros;
  assert.equal(limitDuring, M.kClawSpeedVolts);
  assert.ok(m.clawClosed());
  assert.ok(m.pins().some((p) => p.state === 'held' && p.color === 'yellow'));
  // driving onto it, it fired on a reading further out than kGrabMm, aiming the jaws at kGrabMm:
  // the reading less the speed times the lead and the reading's age
  const grab = m.status().lastGrab;
  assert.ok(grab.readingMm > M.kGrabMm, `fired at ${grab.readingMm}mm`);
  assert.ok(grab.aimMm <= M.kGrabMm && grab.aimMm > M.kGrabMm - 15, `aimed at ${grab.aimMm}mm`);
  const aim = grab.readingMm - grab.approachMmPerMs * (M.kClawLeadMs + M.kAutonClawPollMs + grab.ageMs);
  assert.ok(Math.abs(aim - grab.aimMm) < 1e-9);
  assert.equal(m.autoClaw(), false);
  assert.equal(sim.robot.events.some((e) => /autoClaw off \(grabbed\)/.test(e.text)), true);
});

// From 20in out, drives onto the yellow Pin with autoClaw on and the drive capped at `volts`
// rather than clawSpeed's, on through where the Pin stands (the simulator's Pins don't stop the
// robot), so it's still at speed as it grabs; says how fast it went, what the sensor read as it
// fired, and whether the claw ended up holding the Pin
function grabAt(volts, clawRule = null) {
  const start = { xIn: -T, yIn: -T + 20, headingDeg: 180 };
  const sim = run(start, function* (a, m) {
    m.setAutoClaw(true);
    a.setSpeedLimit(volts);
    yield* a.delay(500);
    a.runAsync(function* () { yield* a.drive(32); });
    yield* a.waitUntil(() => m.clawClosed(), 3000);
    yield* a.waitForMotion();
    yield* a.delay(400);
  }, { preload: false, clawRule });
  const m = sim.robot.macros;
  const grab = m.status().lastGrab;
  return { inPerS: (grab.approachMmPerMs * 1000) / 25.4, readingMm: grab.readingMm,
    held: m.pins().some((p) => p.state === 'held' && p.color === 'yellow') };
}

test('autoClaw\'s lead: the faster the robot drives onto a Pin, the further out it fires, and it holds the Pin at every speed', () => {
  const grabs = [3, 5, 8, 12].map((volts) => grabAt(volts));
  for (const g of grabs) assert.ok(g.held, `missed at ${g.inPerS.toFixed(1)} in/s`);
  for (let i = 1; i < grabs.length; ++i) {
    assert.ok(grabs[i].inPerS > grabs[i - 1].inPerS + 5, `${grabs[i].inPerS} after ${grabs[i - 1].inPerS}`);
    assert.ok(grabs[i].readingMm > grabs[i - 1].readingMm, `${grabs[i].readingMm} after ${grabs[i - 1].readingMm}`);
  }
  // full speed reaches 40in/s, twice what clawSpeed's 5V does
  assert.ok(grabs[3].inPerS > 40, `${grabs[3].inPerS}`);
});

test('without the lead, a fixed trigger is right for one speed only: set for a slow grab it shuts behind the Pin at full speed, and set for full speed, in front of it slowly', () => {
  // about 95ms from a reading to the jaws shut: 24mm of travel at 3V, 100mm at 12V
  const setSlow = { rule: 'fixed', fixedMm: M.kGrabMm + 25 };
  const setFast = { rule: 'fixed', fixedMm: M.kGrabMm + 100 };
  assert.ok(grabAt(3, setSlow).held);
  assert.equal(grabAt(12, setSlow).held, false);
  assert.ok(grabAt(12, setFast).held);
  assert.equal(grabAt(3, setFast).held, false);
});

test('setAutoClaw(true, mm) grabs at that reading, whatever the speed, as a routine tuned at its own approach wants', () => {
  const start = { xIn: -T, yIn: -T + 20, headingDeg: 180 };
  const grabs = [3, 12].map((volts) => {
    const sim = run(start, function* (a, m) {
      m.setAutoClaw(true, 85);
      a.setSpeedLimit(volts);
      yield* a.delay(500);
      a.runAsync(function* () { yield* a.drive(32); });
      yield* a.waitUntil(() => m.clawClosed(), 3000);
      yield* a.waitForMotion();
    }, { preload: false });
    return sim.robot.macros.status().lastGrab;
  });
  for (const g of grabs) {
    // the first sample at 85mm or closer: within a sample period's travel of it
    const stepMm = g.approachMmPerMs * 33 + 1;
    assert.ok(g.readingMm <= 85 && g.readingMm > 85 - stepMm, `fired at ${g.readingMm}mm`);
  }
  // full speed: the lead would have fired well out past 85mm
  assert.ok(grabs[1].approachMmPerMs * (M.kClawLeadMs + M.kAutonClawPollMs) + M.kGrabMm > 120);
});

test('autoClaw waits for the claw to have been empty: started on a Pin, it doesn\'t shut on it', () => {
  // the Pin already between the open jaws, as just after letting go of it
  const onPin = { xIn: -T, yIn: -T + M.kClawReachIn, headingDeg: 180 };
  const sim = run(onPin, function* (a, m) {
    m.setAutoClaw(true);
    yield* a.delay(1000);
  }, { preload: false });
  assert.equal(sim.robot.macros.clawClosed(), false);
  assert.ok(sim.robot.macros.pinInClaw());
});

test('liftOnGrab(): the grab sends the lift on to its level at once, or once the robot has backed out', () => {
  // as the autoClaw test above: the yellow Pin 19in ahead of the claw
  const grab = (clearIn, backIn) => {
    let atGrab = null;
    let afterBack = null;
    const sim = run({ xIn: -48, yIn: -23.55, headingDeg: 90 }, function* (a, m) {
      yield* a.delay(500);
      m.setAutoClaw(true);
      m.liftOnGrab(m.Goal.alliance, 3, clearIn);
      yield* a.drive(22, { timeoutMs: 3000 });
      yield* a.delay(300);
      atGrab = m.status();
      yield* a.drive(-backIn, { timeoutMs: 2000 });
      yield* a.delay(1200);
      afterBack = m.status();
    }, { preload: false });
    assert.ok(sim.robot.macros.status().clawClosed, 'grabbed');
    return { atGrab, afterBack };
  };
  const now = grab(0, 2);
  assert.equal(now.atGrab.level, 3, 'L3 as the claw shut');
  assert.ok(now.atGrab.liftDeg > 150, `already climbing: ${now.atGrab.liftDeg}`);
  const out = grab(6, 10);
  assert.equal(out.atGrab.level, 0, 'held at the bottom level until out');
  assert.ok(out.atGrab.liftDeg < 120, `just off the floor until out: ${out.atGrab.liftDeg}`);
  assert.equal(out.afterBack.level, 3, 'L3 once backed out');
  assert.ok(Math.abs(out.afterBack.liftDeg - 540) <= 30, `at L3: ${out.afterBack.liftDeg}`);
});

test('lowerAfterBackOff(): with the claw open, the lift holds until the robot backs 3in off, then goes down', () => {
  const lower = (backIn) => {
    let before = null;
    let after = null;
    run({ xIn: -48, yIn: -23.55, headingDeg: 90 }, function* (a, m) {
      m.setLiftLevel(m.Goal.alliance, 2);
      yield* m.waitForLift(2000);
      m.setClawClosed(false);
      m.lowerAfterBackOff();
      yield* a.delay(400);
      before = m.status();
      if (backIn) yield* a.drive(-backIn, { timeoutMs: 2000 });
      yield* a.delay(1500);
      after = m.status();
    }, { preload: false });
    return { before, after };
  };
  const stay = lower(0);
  assert.equal(stay.before.level, 2, 'held while still on the goal');
  assert.equal(stay.after.level, 2, 'never backed off: still up');
  const down = lower(6);
  assert.equal(down.after.level, 0, 'down once backed off');
  assert.ok(down.after.liftDeg < 30, `at the bottom: ${down.after.liftDeg}`);
});

test('liftOnGrab(): the routine moving the lift itself cancels it', () => {
  const sim = run({ xIn: -48, yIn: -23.55, headingDeg: 90 }, function* (a, m) {
    yield* a.delay(500);
    m.setAutoClaw(true);
    m.liftOnGrab(m.Goal.alliance, 3);
    m.setLiftLevel(m.Goal.alliance, 0);
    yield* a.drive(22, { timeoutMs: 3000 });
    yield* a.delay(600);
  }, { preload: false });
  const st = sim.robot.macros.status();
  assert.ok(st.clawClosed, 'grabbed');
  assert.equal(st.level, 0);
});

test('countScore(): a grab still held 6in on carries; an open claw lowers the goal\'s later levels one, until its L1 or another goal', () => {
  let held = null;
  let empty = null;
  const levels = [];
  run({ xIn: -48, yIn: -23.55, headingDeg: 90 }, function* (a, m) {
    yield* a.delay(500);
    m.setAutoClaw(true);
    yield* a.drive(22, { timeoutMs: 3000 });
    yield* a.delay(300);
    yield* a.drive(-10, { timeoutMs: 2000 });
    held = m.countScore();
    m.setClawClosed(false);
    empty = m.countScore(); // nothing grabbed: an empty score
    m.setLiftLevel(m.Goal.alliance, 3);
    levels.push(m.liftLevel()); // one lower
    m.setLiftLevel(m.Goal.alliance, 0);
    levels.push(m.liftLevel()); // the bottom stays
    m.setLiftLevel(m.Goal.alliance, 1);
    m.setLiftLevel(m.Goal.alliance, 3);
    levels.push(m.liftLevel()); // a goal's L1 starts the count again
    empty = empty || m.countScore();
    m.setLiftLevel(m.Goal.medium, 3);
    levels.push(m.liftLevel()); // so does another goal
    yield* a.delay(10);
  }, { preload: false });
  assert.equal(held, true);
  assert.equal(empty, false);
  assert.deepEqual(levels, [2, 0, 3, 3]);
});

test('autoClaw gives up on a grab that never came: driven in and backed out, it\'s off and its liftOnGrab lifts open', () => {
  // facing away from every Pin: nothing to grab
  let afterIn = null;
  let afterOut = null;
  let level = null;
  run({ xIn: -48, yIn: -23.55, headingDeg: 270 }, function* (a, m) {
    yield* a.delay(500);
    m.setAutoClaw(true);
    m.liftOnGrab(m.Goal.alliance, 4, 6);
    yield* a.drive(6, { timeoutMs: 2000 });
    afterIn = m.autoClaw();
    yield* a.drive(-6, { timeoutMs: 2000 });
    yield* a.delay(100);
    afterOut = m.autoClaw();
    level = m.status().level;
  }, { preload: false });
  assert.equal(afterIn, true, 'still on while driving in');
  assert.equal(afterOut, false, 'off once backed out');
  assert.notEqual(level, 0, 'its liftOnGrab still lifts (user: clears what got under the claw)');
});

test('liftOnGrabDeg(): the grab lifts to a height between levels, which counts as the level above and dips toward the one below', () => {
  // the sim's ALLIANCE: L3 540, L4 730
  let after = null;
  let level = null;
  let dip = null;
  const sim = run({ xIn: -48, yIn: -23.55, headingDeg: 90 }, function* (a, m) {
    yield* a.delay(500);
    m.setAutoClaw(true);
    m.liftOnGrabDeg(m.Goal.alliance, 640);
    yield* a.drive(22, { timeoutMs: 3000 });
    yield* m.waitForLift(2500);
    after = m.status();
    level = m.liftLevel();
    dip = m.liftScoreDeg();
  }, { preload: false });
  assert.ok(sim.robot.macros.status().clawClosed, 'grabbed');
  assert.ok(Math.abs(after.liftDeg - 640) <= 30, `at 640: ${after.liftDeg}`);
  assert.equal(level, 4, 'counts as L4');
  assert.equal(dip, Math.max((640 + 540) / 2 - 30, 540), 'dips from 640 toward L3 (the sim\'s kScoreExtraDipDeg 30)');
});

test('grabNow(): shuts the claw when autoClaw never fired, and its liftOnGrab goes on; already shut, nothing', () => {
  // facing away from every Pin: autoClaw sees nothing
  let shut = null;
  let again = null;
  let level = null;
  run({ xIn: -48, yIn: -23.55, headingDeg: 270 }, function* (a, m) {
    yield* a.delay(500);
    m.setAutoClaw(true);
    m.liftOnGrab(m.Goal.alliance, 2);
    yield* a.delay(200);
    shut = m.grabNow();
    again = m.grabNow();
    yield* a.delay(1200);
    level = m.status().level;
  }, { preload: false });
  assert.equal(shut, true, 'closed it');
  assert.equal(again, false, 'already shut');
  assert.equal(level, 2, 'liftOnGrab went on');
});

test('an empty grab check opens the claw, the lift still goes up, and the score counts empty', () => {
  let carried = null;
  let st = null;
  run({ xIn: -48, yIn: -23.55, headingDeg: 270 }, function* (a, m) {
    yield* a.delay(500);
    m.setAutoClaw(true);
    m.liftOnGrab(m.Goal.alliance, 2);
    yield* a.delay(200);
    m.grabNow(); // shut on nothing
    yield* a.delay(400);
    yield* a.drive(-10, { timeoutMs: 2000 });
    yield* a.delay(800);
    st = m.status();
    carried = m.countScore();
  }, { preload: false });
  assert.equal(st.clawClosed, false, 'open again');
  assert.equal(st.level, 2, 'lifted to the grab\'s level anyway');
  assert.ok(st.liftDeg > 100, `up off the floor: ${st.liftDeg}`);
  assert.equal(carried, false);
});

test('autoClaw turned off with no grab (a missed floor stack) still lifts, the claw open, and the score counts empty', () => {
  let st = null;
  let carried = null;
  run({ xIn: -48, yIn: -23.55, headingDeg: 270 }, function* (a, m) {
    yield* a.delay(500);
    m.setAutoClaw(true);
    m.liftOnGrab(m.Goal.alliance, 2);
    yield* a.delay(300);
    m.setAutoClaw(false);
    yield* a.delay(1200);
    st = m.status();
    carried = m.countScore();
  }, { preload: false });
  assert.equal(st.clawClosed, false, 'never shut');
  assert.equal(st.level, 2, 'lifted to the grab\'s level');
  assert.ok(st.liftDeg > 100, `up off the floor: ${st.liftDeg}`);
  assert.equal(carried, false);
});
