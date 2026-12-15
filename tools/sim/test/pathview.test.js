// Tests for js/pathview.js: the Paths tab's path document, and its C++ both
// ways. Run: node --test tools/sim/test/*.test.js
//
// What Copy C++ writes is what src/robot/autons.cpp compiles, so the
// snippet's exact text is pinned here, and reading it back must give the same
// chain.
'use strict';

const test = require('node:test');
const assert = require('node:assert/strict');
const P = require('../js/pathview.js');
const T = require('../js/trajectory.js');
const F = require('../js/field.js');
const { TOUR_CHAIN } = require('../js/routines.js');

test('a chain survives the document and back', () => {
  const doc = P.fromSections(TOUR_CHAIN, 'tour');
  assert.equal(doc.waypoints.length, 8);
  assert.deepEqual(doc.breaks, [2, 4]);
  assert.equal(doc.sections.length, 3);
  const back = P.toSections(doc);
  assert.equal(back.length, 3);
  back.forEach((section, k) => {
    assert.deepEqual(section.waypoints, TOUR_CHAIN[k].waypoints);
    assert.deepEqual(section.constraints, T.trajectoryConstraints(TOUR_CHAIN[k].constraints));
    assert.equal(section.stopAtEnd, !!TOUR_CHAIN[k].stopAtEnd);
  });
  // a waypoint at a junction belongs to the section it ends
  assert.equal(P.sectionOf(doc, 2), 0);
  assert.equal(P.sectionOf(doc, 3), 1);
  assert.equal(P.sectionOf(doc, 7), 2);
});

test('Logged models: all three axes from the robot\'s logs, or which are missing', () => {
  const fwd = { kS: 0.3, kV: 0.1698, kA: 0.0383, delayS: null, from: 'logged', file: 'SL000010.CSV' };
  const strafe = { kS: 2.21, kV: 0.3234, kA: 0.0838, delayS: null, from: 'logged', file: 'SL000010.CSV' };
  const turn = { kS: 0.9, kV: 0.031, kA: 0.002, delayS: 0.045, from: 'autotune', file: 'SL000011.CSV' };
  const found = P.loggedPlanModels({ fwd, strafe, turn });
  assert.deepEqual(found.models, {
    forward: { kS: 0.3, kV: 0.1698, kA: 0.0383 },
    strafe: { kS: 2.21, kV: 0.3234, kA: 0.0838 },
    turn: { kS: 0.9, kV: 0.031, kA: 0.002 },
  });
  assert.deepEqual(found.files, ['SL000010.CSV', 'SL000011.CSV']);
  assert.deepEqual(found.missing, []);
  // and they plan
  assert.ok(T.generateTrajectory(TOUR_CHAIN, found.models).ok);

  const partial = P.loggedPlanModels({ fwd });
  assert.equal(partial.models, null);
  assert.deepEqual(partial.missing, ['strafe', 'turn']);
  assert.deepEqual(partial.files, ['SL000010.CSV']);
  assert.deepEqual(P.loggedPlanModels({}).files, []);
});

test('editing keeps the sections in step with the points', () => {
  const doc = P.emptyDoc('edit');
  P.addWaypoint(doc, { xIn: 0, yIn: 0 });
  assert.equal(doc.waypoints[0].headingDeg, 0, 'the start always gets a heading');
  for (const y of [10, 20, 30, 40]) P.addWaypoint(doc, { xIn: 0, yIn: y });
  assert.ok(P.splitAt(doc, 2));
  assert.ok(!P.splitAt(doc, 2), 'already a junction');
  assert.ok(!P.splitAt(doc, 0) && !P.splitAt(doc, 4), 'not at either end');
  doc.sections[0].constraints.voltageBudget = 6;
  assert.deepEqual(doc.breaks, [2]);
  assert.equal(doc.sections[1].constraints.voltageBudget, 10, 'the new section copies the old limits');

  // inserting before the junction moves it along
  P.insertWaypoint(doc, 1, { xIn: 5, yIn: 5 });
  assert.deepEqual(doc.breaks, [3]);
  // removing the junction joins the sections, keeping the first's limits
  doc.sections[1].stopAtEnd = false;
  P.removeWaypoint(doc, 3);
  assert.deepEqual(doc.breaks, []);
  assert.equal(doc.sections.length, 1);
  assert.equal(doc.sections[0].constraints.voltageBudget, 6);

  // a junction left at the very end by a deletion is dropped
  P.splitAt(doc, 3);
  P.removeWaypoint(doc, 4);
  assert.deepEqual(doc.breaks, []);
  assert.equal(doc.sections.length, 1);

  // deleting the start hands the heading on
  doc.waypoints[1].headingDeg = null;
  P.removeWaypoint(doc, 0);
  assert.equal(doc.waypoints[0].headingDeg, 0);

  // a click near the second chord inserts there, not at the end
  const line = P.emptyDoc();
  for (const [x, y] of [[0, 0], [0, 20], [20, 20]]) P.addWaypoint(line, { xIn: x, yIn: y });
  assert.equal(P.insertionIndex(line, 10, 21), 2);
  assert.equal(P.insertionIndex(line, 1, 10), 1);
});

test('reversing drives the same chain backward, and twice is where it started', () => {
  const doc = P.fromSections(TOUR_CHAIN, 'tour');
  P.reverse(doc);
  assert.deepEqual(doc.waypoints[0], { xIn: -48, yIn: -60, headingDeg: 0 });
  assert.deepEqual(doc.breaks, [3, 5]);
  // the stop was at the end of the old middle section; reversed, the middle still ends there
  assert.equal(doc.sections[1].stopAtEnd, false);
  assert.equal(doc.sections[0].stopAtEnd, true);
  assert.equal(doc.sections[1].constraints.voltageBudget, 7);
  P.reverse(doc);
  assert.deepEqual(P.toSections(doc), P.toSections(P.fromSections(TOUR_CHAIN, 'tour')));
});

test('the other alliance\'s routine is a half turn, the other Quadrant\'s a mirror, and twice is where it started', () => {
  const doc = P.fromSections(TOUR_CHAIN, 'tour');
  const original = P.toSections(P.fromSections(TOUR_CHAIN, 'tour'));
  P.rotate180(doc);
  assert.deepEqual(doc.waypoints[0], { xIn: 48, yIn: 60, headingDeg: 180 });
  assert.deepEqual(doc.waypoints[1], { xIn: 50, yIn: 24, headingDeg: null });
  // a point on an axis stays a plain 0, so the C++ never says -0
  assert.ok(Object.is(doc.waypoints[3].xIn, 0));
  P.rotate180(doc);
  assert.deepEqual(P.toSections(doc), original);

  P.mirrorDiagonal(doc);
  // (-48, -60) facing +y becomes (-60, -48) facing +x; facing +x becomes facing +y
  assert.deepEqual(doc.waypoints[0], { xIn: -60, yIn: -48, headingDeg: 90 });
  assert.equal(doc.waypoints[2].headingDeg, 0);
  assert.equal(doc.waypoints[4].headingDeg, 270);
  P.mirrorDiagonal(doc);
  assert.deepEqual(P.toSections(doc), original);
});

test('the field check finds the same hits, red for blue, on the other alliance\'s routine', () => {
  const field = F.override();
  const doc = P.fromSections(TOUR_CHAIN, 'tour');
  const models = { forward: { kS: 1.0, kV: 0.2, kA: 0.045 }, strafe: { kS: 1.3, kV: 0.24, kA: 0.055 }, turn: { kS: 0.6, kV: 0.045, kA: 0.0065 } };
  const check = P.fieldCheckText(doc, T.generateTrajectory(P.toSections(doc), models), 15, 15, field);
  // the demo chain predates Override: it starts off the wall and cuts through three Goals
  assert.ok(check.warn);
  assert.match(check.text, /^Starts on red's side, in the bottom Quadrant\. SG1: it starts off the perimeter\./);
  assert.deepEqual(check.hits.map((h) => h.name), ['red goal (left)', 'center goal', 'red goal (bottom)']);

  P.rotate180(doc);
  const turned = P.fieldCheckText(doc, T.generateTrajectory(P.toSections(doc), models), 15, 15, field);
  assert.match(turned.text, /^Starts on blue's side, in the top Quadrant\./);
  assert.deepEqual(turned.hits.map((h) => h.name), ['blue goal (right)', 'center goal', 'blue goal (top)']);
  turned.hits.forEach((h, i) => assert.ok(Math.abs(h.tS - check.hits[i].tS) < 1e-6));

  assert.equal(P.fieldCheckText(P.emptyDoc(), null, 15, 15, field).text, '');
});

const SMALL = [
  { waypoints: [{ xIn: -48, yIn: -60, headingDeg: 0 }, { xIn: -40, yIn: -30.25 }] },
  { waypoints: [{ xIn: -24, yIn: -12, headingDeg: 45 }],
    constraints: { voltageBudget: 7, strafe: { maxVelocity: 30 }, turn: { maxAcceleration: 400 } },
    stopAtEnd: true },
  { waypoints: [{ xIn: 0, yIn: 0 }] },
];

test('Copy C++ writes what autons.cpp compiles', () => {
  const text = P.toCpp(P.fromSections(SMALL, 'left rush'), '3.42 s planned with the Robot tab\'s models');
  assert.equal(text, [
    '// Sapphire Sim path "left rush": 3.42 s planned with the Robot tab\'s models',
    'const std::vector<sapphirelib::motion::TrajectorySection> kLeftRush{',
    '    {.waypoints = {{.xIn = -48, .yIn = -60, .headingDeg = 0},',
    '                   {.xIn = -40, .yIn = -30.25}}},',
    '    {.waypoints = {{.xIn = -24, .yIn = -12, .headingDeg = 45}},',
    '     .constraints = {.voltageBudget = 7, .strafe = {.maxVelocity = 30}, .turn = {.maxAcceleration = 400}},',
    '     .stopAtEnd = true},',
    '    {.waypoints = {{.xIn = 0, .yIn = 0}}},',
    '};',
    '',
    '// in registerAutons(): selector.addRoutine("left rush", &leftRush);',
    'void leftRush() {',
    '    setPose(-48, -60, 0);',
    '    followTrajectory(kLeftRush);',
    '}',
  ].join('\n'));
  assert.equal(P.identifier('2nd try!'), 'kPath2ndTry');
  assert.equal(P.routineName('2nd try!'), 'path2ndTry');
});

test('a top brake goes into Copy C++ and back', () => {
  const braking = [{ waypoints: [{ xIn: 0, yIn: 0, headingDeg: 0 }, { xIn: 0, yIn: 40 }],
    constraints: { forward: { maxAcceleration: 120, maxDeceleration: 160 } } }];
  const text = P.toCpp(P.fromSections(braking, 'brake'));
  assert.ok(text.includes('.constraints = {.forward = {.maxAcceleration = 120, .maxDeceleration = 160}}'), text);
  const parsed = P.parseCpp(text);
  assert.ok(parsed.ok, parsed.error);
  assert.equal(P.toSections(parsed.doc)[0].constraints.forward.maxDeceleration, 160);
  // none set: nothing written
  assert.ok(!P.toCpp(P.fromSections(SMALL, 'x')).includes('maxDeceleration'));
});

test('Paste C++ reads it back, comments and all', () => {
  const doc = P.fromSections(SMALL, 'left rush');
  const parsed = P.parseCpp(`/* from the sim */\n${P.toCpp(doc)}\n// trailing comment`);
  assert.ok(parsed.ok, parsed.error);
  assert.equal(parsed.doc.name, 'left rush');
  assert.deepEqual(P.toSections(parsed.doc), P.toSections(doc));

  // the plan's own example, written by hand
  const hand = P.parseCpp(`const std::vector<sapphirelib::motion::TrajectorySection> kRush{
      {.waypoints = {{.xIn = -48, .yIn = -60, .headingDeg = 0}, {.xIn = -40, .yIn = -30}},
       .constraints = {.voltageBudget = 10.0}},
      {.waypoints = {{.xIn = -24, .yIn = -12, .headingDeg = 45}},
       .constraints = {.voltageBudget = 7.0}}, // slower through the intake
  };`);
  assert.ok(hand.ok, hand.error);
  assert.equal(hand.doc.waypoints.length, 3);
  assert.equal(hand.doc.sections[1].constraints.voltageBudget, 7);

  // one section, as a list of waypoints
  const single = P.parseCpp('const std::vector<sapphirelib::motion::TrajectoryWaypoint> kLine{{.xIn = 0, .yIn = 0, .headingDeg = 90}, {.xIn = 24, .yIn = 0}};');
  assert.ok(single.ok, single.error);
  assert.equal(single.doc.sections.length, 1);
  assert.equal(single.doc.waypoints[0].headingDeg, 90);

  assert.ok(!P.parseCpp('nothing here').ok);
  assert.match(P.parseCpp('kX{{.waypoints = {{.yIn = 1}}}};').error, /needs \.xIn and \.yIn/);
  assert.match(P.parseCpp('kX{{.waypoints = {{.xIn = 1, .yIn = 2}}').error, /missing \}/);
  // a name is only for the actions: in the sections it's still a mistake
  assert.match(P.parseCpp('kX{{.waypoints = {{.xIn = kA, .yIn = 2}}}};').error, /expected a number, true, false, or \{/);
});

test('a point\'s claw actions go out in the routine, and come back', () => {
  const doc = P.fromSections(SMALL, 'left rush');
  P.setAction(doc, 1, 'claw', 'close');
  P.setAction(doc, 2, 'claw', 'open');
  P.setAction(doc, 3, 'claw', 'close');
  assert.deepEqual(P.actionLabels(doc.waypoints[2]), ['claw open']);
  // the sections the planner gets don't change
  assert.deepEqual(P.toSections(doc), P.toSections(P.fromSections(SMALL, 'left rush')));
  const text = P.toCpp(doc, '3.42 s planned with the Robot tab\'s models');
  // the trajectory in the background, and each point's calls once the plan reaches it
  assert.equal(text.split('\n').slice(9).join('\n'), [
    '',
    '// in registerAutons(): selector.addRoutine("left rush", &leftRush);',
    'void leftRush() {',
    '    setPose(-48, -60, 0);',
    '    runAsync([] { followTrajectory(kLeftRush); });',
    '    if (!waitUntilWaypoint(1)) return;',
    '    macros::setClawClosed(true);',
    '    if (!waitUntilWaypoint(2)) return;',
    '    macros::setClawClosed(false);',
    '    if (!waitUntilWaypoint(3)) return;',
    '    macros::setClawClosed(true);',
    '    waitForMotion();',
    '}',
  ].join('\n'));

  // Paste C++ puts them back on their points
  const parsed = P.parseCpp(text);
  assert.ok(parsed.ok, parsed.error);
  assert.deepEqual(parsed.doc.waypoints, doc.waypoints);
  assert.equal(P.toCpp(parsed.doc, '3.42 s planned with the Robot tab\'s models'), text);
  // ...written by hand, spaced out, with other code between
  const sections = P.toCpp(P.fromSections(SMALL, 'left rush')).split('\n').slice(0, 9).join('\n');
  const hand = P.parseCpp(`${sections}
    void mine() {
        runAsync([] { followTrajectory(kLeftRush); });
        waitUntilWaypoint( 0 );
        printf("go\\n");
        macros :: setClawClosed( true );
    }`);
  assert.ok(hand.ok, hand.error);
  assert.equal(hand.doc.waypoints[0].claw, 'close');
  // a call that isn't an action, on a point the path doesn't have, or before any point
  assert.match(P.parseCpp(`${sections} waitUntilWaypoint(0); macros::setIntake(true);`).error,
    /isn't something a point can do/);
  assert.match(P.parseCpp(`${sections} waitUntilWaypoint(9); macros::setClawClosed(false);`).error, /no point 9/);
  assert.match(P.parseCpp(`${sections} macros::setClawClosed(false);`).error, /before any waitUntilWaypoint/);

  // clearing one takes it off; with none left, the routine just drives it
  for (const j of [1, 2, 3]) {
    P.setAction(doc, j, 'claw', null);
  }
  assert.deepEqual(P.actionsOf(doc), []);
  assert.ok(!P.toCpp(doc).includes('waitUntilWaypoint'));
  assert.ok(P.toCpp(doc).includes('    followTrajectory(kLeftRush);'));
});

test('a section\'s direction goes out as DriveDirection, comes back, flips on Reverse, and the tank follows it', () => {
  const doc = P.fromSections(SMALL, 'left rush');
  assert.deepEqual(doc.sections.map((s) => s.direction), ['automatic', 'automatic', 'automatic']);
  // left at automatic, the C++ doesn't change
  assert.ok(!P.toCpp(doc).includes('.direction'));
  doc.sections[1].direction = 'reverse';
  const text = P.toCpp(doc);
  assert.ok(text.includes([
    '     .stopAtEnd = true,',
    '     .direction = sapphirelib::motion::DriveDirection::reverse},',
  ].join('\n')), text);
  const parsed = P.parseCpp(text);
  assert.ok(parsed.ok, parsed.error);
  assert.deepEqual(P.toSections(parsed.doc), P.toSections(doc));
  // by hand, with autons.cpp's shorter name; a value DriveDirection doesn't have is a mistake
  const hand = P.parseCpp('kX{{.waypoints = {{.xIn = 0, .yIn = 0}, {.xIn = 0, .yIn = 24}}, .direction = DriveDirection::forward}};');
  assert.ok(hand.ok, hand.error);
  assert.equal(hand.doc.sections[0].direction, 'forward');
  assert.match(P.parseCpp('kX{{.waypoints = {{.xIn = 0, .yIn = 0}}, .direction = DriveDirection::sideways}};').error,
    /must be DriveDirection::automatic, forward or reverse/);
  // a split keeps it on both halves; Reverse backs through what led front first, and twice is the same
  const split = P.fromSections([{ waypoints: [{ xIn: 0, yIn: 0, headingDeg: 0 }, { xIn: 0, yIn: 12 }, { xIn: 0, yIn: 24 }],
    direction: 'forward' }]);
  P.splitAt(split, 1);
  assert.deepEqual(split.sections.map((s) => s.direction), ['forward', 'forward']);
  P.reverse(doc);
  assert.deepEqual(doc.sections.map((s) => s.direction), ['automatic', 'forward', 'automatic']);
  P.reverse(doc);
  assert.deepEqual(doc.sections.map((s) => s.direction), ['automatic', 'reverse', 'automatic']);
  // what the planner gets: backing to a point ahead, still facing the start's way
  const models = { forward: { kS: 1.0, kV: 0.2, kA: 0.045 }, turn: { kS: 0.6, kV: 0.045, kA: 0.0065 } };
  const back = P.fromSections([{ waypoints: [{ xIn: 0, yIn: 0, headingDeg: 0 }, { xIn: 0, yIn: -24 }], direction: 'reverse' }]);
  const result = P.planFor(true, P.toSections(back), models);
  assert.ok(result.ok, result.error);
  assert.ok(result.trajectory.samples.every((s) => s.forwardPerIn === -1));
  // and two ends in one run, with no stop between, is the planner's error to show
  const clash = P.fromSections([
    { waypoints: [{ xIn: 0, yIn: 0, headingDeg: 0 }, { xIn: 0, yIn: 24 }], direction: 'forward' },
    { waypoints: [{ xIn: 0, yIn: 48 }], direction: 'reverse' },
  ]);
  assert.match(P.planFor(true, P.toSections(clash), models).error, /without a stop/);
});

test('half turns at the start finish before the robot drives off; on the way it drives on', () => {
  const doc = P.fromSections([{ waypoints: [{ xIn: -61.8, yIn: 0, headingDeg: 90 }, { xIn: -46, yIn: -17 },
    { xIn: -30, yIn: -24 }] }], 'start turns');
  P.setAction(doc, 0, 'claw', 'close');
  P.setAction(doc, 0, 'halfTurns', 2);
  P.setAction(doc, 1, 'halfTurns', 1);
  const models = { forward: { kS: 1.0, kV: 0.2, kA: 0.045 }, turn: { kS: 0.6, kV: 0.045, kA: 0.0065 } };
  const text = P.toCpp(doc, '', P.planLegs(doc, true, models));
  assert.ok(text.endsWith([
    'void startTurns() {',
    '    setPose(-61.8, 0, 90);',
    '    macros::setClawClosed(true);',
    '    halfturn::turn(2);',
    '    halfturn::waitForTurn(1500);',
    '    runAsync([] { followTrajectory(kStartTurns); });',
    '    if (!waitUntilWaypoint(1)) return;',
    '    halfturn::turn(1);',
    '    waitForMotion();',
    '}',
  ].join('\n')), text);
  // the wait isn't a point's action: Paste C++ reads the same points back
  const back = P.parseCppAll(text);
  assert.ok(back.ok, back.error);
  assert.equal(back.docs[0].waypoints[0].halfTurns, 2);
  assert.equal(back.docs[0].waypoints[1].halfTurns, 1);
});

test('a point can lift, half turn, turn in place and score: holds cut the path into legs, and the C++ comes back whole', () => {
  const doc = P.fromSections([{ waypoints: [{ xIn: -48, yIn: -60, headingDeg: 0 }, { xIn: -48, yIn: -36 },
    { xIn: -48, yIn: -24 }, { xIn: -30, yIn: -24 }] }], 'score run');
  P.setAction(doc, 1, 'lift', { goal: 'alliance', level: 2 });
  P.setAction(doc, 1, 'halfTurns', 2);
  P.setAction(doc, 2, 'turnToDeg', 90);
  P.setAction(doc, 2, 'score', true);
  assert.deepEqual(P.actionLabels(doc.waypoints[1]), ['lift ALLIANCE L2', '2 half turns']);
  assert.deepEqual(P.actionLabels(doc.waypoints[2]), ['turn to 90°', 'score']);
  // the hold at point 2 ends a section that stops there, and the path is two legs
  assert.ok(P.isHold(doc.waypoints[2]) && !P.isHold(doc.waypoints[1]));
  assert.deepEqual(P.normalizeHolds(doc), [2]);
  assert.deepEqual(doc.breaks, [2]);
  assert.equal(doc.sections[0].stopAtEnd, true);
  assert.deepEqual(P.legsOf(doc).map((l) => [l.first, l.last]), [[0, 2], [2, 3]]);
  // the second leg starts where the turn left the robot, facing 90, and drives straight east
  const models = { forward: { kS: 1.0, kV: 0.2, kA: 0.045 }, turn: { kS: 0.6, kV: 0.045, kA: 0.0065 } };
  const plan = P.planLegs(doc, true, models);
  assert.ok(plan.ok, plan.error);
  assert.deepEqual(plan.legs[1].sections[0].waypoints[0], { xIn: -48, yIn: -24, headingDeg: 90 });
  assert.ok(plan.legs[1].trajectory.samples.every((s) => Math.abs(s.headingDeg - 90) < 1e-6));
  const legTimes = plan.legs.reduce((sum, l) => sum + l.trajectory.durationS(), 0);
  assert.ok(Math.abs(plan.trajectory.durationS() - legTimes - 1e-3) < 1e-9);

  const text = P.toCpp(doc, '', plan);
  assert.ok(text.includes('const std::vector<sapphirelib::motion::TrajectorySection> kScoreRun{'));
  assert.ok(text.includes('const std::vector<sapphirelib::motion::TrajectorySection> kScoreRun2{\n' +
    '    {.waypoints = {{.xIn = -48, .yIn = -24, .headingDeg = 90},'));
  // the lift and the half turns on the way, the turn and the score standing still, then on. The leg
  // ends in the turn, so it's chained into it; the last leg ends the routine, and stops
  assert.ok(text.endsWith([
    'void scoreRun() {',
    '    setPose(-48, -60, 0);',
    '    runAsync([] { followTrajectory(kScoreRun, {.chain = true}); });',
    '    if (!waitUntilWaypoint(1)) return;',
    '    macros::setLiftLevel(macros::Goal::alliance, 2);',
    '    halfturn::turn(2);',
    '    waitForMotion();',
    '    turnTo(90);',
    '    scoreOnGoal();',
    '    followTrajectory(kScoreRun2);',
    '}',
  ].join('\n')), text);
  // Paste C++ reads it back as one path, its points' actions on
  const parsed = P.parseCppAll(text);
  assert.ok(parsed.ok, parsed.error);
  assert.equal(parsed.docs.length, 1);
  const back = parsed.docs[0];
  assert.deepEqual(back.waypoints, doc.waypoints);
  assert.deepEqual(back.breaks, doc.breaks);
  assert.deepEqual(back.sections.map((s) => s.stopAtEnd), doc.sections.map((s) => s.stopAtEnd));
  assert.equal(P.toCpp(back, '', P.planLegs(back, true, models)), text);

  // a turn at the start turns before the first leg, which leaves facing it; the leg drives on from
  // it, so it's chained. Before the score above it settles
  const start = P.fromSections([{ waypoints: [{ xIn: 0, yIn: 0, headingDeg: 0 }, { xIn: 24, yIn: 0 }] }], 'spin');
  P.setAction(start, 0, 'turnToDeg', 90);
  const spun = P.planLegs(start, true, models);
  assert.ok(spun.ok, spun.error);
  assert.equal(spun.legs.length, 1);
  assert.equal(spun.legs[0].sections[0].waypoints[0].headingDeg, 90);
  assert.ok(P.toCpp(start, '', spun).includes('    setPose(0, 0, 0);\n    turnTo(90, {.chain = true});\n    followTrajectory(kSpin);'));
  // a turn can keep at least some volts (Options::minVolts), with or without the chain, and the
  // points line carries it back in
  P.setAction(start, 0, 'turnMinVolts', 5);
  const strong = P.toCpp(start, '', spun);
  assert.ok(strong.includes('    turnTo(90, {.chain = true, .minVolts = 5});'), strong);
  const strongBack = P.parseCppAll(strong);
  assert.ok(strongBack.ok, strongBack.error);
  assert.equal(strongBack.docs[0].waypoints[0].turnMinVolts, 5);
  P.setAction(doc, 2, 'turnMinVolts', 6.5);
  const scored = P.toCpp(doc, '', plan);
  assert.ok(scored.includes('    turnTo(90, {.minVolts = 6.5});\n    scoreOnGoal();'), scored);
  const scoredBack = P.parseCppAll(scored).docs[0];
  assert.equal(P.toCpp(scoredBack, '', P.planLegs(scoredBack, true, models)), scored);
  // a turning point's lift can wait for the turn: after it, before the robot drives on, and the
  // turn still chains into the leg
  P.setAction(start, 0, 'lift', { goal: 'alliance', level: 3 });
  P.setAction(start, 0, 'liftAfterTurn', true);
  const lifted = P.toCpp(start, '', spun);
  assert.ok(lifted.includes('    turnTo(90, {.chain = true, .minVolts = 5});\n' +
    '    macros::setLiftLevel(macros::Goal::alliance, 3);\n    followTrajectory(kSpin);'), lifted);
  assert.equal(P.parseCppAll(lifted).docs[0].waypoints[0].liftAfterTurn, true);
  // without it the lift goes first, as the robot reaches the point
  P.setAction(start, 0, 'liftAfterTurn', false);
  assert.ok(P.toCpp(start, '', spun).includes('    macros::setLiftLevel(macros::Goal::alliance, 3);\n    turnTo(90'));
  P.setAction(start, 0, 'liftAfterTurn', true);
  P.setAction(start, 0, 'lift', null);
  assert.equal(start.waypoints[0].liftAfterTurn, undefined);
  // a wait: pros::delay() after the point's actions, read back from the points line, 0 for none
  P.setAction(start, 0, 'waitMs', 500);
  const waited = P.toCpp(start, '', spun);
  assert.ok(waited.includes('    pros::delay(500);\n    turnTo(90'), waited);
  assert.equal(P.parseCppAll(waited).docs[0].waypoints[0].waitMs, 500);
  P.setAction(start, 0, 'waitMs', 0);
  assert.equal(start.waypoints[0].waitMs, undefined);
  // 0 is none, and a point that stops turning drops it
  P.setAction(start, 0, 'turnMinVolts', 0);
  assert.equal(start.waypoints[0].turnMinVolts, undefined);
  P.setAction(start, 0, 'turnMinVolts', 5);
  P.setAction(start, 0, 'turnToDeg', null);
  assert.equal(start.waypoints[0].turnMinVolts, undefined);
  // without any of these, a path's C++ is as it always was: one trajectory, no points line
  assert.ok(!P.toCpp(P.fromSections(SMALL, 'left rush')).includes('Sapphire Paths points'));
});

test('autoClaw at a point: on to grab the next Pin, warned while the claw still holds the preload', () => {
  const doc = P.fromSections([{ waypoints: [{ xIn: -48, yIn: -23.55, headingDeg: 90 }, { xIn: -40, yIn: -23.55 },
    { xIn: -30.2, yIn: -23.55 }] }], 'grab');
  P.setAction(doc, 1, 'autoClaw', 'on');
  assert.deepEqual(P.actionLabels(doc.waypoints[1]), ['autoClaw on']);
  // autonomous shuts the claw on the preload before the routine: nothing has opened it yet
  assert.ok(P.autoClawWithoutOpenClaw(doc, 1));
  P.setAction(doc, 0, 'claw', 'open');
  assert.ok(!P.autoClawWithoutOpenClaw(doc, 1));
  // it isn't a hold: one trajectory, autoClaw turned on as the plan reaches point 1
  assert.equal(P.legsOf(doc).length, 1);
  const text = P.toCpp(doc);
  assert.ok(text.endsWith([
    'void grab() {',
    '    setPose(-48, -23.55, 90);',
    '    macros::setClawClosed(false);',
    '    runAsync([] { followTrajectory(kGrab); });',
    '    if (!waitUntilWaypoint(1)) return;',
    '    macros::setAutoClaw(true);',
    '    waitForMotion();',
    '}',
  ].join('\n')), text);
  const back = P.parseCppAll(text);
  assert.ok(back.ok, back.error);
  assert.deepEqual(back.docs[0].waypoints, doc.waypoints);
  // and off again
  P.setAction(doc, 2, 'autoClaw', 'off');
  assert.ok(P.toCpp(doc).includes('    macros::setAutoClaw(false);'));
});

test('actions stay on their points through editing and reversing', () => {
  const doc = P.fromSections(SMALL, 'left rush');
  P.setAction(doc, 2, 'claw', 'open');
  // a point inserted before it moves it along, and removing another doesn't take it
  P.insertWaypoint(doc, 1, { xIn: -44, yIn: -45 });
  assert.equal(doc.waypoints[3].claw, 'open');
  P.removeWaypoint(doc, 1);
  assert.equal(doc.waypoints[2].claw, 'open');
  // driven backward, it's still where it was on the field
  P.reverse(doc);
  const at = doc.waypoints.findIndex((w) => w.claw === 'open');
  assert.deepEqual([doc.waypoints[at].xIn, doc.waypoints[at].yIn], [-24, -12]);
  assert.deepEqual(P.actionsOf(doc).map(({ waypoint, action }) => [waypoint, action.label]), [[at, 'claw open']]);
});

test('every action calls something robot/macros.hpp declares', () => {
  // the routine Copy C++ writes calls these from autons.cpp, as macros::<call>(<arg>)
  const header = require('node:fs').readFileSync(require('node:path').join(__dirname, '../../../include/robot/macros.hpp'), 'utf8');
  for (const call of new Set(P.ACTIONS.map((a) => a.call))) {
    assert.match(header, new RegExp(`\\bvoid ${call}\\(bool \\w+\\);`), `macros.hpp declares ${call}(bool)`);
  }
});

test('Paste C++ reads every path a routine has: autons.cpp\'s, which plans with the simulator\'s chassis and the robot\'s', () => {
  const fs = require('node:fs');
  const path = require('node:path');
  const W = require('../js/world.js');
  const source = fs.readFileSync(path.join(__dirname, '../../../src/robot/autons.cpp'), 'utf8');
  // a routine the planner made has a points line, which makes a paste of the whole file that
  // routine's path, its legs joined: it plans for the tank (Auto-Tune's models, 2026-11-28)
  const pointsLine = /\/\/\s*Sapphire Paths points:[^\n]*/g;
  if (pointsLine.test(source)) {
    const routine = P.parseCppAll(source);
    assert.ok(routine.ok, routine.error);
    assert.equal(routine.docs.length, 1);
    const tankModels = { forward: { kS: 1.178, kV: 0.1641, kA: 0.0313 }, turn: { kS: 1.207, kV: 0.01855, kA: 0.00271 } };
    const plan = P.planLegs(routine.docs[0], true, tankModels);
    assert.ok(plan.ok, plan.error);
  }
  // without it, the trajectory example's path comes in with any others
  const parsed = P.parseCppAll(source.replace(pointsLine, ''));
  assert.ok(parsed.ok, parsed.error);
  const example = parsed.docs.find((d) => d.name === 'trajectory example');
  assert.ok(example, parsed.docs.map((d) => d.name).join(', '));
  const robotModels = {
    forward: { kS: 0.30, kV: 0.1698, kA: 0.0383 },
    strafe: { kS: 2.21, kV: 0.3234, kA: 0.0838 },
    turn: { kS: 1.10, kV: 0.0318, kA: 0.0019 },
  };
  for (const models of [W.defaultSettings().models, robotModels]) {
    const plan = T.generateTrajectory(P.toSections(example), models);
    assert.ok(plan.ok, plan.error);
  }
});

test('a lone path pasted with other constants keeps its actions; several paths come in without', () => {
  const doc = P.fromSections(SMALL, 'left rush');
  P.setAction(doc, 1, 'claw', 'open');
  const config = 'const sapphirelib::motion::TrajectoryFollowConfig kFollow{.positionErrorThresholdIn = 0.5};\n';
  const one = P.parseCppAll(config + P.toCpp(doc));
  assert.ok(one.ok, one.error);
  assert.equal(one.docs.length, 1);
  assert.equal(one.docs[0].waypoints[1].claw, 'open');
  // a lone path's actions are read from what follows it: in a whole autons.cpp, every routine after
  // it, whose other macros calls aren't a point's. The path comes in without them, saying so
  const file = P.parseCppAll(`${P.toCpp(doc)}\nvoid later() {\n    macros::setAutoClaw(true);\n}\n`);
  assert.ok(file.ok, file.error);
  assert.equal(file.docs.length, 1);
  assert.match(file.warning, /actions weren't read/);

  const two = P.parseCppAll(`${P.toCpp(doc)}\n${P.toCpp(P.fromSections(TOUR_CHAIN, 'tour'))}`);
  assert.ok(two.ok, two.error);
  assert.deepEqual(two.docs.map((d) => d.name), ['left rush', 'tour']);
  assert.equal(two.docs[0].waypoints[1].claw, undefined);

  assert.ok(!P.parseCppAll('nothing here').ok);
  assert.match(P.parseCppAll(config).error, /expected a list of sections/);
});

test('a loop drives a stretch again: a for loop in the C++, its scores climbing, the bottom staying, read back whole', () => {
  // the skills shape: off the goal backward to the loader, back onto the goal, three times
  const doc = P.fromSections([
    { waypoints: [{ xIn: -48, yIn: -60, headingDeg: 0 }, { xIn: -48, yIn: -36, headingDeg: 0 }], stopAtEnd: true },
    { waypoints: [{ xIn: -48, yIn: -52, headingDeg: 0 }], stopAtEnd: true, direction: 'reverse' },
    { waypoints: [{ xIn: -48, yIn: -36.5, headingDeg: 0 }], stopAtEnd: true, direction: 'forward' },
    { waypoints: [{ xIn: -30, yIn: -36 }] },
  ], 'loader loop');
  P.setAction(doc, 1, 'score', true);
  // down at the loader, up to L4 back at the goal: only the score's level climbs
  P.setAction(doc, 2, 'lift', { goal: 'alliance', level: 0 });
  P.setAction(doc, 3, 'lift', { goal: 'alliance', level: 4 });
  P.setAction(doc, 3, 'score', true);
  P.setAction(doc, 3, 'loop', { from: 1, count: 3, liftPerLoop: 1 });
  assert.deepEqual(P.validLoops(doc), [{ from: 1, to: 3, count: 3, liftPerLoop: 1 }]);
  assert.deepEqual(P.actionLabels(doc.waypoints[3]), ['lift ALLIANCE L4', 'score', 'loop to 1 ×3, lifts +1 a loop']);
  P.normalizeHolds(doc);
  assert.deepEqual(P.legsOf(doc).map((l) => [l.first, l.last]), [[0, 1], [1, 3], [3, 4]]);

  const models = { forward: { kS: 1.0, kV: 0.2, kA: 0.045 }, turn: { kS: 0.6, kV: 0.045, kA: 0.0065 } };
  const plan = P.planLegs(doc, true, models);
  assert.ok(plan.ok, plan.error);
  assert.deepEqual(P.loopProblems(doc, plan), []);
  // the loop's leg twice more
  assert.ok(Math.abs(P.loopDrivingS(doc, plan) - 2 * plan.legs[1].trajectory.durationS()) < 1e-9);
  const text = P.toCpp(doc, '', plan);
  assert.ok(text.includes('    scoreOnGoal();\n    for (int i = 0; i < 3; i++) {\n' +
    '        runAsync([] { followTrajectory(kLoaderLoop2, {.stallMs = 100}); });\n        if (!waitUntilWaypoint(1)) return;\n' +
    '        macros::setLiftLevel(macros::Goal::alliance, 0);\n        if (!waitUntilWaypoint(2)) return;\n' +
    '        macros::setLiftLevel(macros::Goal::alliance, 4 + i);\n        waitForMotion();\n' +
    '        scoreOnGoal();\n    }\n    followTrajectory(kLoaderLoop3);\n'), text);
  const back = P.parseCppAll(text).docs[0];
  assert.deepEqual(back.waypoints[3].loop, { from: 1, count: 3, liftPerLoop: 1 });
  assert.equal(P.toCpp(back, '', P.planLegs(back, true, models)), text);

  // a loop that doesn't say climbs 1 a time round; 0 keeps the same level
  P.setAction(doc, 3, 'loop', { from: 1, count: 3 });
  assert.equal(P.validLoops(doc)[0].liftPerLoop, 1);
  assert.ok(P.toCpp(doc, '', plan).includes('        macros::setLiftLevel(macros::Goal::alliance, 4 + i);\n'));
  P.setAction(doc, 3, 'loop', { from: 1, count: 3, liftPerLoop: 0 });
  assert.ok(P.toCpp(doc, '', plan).includes('        macros::setLiftLevel(macros::Goal::alliance, 4);\n'));
  assert.deepEqual(P.actionLabels(doc.waypoints[3]), ['lift ALLIANCE L4', 'score', 'loop to 1 ×3, lifts 0 a loop']);
  P.setAction(doc, 3, 'loop', { from: 1, count: 3, liftPerLoop: 1 });
  // points added or removed before the loop's start move it with them; removing that point drops it
  P.insertWaypoint(doc, 1, { xIn: -48, yIn: -50 });
  assert.deepEqual(doc.waypoints[4].loop, { from: 2, count: 3, liftPerLoop: 1 });
  P.removeWaypoint(doc, 1);
  assert.deepEqual(doc.waypoints[3].loop, { from: 1, count: 3, liftPerLoop: 1 });

  // what's wrong is said: the end away from the start, a lift past its top, a loop forward
  doc.waypoints[3].xIn = -44;
  P.setAction(doc, 3, 'lift', { goal: 'alliance', level: 5 });
  const problems = P.loopProblems(doc, null);
  assert.ok(problems.some((p) => p.includes('point 3 is 4.0 in from point 1')), problems.join('; '));
  assert.ok(problems.some((p) => p.includes("point 3's lift reaches L7")), problems.join('; '));
  assert.ok(!problems.some((p) => p.includes("point 2's lift")), problems.join('; '));
  P.setAction(doc, 1, 'loop', { from: 3, count: 2 });
  assert.ok(P.loopProblems(doc, null).some((p) => p.includes('must go back to an earlier point')));

  // a new path, no points yet, still writes its C++
  assert.ok(P.toCpp(P.emptyDoc('fresh')).includes('void fresh() {'));
});

test('a lift on grab goes out with the autoClaw before it, and round a loop for the next time round', () => {
  const doc = P.fromSections([{ waypoints: [
    { xIn: 0, yIn: 0, headingDeg: 90 }, { xIn: 12, yIn: 0 }, { xIn: 24, yIn: 0 }, { xIn: 36, yIn: 0 },
    { xIn: 48, yIn: 0 }, { xIn: 60, yIn: 0, headingDeg: 90 },
  ] }], 'grab lift');
  P.setAction(doc, 1, 'autoClaw', 'on');
  P.setAction(doc, 2, 'lift', { goal: 'alliance', level: 3 });
  P.setAction(doc, 2, 'liftOnGrab', true);
  P.setAction(doc, 2, 'grabClearIn', 6);
  // a loop over 2..5 whose grab (point 4) lifts point 3's on the next time round
  P.setAction(doc, 3, 'lift', { goal: 'alliance', level: 2 });
  P.setAction(doc, 3, 'liftOnGrab', true);
  P.setAction(doc, 4, 'autoClaw', 'on');
  P.setAction(doc, 5, 'loop', { from: 2, count: 3 });
  const grabs = P.grabLiftsOf(doc);
  assert.deepEqual([...grabs.byClaw], [[1, { at: 2, nextLoop: false }], [4, { at: 3, nextLoop: true }]]);
  const text = P.toCpp(doc);
  assert.match(text, /macros::setAutoClaw\(true\);\n\s*macros::liftOnGrab\(macros::Goal::alliance, 3, 6\);/);
  assert.match(text, /if \(i \+ 1 < 3\) macros::liftOnGrab\(macros::Goal::alliance, 2 \+ \(i \+ 1\)\);/);
  assert.doesNotMatch(text, /setLiftLevel\(macros::Goal::alliance, [23]/);
  // clearing the lift clears both
  P.setAction(doc, 2, 'lift', null);
  assert.equal(doc.waypoints[2].liftOnGrab, undefined);
  assert.equal(doc.waypoints[2].grabClearIn, undefined);
});

test('a leg onto a goal it scores on gives up its hold after a short stall; others keep the default', () => {
  const doc = P.fromSections([{ waypoints: [
    { xIn: 0, yIn: 0, headingDeg: 90 }, { xIn: 12, yIn: 0 }, { xIn: 24, yIn: 0, headingDeg: 90 },
    { xIn: 12, yIn: 0 }, { xIn: 0, yIn: 0, headingDeg: 90 },
  ] }], 'goal stall');
  P.setAction(doc, 1, 'autoClaw', 'on'); // a point action: the leg runs in the background
  P.setAction(doc, 2, 'score', true);
  P.setAction(doc, 4, 'turnToDeg', 0);
  const text = P.toCpp(doc);
  assert.match(text, /runAsync\(\[\] \{ followTrajectory\(kGoalStall, \{\.stallMs = 100\}\); \}\);[\s\S]*waitForMotion\(\);\n\s*scoreOnGoal\(\);/);
  assert.match(text, /followTrajectory\(kGoalStall2, \{\.chain = true\}\);/);
});

test('a point can wait for the lift: a hold, after its turn, macros::waitForLift() in the C++, read back whole', () => {
  const doc = P.fromSections([{ waypoints: [{ xIn: -48, yIn: -60, headingDeg: 0 }, { xIn: -48, yIn: -40 },
    { xIn: -30, yIn: -40 }] }], 'lift wait');
  P.setAction(doc, 1, 'lift', { goal: 'alliance', level: 4 });
  P.setAction(doc, 1, 'turnToDeg', 90);
  P.setAction(doc, 1, 'waitLift', true);
  assert.ok(P.isHold(doc.waypoints[1]));
  assert.deepEqual(P.actionLabels(doc.waypoints[1]), ['lift ALLIANCE L4', 'turn to 90°', 'wait for lift']);
  const text = P.toCpp(doc);
  // the turn settles before the wait (not chained into the leg after it), then the robot drives on
  assert.match(text, /turnTo\(90\);\n    macros::waitForLift\(1500\);\n    followTrajectory\(kLiftWait2\);/);
  const parsed = P.parseCppAll(text);
  assert.ok(parsed.ok, parsed.error);
  assert.equal(parsed.docs[0].waypoints[1].waitLift, true);
  assert.equal(P.toCpp(parsed.docs[0]), text);
  P.setAction(doc, 1, 'waitLift', false);
  assert.equal(doc.waypoints[1].waitLift, undefined);
});

test('a point can wait for its half turns: a hold, halfturn::waitForTurn() after them, read back whole', () => {
  const doc = P.fromSections([{ waypoints: [{ xIn: -48, yIn: -60, headingDeg: 90 }, { xIn: -24, yIn: -60 },
    { xIn: 0, yIn: -60 }] }], 'toggle wait');
  P.setAction(doc, 1, 'halfTurns', 6);
  P.setAction(doc, 1, 'waitHalfTurns', true);
  assert.ok(P.isHold(doc.waypoints[1]));
  assert.deepEqual(P.actionLabels(doc.waypoints[1]), ['6 half turns, waited for']);
  const text = P.toCpp(doc);
  // half a second a half turn and half a second more, standing at the point
  assert.match(text, /halfturn::turn\(6\);\n    waitForMotion\(\);\n    halfturn::waitForTurn\(3500\);\n    followTrajectory\(kToggleWait2\);/);
  assert.equal(P.toCpp(P.parseCppAll(text).docs[0]), text);
  // no half turns, nothing to wait for
  P.setAction(doc, 1, 'halfTurns', 0);
  assert.equal(doc.waypoints[1].waitHalfTurns, undefined);
  assert.ok(!P.isHold(doc.waypoints[1]));
});

test('a turn can settle instead of chaining into the leg after it, read back whole', () => {
  const doc = P.fromSections([{ waypoints: [{ xIn: -48, yIn: -60, headingDeg: 0 }, { xIn: -48, yIn: -40 },
    { xIn: -30, yIn: -40 }] }], 'turn settle');
  P.setAction(doc, 1, 'turnToDeg', 90);
  P.setAction(doc, 1, 'turnMinVolts', 2);
  assert.match(P.toCpp(doc), /turnTo\(90, \{\.chain = true, \.minVolts = 2\}\);/);
  P.setAction(doc, 1, 'turnSettle', true);
  assert.deepEqual(P.actionLabels(doc.waypoints[1]), ['turn to 90° at 2V+, settled']);
  const text = P.toCpp(doc);
  assert.match(text, /turnTo\(90, \{\.minVolts = 2\}\);\n    followTrajectory\(kTurnSettle2\);/);
  assert.match(text, /followTrajectory\(kTurnSettle, \{\.chain = true\}\);\n    turnTo\(90/);
  const parsed = P.parseCppAll(text);
  assert.ok(parsed.ok, parsed.error);
  assert.equal(parsed.docs[0].waypoints[1].turnSettle, true);
  assert.equal(P.toCpp(parsed.docs[0]), text);
  P.setAction(doc, 1, 'turnToDeg', null);
  assert.equal(doc.waypoints[1].turnSettle, undefined);
});

test('a turn point can be reached: the leg into it hands over within 0.5in, read back whole', () => {
  const doc = P.fromSections([{ waypoints: [{ xIn: -48, yIn: -60, headingDeg: 0 }, { xIn: -48, yIn: -40 },
    { xIn: -30, yIn: -40 }] }], 'turn reach');
  P.setAction(doc, 1, 'turnToDeg', 90);
  P.setAction(doc, 1, 'turnReach', true);
  assert.deepEqual(P.actionLabels(doc.waypoints[1]), ['turn to 90°, reached']);
  const text = P.toCpp(doc);
  assert.match(text, /followTrajectory\(kTurnReach, \{\.chain = true, \.chainErrorIn = 0\.5\}\);\n    turnTo\(90, \{\.chain = true\}\);/);
  const parsed = P.parseCppAll(text);
  assert.ok(parsed.ok, parsed.error);
  assert.equal(parsed.docs[0].waypoints[1].turnReach, true);
  assert.equal(P.toCpp(parsed.docs[0]), text);
  P.setAction(doc, 1, 'turnToDeg', null);
  assert.equal(doc.waypoints[1].turnReach, undefined);
});

test('a point can grab at the end: a hold, macros::grabNow() first, read back whole', () => {
  const doc = P.fromSections([{ waypoints: [{ xIn: -48, yIn: -57, headingDeg: 266 }, { xIn: -61.5, yIn: -58 },
    { xIn: -48, yIn: -57 }] }], 'grab end');
  P.setAction(doc, 1, 'grabAtEnd', true);
  assert.ok(P.isHold(doc.waypoints[1]));
  assert.deepEqual(P.actionLabels(doc.waypoints[1]), ['grab at end']);
  const text = P.toCpp(doc);
  assert.match(text, /followTrajectory\(kGrabEnd\);\n    macros::grabNow\(\);\n    followTrajectory\(kGrabEnd2\);/);
  const parsed = P.parseCppAll(text);
  assert.ok(parsed.ok, parsed.error);
  assert.equal(parsed.docs[0].waypoints[1].grabAtEnd, true);
  assert.equal(P.toCpp(parsed.docs[0]), text);
});

test('a document can start every leg from the robot: .startFromRobotIn on each, read back whole', () => {
  const doc = P.fromSections([{ waypoints: [{ xIn: -48, yIn: -60, headingDeg: 0 }, { xIn: -48, yIn: -40 },
    { xIn: -30, yIn: -40 }] }], 'from robot');
  P.setAction(doc, 1, 'turnToDeg', 90);
  doc.fromRobot = true;
  const text = P.toCpp(doc);
  assert.match(text, /followTrajectory\(kFromRobot, \{\.chain = true, \.startFromRobotIn = 6\}\);/);
  assert.match(text, /followTrajectory\(kFromRobot2, \{\.startFromRobotIn = 6\}\);/);
  const parsed = P.parseCppAll(text);
  assert.ok(parsed.ok, parsed.error);
  assert.equal(parsed.docs[0].fromRobot, true);
  assert.equal(P.toCpp(parsed.docs[0]), text);
});

test('a score can dip deeper: scoreOnGoal(deg), read back whole, cleared with the score', () => {
  const doc = P.fromSections([{ waypoints: [{ xIn: -48, yIn: -60, headingDeg: 0 }, { xIn: -48, yIn: -40 },
    { xIn: -48, yIn: -55 }] }], 'deep dip');
  P.setAction(doc, 1, 'score', true);
  P.setAction(doc, 1, 'scoreDipDeg', 20);
  assert.deepEqual(P.actionLabels(doc.waypoints[1]), ['score, 20° deeper']);
  const text = P.toCpp(doc);
  assert.match(text, /\n    scoreOnGoal\(20\);\n/);
  const parsed = P.parseCppAll(text);
  assert.ok(parsed.ok, parsed.error);
  assert.equal(parsed.docs[0].waypoints[1].scoreDipDeg, 20);
  assert.equal(P.toCpp(parsed.docs[0]), text);
  P.setAction(doc, 1, 'scoreHold', true);
  assert.deepEqual(P.actionLabels(doc.waypoints[1]), ['score, 20° deeper, held']);
  assert.match(P.toCpp(doc), /\n    scoreOnGoal\(20, false\);\n/);
  P.setAction(doc, 1, 'score', false);
  assert.equal(doc.waypoints[1].scoreDipDeg, undefined);
  assert.equal(doc.waypoints[1].scoreHold, undefined);
});

test("a point's lift comes before its autoClaw, so it can't cancel the grab's lift (SL000278)", () => {
  const doc = P.fromSections([{ waypoints: [{ xIn: -48, yIn: -60, headingDeg: 0 }, { xIn: -48, yIn: -40 },
    { xIn: -48, yIn: -55 }] }], 'lift first');
  P.setAction(doc, 1, 'lift', { goal: 'alliance', level: 0 });
  P.setAction(doc, 1, 'autoClaw', 'on');
  const text = P.toCpp(doc);
  assert.ok(text.indexOf('setLiftLevel(macros::Goal::alliance, 0)') < text.indexOf('setAutoClaw(true)'), text);
});
