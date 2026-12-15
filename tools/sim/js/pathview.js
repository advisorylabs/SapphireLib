/*
 * SapphireLib simulator: pathview.js
 *
 * The path planner (planner.html, planner.js): draw a trajectory chain on the field, split it into
 * sections with their own limits, see the speed the planner gives it, drive
 * it in the simulator, and copy it out as C++ for src/robot/autons.cpp (and
 * paste that back in to keep editing). The robot plans the same chain with
 * the same planner (trajectory.js is its port), so what this shows is what
 * the robot drives, given the same axis models. Planned on Override's field
 * (field.js): it says where the routine starts against SG1 and what the
 * robot's footprint runs into on the way, and turns a routine into the other
 * alliance's or the other Quadrant's.
 *
 * The path document, and its C++ in both directions, are plain functions
 * that also load under Node for the tests. build() wires the planner's
 * panels, in a browser only.
 *
 * A document is { name, waypoints: [{ xIn, yIn, headingDeg }] (headingDeg
 * null for none), breaks, sections }: section k ends at waypoint breaks[k]
 * (each section after the first starts from the previous one's last point),
 * and sections[k] is { constraints, stopAtEnd, direction }: direction is which
 * end leads on a tank (TrajectorySection::direction), 'automatic', 'forward'
 * or 'reverse' (DIRECTIONS). A waypoint may also say what
 * happens there (absent for nothing): claw 'open' or 'close' (see ACTIONS),
 * autoClaw 'on' or 'off' (macros::setAutoClaw()), lift { goal, level } (macros::setLiftLevel()), halfTurns (the half-turn
 * motor's halfturn::turn(); the start's finish before the robot moves, and so do a point's with waitHalfTurns, a hold:
 * halfturn::waitForTurn() there) as the plan reaches the point, and turnToDeg (a
 * turn in place, at least turnMinVolts if set: turnTo()'s Options::minVolts; liftAfterTurn moves the
   * point's lift to after that turn, before it drives on; liftOnGrab moves it to the moment the grab
   * of the autoClaw 'on' before it shuts the claw, macros::liftOnGrab(), grabClearIn inches from the
   * grab if set), waitMs (pros::delay() after the point's
 * actions, and at the start after the half turns' wait: the routine waits, and the robot with it
 * unless the point is partway through a leg)
 * waitLift (macros::waitForLift(), after the turn: a Pin lifted high is all the way up before the
 * robot drives on, so it doesn't sweep a stack over) and score (autons.cpp's scoreOnGoal()) with
 * the robot stopped there. A point may also loop: loop { from, count, liftPerLoop } on it sends the routine
 * back to just after point `from` once it's done here, `count` times round in all (a for loop in
 * the C++), every lift in that stretch above the bottom climbing liftPerLoop levels each time round
 * (1 unless it says: scores stack on the goal; 0 for the same level each time; a lift to the
 * bottom stays there).
 * Its two ends cut the path into legs as holds do, and the loop's last point should be where its
 * first is, facing the same way, since each time round starts from there.
 * A point that turns, waits for the lift or scores is a hold: it ends a section
 * that stops (normalizeHolds()), and the path is planned and driven as one
 * trajectory per leg between holds (legsOf(), planLegs()). They go out in the
 * routine Copy C++ writes after the legs' sections (routineSteps()).
 *
 * Plain script: window.SIM.pathview in a browser, require('./pathview.js') in
 * Node.
 *
 * Team 96671H: Hitmen
 */
(function (factory) {
  if (typeof module === 'object' && module.exports) {
    module.exports = factory(require('./trajectory.js'), require('./field.js'));
  } else {
    const root = typeof self !== 'undefined' ? self : this;
    root.SIM = root.SIM || {};
    root.SIM.pathview = factory(root.SIM.trajectory, root.SIM.field);
  }
})(function (T, F) {
  'use strict';

  const kStorageKey = 'sapphire-sim.paths.v1';
  // the footprint, kept apart from the paths: it's the robot's, not any one path's
  const kRobotStorageKey = 'sapphire-sim.robot.v1';
  const kSnapIn = 0.5;
  // Seat in aligner: how far from the aligner a Goal, Pin or Cup may be, and the gap it leaves
  const kSeatReachIn = 18;
  const kSeatClearIn = 0.02;
  const kFieldHalfIn = 70.25;
  const AXES = [['forward', 'Fwd', 'in'], ['strafe', 'Strafe', 'in'], ['turn', 'Turn', '°']];
  // each section's color, by the page's CSS tokens (render.js reads the same names)
  const SECTION_COLORS = ['series-1', 'series-3', 'series-7', 'series-5', 'series-4', 'series-2'];
  // What a point can have the robot's claw do, and the call that does it in
  // autons.cpp (include/robot/macros.hpp). `field` is the waypoint's field for that mechanism and
  // `value` what it holds for this one; within a point they go out in this order.
  const ACTIONS = [
    { field: 'claw', value: 'open', call: 'setClawClosed', arg: 'false', label: 'claw open' },
    { field: 'claw', value: 'close', call: 'setClawClosed', arg: 'true', label: 'claw close' },
  ];
  // each mechanism's field and name, in ACTIONS' order
  const MECHANISMS = [['claw', 'Claw']];
  // the lift's goals and their top level, as macros.cpp's ladder has them (every goal from L1; 0 is
  // the bottom): what a point's lift can be set to
  const LIFT_GOALS = [
    { goal: 'alliance', label: 'ALLIANCE', top: 6 },
    { goal: 'medium', label: 'MEDIUM', top: 5 },
    { goal: 'center', label: 'CENTER', top: 5 },
  ];
  // everything a point can do, as its fields
  // a scoring leg's TrajectoryFollowConfig::stallMs (routineSteps())
  const GOAL_STALL_MS = 100;
  // a leg into a Reach point's turn hands over within this along its heading
  // (TrajectoryFollowConfig::chainErrorIn), not 3in: the back-ups into the stack turns stopped ~1.5in
  // short, and the stack legs started 1-1.7in off their lines (SL000264-266). Not every settled turn:
  // on the loader turn points it cost 0.15-0.7s each (SL000268, 62.6s)
  const REACH_CHAIN_IN = 0.5;
  // a document with fromRobot: every leg starts from the robot when it's within this of the leg's first point
  // (TrajectoryFollowConfig::startFromRobotIn): planned from fixed points, legs started 1-6in off the robot and
  // it swung across them getting on (SL000264-268)
  const FROM_ROBOT_IN = 6;
  // a waitLift point's macros::waitForLift() timeout: L6 took 1.6s from the bottom (SL000234)
  const WAIT_LIFT_MS = 1500;
  const POINT_FIELDS = ['claw', 'autoClaw', 'grabAtEnd', 'lift', 'liftAfterTurn', 'liftOnGrab', 'grabClearIn', 'halfTurns', 'waitHalfTurns', 'waitMs', 'turnToDeg', 'turnMinVolts', 'turnSettle', 'turnReach', 'waitLift', 'score', 'scoreDipDeg', 'scoreHold', 'loop'];
  // the most times round a loop, and how far its last point may end from its first
  const kMaxLoopCount = 20;
  const kLoopGapIn = 2;
  const kLoopGapDeg = 10;
  // TrajectorySection::direction's values (DriveDirection), and what the tab calls them
  const DIRECTIONS = [
    { value: 'automatic', label: 'Auto', title: 'Goes along with the rest of its run; if no section of the run says, '
      + 'the end that faces the run\'s first point leads' },
    { value: 'forward', label: 'Front', title: 'Drives this section front first (DriveDirection::forward)' },
    { value: 'reverse', label: 'Back', title: 'Backs through this section (DriveDirection::reverse)' },
  ];
  const kDirectionEnum = 'sapphirelib::motion::DriveDirection';
  const directionOf = (section) => (section && DIRECTIONS.some((d) => d.value === section.direction) ? section.direction
    : 'automatic');

  // --- The document -----------------------------------------------------------------------------

  function clone(value) {
    return JSON.parse(JSON.stringify(value));
  }

  function emptyDoc(name = 'path') {
    return { name, waypoints: [], breaks: [],
      sections: [{ constraints: T.trajectoryConstraints(), stopAtEnd: false, direction: 'automatic' }] };
  }

  /** A document from a chain of sections (TrajectorySection-shaped objects). */
  function fromSections(sections, name = 'path') {
    const doc = { name, waypoints: [], breaks: [], sections: [] };
    sections.forEach((section, k) => {
      for (const w of section.waypoints) {
        doc.waypoints.push({ xIn: w.xIn, yIn: w.yIn, headingDeg: w.headingDeg === undefined ? null : w.headingDeg });
      }
      if (k + 1 < sections.length) doc.breaks.push(doc.waypoints.length - 1);
      doc.sections.push({ constraints: T.trajectoryConstraints(section.constraints), stopAtEnd: !!section.stopAtEnd,
        direction: directionOf(section) });
    });
    if (doc.sections.length === 0) {
      doc.sections.push({ constraints: T.trajectoryConstraints(), stopAtEnd: false, direction: 'automatic' });
    }
    return doc;
  }

  /** The chain generateTrajectory() takes. */
  function toSections(doc) {
    const out = [];
    let start = 0;
    for (let k = 0; k < doc.sections.length; ++k) {
      const end = k < doc.breaks.length ? doc.breaks[k] : doc.waypoints.length - 1;
      const waypoints = doc.waypoints.slice(start, end + 1).map((w) => {
        const point = { xIn: w.xIn, yIn: w.yIn };
        if (w.headingDeg !== null && w.headingDeg !== undefined) point.headingDeg = w.headingDeg;
        return point;
      });
      out.push({ waypoints, constraints: clone(doc.sections[k].constraints), stopAtEnd: doc.sections[k].stopAtEnd,
        direction: directionOf(doc.sections[k]) });
      start = end + 1;
    }
    return out;
  }

  /** The section waypoint j is in. A section's last point (the junction) is its own. */
  function sectionOf(doc, j) {
    let k = 0;
    while (k < doc.breaks.length && doc.breaks[k] < j) ++k;
    return k;
  }

  /** Merge section k + 1 into section k: the joined section keeps k's limits and k + 1's stop. */
  function mergeSections(doc, k) {
    if (k < 0 || k >= doc.breaks.length) return;
    doc.breaks.splice(k, 1);
    doc.sections[k].stopAtEnd = doc.sections[k + 1].stopAtEnd;
    doc.sections.splice(k + 1, 1);
  }

  /** Breaks must sit strictly inside the path; drop any that don't, merging their sections. */
  function tidyBreaks(doc) {
    for (let k = doc.breaks.length - 1; k >= 0; --k) {
      const b = doc.breaks[k];
      if (b < 1 || b > doc.waypoints.length - 2 || (k > 0 && doc.breaks[k - 1] >= b)) mergeSections(doc, k);
    }
  }

  function insertWaypoint(doc, index, point) {
    const w = { xIn: point.xIn, yIn: point.yIn, headingDeg: point.headingDeg === undefined ? null : point.headingDeg };
    for (const field of POINT_FIELDS) if (point[field] !== undefined && point[field] !== null) w[field] = point[field];
    // the first point is where the robot starts: it always has a heading
    if (doc.waypoints.length === 0 && w.headingDeg === null) w.headingDeg = 0;
    doc.waypoints.splice(index, 0, w);
    for (let k = 0; k < doc.breaks.length; ++k) if (doc.breaks[k] >= index) doc.breaks[k]++;
    for (const p of doc.waypoints) if (p !== w && p.loop && p.loop.from >= index) p.loop.from++;
    tidyBreaks(doc);
    return index;
  }

  function addWaypoint(doc, point) {
    return insertWaypoint(doc, doc.waypoints.length, point);
  }

  function removeWaypoint(doc, index) {
    if (index < 0 || index >= doc.waypoints.length) return;
    const k = doc.breaks.indexOf(index);
    if (k >= 0) mergeSections(doc, k);
    doc.waypoints.splice(index, 1);
    for (let i = 0; i < doc.breaks.length; ++i) if (doc.breaks[i] > index) doc.breaks[i]--;
    // a loop back to the point removed goes with it
    for (const p of doc.waypoints) {
      if (!p.loop) continue;
      if (p.loop.from === index) delete p.loop;
      else if (p.loop.from > index) p.loop.from--;
    }
    if (index === 0 && doc.waypoints.length && doc.waypoints[0].headingDeg === null) doc.waypoints[0].headingDeg = 0;
    tidyBreaks(doc);
  }

  /** End a section at waypoint j; the new section after it copies the limits it splits off from. */
  function splitAt(doc, j) {
    if (j < 1 || j > doc.waypoints.length - 2 || doc.breaks.includes(j)) return false;
    const k = sectionOf(doc, j);
    doc.breaks.splice(k, 0, j);
    const original = doc.sections[k];
    doc.sections.splice(k + 1, 0, { constraints: clone(original.constraints), stopAtEnd: original.stopAtEnd,
      direction: directionOf(original) });
    original.stopAtEnd = false;
    return true;
  }

  /**
   * The same chain driven backward: the points in reverse, each junction's stop moved to the
   * section that now ends there, and the start facing the way the old end did. A section that led
   * front first backs through it now, and the other way round.
   */
  function reverse(doc) {
    const n = doc.waypoints.length;
    if (n === 0) return;
    // the heading the old end faced: its own, or the last one set before it
    let endHeading = 0;
    for (const w of doc.waypoints) if (w.headingDeg !== null) endHeading = w.headingDeg;
    const points = doc.waypoints.slice().reverse();
    if (points[0].headingDeg === null) points[0].headingDeg = endHeading;
    // a loop doesn't run backward
    for (const w of points) delete w.loop;
    const breaks = doc.breaks.map((b) => n - 1 - b).reverse();
    // reversed section k ends where old section (count - 2 - k) did
    const flipped = { automatic: 'automatic', forward: 'reverse', reverse: 'forward' };
    const sections = doc.sections.slice().reverse().map((s, k, all) => ({
      constraints: s.constraints,
      stopAtEnd: k + 1 < all.length ? all[k + 1].stopAtEnd : false,
      direction: flipped[directionOf(s)],
    }));
    Object.assign(doc, { waypoints: points, breaks, sections });
  }

  const wrapHeading = (deg) => ((deg % 360) + 360) % 360;

  /**
   * The same routine for the other alliance. Override's field turns into itself under a half turn
   * about the middle, red for blue, so every point turns half a turn and every heading with it.
   */
  function rotate180(doc) {
    for (const w of doc.waypoints) {
      // || 0 so a point on an axis doesn't come back as -0
      w.xIn = -w.xIn || 0;
      w.yIn = -w.yIn || 0;
      if (w.headingDeg !== null) w.headingDeg = wrapHeading(w.headingDeg + 180);
    }
  }

  /**
   * The same routine from the alliance's other Quadrant: mirrored across the y = x diagonal, which
   * swaps left for bottom and top for right. The Goals, the tape, the Toggles and the objects along
   * the walls land on their twins; the Loaders don't, being on the side walls only.
   */
  function mirrorDiagonal(doc) {
    for (const w of doc.waypoints) {
      [w.xIn, w.yIn] = [w.yIn, w.xIn];
      // facing (sin h, cos h) becomes (cos h, sin h): 90 - h
      if (w.headingDeg !== null) w.headingDeg = wrapHeading(90 - w.headingDeg);
    }
  }

  /** Index to insert a point clicked near the path at: after the nearest chord's start. */
  function insertionIndex(doc, xIn, yIn) {
    let best = doc.waypoints.length;
    let bestDistance = Infinity;
    for (let j = 0; j + 1 < doc.waypoints.length; ++j) {
      const a = doc.waypoints[j];
      const b = doc.waypoints[j + 1];
      const dx = b.xIn - a.xIn;
      const dy = b.yIn - a.yIn;
      const lengthSq = dx * dx + dy * dy;
      const f = lengthSq > 0 ? Math.min(1, Math.max(0, ((xIn - a.xIn) * dx + (yIn - a.yIn) * dy) / lengthSq)) : 0;
      const d = Math.hypot(a.xIn + f * dx - xIn, a.yIn + f * dy - yIn);
      if (d < bestDistance) {
        bestDistance = d;
        best = j + 1;
      }
    }
    return best;
  }

  /**
   * Set what waypoint j does: `field` one of POINT_FIELDS, `value` its value (claw 'open' or
   * 'close', lift { goal, level }, halfTurns a count, turnToDeg a heading, turnMinVolts the turn's
   * least volts (Options::minVolts), liftAfterTurn true, waitMs a delay, score true), or null, false
   * or a halfTurns, waitMs or turnMinVolts of 0 for nothing. Clearing turnToDeg clears turnMinVolts and liftAfterTurn
   * with it, and clearing lift clears liftAfterTurn.
   */
  function setAction(doc, j, field, value) {
    const w = doc.waypoints[j];
    if (!w) return;
    const none = value === null || value === undefined || value === false || value === '' ||
      ((field === 'halfTurns' || field === 'turnMinVolts' || field === 'waitMs' || field === 'grabClearIn') && !(value > 0));
    if (none) delete w[field];
    else w[field] = value;
    if (field === 'scoreDipDeg' && !(value > 0)) delete w.scoreDipDeg;
    if (field === 'score' && none) {
      delete w.scoreDipDeg;
      delete w.scoreHold;
    }
    if (field === 'turnToDeg' && none) {
      delete w.turnMinVolts;
      delete w.turnSettle;
      delete w.turnReach;
      delete w.liftAfterTurn;
    }
    if (field === 'lift' && none) {
      delete w.liftAfterTurn;
      delete w.liftOnGrab;
      delete w.grabClearIn;
    }
    if (field === 'liftOnGrab' && none) delete w.grabClearIn;
    if (field === 'halfTurns' && none) delete w.waitHalfTurns;
  }

  /**
   * Whether point j turns autoClaw on with the claw, as far as the routine knows, still shut on the
   * preload: autonomous closes it on the preload before the routine (macros::grabPreload()), and
   * autoClaw only grabs with the claw open and empty. A claw opened, or a score, at or before j
   * empties it.
   */
  function autoClawWithoutOpenClaw(doc, j) {
    const w = doc.waypoints[j];
    if (!w || w.autoClaw !== 'on') return false;
    for (let i = 0; i <= j; ++i) {
      const p = doc.waypoints[i];
      if (p.claw === 'open' || (i < j && p.score)) return false;
    }
    return true;
  }

  /**
   * Whether the robot turns, waits for the lift or its half turns, or scores at waypoint w,
   * standing still: a hold.
   */
  function isHold(w) {
    return !!w && (w.score === true || w.waitLift === true || w.grabAtEnd === true || Number.isFinite(w.turnToDeg) ||
      (w.waitHalfTurns === true && w.halfTurns > 0));
  }

  /** Whether any point does more than open or close the claw. */
  function hasRoutineActions(doc) {
    return doc.waypoints.some((w) => w.autoClaw || w.lift || w.halfTurns > 0 || w.waitMs > 0 || w.loop || isHold(w));
  }

  // levels a loop's lifts climb each time round: 1 unless it says
  function loopClimb(loop) {
    return Number.isFinite(loop.liftPerLoop) ? Math.round(loop.liftPerLoop) : 1;
  }

  /** Every point's loop: { from, to, count, liftPerLoop }, to the point it's on. */
  function loopsOf(doc) {
    const out = [];
    doc.waypoints.forEach((w, j) => {
      if (w.loop && Number.isInteger(w.loop.from) && w.loop.count >= 2) {
        out.push({ from: w.loop.from, to: j, count: Math.min(kMaxLoopCount, Math.round(w.loop.count)),
          liftPerLoop: loopClimb(w.loop) });
      }
    });
    return out;
  }

  /**
   * The loops Copy C++ and Run drive: back to an earlier point, and not inside or across another
   * (the first one wins). Two may meet at a point, one ending where the next starts.
   */
  function validLoops(doc) {
    const ok = [];
    for (const l of loopsOf(doc)) {
      if (l.from < 0 || l.from >= l.to) continue;
      if (ok.some((o) => l.from < o.to && o.from < l.to)) continue;
      ok.push(l);
    }
    return ok;
  }

  // the points the path is cut into legs at: its holds and its loops' ends
  function cutPoints(doc) {
    const cuts = new Set();
    doc.waypoints.forEach((w, j) => { if (isHold(w)) cuts.add(j); });
    for (const l of validLoops(doc)) {
      cuts.add(l.from);
      cuts.add(l.to);
    }
    return cuts;
  }

  /** The driving the loops add to the plan: each loop's legs again, count - 1 more times. */
  function loopDrivingS(doc, plan) {
    if (!plan || !plan.ok) return 0;
    let extra = 0;
    for (const l of validLoops(doc)) {
      const body = plan.legs.filter((leg) => leg.first >= l.from && leg.last <= l.to);
      extra += (l.count - 1) * body.reduce((sum, leg) => sum + leg.trajectory.durationS(), 0);
    }
    return extra;
  }

  /**
   * What's wrong with the loops, as sentences: one not driven, a last point away from where each
   * time round starts (position, or the heading the plan has there), a lift climbing past its goal's
   * top or below the bottom.
   */
  function loopProblems(doc, plan) {
    const problems = [];
    const valid = validLoops(doc);
    for (const l of loopsOf(doc)) {
      if (!valid.some((v) => v.to === l.to)) {
        problems.push(l.from >= l.to ? `point ${l.to}'s loop must go back to an earlier point`
          : `point ${l.to}'s loop crosses another loop, so it isn't driven`);
      }
    }
    for (const l of valid) {
      const a = doc.waypoints[l.from];
      const b = doc.waypoints[l.to];
      const gap = Math.hypot(a.xIn - b.xIn, a.yIn - b.yIn);
      if (gap > kLoopGapIn) {
        problems.push(`point ${l.to} is ${gap.toFixed(1)} in from point ${l.from}, where each time round its loop starts`);
      }
      if (plan && plan.ok) {
        const out = plan.legs.find((leg) => leg.first === l.from);
        const back = plan.legs.find((leg) => leg.last === l.to);
        if (out && back) {
          const leaves = out.trajectory.samples[0].headingDeg;
          const arrives = Number.isFinite(b.turnToDeg) ? b.turnToDeg
            : back.trajectory.samples[back.trajectory.samples.length - 1].headingDeg;
          const off = Math.abs(((arrives - leaves) % 360 + 540) % 360 - 180);
          if (off > kLoopGapDeg) {
            problems.push(`point ${l.to} faces ${off.toFixed(0)}° off how its loop leaves point ${l.from}`);
          }
        }
      }
      for (let j = l.from + 1; j <= l.to && l.liftPerLoop; ++j) {
        const lift = doc.waypoints[j].lift;
        if (!lift || lift.level === 0) continue;
        const goal = LIFT_GOALS.find((g) => g.goal === lift.goal);
        const lastLevel = lift.level + (l.count - 1) * l.liftPerLoop;
        if (lastLevel < 0 || (goal && lastLevel > goal.top)) {
          problems.push(`point ${j}'s lift reaches L${lastLevel} on its last time round`);
        }
      }
    }
    return problems;
  }

  /**
   * Every hold in the middle of the path made the end of a section that stops: the robot turns and
   * scores standing still, between one leg's trajectory and the next. Returns the points it changed.
   */
  function normalizeHolds(doc) {
    const changed = [];
    const cuts = cutPoints(doc);
    for (let j = 1; j < doc.waypoints.length - 1; ++j) {
      if (!cuts.has(j)) continue;
      let k = doc.breaks.indexOf(j);
      if (k < 0) {
        if (!splitAt(doc, j)) continue;
        k = doc.breaks.indexOf(j);
        changed.push(j);
      }
      if (!doc.sections[k].stopAtEnd) {
        doc.sections[k].stopAtEnd = true;
        if (!changed.includes(j)) changed.push(j);
      }
    }
    return changed;
  }

  /**
   * The path cut at its holds: [{ first, last, sections }], one trajectory per leg, from waypoint
   * `first` to waypoint `last`, with toSections()'s sections for it. A leg after the first doesn't
   * have its first point yet: legSections() adds it, facing where the hold left the robot. For a
   * doc normalizeHolds() has seen to.
   */
  function legsOf(doc) {
    const n = doc.waypoints.length;
    const sections = toSections(doc);
    if (n < 2) return [{ first: 0, last: Math.max(0, n - 1), sections }];
    const ends = doc.sections.map((_, k) => (k < doc.breaks.length ? doc.breaks[k] : n - 1));
    const cuts = [0];
    const at = cutPoints(doc);
    for (let j = 1; j < n - 1; ++j) if (at.has(j) && doc.breaks.includes(j)) cuts.push(j);
    cuts.push(n - 1);
    const legs = [];
    let k = 0;
    for (let c = 0; c + 1 < cuts.length; ++c) {
      const leg = { first: cuts[c], last: cuts[c + 1], sections: [] };
      while (k < sections.length && ends[k] <= leg.last) leg.sections.push(sections[k++]);
      legs.push(leg);
    }
    return legs;
  }

  /** A leg's sections to drive, its first point added (after the first leg) facing headingDeg. */
  function legSections(doc, leg, k, headingDeg) {
    const sections = clone(leg.sections);
    if (!sections.length || !sections[0].waypoints.length) return sections;
    if (k === 0) {
      sections[0].waypoints[0].headingDeg = headingDeg;
    } else {
      const w = doc.waypoints[leg.first];
      sections[0].waypoints.unshift({ xIn: w.xIn, yIn: w.yIn, headingDeg });
    }
    return sections;
  }

  // where the robot faces leaving a leg's first point: the hold's turn, else what it arrived facing
  function departureHeading(doc, leg, arrivalDeg) {
    const w = doc.waypoints[leg.first];
    return Number.isFinite(w.turnToDeg) ? w.turnToDeg : arrivalDeg;
  }

  /**
   * The legs planned, each from where the last left the robot: { ok, error, legs: [{ first, last,
   * sections, trajectory }], trajectory } with trajectory the legs end to end, for drawing and the
   * field check (the turns and scores between them take no time in it).
   */
  function planLegs(doc, tank, models) {
    const d = clone(doc);
    normalizeHolds(d);
    const legs = legsOf(d);
    const start = d.waypoints[0];
    let heading = start && Number.isFinite(start.headingDeg) ? start.headingDeg : 0;
    const out = [];
    for (let k = 0; k < legs.length; ++k) {
      const sections = legSections(d, legs[k], k, departureHeading(d, legs[k], heading));
      const result = planFor(tank, sections, models);
      if (!result.ok) {
        return { ok: false, error: legs.length > 1 ? `leg ${k + 1}, from point ${legs[k].first}: ${result.error}` : result.error,
          legs: out, trajectory: new T.Trajectory() };
      }
      const samples = result.trajectory.samples;
      heading = wrapHeading(samples[samples.length - 1].headingDeg);
      out.push({ first: legs[k].first, last: legs[k].last, sections, trajectory: result.trajectory });
    }
    return { ok: true, error: '', legs: out, trajectory: joinTrajectories(out.map((l) => l.trajectory)) };
  }

  /** Trajectories end to end, as one to draw: each starts where the one before ended, 1ms on. */
  function joinTrajectories(list) {
    if (list.length === 1) return list[0];
    const samples = [];
    const starts = [];
    let t0 = 0;
    let s0 = 0;
    let section0 = 0;
    list.forEach((t, i) => {
      const shift = i === 0 ? 0 : t0 + 1e-3;
      for (const st of t.sectionStarts) starts.push(Object.assign({}, st, { tS: st.tS + shift, sIn: st.sIn + s0 }));
      for (const s of t.samples) {
        samples.push(Object.assign({}, s, { tS: s.tS + shift, sIn: s.sIn + s0, section: (s.section || 0) + section0 }));
      }
      t0 = samples[samples.length - 1].tS;
      s0 = samples[samples.length - 1].sIn;
      section0 += t.sectionCount();
    });
    return new T.Trajectory(samples, starts);
  }

  /** The legs without a plan: each after the first starting at its hold's turn, or its keyframe. */
  function keyframeLegs(doc) {
    // a new path, no points yet: nothing to drive
    if (!doc.waypoints.length) return [];
    const legs = legsOf(doc);
    return legs.map((leg, k) => {
      let heading = 0;
      for (let i = leg.first; i >= 0; --i) {
        if (Number.isFinite(doc.waypoints[i].headingDeg)) {
          heading = doc.waypoints[i].headingDeg;
          break;
        }
      }
      return Object.assign({}, leg, { sections: legSections(doc, leg, k, departureHeading(doc, leg, heading)) });
    });
  }

  // a point's actions done as the plan reaches it, then those it does standing still
  // whether a point's lift waits for its turn in place (liftAfterTurn)
  function liftsAfterTurn(w) {
    return !!(w.lift && w.liftAfterTurn && Number.isFinite(w.turnToDeg));
  }

  /**
   * The lifts that go on a grab (liftOnGrab): each autoClaw 'on' point j with the first later point
   * that lifts on its grab, with no claw, autoClaw or score from j up to it. In a loop that ends
   * before that point, the search goes on round the loop, from just after its first point: the
   * grab is for the next time round (nextLoop). Returns { byClaw: Map(j -> { at, nextLoop }), moved:
   * Set of those points }: their lift goes out after j's setAutoClaw(true) instead of at the point.
   * One with no such autoClaw before it lifts at its point.
   */
  function grabLiftsOf(doc) {
    const byClaw = new Map();
    const moved = new Set();
    const ws = doc.waypoints;
    const loops = validLoops(doc);
    ws.forEach((w, j) => {
      if (w.autoClaw !== 'on') return;
      let nextLoop = false;
      for (let k = j + 1; k < ws.length; ++k) {
        const v = ws[k];
        if (v.lift && v.liftOnGrab && v.lift.level > 0) {
          byClaw.set(j, { at: k, nextLoop });
          moved.add(k);
          return;
        }
        if (v.claw || v.autoClaw || v.score) return;
        // the loop's last point, with j inside it: round again from just after its first
        const loop = loops.find((l) => l.to === k && l.from < j);
        if (loop && !nextLoop) {
          nextLoop = true;
          k = loop.from;
        }
      }
    });
    return { byClaw, moved };
  }

  const kNoGrabLifts = { byClaw: new Map(), moved: new Set() };

  function instantSteps(w, j, grabs = kNoGrabLifts) {
    const out = [];
    if (w.claw) out.push({ op: 'claw', j, closed: w.claw === 'close' });
    // the lift before autoClaw's liftOnGrab: setLiftLevel() cancels a waiting grab lift (SL000278: L0
    // after it dropped goal 2's 600)
    if (w.lift && !liftsAfterTurn(w) && !grabs.moved.has(j)) out.push({ op: 'lift', j, goal: w.lift.goal, level: w.lift.level });
    if (w.autoClaw) out.push({ op: 'autoClaw', j, on: w.autoClaw === 'on' });
    if (grabs.byClaw.has(j)) {
      const { at, nextLoop } = grabs.byClaw.get(j);
      const v = grabs.doc.waypoints[at];
      const step = { op: 'liftOnGrab', j, goal: v.lift.goal, level: v.lift.level, clearIn: v.grabClearIn > 0 ? v.grabClearIn : 0 };
      if (nextLoop) step.nextLoop = true;
      out.push(step);
    }
    if (w.halfTurns > 0) out.push({ op: 'halfTurn', j, count: w.halfTurns });
    return out;
  }

  // the point's wait, after its actions (and at the start after the half turns' wait)
  function waitSteps(w, j) {
    return w.waitMs > 0 ? [{ op: 'wait', j, ms: Math.round(w.waitMs) }] : [];
  }

  function holdSteps(w, j, grabs = kNoGrabLifts) {
    const out = [];
    // a grab at the end: the claw shut standing there, before anything else (a loader's run-in, so it
    // never backs out empty because autoClaw didn't fire: SL000260)
    if (w.grabAtEnd) out.push({ op: 'grab', j });
    // a turn here runs while the half turns do, before waiting for them (user: pivot against the wall
    // during goal 2's toggle flip, for traction)
    if (Number.isFinite(w.turnToDeg)) {
      const turn = { op: 'turn', j, headingDeg: w.turnToDeg };
      if (w.turnMinVolts > 0) turn.minVolts = w.turnMinVolts;
      if (w.turnSettle) turn.settle = true;
      out.push(turn);
    }
    // the start's half turns are always waited for (routineSteps())
    if (j > 0 && w.waitHalfTurns && w.halfTurns > 0) {
      out.push({ op: 'waitHalfTurn', j, timeoutMs: halfTurnWaitMs(w.halfTurns) });
    }
    if (liftsAfterTurn(w) && !grabs.moved.has(j)) out.push({ op: 'lift', j, goal: w.lift.goal, level: w.lift.level });
    if (w.waitLift) out.push({ op: 'waitLift', j, timeoutMs: WAIT_LIFT_MS });
    if (w.score) {
      const score = { op: 'score', j };
      if (w.scoreDipDeg > 0) score.extraDipDeg = w.scoreDipDeg;
      if (w.scoreHold) score.hold = true;
      out.push(score);
    }
    return out;
  }

  /**
   * How long the routine waits for the start's half turns to finish (halfturn::waitForTurn()): half
   * a second a half turn and half a second more, then it drives anyway, so a jammed mechanism
   * doesn't hold the routine up.
   */
  function halfTurnWaitMs(count) {
    return 500 * (count + 1);
  }

  /**
   * The routine, step by step, as Copy C++ writes it and the planner's Run drives it: setPose, the
   * start's actions, then each leg (in the background when its points have actions, each after a
   * waitUntilWaypoint() for it, numbered within the leg) and what its last point does standing
   * still. The start's half turns finish before the robot moves (SL000155: it drove off while they
   * turned); elsewhere it drives on while they turn. A turn the next leg starts from is chained
   * (chain: true), and so is a leg that ends in a turn. Steps are { op: 'setPose' | 'claw' | 'lift' |
   * 'halfTurn' | 'waitHalfTurn' | 'wait' | 'follow' | 'waitPoint' | 'waitMotion' | 'turn' | 'waitLift' | 'score' |
   * 'loopStart' | 'loopEnd', ... }: a loop's legs, and what their points do, between its loopStart
   * ({ count }) and loopEnd, and a lift there that climbs each time round carries perLoop.
   */
  function routineSteps(doc, legs) {
    const w0 = doc.waypoints[0] || { xIn: 0, yIn: 0, headingDeg: 0 };
    const steps = [{ op: 'setPose', xIn: w0.xIn, yIn: w0.yIn, headingDeg: Number.isFinite(w0.headingDeg) ? w0.headingDeg : 0 }];
    if (!doc.waypoints.length) return steps;
    const grabs = Object.assign({ doc }, grabLiftsOf(doc));
    steps.push(...instantSteps(w0, 0, grabs));
    if (w0.halfTurns > 0) steps.push({ op: 'waitHalfTurn', j: 0, timeoutMs: halfTurnWaitMs(w0.halfTurns) });
    steps.push(...waitSteps(w0, 0), ...holdSteps(w0, 0, grabs));
    const loops = validLoops(doc);
    let open = null;
    legs.forEach((leg, k) => {
      const starting = loops.find((l) => l.from === leg.first);
      if (starting && !open) {
        open = starting;
        steps.push({ op: 'loopStart', count: starting.count, from: starting.from, to: starting.to,
          liftPerLoop: starting.liftPerLoop });
      }
      const inner = [];
      for (let j = leg.first + 1; j <= leg.last; ++j) {
        const w = doc.waypoints[j];
        if (instantSteps(w, j, grabs).length || waitSteps(w, j).length) inner.push(j);
      }
      if (!inner.length) {
        steps.push({ op: 'follow', leg: k, async: false });
      } else {
        steps.push({ op: 'follow', leg: k, async: true });
        for (const j of inner) {
          // never reached (held up until the motion timed out): the rest isn't done either
          const w = doc.waypoints[j];
          steps.push({ op: 'waitPoint', leg: k, local: j - leg.first, j }, ...instantSteps(w, j, grabs), ...waitSteps(w, j));
        }
        steps.push({ op: 'waitMotion' });
      }
      if (leg.last > 0) steps.push(...holdSteps(doc.waypoints[leg.last], leg.last, grabs));
      if (open && open.to === leg.last) {
        steps.push({ op: 'loopEnd' });
        open = null;
      }
    });
    if (open) steps.push({ op: 'loopEnd' });
    // the lifts inside a loop above the bottom climb each time round; one to the bottom stays
    // (a lift on a grab for the next time round climbs one more, and only if there is one: loopCount)
    let climb = 0;
    let count = 0;
    for (const step of steps) {
      if (step.op === 'loopStart') {
        climb = step.liftPerLoop || 0;
        count = step.count;
      } else if (step.op === 'loopEnd') {
        climb = 0;
      } else if (step.op === 'liftOnGrab' && step.nextLoop) {
        step.loopCount = count;
        if (climb) step.perLoop = climb;
      } else if (climb && (step.op === 'lift' || step.op === 'liftOnGrab') && step.level > 0) {
        step.perLoop = climb;
      }
    }
    // a turn the next leg drives on from is chained (Options::chain): it ends within 5 degrees, still
    // turning, and the trajectory takes the rest out as it pulls away, instead of settling first
    // (0.3s a turn on SL000174-179's). Before a score, or at the end, it settles. And a leg that
    // ends in a turn is chained into it (TrajectoryFollowConfig::chain): within 3in it hands over
    // still moving, whatever its heading, instead of holding the point (up to 1.2s before Triple
    // Pin's last turn, SL000174-179)
    steps.forEach((step, i) => {
      if (step.op === 'turn') {
        const next = steps.slice(i + 1).find((s) => !['lift', 'liftOnGrab', 'loopStart', 'loopEnd'].includes(s.op));
        // a turnSettle point's turn settles (within 2 degrees) even so: chained off a reverse that
        // ended 3.5 deg off, the turn ended at once and the robot drifted 2in toward the wall through
        // goal 2's alley (SL000249)
        if (next && next.op === 'follow' && !step.settle) step.chain = true;
      }
      if (step.op === 'follow' && Number.isFinite(doc.waypoints[legs[step.leg].last].turnToDeg)) {
        step.chain = true;
        if (doc.waypoints[legs[step.leg].last].turnReach) step.chainErrorIn = REACH_CHAIN_IN;
      }
      if (step.op === 'follow' && doc.fromRobot) step.fromRobotIn = FROM_ROBOT_IN;
      // a leg onto a goal it scores on gives up its hold once the robot stops closing in for
      // GOAL_STALL_MS: pressed on the goal 2-3in short and 3-17 deg off, it can't settle, and it
      // stood there 0.45-0.65s past the plan's end each time (SL000224)
      if (step.op === 'follow' && !step.chain) {
        // after the leg: past its waitMotion when its points' actions run while it drives
        const after = step.async ? steps.findIndex((s, n) => n > i && s.op === 'waitMotion') + 1 : i + 1;
        const next = after > 0 && steps.slice(after).find((s) => !['lift', 'liftOnGrab', 'loopEnd'].includes(s.op));
        if (next && next.op === 'score') step.stallMs = GOAL_STALL_MS;
      }
    });
    return steps;
  }

  /** Every action on the path, as Copy C++ writes them: by point, then ACTIONS' order. */
  function actionsOf(doc) {
    const out = [];
    doc.waypoints.forEach((w, j) => {
      for (const action of ACTIONS) if (w[action.field] === action.value) out.push({ waypoint: j, action });
    });
    return out;
  }

  function liftLabel(lift) {
    if (lift.level === 0) return 'the bottom';
    const goal = LIFT_GOALS.find((g) => g.goal === lift.goal);
    return `${goal ? goal.label : lift.goal} L${lift.level}`;
  }

  /** What waypoint w does, as short labels for the field. */
  function actionLabels(w) {
    const labels = ACTIONS.filter((action) => w[action.field] === action.value).map((action) => action.label);
    if (w.autoClaw) labels.push(`autoClaw ${w.autoClaw}`);
    const liftText = w.lift ? (w.lift.level === 0 ? 'lift down' : `lift ${liftLabel(w.lift)}`) : '';
    const onGrab = w.lift && w.liftOnGrab ? ` on grab${w.grabClearIn > 0 ? ` +${num(w.grabClearIn)}in` : ''}` : '';
    if (w.lift && !liftsAfterTurn(w)) labels.push(liftText + onGrab);
    if (w.halfTurns > 0) {
      labels.push((w.halfTurns === 1 ? 'half turn' : `${w.halfTurns} half turns`) + (w.waitHalfTurns ? ', waited for' : ''));
    }
    if (w.waitMs > 0) labels.push(`wait ${num(w.waitMs)} ms`);
    if (Number.isFinite(w.turnToDeg)) labels.push(`turn to ${num(w.turnToDeg)}°${w.turnMinVolts > 0 ? ` at ${num(w.turnMinVolts)}V+` : ''}${w.turnSettle ? ', settled' : ''}${w.turnReach ? ', reached' : ''}`);
    if (liftsAfterTurn(w)) labels.push(`then ${liftText}${onGrab}`);
    if (w.grabAtEnd) labels.push('grab at end');
    if (w.waitLift) labels.push('wait for lift');
    if (w.score) labels.push(`score${w.scoreDipDeg > 0 ? `, ${num(w.scoreDipDeg)}° deeper` : ''}${w.scoreHold ? ', held' : ''}`);
    if (w.loop) {
      const climb = loopClimb(w.loop);
      labels.push(`loop to ${w.loop.from} ×${w.loop.count}, lifts ${climb > 0 ? '+' : ''}${climb} a loop`);
    }
    return labels;
  }


  // --- C++ out --------------------------------------------------------------------------------

  function num(value) {
    const rounded = Math.round(value * 100) / 100;
    return String(Object.is(rounded, -0) ? 0 : rounded);
  }

  /** A C++ identifier from the path's name: "left rush" is kLeftRush. */
  function identifier(name) {
    const words = String(name || 'path').replace(/[^A-Za-z0-9]+/g, ' ').trim().split(/\s+/).filter(Boolean);
    const camel = words.map((w) => w.charAt(0).toUpperCase() + w.slice(1)).join('') || 'Path';
    return `k${/^[0-9]/.test(camel) ? `Path${camel}` : camel}`;
  }

  /** The routine's name from the path's: "left rush" is leftRush. */
  function routineName(name) {
    const constant = identifier(name).slice(1);
    return constant.charAt(0).toLowerCase() + constant.slice(1);
  }

  function waypointLiteral(w) {
    const heading = w.headingDeg !== undefined && w.headingDeg !== null ? `, .headingDeg = ${num(w.headingDeg)}` : '';
    return `{.xIn = ${num(w.xIn)}, .yIn = ${num(w.yIn)}${heading}}`;
  }

  /** The non-default constraints, in declaration order, or '' for all defaults. */
  function constraintsLiteral(c) {
    const defaults = T.trajectoryConstraints();
    const fields = [];
    if (c.voltageBudget !== defaults.voltageBudget) fields.push(`.voltageBudget = ${num(c.voltageBudget)}`);
    for (const [axis] of AXES) {
      const limits = c[axis];
      const parts = [];
      if (limits.maxVelocity > 0) parts.push(`.maxVelocity = ${num(limits.maxVelocity)}`);
      if (limits.maxAcceleration > 0) parts.push(`.maxAcceleration = ${num(limits.maxAcceleration)}`);
      if (limits.maxDeceleration > 0) parts.push(`.maxDeceleration = ${num(limits.maxDeceleration)}`);
      if (parts.length) fields.push(`.${axis} = {${parts.join(', ')}}`);
    }
    return fields.length ? `{${fields.join(', ')}}` : '';
  }

  // a lift's level in the routine: in a loop, climbing perLoop each time round (i); a lift on a grab
  // for the next time round, one more (i + 1)
  function liftLevelCpp(step) {
    const p = step.perLoop || 0;
    if (!p) return String(step.level);
    if (step.nextLoop) return p === 1 ? `${step.level} + (i + 1)` : `${step.level} + ${p} * (i + 1)`;
    if (p === 1) return `${step.level} + i`;
    if (p === -1) return `${step.level} - i`;
    return p > 0 ? `${step.level} + ${p} * i` : `${step.level} - ${-p} * i`;
  }

  /**
   * The chain as C++ to paste into autons.cpp, and a routine that drives it
   * from its first point. `about` is the comment's description of the plan,
   * e.g. "3.42 s planned with the Robot tab's models". With actions on its
   * points, the routine runs the trajectory in the background and does each
   * one as the plan reaches its point (waitUntilWaypoint()), stopping there if
   * the plan never does, so the claw doesn't open short of the goal.
   */
  function toCpp(doc, about = '', planned = null) {
    const d = clone(doc);
    normalizeHolds(d);
    const base = identifier(d.name);
    // the legs as planned (each later one starting the way the robot arrived), else by keyframes
    const legs = planned && planned.ok && planned.legs.length ? planned.legs : keyframeLegs(d);
    const names = legs.map((_, k) => (k === 0 ? base : `${base}${k + 1}`));
    const lines = [`// Sapphire Sim path "${d.name}"${about ? `: ${about}` : ''}`];
    legs.forEach((leg, k) => {
      if (k > 0) lines.push(`// leg ${k + 1}, from point ${leg.first}`);
      lines.push(`const std::vector<sapphirelib::motion::TrajectorySection> ${names[k]}{`);
      leg.sections.forEach((section) => {
        const open = '    {.waypoints = {';
        const pad = ' '.repeat(open.length);
        const points = section.waypoints.map(waypointLiteral);
        const body = [`${open}${points.join(`,\n${pad}`)}}`];
        const constraints = constraintsLiteral(section.constraints);
        if (constraints) body.push(`     .constraints = ${constraints}`);
        if (section.stopAtEnd) body.push('     .stopAtEnd = true');
        if (section.direction && section.direction !== 'automatic') {
          body.push(`     .direction = ${kDirectionEnum}::${section.direction}`);
        }
        lines.push(`${body.join(',\n')}},`);
      });
      lines.push('};');
    });

    const routine = routineName(d.name);
    lines.push('', `// in registerAutons(): selector.addRoutine("${d.name}", &${routine});`);
    if (hasRoutineActions(d) || legs.length > 1) {
      // what each point does, for Paste C++ to read back whole; scoreOnGoal() is autons.cpp's
      const points = {};
      d.waypoints.forEach((w, j) => {
        const fields = {};
        for (const field of POINT_FIELDS) if (w[field] !== undefined) fields[field] = w[field];
        if (Object.keys(fields).length) points[j] = fields;
      });
      lines.push(`// Sapphire Paths points: ${JSON.stringify(Object.assign({ legs: names, points }, d.fromRobot ? { fromRobot: true } : {}))}`);
    }
    lines.push(`void ${routine}() {`);
    // a loop's body goes inside its for, a level in
    let inLoop = false;
    const emit = (line) => lines.push(inLoop ? `    ${line}` : line);
    for (const step of routineSteps(d, legs)) {
      switch (step.op) {
        case 'setPose': emit(`    setPose(${num(step.xIn)}, ${num(step.yIn)}, ${num(step.headingDeg)});`); break;
        case 'claw': emit(`    macros::setClawClosed(${step.closed});`); break;
        case 'autoClaw': emit(`    macros::setAutoClaw(${step.on});`); break;
        case 'lift': emit(`    macros::setLiftLevel(macros::Goal::${step.goal}, ${liftLevelCpp(step)});`); break;
        case 'liftOnGrab': {
          const call = `macros::liftOnGrab(macros::Goal::${step.goal}, ${liftLevelCpp(step)}${step.clearIn > 0 ? `, ${num(step.clearIn)}` : ''});`;
          // for the next time round: none after the last
          emit(step.nextLoop ? `    if (i + 1 < ${step.loopCount}) ${call}` : `    ${call}`);
          break;
        }
        case 'loopStart':
          emit(`    for (int i = 0; i < ${step.count}; i++) {`);
          inLoop = true;
          break;
        case 'loopEnd':
          inLoop = false;
          emit('    }');
          break;
        case 'halfTurn': emit(`    halfturn::turn(${step.count});`); break;
        case 'waitHalfTurn': emit(`    halfturn::waitForTurn(${step.timeoutMs});`); break;
        case 'wait': emit(`    pros::delay(${step.ms});`); break;
        case 'follow': {
          const call = `followTrajectory(${names[step.leg]}${followOptionsCpp(step)})`;
          emit(step.async ? `    runAsync([] { ${call}; });` : `    ${call};`);
          break;
        }
        case 'waitPoint': emit(`    if (!waitUntilWaypoint(${step.local})) return;`); break;
        case 'waitMotion': emit('    waitForMotion();'); break;
        case 'turn': emit(`    turnTo(${num(step.headingDeg)}${turnOptionsCpp(step)});`); break;
        case 'waitLift': emit(`    macros::waitForLift(${step.timeoutMs});`); break;
        case 'grab': emit('    macros::grabNow();'); break;
        case 'score': emit(`    scoreOnGoal(${step.hold ? `${num(step.extraDipDeg || 0)}, false` : step.extraDipDeg ? num(step.extraDipDeg) : ''});`); break;
        default: break;
      }
    }
    lines.push('}');
    return lines.join('\n');
  }

  // a follow step's TrajectoryFollowConfig, or '' for none
  function followOptionsCpp(step) {
    const fields = [];
    if (step.stallMs) fields.push(`.stallMs = ${step.stallMs}`);
    if (step.chain) fields.push('.chain = true');
    if (step.chainErrorIn) fields.push(`.chainErrorIn = ${num(step.chainErrorIn)}`);
    if (step.fromRobotIn) fields.push(`.startFromRobotIn = ${num(step.fromRobotIn)}`);
    return fields.length ? `, {${fields.join(', ')}}` : '';
  }

  // a turn step's Options for turnTo(), or '' for none
  function turnOptionsCpp(step) {
    const fields = [];
    if (step.chain) fields.push('.chain = true');
    if (step.minVolts > 0) fields.push(`.minVolts = ${num(step.minVolts)}`);
    return fields.length ? `, {${fields.join(', ')}}` : '';
  }

  // --- C++ in ---------------------------------------------------------------------------------

  /**
   * Reads C++ that toCpp() wrote (or hand-edited the same way): a
   * std::vector of TrajectorySection, or of TrajectoryWaypoint for a single
   * section, and the actions in the routine after it if there is one: each
   * macros:: call after a waitUntilWaypoint() goes on that point (unless
   * `actions` is false). Returns { ok, error, doc }.
   */
  function parseCpp(text, { actions = true } = {}) {
    const source = String(text).replace(/\/\*[\s\S]*?\*\//g, ' ').replace(/\/\/[^\n]*/g, ' ');
    const nameMatch = source.match(/\bk([A-Za-z0-9_]+)\s*\{/);
    const start = nameMatch ? source.indexOf('{', nameMatch.index) : source.indexOf('{');
    if (start < 0) return { ok: false, error: 'no { ... } to read', doc: null };
    let i = start;
    const fail = (message) => { throw new Error(`${message} (character ${i})`); };
    const skip = () => { while (i < source.length && /\s/.test(source[i])) ++i; };
    const value = () => {
      skip();
      if (source[i] === '{') {
        ++i;
        const items = [];
        const named = {};
        let anyNamed = false;
        skip();
        while (source[i] !== '}') {
          if (i >= source.length) fail('missing }');
          skip();
          if (source[i] === '.') {
            ++i;
            const m = /^[A-Za-z_]\w*/.exec(source.slice(i));
            if (!m) fail('expected a field name after .');
            i += m[0].length;
            skip();
            if (source[i] !== '=') fail(`expected = after .${m[0]}`);
            ++i;
            named[m[0]] = value();
            anyNamed = true;
          } else {
            items.push(value());
          }
          skip();
          if (source[i] === ',') ++i;
          skip();
        }
        ++i;
        if (anyNamed && items.length) fail('mixed named and unnamed values');
        return anyNamed ? named : items;
      }
      // a scoped enum's value, DriveDirection::reverse: its last name
      const scoped = /^(?:[A-Za-z_]\w*\s*::\s*)+([A-Za-z_]\w*)/.exec(source.slice(i));
      if (scoped) {
        i += scoped[0].length;
        return { enumValue: scoped[1] };
      }
      const m = /^(true|false|[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?)[fF]?/.exec(source.slice(i));
      if (!m) fail('expected a number, true, false, or {');
      i += m[0].length;
      if (m[1] === 'true') return true;
      if (m[1] === 'false') return false;
      return Number(m[1]);
    };
    try {
      const top = value();
      if (!Array.isArray(top) || top.length === 0) throw new Error('expected a list of sections');
      const isWaypoint = (o) => o && typeof o === 'object' && !Array.isArray(o) && 'xIn' in o;
      const sections = isWaypoint(top[0]) ? [{ waypoints: top }] : top;
      const chain = sections.map((s, k) => {
        if (!s || Array.isArray(s) || !Array.isArray(s.waypoints)) throw new Error(`section ${k} has no .waypoints`);
        for (const w of s.waypoints) {
          if (!isWaypoint(w) || typeof w.xIn !== 'number' || typeof w.yIn !== 'number') {
            throw new Error(`section ${k}: every waypoint needs .xIn and .yIn`);
          }
        }
        let direction = 'automatic';
        if (s.direction !== undefined) {
          direction = s.direction && s.direction.enumValue;
          if (!DIRECTIONS.some((d) => d.value === direction)) {
            throw new Error(`section ${k}: .direction must be DriveDirection::automatic, forward or reverse`);
          }
        }
        return { waypoints: s.waypoints, constraints: s.constraints || {}, stopAtEnd: s.stopAtEnd === true, direction };
      });
      const name = nameMatch ? nameMatch[1].replace(/([a-z0-9])([A-Z])/g, '$1 $2').toLowerCase() : 'pasted';
      const doc = fromSections(chain, name);
      if (!actions) return { ok: true, error: '', doc };
      // what the claw does along it, if the routine was pasted too: each call
      // after a waitUntilWaypoint() happens at that point
      const calls = /\bwaitUntilWaypoint\s*\(\s*(\d+)\s*\)|\bmacros\s*::\s*(\w+)\s*\(\s*(\w+)\s*\)/g;
      let at = null;
      for (const call of source.slice(i).matchAll(calls)) {
        if (call[1] !== undefined) {
          at = Number(call[1]);
          if (at >= doc.waypoints.length) throw new Error(`waitUntilWaypoint(${at}): the path has no point ${at}`);
          continue;
        }
        const action = ACTIONS.find((candidate) => candidate.call === call[2] && candidate.arg === call[3]);
        if (!action) throw new Error(`macros::${call[2]}(${call[3]}) isn't something a point can do`);
        if (at === null) throw new Error(`macros::${call[2]}(${call[3]}) comes before any waitUntilWaypoint()`);
        doc.waypoints[at][action.field] = action.value;
      }
      return { ok: true, error: '', doc };
    } catch (error) {
      return { ok: false, error: error.message, doc: null };
    }
  }

  /**
   * Every path in pasted C++, in order: each constant parseCpp() can read, so a routine driven in
   * several trajectories comes in whole, a path each. With several, their claw
   * actions aren't read (a routine's calls don't say which path they're for); a lone path's are, as
   * parseCpp() reads them, from everything after it: in a whole file (autons.cpp) that's other
   * routines too, and if their calls aren't a point's the path comes in without its actions, with
   * `warning` saying why. Other constants (a TrajectoryFollowConfig, PID gains) are passed over.
   * Returns { ok, error, docs, warning? }.
   */
  function parseCppAll(text) {
    // a path Copy C++ wrote with legs or more than the claw: its points line says which constants
    // are its legs, in order, and what each point does
    const marker = /\/\/\s*Sapphire Paths points:\s*(\{.*\})\s*$/m.exec(String(text));
    const source = String(text).replace(/\/\*[\s\S]*?\*\//g, ' ').replace(/\/\/[^\n]*/g, ' ');
    if (marker) return parseLegs(source, marker[1]);
    const found = [];
    for (const match of source.matchAll(/\bk[A-Za-z0-9_]+\s*\{/g)) {
      const parsed = parseCpp(source.slice(match.index), { actions: false });
      if (parsed.ok) found.push({ at: match.index, doc: parsed.doc });
    }
    if (found.length > 1) return { ok: true, error: '', docs: found.map((f) => f.doc) };
    // one path, with its actions; or none, and parseCpp() says why
    const one = parseCpp(found.length ? source.slice(found[0].at) : text);
    if (one.ok || !found.length) return { ok: one.ok, error: one.error, docs: one.ok ? [one.doc] : [] };
    // one path whose actions can't be read, the rest of a whole file (autons.cpp's other
    // routines) after it: the path alone, saying why its actions didn't come in
    return { ok: true, error: '', docs: [found[0].doc], warning: `its claw actions weren't read: ${one.error}` };
  }

  /** parseCppAll() for a path with a points line: its legs joined into one path, its actions on. */
  function parseLegs(source, json) {
    let meta;
    try {
      meta = JSON.parse(json);
    } catch (error) {
      return { ok: false, error: `its Sapphire Paths points line isn't readable (${error.message})`, docs: [] };
    }
    const legs = [];
    for (const name of meta.legs || []) {
      const at = source.search(new RegExp(`\\b${name}\\s*\\{`));
      if (at < 0) return { ok: false, error: `no ${name}, its leg ${legs.length + 1}`, docs: [] };
      const parsed = parseCpp(source.slice(at), { actions: false });
      if (!parsed.ok) return { ok: false, error: `${name}: ${parsed.error}`, docs: [] };
      legs.push(parsed.doc);
    }
    if (!legs.length) return { ok: false, error: 'its Sapphire Paths points line names no legs', docs: [] };
    // each leg after the first starts at the last one's end, where the robot stopped: that point
    // once, a stop at the junction
    const doc = clone(legs[0]);
    for (const next of legs.slice(1)) {
      const junction = doc.waypoints.length - 1;
      doc.sections[doc.sections.length - 1].stopAtEnd = true;
      doc.breaks.push(junction);
      doc.waypoints.push(...clone(next.waypoints.slice(1)));
      for (const b of next.breaks) doc.breaks.push(b + junction);
      doc.sections.push(...clone(next.sections));
    }
    for (const [j, fields] of Object.entries(meta.points || {})) {
      const w = doc.waypoints[Number(j)];
      if (!w) return { ok: false, error: `its points line has point ${j}, which the path doesn't`, docs: [] };
      for (const field of POINT_FIELDS) if (fields[field] !== undefined) w[field] = fields[field];
    }
    if (meta.fromRobot === true) doc.fromRobot = true;
    normalizeHolds(doc);
    return { ok: true, error: '', docs: [doc] };
  }

  // --- The robot's logged models ---------------------------------------------------------------

  const kLoggedAxes = [['fwd', 'forward'], ['strafe', 'strafe'], ['turn', 'turn']];

  /**
   * What to plan with from the robot's logs: `logged` is slt.axisModels()'s
   * { fwd, strafe, turn } (each log's #meta model.* lines, and any Auto-Tune
   * since). { models: { forward, strafe, turn }, files, missing: [] } with
   * the files they came from, or { models: null, files, missing } naming the
   * axes no log had, since a holonomic plan needs all three. A tank's
   * (`tank`) needs only forward and turn, and has no strafe model.
   */
  function loggedPlanModels(logged, tank = false) {
    const axes = tank ? kLoggedAxes.filter(([key]) => key !== 'strafe') : kLoggedAxes;
    const missing = axes.filter(([key]) => !logged[key]).map(([key]) => key);
    const files = [...new Set(axes.filter(([key]) => logged[key]).map(([key]) => logged[key].file))];
    if (missing.length) return { models: null, files, missing };
    const models = {};
    for (const [key, axis] of axes) models[axis] = { kS: logged[key].kS, kV: logged[key].kV, kA: logged[key].kA };
    return { models, files, missing };
  }

  /** The planner for a chassis: the tank's (generateTankTrajectory()) or the holonomic one's. */
  function planFor(tank, sections, models) {
    return tank ? T.generateTankTrajectory(sections, models) : T.generateTrajectory(sections, models);
  }

  // --- Against the field ------------------------------------------------------------------------

  /**
   * What the tab says about a path on Override's field: where it starts against SG1, and what the
   * robot's footprint runs into along the plan (field.planHits()). { text, warn, hits }, with hits
   * for drawing; text is '' for a path with no points. fieldCheckText(doc, plan, shape, field) with
   * a field.robotShape() (the goal aligner's notch and all), or (doc, plan, widthIn, lengthIn,
   * field) for a plain box.
   */
  function fieldCheckText(doc, plan, ...rest) {
    if (!doc.waypoints.length) return { text: '', warn: false, hits: [] };
    const box = typeof rest[0] !== 'object';
    const shape = box ? F.robotShape({ robotWidthIn: rest[0], robotLengthIn: rest[1] }) : rest[0];
    const field = box ? rest[2] : rest[1];
    const first = doc.waypoints[0];
    const start = F.startCheck({ xIn: first.xIn, yIn: first.yIn, headingDeg: first.headingDeg || 0 }, shape, field);
    const parts = [];
    const problems = [];
    if (start.side) {
      parts.push(`Starts on ${start.side}'s side, in the ${start.quadrant} Quadrant.`);
    } else {
      problems.push('across the Autonomous Line');
    }
    if (!start.touchingWall) problems.push('off the perimeter');
    if (start.loadZone) problems.push(`in the ${start.loadZone}`);
    if (problems.length) parts.push(`SG1: it starts ${problems.join(', ')}.`);
    if (start.oversize) parts.push('SG1: it\'s bigger than 18 × 18 in.');
    let hits = [];
    if (plan && plan.ok) {
      hits = F.planHits(plan.trajectory.samples, shape, field);
      parts.push(hits.length ? `Runs into ${hits.map((h) => `the ${h.name} at ${h.tS.toFixed(2)} s`).join(', ')}.`
        : 'Clear of the Goals, Loaders and walls.');
    }
    const loopIssues = loopProblems(doc, plan);
    if (loopIssues.length) parts.push(`Loops: ${loopIssues.join('; ')}.`);
    return { text: parts.join(' '), warn: problems.length > 0 || start.oversize || hits.length > 0 || loopIssues.length > 0, hits };
  }

  // --- The planner's panels (browser only) ----------------------------------------------------

  /**
   * Wires the planner's panels. `ctx` is the page's: { $, el, fmt, segmented,
   * setSegment, slt, options, renderer, runPath(routine), tuneModels(),
   * openTune(text, name), pathShown(doc), defaultChain } where tuneModels() is
   * the axis models of the TUNE.CFG the page has open, or null; openTune()
   * reads one dropped with the logs and says { ok, text }; pathShown() hears
   * of every path shown whole (the page puts the robot at its start); slt is
   * the analyzer's log reader; and defaultChain is the path a first visit
   * starts with. runPath()'s routine carries plannedS and the plan's end
   * pose, `end`, for the page to say how the run went.
   */
  function build(ctx) {
    const { $, el, fmt } = ctx;
    const state = {
      paths: [],
      current: 0,
      selected: -1,
      modelsSource: 'robot',
      // useLogs(): loggedPlanModels() of the robot's logs opened last, or null
      logged: null,
      plan: null,
      planDirty: true,
      // fieldCheckText() of the plan: what it says under it, and what the field draws in red
      fieldCheck: { text: '', warn: false, hits: [] },
      // what Seat in aligner last did, under the selected point's actions
      seatNote: null,
      drag: null,
      active: false,
    };

    let fieldModel = null;
    function field() {
      const sizeIn = ctx.options.world.fieldSizeIn;
      if (!fieldModel || fieldModel.sizeIn !== sizeIn) fieldModel = F.override(sizeIn);
      return fieldModel;
    }

    // the robot's shape, as the world's settings hold it (field.robotShape()): the stored name, the
    // input, and the range a value must be in, given the rest of the shape
    const ROBOT_FIELDS = [
      ['widthIn', 'robotWidthIn', 'path-robot-width', () => [6, 24]],
      ['lengthIn', 'robotLengthIn', 'path-robot-length', () => [6, 24]],
      ['frontIn', 'robotFrontIn', 'path-robot-front', (w) => [0, w.robotLengthIn]],
      ['alignerWidthIn', 'alignerWidthIn', 'path-aligner-width', (w) => [0, w.robotWidthIn]],
      ['alignerDepthIn', 'alignerDepthIn', 'path-aligner-depth', (w) => [0, w.robotLengthIn]],
    ];

    /** The robot's shape, from the last visit; the simulated robot takes it too. */
    function loadRobot() {
      try {
        const stored = JSON.parse(localStorage.getItem(kRobotStorageKey) || 'null');
        if (stored && stored.widthIn > 0 && stored.lengthIn > 0) {
          for (const [name, key] of ROBOT_FIELDS) {
            if (Number.isFinite(stored[name])) ctx.options.world[key] = stored[name];
          }
        }
      } catch (error) {
        // no storage: the default shape
      }
      showRobot();
    }

    function showRobot() {
      const shape = F.robotShape(ctx.options.world);
      for (const [name, , id] of ROBOT_FIELDS) {
        if ($(id)) $(id).value = String(Math.round(shape[name] * 100) / 100);
      }
    }

    function setRobot(key, value) {
      const [, , , range] = ROBOT_FIELDS.find((f) => f[1] === key);
      const [lo, hi] = range(ctx.options.world);
      if (!(value >= lo && value <= hi)) {
        showRobot();
        return;
      }
      // the front edge stays where it was on a centered robot whose length changes
      if (key === 'robotLengthIn' && !Number.isFinite(ctx.options.world.robotFrontIn)) {
        ctx.options.world.robotFrontIn = ctx.options.world.robotLengthIn / 2 + (value - ctx.options.world.robotLengthIn) / 2;
      }
      ctx.options.world[key] = value;
      const shape = F.robotShape(ctx.options.world);
      try {
        const stored = {};
        for (const [name] of ROBOT_FIELDS) stored[name] = shape[name];
        localStorage.setItem(kRobotStorageKey, JSON.stringify(stored));
      } catch (error) {
        // it just won't be remembered
      }
      showRobot();
      state.planDirty = true;
      replan();
    }

    function load() {
      try {
        const stored = JSON.parse(localStorage.getItem(kStorageKey) || 'null');
        if (stored && Array.isArray(stored.paths) && stored.paths.length) {
          state.paths = stored.paths;
          state.current = Math.min(stored.current || 0, stored.paths.length - 1);
          return;
        }
      } catch (error) {
        // no storage here (a private window, a file:// page that refuses it): start fresh
      }
      state.paths = [fromSections(ctx.defaultChain, 'tour')];
      state.current = 0;
    }

    function save() {
      try {
        localStorage.setItem(kStorageKey, JSON.stringify({ paths: state.paths, current: state.current }));
      } catch (error) {
        // drafts just don't outlive the page
      }
    }

    const doc = () => state.paths[state.current];

    const loggedModels = () => (state.logged && state.logged.models ? state.logged : null);

    // whether the Robot tab's chassis is a tank (world.js's settings.drive): the plan is its
    const isTank = () => ctx.options.world.drive !== 'holonomic';

    function models() {
      if (state.modelsSource === 'tune') {
        const m = ctx.tuneModels();
        if (m) return m;
      }
      if (state.modelsSource === 'log' && loggedModels()) return loggedModels().models;
      return ctx.options.world.models;
    }

    function modelsLabel() {
      if (state.modelsSource === 'tune' && ctx.tuneModels()) return 'the open TUNE.CFG\'s models';
      if (state.modelsSource === 'log' && loggedModels()) return `the models ${loggedModels().files.join(' and ')} ran with`;
      return 'the Robot tab\'s models';
    }

    /**
     * The models the robot's logs say it ran, for "Logged models". `select`
     * switches to them, when the logs were opened for that.
     */
    function logStatus(text, warn = false) {
      const box = $('path-log-status');
      box.hidden = false;
      box.className = warn ? 'result warn' : 'result';
      box.textContent = text;
    }

    function useLogs(logs, { select = false } = {}) {
      if (!logs.length) return;
      const found = loggedPlanModels(ctx.slt.axisModels(logs), isTank());
      if (!found.models) {
        const names = logs.map((log) => log.meta.file || log.fileName).join(', ');
        logStatus(found.files.length
          ? `No ${found.missing.join(' or ')} model in ${names}: a plan needs ${isTank() ? 'Fwd and Turn' : 'all three'}.`
          : `No axis models in ${names}: logs from before the robot logged them (model.* lines), or none measured.`, true);
        return;
      }
      state.logged = found;
      logStatus(`Logged models from ${found.files.join(' and ')}.`);
      if (select) {
        state.modelsSource = 'log';
        ctx.setSegment($('path-models-seg'), 'log');
      }
      if (state.modelsSource !== 'log') return;
      state.planDirty = true;
      if (state.active) renderAll();
    }

    async function openLogs(files) {
      const logs = [];
      const problems = [];
      for (const file of files) {
        // a TUNE.CFG: its models, for "TUNE.CFG's"
        if (/\.cfg$/i.test(file.name) && ctx.openTune) {
          const opened = ctx.openTune(await file.text(), file.name);
          logStatus(opened.text, !opened.ok);
          if (opened.ok) {
            state.modelsSource = 'tune';
            ctx.setSegment($('path-models-seg'), 'tune');
            changed();
          }
          continue;
        }
        try {
          logs.push(ctx.slt.parse(await file.text(), file.name));
        } catch (error) {
          problems.push(`${file.name}: ${error.message}`);
        }
      }
      if (problems.length) logStatus(problems.join(' '), true);
      useLogs(logs, { select: true });
    }

    function changed({ list = true } = {}) {
      // a point that turns or scores keeps ending a section that stops
      normalizeHolds(doc());
      state.planDirty = true;
      save();
      if (list) renderAll();
    }

    function replan() {
      // the Robot tab's chassis changed: the plan is the other one's
      if (state.planTank !== isTank()) state.planDirty = true;
      if (!state.planDirty) return state.plan;
      state.planDirty = false;
      state.planTank = isTank();
      const d = doc();
      state.plan = d.waypoints.length >= 2 ? planLegs(d, isTank(), models())
        : { ok: false, error: 'click the field to add points (at least 2)', legs: [], trajectory: new T.Trajectory() };
      const w = ctx.options.world;
      state.fieldCheck = fieldCheckText(d, state.plan, F.robotShape(w), field());
      renderPlan();
      return state.plan;
    }

    // -- panels --

    function renderSelect() {
      const select = $('path-select');
      select.replaceChildren(...state.paths.map((p, i) => el('option', { value: String(i), text: p.name || `path ${i + 1}` })));
      select.value = String(state.current);
      $('path-name').value = doc().name;
    }

    function numberInput(value, step, onChange, attrs = {}) {
      const input = el('input', Object.assign({ type: 'number', step, value: String(value), class: 'num-input' }, attrs));
      input.addEventListener('change', () => {
        const v = Number(input.value);
        if (Number.isFinite(v)) onChange(v);
      });
      return input;
    }

    function renderPoints() {
      const d = doc();
      const table = $('path-points');
      const head = el('thead', {}, el('tr', {}, ['#', 'x', 'y', 'Heading', 'Sec', ''].map((t) => el('th', { text: t }))));
      const rows = d.waypoints.map((w, j) => {
        const section = sectionOf(d, j);
        const isBreak = d.breaks.includes(j);
        const hasHeading = w.headingDeg !== null;
        const check = el('input', { type: 'checkbox', title: j === 0 ? 'The first point is where the robot starts: it needs a heading' : 'Face a heading here' });
        check.checked = hasHeading;
        check.disabled = j === 0;
        check.addEventListener('change', () => {
          w.headingDeg = check.checked ? Math.round(plannedHeadingAt(j)) : null;
          changed();
        });
        const heading = numberInput(hasHeading ? w.headingDeg : '', 1, (v) => { w.headingDeg = v; changed(); },
          { disabled: !hasHeading, 'aria-label': `Waypoint ${j} heading` });
        const swatch = el('i', { class: 'sec-sw' });
        swatch.style.background = sectionColor(section);
        // a dot for a point where the claw does something (renderPointActions())
        const labels = actionLabels(w);
        const dot = labels.length ? el('i', { class: 'act-dot', title: labels.join(', ') }) : null;
        const actions = el('td', { class: 'actions' }, [
          j >= 1 && j <= d.waypoints.length - 2 && !isBreak
            ? el('button', { class: 'mini', type: 'button', text: 'Split', title: 'End a section here: the rest of the path gets its own limits',
              onclick: () => { splitAt(d, j); changed(); } }) : null,
          el('button', { class: 'mini', type: 'button', text: '✕', title: 'Remove this point', 'aria-label': `Remove waypoint ${j}`,
            onclick: () => { removeWaypoint(d, j); state.selected = -1; changed(); } }),
        ]);
        const row = el('tr', { class: j === state.selected ? 'selected' : '' }, [
          el('td', {}, [String(j), dot]),
          el('td', {}, numberInput(w.xIn, kSnapIn, (v) => { w.xIn = clampField(v); changed(); }, { 'aria-label': `Waypoint ${j} x` })),
          el('td', {}, numberInput(w.yIn, kSnapIn, (v) => { w.yIn = clampField(v); changed(); }, { 'aria-label': `Waypoint ${j} y` })),
          el('td', { class: 'heading-cell' }, [check, heading]),
          el('td', {}, [swatch, String(section)]),
          actions,
        ]);
        row.addEventListener('click', (event) => {
          if (event.target.closest('input, button, select')) return;
          state.selected = j;
          renderPoints();
        });
        return row;
      });
      table.replaceChildren(head, el('tbody', {}, rows));
      renderPointActions();
    }

    /** Under the table: what the claw does as the robot reaches the selected point. */
    function renderPointActions() {
      const d = doc();
      const j = state.selected;
      const w = d.waypoints[j];
      const box = $('path-point-actions');
      if (!w) {
        box.replaceChildren(el('span', { class: 'hint',
          text: 'Select a point to set what the claw, the lift and the half-turn motor do there, or to turn or score there.' }));
        return;
      }
      // a change to what the point does; one that makes it a hold makes it a stop too
      const set = (field, value) => {
        setAction(d, j, field, value);
        const stopped = normalizeHolds(d);
        state.seatNote = stopped.includes(j) ? { j, warn: false,
          text: `Point ${j} now ends a section that stops there: the robot turns and scores standing still, then drives on.` } : null;
        changed();
      };
      const claws = MECHANISMS.map(([field, label]) => {
        const select = el('select', {
          class: w[field] ? 'mech-select set' : 'mech-select',
          title: `What the ${field} does as the robot reaches point ${j} (waitUntilWaypoint() in the routine Copy C++ writes)`,
          'aria-label': `Point ${j} ${field}`,
        }, [el('option', { value: '', text: '—' }),
          ...ACTIONS.filter((a) => a.field === field).map((a) => el('option', { value: a.value, text: a.value }))]);
        select.value = w[field] || '';
        select.addEventListener('change', () => set(field, select.value || null));
        return el('label', { class: 'inline' }, [label, select]);
      });
      // autoClaw: on to grab the next Pin it drives into, off to stop (macros::setAutoClaw())
      const autoClaw = el('select', {
        class: w.autoClaw ? 'mech-select set' : 'mech-select', 'aria-label': `Point ${j} autoClaw`,
        title: `autoClaw from point ${j} on: the claw shuts on the next Pin by itself, the lift sent down to pick it up ` +
          '(macros::setAutoClaw()). The claw has to be open and empty: score or open it before. The path sets the speed: ' +
          'slow the section onto the Pin',
      }, [el('option', { value: '', text: '—' }), el('option', { value: 'on', text: 'on' }), el('option', { value: 'off', text: 'off' })]);
      autoClaw.value = w.autoClaw || '';
      autoClaw.addEventListener('change', () => set('autoClaw', autoClaw.value || null));
      // the lift: every goal's levels in one list (macros::setLiftLevel())
      const lift = el('select', {
        class: w.lift ? 'mech-select set' : 'mech-select', 'aria-label': `Point ${j} lift`,
        title: `Where the lift goes as the robot reaches point ${j}: macros::setLiftLevel()`,
      }, [el('option', { value: '', text: '—' }), el('option', { value: 'alliance:0', text: 'bottom' }),
        ...LIFT_GOALS.flatMap((g) => Array.from({ length: g.top },
          (_, i) => el('option', { value: `${g.goal}:${i + 1}`, text: `${g.label} L${i + 1}` })))]);
      lift.value = w.lift ? (w.lift.level === 0 ? 'alliance:0' : `${w.lift.goal}:${w.lift.level}`) : '';
      lift.addEventListener('change', () => {
        if (!lift.value) {
          set('lift', null);
          return;
        }
        const [goal, level] = lift.value.split(':');
        set('lift', { goal, level: Number(level) });
      });
      const halfTurns = numberInput(w.halfTurns || 0, 1, (v) => set('halfTurns', Math.max(0, Math.min(20, Math.round(v)))), {
        min: 0, max: 20, 'aria-label': `Point ${j} half turns`,
        title: j === 0
          ? 'Half turns of the half-turn motor (Y\'s, port 4) at the start: halfturn::turn(), then halfturn::waitForTurn(), so the robot drives off once they finish. Not in the simulator'
          : `Half turns of the half-turn motor (Y's, port 4) as the robot reaches point ${j}: halfturn::turn(), driving on while they turn. Not in the simulator`,
      });
      const waitMs = numberInput(w.waitMs > 0 ? w.waitMs : '', 50,
        (v) => set('waitMs', Number.isFinite(v) ? Math.max(0, Math.min(15000, Math.round(v))) : null), {
          min: 0, max: 15000, placeholder: '0', 'aria-label': `Point ${j} wait`,
          title: j === 0
            ? 'Wait this long at the start before driving off, after the half turns finish: pros::delay()'
            : `Wait this long after point ${j}'s actions before the routine goes on: pros::delay(). Partway through a leg the robot keeps driving meanwhile`,
        });
      // a loop: back to an earlier point, so many times round; a lift in one can climb each time
      const loopWith = (fields) => {
        const loop = Object.assign({ from: w.loop.from, count: w.loop.count },
          Number.isFinite(w.loop.liftPerLoop) ? { liftPerLoop: w.loop.liftPerLoop } : {}, fields);
        // the default, 1, isn't written out
        if (loop.liftPerLoop === 1) delete loop.liftPerLoop;
        set('loop', loop);
      };
      const perLoop = numberInput(w.loop ? loopClimb(w.loop) : '', 1, (v) => {
        if (w.loop) loopWith({ liftPerLoop: Math.max(-6, Math.min(6, Math.round(v))) });
      }, { disabled: !w.loop, min: -6, max: 6, placeholder: '0', 'aria-label': `Point ${j} loop lift climb`,
        title: 'Levels every lift in this loop climbs each time round: setLiftLevel(goal, level + i), so the scores stack up (1 by default; 0 for the same level every time). A lift to the bottom stays at the bottom' });
      const loopFrom = el('input', { type: 'number', step: 1, min: 0, max: Math.max(0, j - 1), class: 'num-input', placeholder: '—',
        value: w.loop ? String(w.loop.from) : '', disabled: j === 0, 'aria-label': `Point ${j} loops back to`,
        title: `Once point ${j}'s actions are done, go back to just after this earlier point and drive the stretch again: a for loop in the routine. Put point ${j} where that point is, facing the same way. Blank for no loop` });
      loopFrom.addEventListener('change', () => {
        const v = loopFrom.value === '' ? NaN : Math.round(Number(loopFrom.value));
        set('loop', Number.isFinite(v) && v >= 0 && v < j
          ? Object.assign({ from: v, count: w.loop ? w.loop.count : 2 }, w.loop && Number.isFinite(w.loop.liftPerLoop) ? { liftPerLoop: w.loop.liftPerLoop } : {})
          : null);
      });
      const loopCount = numberInput(w.loop ? w.loop.count : '', 1, (v) => {
        if (w.loop) loopWith({ count: Math.max(2, Math.min(kMaxLoopCount, Math.round(v))) });
      }, { disabled: !w.loop, min: 2, max: kMaxLoopCount, 'aria-label': `Point ${j} loop count`,
        title: 'How many times the loop is driven in all, the first included' });
      // what it does standing still: a turn in place, then a score
      const turning = Number.isFinite(w.turnToDeg);
      const turnCheck = el('input', { type: 'checkbox', 'aria-label': `Point ${j} turns in place`,
        title: `Turn in place at point ${j} before driving on: turnTo(), chained into the next leg (it ends within 5°, still turning)` });
      turnCheck.checked = turning;
      turnCheck.addEventListener('change', () => set('turnToDeg', turnCheck.checked ? Math.round(headingAtPoint(j)) : null));
      const turnTo = numberInput(turning ? w.turnToDeg : '', 1, (v) => set('turnToDeg', wrapHeading(v)), {
        disabled: !turning, 'aria-label': `Point ${j} turn to heading`, title: 'The heading to turn to, degrees clockwise from +y',
      });
      const turnMin = numberInput(turning && w.turnMinVolts > 0 ? w.turnMinVolts : '', 0.5,
        (v) => set('turnMinVolts', Number.isFinite(v) ? Math.max(0, Math.min(12, v)) : null), {
          disabled: !turning, min: 0, max: 12, placeholder: '0', 'aria-label': `Point ${j} turn least volts`,
          title: 'The least volts the turn drives with until it first gets within its threshold (Options::minVolts): it keeps its speed instead of slowing to a crawl near the end. Blank or 0 slows down as the PID does',
        });
      const turnSettle = el('input', { type: 'checkbox', 'aria-label': `Point ${j} turn settles`, disabled: !turning,
        title: 'Settle the turn (within 2°) before driving on, instead of chaining it into the next leg (within 5°, still ' +
          'turning): for a leg that has to start square, down a narrow gap or onto a Pin' });
      turnSettle.checked = !!w.turnSettle;
      turnSettle.addEventListener('change', () => set('turnSettle', turnSettle.checked));
      const turnReach = el('input', { type: 'checkbox', 'aria-label': `Point ${j} reached before the turn`, disabled: !turning,
        title: `The leg into point ${j} gets within 0.5in of it before the turn (chainErrorIn), not 3in: for a leg that has ` +
          'to start on its line, onto a Pin. Costs time where the robot comes in off to the side' });
      turnReach.checked = !!w.turnReach;
      turnReach.addEventListener('change', () => set('turnReach', turnReach.checked));
      const liftAfter = el('input', { type: 'checkbox', 'aria-label': `Point ${j} lifts after the turn`,
        title: `Move the lift after the turn in place, before the robot drives on, instead of as it reaches point ${j}. Needs a turn and a lift here` });
      liftAfter.checked = !!w.liftAfterTurn;
      liftAfter.disabled = !(turning && w.lift);
      liftAfter.addEventListener('change', () => set('liftAfterTurn', liftAfter.checked));
      const liftGrab = el('input', { type: 'checkbox', 'aria-label': `Point ${j} lifts on the grab`,
        title: `Move this lift to the moment the autoClaw before point ${j} grabs: macros::liftOnGrab() right after its ` +
          'setAutoClaw(true), so the lift starts up as the claw shuts. Needs a lift above the bottom here, and an autoClaw on ' +
          'before it with no claw, autoClaw or score between' });
      liftGrab.checked = !!w.liftOnGrab;
      liftGrab.disabled = !(w.lift && w.lift.level > 0);
      liftGrab.addEventListener('change', () => set('liftOnGrab', liftGrab.checked));
      const grabClear = numberInput(w.liftOnGrab && w.grabClearIn > 0 ? w.grabClearIn : '', 1,
        (v) => set('grabClearIn', Number.isFinite(v) ? Math.max(0, Math.min(48, v)) : null), {
          disabled: !w.liftOnGrab, min: 0, max: 48, placeholder: '0', 'aria-label': `Point ${j} lift on grab after inches`,
          title: 'Hold the Pin just off the floor (85°) until the robot has driven this far from where it grabbed, then lift: ' +
            'out of a loader first. Blank or 0 lifts as soon as the claw is shut',
        });
      const waitTurns = el('input', { type: 'checkbox', 'aria-label': `Point ${j} waits for its half turns`,
        disabled: !(w.halfTurns > 0),
        title: `Stop at point ${j} until its half turns are done: halfturn::waitForTurn(), half a second a half ` +
          'turn and half a second more at most' });
      waitTurns.checked = !!w.waitHalfTurns;
      waitTurns.addEventListener('change', () => set('waitHalfTurns', waitTurns.checked));
      const grabEnd = el('input', { type: 'checkbox', 'aria-label': `Point ${j} grabs at the end`,
        title: `Stop at point ${j} and shut the claw if it's still open: macros::grabNow(), as autoClaw's grab (its lift ` +
          'on grab and grab check go on). For a loader\'s run-in: autoClaw may still grab on the way in' });
      grabEnd.checked = !!w.grabAtEnd;
      grabEnd.addEventListener('change', () => set('grabAtEnd', grabEnd.checked));
      const waitLift = el('input', { type: 'checkbox', 'aria-label': `Point ${j} waits for the lift`,
        title: `At point ${j}, standing still, after any turn: macros::waitForLift(${WAIT_LIFT_MS}), the lift all the way ` +
          'up before the robot drives on (a matchload lifted high, so it doesn\'t knock a stack over)' });
      waitLift.checked = !!w.waitLift;
      waitLift.addEventListener('change', () => set('waitLift', waitLift.checked));
      const score = el('input', { type: 'checkbox', 'aria-label': `Point ${j} scores`,
        title: `Score at point ${j}, standing still: autons.cpp's scoreOnGoal(), the dip and let go from the lift's level` });
      score.checked = !!w.score;
      score.addEventListener('change', () => set('score', score.checked));
      const scoreDip = el('input', { type: 'number', step: '5', min: 0, max: 200, placeholder: '0', disabled: !w.score,
        'aria-label': `Point ${j} score dips deeper`, value: w.scoreDipDeg > 0 ? String(w.scoreDipDeg) : '',
        title: 'Dip this many motor degrees deeper than the level\'s own dip, and keep the claw shut until the lift gets ' +
          'there: scoreOnGoal(deg). Blank or 0 dips and lets go as R2 does' });
      scoreDip.addEventListener('change', () => set('scoreDipDeg', Number(scoreDip.value) || 0));
      const scoreHold = el('input', { type: 'checkbox', 'aria-label': `Point ${j} score keeps hold`, disabled: !w.score,
        title: 'Dip all the way and never open the claw: scoreOnGoal(deg, false). For the routine\'s last score' });
      scoreHold.checked = !!w.scoreHold;
      scoreHold.addEventListener('change', () => set('scoreHold', scoreHold.checked));
      box.replaceChildren(
        el('div', { class: 'point-row' }, [el('strong', { text: `Point ${j}` }), ...claws,
          el('label', { class: 'inline' }, ['AutoClaw', autoClaw]), el('label', { class: 'inline' }, [grabEnd, 'Grab at end']), el('label', { class: 'inline' }, ['Lift', lift]),
          el('label', { class: 'inline' }, ['Half turns', halfTurns]), el('label', { class: 'inline' }, [waitTurns, 'wait for them']),
          el('label', { class: 'inline' }, ['Wait', waitMs, 'ms'])]),
        el('div', { class: 'point-row' }, [el('label', { class: 'inline' }, [turnCheck, 'Turn to', turnTo, '°']),
          el('label', { class: 'inline' }, ['at least', turnMin, 'V']),
          el('label', { class: 'inline' }, [turnSettle, 'Settle']), el('label', { class: 'inline' }, [turnReach, 'Reach']),
          el('label', { class: 'inline' }, [liftAfter, 'Lift after']),
          el('label', { class: 'inline' }, [liftGrab, 'Lift on grab, after', grabClear, 'in']),
          el('label', { class: 'inline' }, [waitLift, 'Wait for lift']),
          el('label', { class: 'inline' }, [score, 'Score']), el('label', { class: 'inline' }, ['dip', scoreDip, '° deeper']), el('label', { class: 'inline' }, [scoreHold, 'keep hold'])]),
        el('div', { class: 'point-row' }, [el('label', { class: 'inline' }, ['Loop back to point', loopFrom]),
          el('label', { class: 'inline' }, ['×', loopCount]),
          el('label', { class: 'inline' }, ['lifts', perLoop, 'levels higher each time'])]));
      if (F.robotShape(ctx.options.world).alignerWidthIn > 0) {
        box.append(el('button', {
          class: 'btn', type: 'button', text: 'Seat in aligner',
          title: 'Move this point so the nearest Goal, Pin or Cup ahead of it sits in the goal aligner, on the robot\'s centerline, facing the way the robot faces here',
          onclick: () => seatSelected(),
        }));
      }
      if (autoClawWithoutOpenClaw(d, j)) {
        box.append(el('p', { class: 'result warn', text: `The claw is still shut on the preload here (autonomous grabs it ` +
          `before the routine), and autoClaw only grabs with the claw open and empty: score it, or set Claw: open, at or ` +
          `before point ${j}.` }));
      }
      if (state.seatNote && state.seatNote.j === j) {
        box.append(el('p', { class: state.seatNote.warn ? 'result warn' : 'result', text: state.seatNote.text }));
      }
    }

    /** Where the robot faces at point j: its own heading, else the plan's there. */
    function headingAtPoint(j) {
      const w = doc().waypoints[j];
      if (w.headingDeg !== null && w.headingDeg !== undefined) return w.headingDeg;
      const plan = state.plan;
      if (plan && plan.ok) {
        let best = null;
        for (const s of plan.trajectory.samples) {
          const d = Math.hypot(s.xIn - w.xIn, s.yIn - w.yIn);
          if (!best || d < best.d) best = { d, headingDeg: s.headingDeg };
        }
        if (best) return ((best.headingDeg % 360) + 360) % 360;
      }
      return plannedHeadingAt(j);
    }

    /**
     * Seat in aligner: the selected point moved so the nearest Goal, Pin or Cup to its aligner sits
     * in it (field.seatPose()), facing the way the robot faces there, which the point then keeps.
     */
    function seatSelected() {
      const d = doc();
      const j = state.selected;
      const w = d.waypoints[j];
      if (!w) return;
      const shape = F.robotShape(ctx.options.world);
      const heading = Math.round(headingAtPoint(j) * 10) / 10;
      const a = heading * Math.PI / 180;
      const reach = shape.frontIn - shape.alignerDepthIn / 2;
      const ax = w.xIn + reach * Math.sin(a);
      const ay = w.yIn + reach * Math.cos(a);
      const nearest = F.seatables(field())
        .map((o) => ({ o, d: Math.hypot(o.xIn - ax, o.yIn - ay) }))
        .sort((p, q) => p.d - q.d)[0];
      if (!nearest || nearest.d > kSeatReachIn) {
        state.seatNote = { j, warn: true, text: `Nothing within ${kSeatReachIn} in of point ${j}'s aligner: drag it nearer, or turn it to face one.` };
        renderPointActions();
        return;
      }
      const seat = F.seatPose(nearest.o, heading, shape);
      // a hair further back, so rounding to hundredths never leaves it touching
      w.xIn = Math.round((seat.xIn - kSeatClearIn * Math.sin(a)) * 100) / 100;
      w.yIn = Math.round((seat.yIn - kSeatClearIn * Math.cos(a)) * 100) / 100;
      w.headingDeg = heading;
      state.seatNote = { j, warn: false, text: `Point ${j} seats the ${nearest.o.name}: its middle ${fmt(seat.aheadIn, 2)} in ahead of the tracking center, the robot facing ${fmt(heading, 1)}°.` };
      changed();
    }

    function renderSections() {
      const d = doc();
      const box = $('path-sections');
      box.replaceChildren(...d.sections.map((section, k) => {
        const c = section.constraints;
        const first = k === 0 ? 0 : d.breaks[k - 1];
        const last = k < d.breaks.length ? d.breaks[k] : d.waypoints.length - 1;
        const swatch = el('i', { class: 'sec-sw' });
        swatch.style.background = sectionColor(k);
        const grid = el('div', { class: 'limit-grid' }, [
          el('span'), el('span', { class: 'h', text: 'top speed' }), el('span', { class: 'h', text: 'top accel' }),
          el('span', { class: 'h', text: 'top brake' }),
          ...AXES.flatMap(([axis, label, unit]) => [
            el('span', { text: `${label} (${unit})` }),
            numberInput(c[axis].maxVelocity, 1, (v) => { c[axis].maxVelocity = Math.max(0, v); changed(); },
              { min: 0, title: `${unit}/s. 0: only the voltage budget limits it`, 'aria-label': `Section ${k} ${label} top speed` }),
            numberInput(c[axis].maxAcceleration, 10, (v) => { c[axis].maxAcceleration = Math.max(0, v); changed(); },
              { min: 0, title: `${unit}/s². 0: only the voltage budget limits it`, 'aria-label': `Section ${k} ${label} top acceleration` }),
            numberInput(c[axis].maxDeceleration, 10, (v) => { c[axis].maxDeceleration = Math.max(0, v); changed(); },
              { min: 0, title: `${unit}/s², slowing down. 0: the same as top accel`, 'aria-label': `Section ${k} ${label} top deceleration` }),
          ]),
        ]);
        const budget = numberInput(c.voltageBudget, 0.5, (v) => { c.voltageBudget = Math.min(12, Math.max(0, v)); changed(); },
          { min: 0, max: 12, 'aria-label': `Section ${k} voltage budget` });
        // which end leads (a tank's): one segmented switch per section
        const direction = directionOf(section);
        const tank = isTank();
        const leads = el('div', { class: 'segments mini-seg', role: 'group', 'aria-label': `Section ${k} leads with` },
          DIRECTIONS.map((option) => {
            const button = el('button', {
              type: 'button', text: option.label, title: option.title, 'aria-pressed': String(option.value === direction),
            });
            button.disabled = !tank;
            button.addEventListener('click', () => {
              section.direction = option.value;
              changed();
            });
            return button;
          }));
        const isLast = k === d.sections.length - 1;
        // a point that turns or scores ends a section that stops: the robot does it standing still
        const holds = !isLast && isHold(d.waypoints[last]);
        const stop = el('input', { type: 'checkbox', title: holds ? `Point ${last} turns or scores: the robot stops there` : null });
        stop.checked = isLast || holds || section.stopAtEnd;
        stop.disabled = isLast || holds;
        stop.addEventListener('change', () => { section.stopAtEnd = stop.checked; changed(); });
        return el('div', { class: 'section-card' }, [
          el('header', {}, [swatch, el('strong', { text: `Section ${k}` }), el('span', { class: 'hint', text: `points ${first}–${last}` }),
            !isLast ? el('button', { class: 'mini', type: 'button', text: 'Join next', title: 'Merge the next section into this one',
              onclick: () => { mergeSections(d, k); changed(); } }) : null]),
          el('label', { class: 'inline', title: 'The most any wheel may be planned to need; the rest of 12V is headroom' },
            ['Voltage budget (V)', budget]),
          grid,
          el('div', { class: 'inline leads-row', title: tank ? 'A tank changes ends only at a stop: every section between two '
            + 'stops leads with the same end' : 'A holonomic drive faces where the headings say: this is for a tank' },
          ['Leads with', leads, tank ? null : el('span', { class: 'hint', text: 'tank only' })]),
          el('label', { class: 'inline', title: isLast ? 'The last section always stops' : 'Come to rest at this section\'s last point: the path may turn sharply there' },
            [stop, 'Stop at its end']),
        ]);
      }));
    }

    function renderPlan() {
      const plan = state.plan;
      const status = $('path-status');
      const summary = $('path-summary');
      summary.replaceChildren();
      $('path-models-hint').textContent = `planned with ${modelsLabel()}`;
      const check = $('path-field');
      check.hidden = !state.fieldCheck.text;
      check.className = state.fieldCheck.warn ? 'result warn' : 'result';
      check.textContent = state.fieldCheck.text;
      if (!plan || !plan.ok) {
        status.textContent = plan ? plan.error : '';
        status.className = 'result warn';
        status.hidden = !plan;
        drawPlanChart(null);
        $('path-code').textContent = toCpp(doc(), 'not plannable yet');
        return;
      }
      const t = plan.trajectory;
      status.hidden = false;
      status.className = 'result';
      status.textContent = `${fmt(t.durationS(), 2)} s over ${fmt(t.lengthIn(), 0)} in.`;
      const looped = loopDrivingS(doc(), plan);
      if (looped > 0) status.textContent += ` Loops drive ${fmt(looped, 2)} s more.`;
      // the turns and scores between legs aren't in the plan's time: Run times them
      const turns = doc().waypoints.filter((w) => Number.isFinite(w.turnToDeg)).length;
      const scores = doc().waypoints.filter((w) => w.score).length;
      if (turns || scores) {
        const parts = [turns ? `${turns} turn${turns > 1 ? 's' : ''}` : '', scores ? `${scores} score${scores > 1 ? 's' : ''}` : '']
          .filter(Boolean);
        status.textContent += ` Plus ${parts.join(' and ')} standing still, in ${plan.legs.length} leg${plan.legs.length > 1 ? 's' : ''}` +
          ' (Run times them).';
      }
      const row = (label, text) => summary.append(el('span', { text: label }), el('span', { text }));
      if (t.sectionCount() > 1) {
        row('Sections start', Array.from({ length: t.sectionCount() }, (_, k) => `${k}: ${fmt(t.sectionStart(k).tS, 2)} s`).join('  '));
      }
      const peak = (key) => Math.max(...t.samples.map((s) => Math.abs(s[key])));
      row('Top speed', `${fmt(peak('speedInPerS'), 1)} in/s`);
      row('Peaks', `fwd ${fmt(peak('forwardInPerS'), 0)}  strafe ${fmt(peak('strafeInPerS'), 0)} in/s  turn ${fmt(peak('omegaDegPerS'), 0)}°/s`);
      drawPlanChart(t);
      $('path-code').textContent = toCpp(doc(), `${fmt(t.durationS(), 2)} s planned with ${modelsLabel()}`, plan);
    }

    function drawPlanChart(trajectory) {
      const canvas = $('path-chart');
      const rect = canvas.getBoundingClientRect();
      const dpr = window.devicePixelRatio || 1;
      canvas.width = Math.round(rect.width * dpr);
      canvas.height = Math.round(rect.height * dpr);
      const g = canvas.getContext('2d');
      g.setTransform(dpr, 0, 0, dpr, 0, 0);
      g.clearRect(0, 0, rect.width, rect.height);
      if (!trajectory || trajectory.empty() || rect.width === 0) return;
      const colors = ctx.renderer.colors;
      const left = 34;
      const right = rect.width - 30;
      const top = 18;
      const bottom = rect.height - 16;
      const duration = trajectory.durationS();
      const m = models();
      const volts = trajectory.samples.map((s) => {
        const v = T.trajectoryFeedforward(m, s);
        return Math.abs(v.forward) + Math.abs(v.strafe) + Math.abs(v.turn);
      });
      const vMax = Math.max(10, ...trajectory.samples.map((s) => s.speedInPerS)) * 1.1;
      const xOf = (t) => left + (t / duration) * (right - left);
      const ySpeed = (v) => bottom - (v / vMax) * (bottom - top);
      const yVolts = (v) => bottom - (v / 12) * (bottom - top);
      g.font = '11px ui-monospace, Consolas, monospace';
      g.fillStyle = colors.muted;
      g.strokeStyle = colors.grid;
      g.lineWidth = 1;
      for (let k = 1; k < trajectory.sectionCount(); ++k) {
        const x = xOf(trajectory.sectionStart(k).tS);
        g.beginPath();
        g.moveTo(x, top);
        g.lineTo(x, bottom);
        g.stroke();
      }
      g.beginPath();
      g.moveTo(left, bottom);
      g.lineTo(right, bottom);
      g.stroke();
      g.fillText('0', 6, bottom + 4);
      g.fillText(`${Math.round(vMax)}`, 6, top + 4);
      g.textAlign = 'right';
      g.fillText('12V', rect.width - 2, top + 4);
      g.fillText(`${fmt(duration, 1)}s`, right, rect.height - 2);
      g.textAlign = 'left';
      const line = (values, color, y, dash) => {
        g.strokeStyle = color;
        g.lineWidth = 2;
        g.setLineDash(dash);
        g.beginPath();
        trajectory.samples.forEach((s, i) => {
          const px = xOf(s.tS);
          const py = y(values[i]);
          if (i === 0) g.moveTo(px, py);
          else g.lineTo(px, py);
        });
        g.stroke();
        g.setLineDash([]);
      };
      line(trajectory.samples.map((s) => s.speedInPerS), colors.accent, ySpeed, []);
      line(volts, colors['series-2'], yVolts, [4, 3]);
      g.font = '11px system-ui, sans-serif';
      g.fillStyle = colors.accent;
      g.fillText('speed (in/s)', left + 4, 11);
      g.fillStyle = colors['series-2'];
      g.fillText('worst wheel (V)', left + 90, 11);
    }

    function renderAll() {
      renderSelect();
      renderPoints();
      renderSections();
      state.planDirty = true;
      replan();
      if (ctx.pathShown) ctx.pathShown(doc());
    }

    // -- headings and colors --

    function plannedHeadingAt(j) {
      // the nearest keyframe at or before it: where the robot faces there until told otherwise
      const d = doc();
      for (let i = j; i >= 0; --i) if (d.waypoints[i].headingDeg !== null) return d.waypoints[i].headingDeg;
      return 0;
    }

    function sectionColor(k) {
      return `var(--${SECTION_COLORS[k % SECTION_COLORS.length]})`;
    }

    function clampField(v) {
      return Math.max(-kFieldHalfIn, Math.min(kFieldHalfIn, v));
    }

    const snap = (v) => Math.round(v / kSnapIn) * kSnapIn;

    // -- the field --

    const kHandlePx = 22;

    function hit(px, py) {
      const d = doc();
      const r = ctx.renderer;
      for (let j = d.waypoints.length - 1; j >= 0; --j) {
        const w = d.waypoints[j];
        if (w.headingDeg === null) continue;
        const [x, y] = r.toPx(w.xIn, w.yIn);
        const a = w.headingDeg * Math.PI / 180;
        if (Math.hypot(px - (x + Math.sin(a) * kHandlePx), py - (y - Math.cos(a) * kHandlePx)) <= 10) return { kind: 'heading', j };
      }
      for (let j = d.waypoints.length - 1; j >= 0; --j) {
        const [x, y] = r.toPx(d.waypoints[j].xIn, d.waypoints[j].yIn);
        if (Math.hypot(px - x, py - y) <= 8) return { kind: 'point', j };
      }
      return null;
    }

    function nearPath(px, py) {
      const plan = state.plan;
      if (!plan || !plan.ok) return false;
      return plan.trajectory.samples.some((s) => {
        const [x, y] = ctx.renderer.toPx(s.xIn, s.yIn);
        return Math.hypot(px - x, py - y) <= 6;
      });
    }

    function pointerDown(px, py, event) {
      const d = doc();
      const h = hit(px, py);
      if (event.button === 2 && h && h.kind === 'point') {
        removeWaypoint(d, h.j);
        state.selected = -1;
        changed();
        return true;
      }
      if (h) {
        state.drag = h;
        state.selected = h.j;
        renderPoints();
        return true;
      }
      const p = ctx.renderer.toField(px, py);
      const point = { xIn: clampField(snap(p.xIn)), yIn: clampField(snap(p.yIn)), headingDeg: null };
      const index = nearPath(px, py) ? insertionIndex(d, p.xIn, p.yIn) : d.waypoints.length;
      insertWaypoint(d, index, point);
      state.selected = index;
      state.drag = { kind: 'point', j: index };
      changed();
      return true;
    }

    function pointerMove(px, py, event) {
      if (!state.drag) {
        const h = hit(px, py);
        return h ? (h.kind === 'heading' ? 'alias' : 'grab') : 'copy';
      }
      const w = doc().waypoints[state.drag.j];
      if (!w) return '';
      const p = ctx.renderer.toField(px, py);
      if (state.drag.kind === 'point') {
        w.xIn = clampField(snap(p.xIn));
        w.yIn = clampField(snap(p.yIn));
      } else {
        let heading = Math.atan2(p.xIn - w.xIn, p.yIn - w.yIn) * 180 / Math.PI;
        heading = event.shiftKey ? Math.round(heading / 15) * 15 : Math.round(heading);
        w.headingDeg = (heading + 360) % 360;
      }
      // the list catches up when the drag ends; the plan every frame
      changed({ list: false });
      return 'grabbing';
    }

    function pointerUp() {
      if (!state.drag) return;
      state.drag = null;
      renderAll();
    }

    function deleteSelected() {
      if (state.selected < 0) return false;
      removeWaypoint(doc(), state.selected);
      state.selected = -1;
      changed();
      return true;
    }

    /** What render.js draws over the field while the tab is open. */
    function editorView() {
      replan();
      const w = doc().waypoints[state.selected];
      return {
        doc: doc(), plan: state.plan, selected: state.selected, handlePx: kHandlePx, sectionOf: (j) => sectionOf(doc(), j),
        hits: state.fieldCheck.hits,
        // a point being dragged: render.js dims the rest to show the field under it
        dragging: !!state.drag,
        // the selected point's footprint, to see the aligner there
        selectedPose: w ? { xIn: w.xIn, yIn: w.yIn, headingDeg: headingAtPoint(state.selected) } : null,
      };
    }

    // -- the buttons --

    $('path-select').addEventListener('change', (event) => {
      state.current = Number(event.target.value);
      state.selected = -1;
      changed();
    });
    $('path-name').addEventListener('change', (event) => {
      doc().name = event.target.value.trim() || 'path';
      changed();
    });
    $('path-new-btn').addEventListener('click', () => {
      state.paths.push(emptyDoc(`path ${state.paths.length + 1}`));
      state.current = state.paths.length - 1;
      state.selected = -1;
      changed();
    });
    $('path-delete-btn').addEventListener('click', () => {
      state.paths.splice(state.current, 1);
      if (state.paths.length === 0) state.paths.push(emptyDoc('path 1'));
      state.current = Math.min(state.current, state.paths.length - 1);
      state.selected = -1;
      changed();
    });
    $('path-reverse-btn').addEventListener('click', () => {
      reverse(doc());
      state.selected = -1;
      changed();
    });
    $('path-rotate-btn').addEventListener('click', () => {
      rotate180(doc());
      changed();
    });
    $('path-mirror-btn').addEventListener('click', () => {
      mirrorDiagonal(doc());
      changed();
    });
    for (const [, key, id] of ROBOT_FIELDS) {
      if ($(id)) $(id).addEventListener('change', (event) => setRobot(key, Number(event.target.value)));
    }
    $('path-run-btn').addEventListener('click', () => {
      const plan = replan();
      if (!plan || !plan.ok) return;
      const d = clone(doc());
      normalizeHolds(d);
      const first = d.waypoints[0];
      const tank = isTank();
      const last = plan.trajectory.samples[plan.trajectory.samples.length - 1];
      const end = d.waypoints[d.waypoints.length - 1];
      // the page drives the routine's steps (routineSteps()) as autons.cpp would: its legs planned
      // and followed with the same models, as the robot plans with its TUNE.CFG's
      ctx.runPath({
        name: `Path: ${d.name}`,
        start: { xIn: first.xIn, yIn: first.yIn, headingDeg: first.headingDeg },
        world: { drive: tank ? 'tank' : 'holonomic' },
        plannedS: plan.trajectory.durationS() + loopDrivingS(d, plan),
        end: { xIn: last.xIn, yIn: last.yIn, headingDeg: Number.isFinite(end.turnToDeg) ? end.turnToDeg : last.headingDeg },
        models: models(),
        legs: plan.legs.map((leg) => leg.sections),
        steps: routineSteps(d, plan.legs),
      });
    });
    ctx.segmented($('path-models-seg'), (value) => {
      state.modelsSource = value;
      if (value === 'tune' && !ctx.tuneModels()) {
        logStatus('No TUNE.CFG with axis models is open: open one below. Planning with the Robot tab\'s models.', true);
      }
      if (value === 'log' && !loggedModels()) {
        logStatus('No log with the robot\'s axis models is open: open an SL*.CSV below. Planning with the Robot tab\'s models.',
          true);
      }
      changed();
    });
    $('path-log-files').addEventListener('change', (event) => {
      openLogs([...event.target.files]);
      event.target.value = '';
    });
    $('path-log-btn').addEventListener('click', () => $('path-log-files').click());
    const logDrop = $('path-log-drop');
    logDrop.addEventListener('dragover', (event) => {
      event.preventDefault();
      logDrop.classList.add('over');
    });
    logDrop.addEventListener('dragleave', () => logDrop.classList.remove('over'));
    logDrop.addEventListener('drop', (event) => {
      event.preventDefault();
      logDrop.classList.remove('over');
      openLogs([...event.dataTransfer.files]);
    });
    $('path-copy-btn').addEventListener('click', async () => {
      const text = $('path-code').textContent;
      try {
        await navigator.clipboard.writeText(text);
        flash('Copied. Paste it into src/robot/autons.cpp, and add the routine to registerAutons().');
      } catch (error) {
        // no clipboard (a file:// page in some browsers): select it for Ctrl+C instead
        const range = document.createRange();
        range.selectNodeContents($('path-code'));
        const selection = window.getSelection();
        selection.removeAllRanges();
        selection.addRange(range);
        flash('Selected: press Ctrl+C (⌘C) to copy.');
      }
    });
    $('path-paste-btn').addEventListener('click', () => {
      $('path-paste').hidden = false;
      $('path-paste-row').hidden = false;
      $('path-paste').focus();
    });
    $('path-paste-cancel').addEventListener('click', () => {
      $('path-paste').hidden = true;
      $('path-paste-row').hidden = true;
    });
    $('path-read-btn').addEventListener('click', () => {
      const parsed = parseCppAll($('path-paste').value);
      if (!parsed.ok) {
        flash(`Couldn't read it: ${parsed.error}.`, true);
        return;
      }
      state.current = state.paths.length;
      state.paths.push(...parsed.docs);
      state.selected = -1;
      $('path-paste').value = '';
      $('path-paste').hidden = true;
      $('path-paste-row').hidden = true;
      const [first] = parsed.docs;
      flash(parsed.docs.length === 1
        ? `Read "${first.name}": ${first.waypoints.length} points in ${first.sections.length} section(s)` +
          (parsed.warning ? `, but ${parsed.warning}.` : '.')
        : `Read ${parsed.docs.length} paths: ${parsed.docs.map((d) => `"${d.name}"`).join(', ')}. Pick one above.`,
        !!parsed.warning);
      changed();
    });

    let flashTimer = null;
    function flash(text, warn = false) {
      const box = $('path-code-status');
      box.hidden = false;
      box.className = warn ? 'result warn' : 'result';
      box.textContent = text;
      clearTimeout(flashTimer);
      flashTimer = setTimeout(() => { box.hidden = true; }, 6000);
    }

    loadRobot();
    load();
    renderAll();

    return {
      setActive(active) {
        state.active = active;
        if (active) {
          state.planDirty = true;
          renderAll();
        }
      },
      isActive: () => state.active,
      modelsChanged() {
        state.planDirty = true;
      },
      useLogs,
      /** How the last run ended, under the Run button. */
      showRunResult(text) {
        const box = $('path-run-result');
        box.hidden = false;
        box.textContent = text;
      },
      editorView,
      pointerDown,
      pointerMove,
      pointerUp,
      deleteSelected,
    };
  }

  return {
    SECTION_COLORS,
    FROM_ROBOT_IN,
    ACTIONS,
    DIRECTIONS,
    LIFT_GOALS,
    isHold,
    autoClawWithoutOpenClaw,
    normalizeHolds,
    legsOf,
    planLegs,
    routineSteps,
    grabLiftsOf,
    loopsOf,
    validLoops,
    loopDrivingS,
    loopProblems,
    emptyDoc,
    fromSections,
    toSections,
    sectionOf,
    insertWaypoint,
    addWaypoint,
    removeWaypoint,
    splitAt,
    mergeSections,
    reverse,
    rotate180,
    mirrorDiagonal,
    fieldCheckText,
    insertionIndex,
    setAction,
    actionsOf,
    actionLabels,
    identifier,
    routineName,
    toCpp,
    parseCpp,
    parseCppAll,
    loggedPlanModels,
    planFor,
    build,
  };
});
