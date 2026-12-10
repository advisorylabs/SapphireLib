/*
 * SapphireLib simulator: field.js
 *
 * The VEX V5 Robotics Competition field for Override (2026-27), to scale, so
 * routines can be planned on it: the tile seams, the tape lines and zones,
 * the nine Goals, the four Loaders and four Toggles, and where the Cups and
 * Pins start a Head-to-Head match. And what the Paths tab checks with it:
 * whether the robot's footprint hits a Goal, a Loader or a wall anywhere
 * along a plan, and where a routine starts (which alliance's side of the
 * Autonomous Line, which Quadrant).
 *
 * Every number is from the game manual's Appendix A drawings (v2.1: Field
 * Element Locations, Tape Line Specifications, Scoring Object Locations and
 * Goal Specifications), moved into odom::Pose's frame: origin in the middle,
 * +x right, +y downfield (away from the audience), headings clockwise from
 * +y. Seen the way the manual draws it, from the audience: red's Alliance
 * Station along the left wall, blue's along the right. The Goals and the
 * objects sit on tile corners, so they're measured from the middle; the
 * Loaders and the objects along the walls are measured from the walls, so
 * they follow the field size given.
 *
 * Plain script: window.SIM.field in a browser, require('./field.js') in Node.
 *
 * Team 96671H: Hitmen
 */
(function (factory) {
  if (typeof module === 'object' && module.exports) {
    module.exports = factory();
  } else {
    const root = typeof self !== 'undefined' ? self : this;
    root.SIM = root.SIM || {};
    root.SIM.field = factory();
  }
})(function () {
  'use strict';

  const kDegToRad = Math.PI / 180;

  // Tile seam to tile seam. The manual's seams are 23.11, 46.66, 70.20, 93.75 and 117.30 in from
  // the left wall of a 140.41 in field: the edge tiles lose a little under the walls.
  const kTilePitchIn = 23.545;
  const T = kTilePitchIn;
  // How far the tiles' puzzle teeth reach either side of a seam (the load zone tape sits past them).
  const kTeethIn = 0.45;
  // White and alliance tape. The Autonomous Line is two of them with a 1 in gap, 2.50 in across,
  // and the Midfield's outer edge is 34.05 in along: both say 3/4 in tape.
  const kTapeIn = 0.75;
  const kAutoLineGapIn = 1.0;

  // Goals: a chamfered square 5.61 in across the flats, 3.22 in to a corner (Goal Specifications).
  const kGoalAcrossIn = 5.61;
  const kGoalCornerIn = 3.22;
  // Loaders reach 3.74 in in from the wall and are 4.02 in wide, centered 11.44 in from the end walls.
  const kLoaderDepthIn = 3.74;
  const kLoaderWidthIn = 4.02;
  const kLoaderFromEndWallIn = 11.44;
  // Toggles: a bar 25.99 in long on top of the middle of each wall.
  const kToggleLengthIn = 25.99;

  // Cups 3.15 in across, Pins 1.6 in across and 6.5 in long (Appendix A).
  const kCupIn = 3.15;
  const kPinIn = 1.6;
  const kPinLengthIn = 6.5;
  // The groups along the walls: a Pin between two Cups, 3.16 in apart, 1.58 in off the wall.
  const kWallGroupSpacingIn = 3.16;
  const kWallGroupFromWallIn = 1.58;
  // The four crosses on the Autonomous Line: Pins lying with their inner ends 1.6 in from the Cup's
  // middle.
  const kCrossInnerIn = 1.6;

  /** The goal's outline, corners in order around it. */
  function goalOutline(xIn, yIn) {
    const h = kGoalAcrossIn / 2;
    const c = Math.sqrt(kGoalCornerIn * kGoalCornerIn - h * h);
    return [[h, c], [c, h], [-c, h], [-h, c], [-h, -c], [-c, -h], [c, -h], [h, -c]]
      .map(([x, y]) => [xIn + x, yIn + y]);
  }

  function boxOutline(minXIn, minYIn, maxXIn, maxYIn) {
    return [[minXIn, minYIn], [maxXIn, minYIn], [maxXIn, maxYIn], [minXIn, maxYIn]];
  }

  /**
   * Which of the four triangular Quadrants a point is in: the two diagonals split the field, and
   * each Quadrant is named for its wall. Red owns left and bottom, blue top and right.
   */
  function quadrantOf(xIn, yIn) {
    if (Math.abs(xIn) >= Math.abs(yIn)) return xIn < 0 ? 'left' : 'right';
    return yIn < 0 ? 'bottom' : 'top';
  }

  /** Whose side of the Autonomous Line (the diagonal from the far left corner to the near right one). */
  function sideOf(xIn, yIn) {
    return xIn + yIn < 0 ? 'red' : 'blue';
  }

  /**
   * The whole field for a wall-to-wall size (140.5 in, the simulator's, by default):
   * { sizeIn, halfIn, tilePitchIn, seams, tape, zones, goals, loaders, toggles, objects }. Tape is
   * { color, widthIn, points, closed } center lines; zones are { name, alliance, outline } (the
   * Load Zones and the Midfield); goals and loaders carry their outline; objects are { kind: 'cup' |
   * 'pin' | 'lyingPin', color, xIn, yIn } with a lying Pin's headingDeg pointing at its colored end.
   */
  function override(sizeIn = 140.5) {
    const half = sizeIn / 2;
    const seams = [-2, -1, 0, 1, 2].map((k) => k * T);

    // -- tape --
    const tape = [];
    const white = (points, closed = false) => tape.push({ color: 'white', widthIn: kTapeIn, points, closed });
    // the Midfield: a square standing on a corner, its tape centered on the four tile corners
    white([[-T, 0], [0, T], [T, 0], [0, -T]], true);
    // each Load Zone's tape: its outside edge on the middle of the corner tile, then along the seam
    // just past the teeth
    const zoneEdge = 2.5 * T;
    const zoneSeam = 2 * T - kTeethIn - kTapeIn;
    const zones = [];
    for (const [alliance, sx] of [['red', -1], ['blue', 1]]) {
      for (const sy of [1, -1]) {
        const x = sx * (zoneEdge + kTapeIn / 2);
        const y = sy * (zoneSeam + kTapeIn / 2);
        tape.push({ color: alliance, widthIn: kTapeIn, points: [[x, sy * half], [x, y], [sx * half, y]], closed: false });
        zones.push({
          name: `${alliance} load zone (${sy > 0 ? 'far' : 'near'})`,
          alliance,
          outline: boxOutline(Math.min(sx * zoneEdge, sx * half), Math.min(sy * zoneSeam, sy * half),
            Math.max(sx * zoneEdge, sx * half), Math.max(sy * zoneSeam, sy * half)),
        });
      }
    }
    zones.push({ name: 'Midfield', alliance: null, outline: [[-T, 0], [0, T], [T, 0], [0, -T]] });
    // the y = x diagonal, one line from each Load Zone to the Midfield
    white([[-zoneEdge, -zoneEdge], [-T / 2, -T / 2]]);
    white([[T / 2, T / 2], [zoneEdge, zoneEdge]]);
    // the Autonomous Line along the other diagonal: two lines, the gap between them on y = -x
    for (const offset of [-1, 1]) {
      const d = (offset * (kAutoLineGapIn + kTapeIn)) / 2;
      const r = Math.SQRT2 * d;
      white([[-zoneEdge, zoneEdge + r], [(r - T) / 2, (r + T) / 2]]);
      white([[(r + T) / 2, (r - T) / 2], [zoneEdge, -zoneEdge + r]]);
    }

    // -- goals: the tall one in the middle, then each Quadrant's pair --
    const goal = (kind, xIn, yIn, heightIn) => ({
      kind, xIn, yIn, heightIn,
      name: kind === 'center' ? 'center goal' : `${kind} goal (${quadrantOf(xIn, yIn)})`,
      outline: goalOutline(xIn, yIn),
    });
    const goals = [
      goal('center', 0, 0, 8.77),
      goal('neutral', -T, 2 * T, 5.77),
      goal('neutral', -2 * T, T, 5.77),
      goal('neutral', 2 * T, -T, 5.77),
      goal('neutral', T, -2 * T, 5.77),
      goal('red', -2 * T, -T, 3.25),
      goal('red', -T, -2 * T, 3.25),
      goal('blue', T, 2 * T, 3.25),
      goal('blue', 2 * T, T, 3.25),
    ];

    // -- loaders: on red's wall and blue's, near each end --
    const loaders = [];
    for (const [alliance, sx] of [['red', -1], ['blue', 1]]) {
      for (const sy of [1, -1]) {
        const yIn = sy * (half - kLoaderFromEndWallIn);
        const inner = sx * (half - kLoaderDepthIn);
        loaders.push({
          alliance, xIn: sx * (half - kLoaderDepthIn / 2), yIn,
          name: `${alliance} loader (${sy > 0 ? 'far' : 'near'})`,
          outline: boxOutline(Math.min(inner, sx * half), yIn - kLoaderWidthIn / 2, Math.max(inner, sx * half), yIn + kLoaderWidthIn / 2),
        });
      }
    }

    // -- toggles: the middle of every wall, each one its Quadrant's --
    const toggles = [[0, half, 0], [0, -half, 0], [-half, 0, 90], [half, 0, 90]].map(([xIn, yIn, angleDeg]) => ({
      xIn, yIn, angleDeg, lengthIn: kToggleLengthIn, quadrant: quadrantOf(xIn, yIn),
    }));

    // -- the Cups and Pins a Head-to-Head match starts with --
    const objects = [];
    const cup = (xIn, yIn) => objects.push({ kind: 'cup', color: null, xIn, yIn });
    const pin = (color, xIn, yIn) => objects.push({ kind: 'pin', color, xIn, yIn });
    // a Pin standing in every neutral Goal
    for (const g of goals) if (g.kind === 'center' || g.kind === 'neutral') pin('yellow', g.xIn, g.yIn);
    // a Cup holding a red or blue Pin at each corner of the Midfield, colored for the side it's on
    for (const [xIn, yIn] of [[-T, 0], [0, -T], [0, T], [T, 0]]) {
      cup(xIn, yIn);
      pin(sideOf(xIn, yIn), xIn, yIn);
    }
    // four crosses on the Autonomous Line: a Cup, and four Pins lying around it, each one's yellow
    // half inward and its alliance half pointing at that alliance's walls
    for (const k of [-2, -1, 1, 2]) {
      const xIn = k * T;
      const yIn = -k * T;
      cup(xIn, yIn);
      for (const [headingDeg, color] of [[0, 'blue'], [90, 'blue'], [180, 'red'], [270, 'red']]) {
        objects.push({ kind: 'lyingPin', color, xIn, yIn, headingDeg, innerIn: kCrossInnerIn });
      }
    }
    // yellow Pins standing on the other diagonal's tile corners
    for (const k of [-2, -1, 1, 2]) pin('yellow', k * T, k * T);
    // along every wall, twice: Cup, yellow Pin, Cup
    const fromWall = half - kWallGroupFromWallIn;
    for (const along of [-T, T]) {
      for (const [ax, ay, nx, ny] of [[1, 0, 0, 1], [1, 0, 0, -1], [0, 1, -1, 0], [0, 1, 1, 0]]) {
        for (const step of [-1, 0, 1]) {
          const xIn = ax * (along + step * kWallGroupSpacingIn) + nx * fromWall;
          const yIn = ay * (along + step * kWallGroupSpacingIn) + ny * fromWall;
          if (step === 0) pin('yellow', xIn, yIn);
          else cup(xIn, yIn);
        }
      }
    }

    return {
      name: 'VEX V5 Override (2026-27)',
      sizeIn, halfIn: half, tilePitchIn: T, seams, tape, zones, goals, loaders, toggles, objects,
      cupIn: kCupIn, pinIn: kPinIn, pinLengthIn: kPinLengthIn,
    };
  }

  /**
   * The Goals and Loaders as boxes, for the simulated world's collisions and the localizer's map
   * (World and FieldMap only know boxes). A Goal's box is its flats, so its chamfers are filled in.
   */
  function obstacleBoxes(field) {
    const box = (name, outline) => ({
      name,
      minXIn: Math.min(...outline.map((p) => p[0])), minYIn: Math.min(...outline.map((p) => p[1])),
      maxXIn: Math.max(...outline.map((p) => p[0])), maxYIn: Math.max(...outline.map((p) => p[1])),
    });
    // what the distance sensors read as their size (world.js's objectSize): a Goal with a Pin in
    // it 32 to 39 (SL000151-153); the center Goal and the Loaders aren't measured (-1)
    const sizeOf = (e) => (e.kind && e.kind !== 'center' ? 35 : -1);
    return [...field.goals, ...field.loaders].map((e) => Object.assign(box(e.name, e.outline), { objectSize: sizeOf(e) }));
  }

  // -- the robot's footprint --

  /** The robot's four corners at a pose: widthIn across, lengthIn front to back, centered on the pose. */
  function footprint(pose, widthIn, lengthIn) {
    const a = pose.headingDeg * kDegToRad;
    const forward = [Math.sin(a), Math.cos(a)];
    const right = [Math.cos(a), -Math.sin(a)];
    return [[1, 1], [1, -1], [-1, -1], [-1, 1]].map(([r, f]) => [
      pose.xIn + (r * widthIn * right[0] + f * lengthIn * forward[0]) / 2,
      pose.yIn + (r * widthIn * right[1] + f * lengthIn * forward[1]) / 2,
    ]);
  }

  /** Whether two convex outlines overlap (separating axes); touching isn't overlapping. */
  function overlaps(a, b) {
    for (const outline of [a, b]) {
      for (let i = 0; i < outline.length; ++i) {
        const p = outline[i];
        const q = outline[(i + 1) % outline.length];
        const nx = q[1] - p[1];
        const ny = p[0] - q[0];
        let aMin = Infinity;
        let aMax = -Infinity;
        let bMin = Infinity;
        let bMax = -Infinity;
        for (const v of a) {
          const d = v[0] * nx + v[1] * ny;
          aMin = Math.min(aMin, d);
          aMax = Math.max(aMax, d);
        }
        for (const v of b) {
          const d = v[0] * nx + v[1] * ny;
          bMin = Math.min(bMin, d);
          bMax = Math.max(bMax, d);
        }
        // a hair of slack, in the axis's units, so a footprint flush against something isn't a hit
        const slack = 1e-6 * Math.hypot(nx, ny);
        if (aMax <= bMin + slack || bMax <= aMin + slack) return false;
      }
    }
    return true;
  }

  // -- the robot's outline, goal aligner and all --

  /**
   * The robot's shape, from a world's settings: robotWidthIn across, robotLengthIn front to back,
   * its front edge robotFrontIn ahead of the tracking center (absent: half the length, centered),
   * and the goal aligner, a notch in the middle of the front edge alignerWidthIn across and
   * alignerDepthIn deep (a semicircle when the depth is half the width; 0 across is none).
   */
  function robotShape(settings) {
    const widthIn = settings.robotWidthIn;
    const lengthIn = settings.robotLengthIn;
    const frontIn = Number.isFinite(settings.robotFrontIn) ? settings.robotFrontIn : lengthIn / 2;
    const alignerWidthIn = Math.max(0, Math.min(settings.alignerWidthIn || 0, widthIn));
    const alignerDepthIn = alignerWidthIn > 0 ? Math.max(0, Math.min(settings.alignerDepthIn || 0, lengthIn)) : 0;
    return { widthIn, lengthIn, frontIn, alignerWidthIn, alignerDepthIn };
  }

  /** A plain box of a shape, for the callers that give a width and a length. */
  function boxShape(widthIn, lengthIn) {
    return { widthIn, lengthIn, frontIn: lengthIn / 2, alignerWidthIn: 0, alignerDepthIn: 0 };
  }

  const kAlignerSteps = 16;

  /**
   * The outline in the robot's own frame, [[rightIn, forwardIn]] from the tracking center, round
   * from the back left corner: up the left side, along the front with the aligner's arc cut into
   * it, and down the right side.
   */
  function robotOutlineLocal(shape) {
    const halfW = shape.widthIn / 2;
    const front = shape.frontIn;
    const back = shape.frontIn - shape.lengthIn;
    const points = [[-halfW, back], [-halfW, front]];
    const a = shape.alignerWidthIn / 2;
    if (a > 0 && shape.alignerDepthIn > 0) {
      for (let k = 0; k <= kAlignerSteps; ++k) {
        const t = Math.PI - (Math.PI * k) / kAlignerSteps;
        points.push([a * Math.cos(t), front - shape.alignerDepthIn * Math.sin(t)]);
      }
    }
    points.push([halfW, front], [halfW, back]);
    return points;
  }

  /** The robot's outline on the field at a pose (robotOutlineLocal(), turned and moved there). */
  function robotOutline(pose, shape) {
    const a = pose.headingDeg * kDegToRad;
    const fx = Math.sin(a);
    const fy = Math.cos(a);
    return robotOutlineLocal(shape).map(([r, f]) => [pose.xIn + r * fy + f * fx, pose.yIn - r * fx + f * fy]);
  }

  // twice the signed area of p, q, r: positive when r is left of p -> q
  const cross3 = (p, q, r) => (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0]);

  // whether two segments cross through each other; touching, or lying along each other, doesn't count
  function segmentsCross(p, q, r, s) {
    const e1 = 1e-6 * Math.hypot(s[0] - r[0], s[1] - r[1]);
    const e2 = 1e-6 * Math.hypot(q[0] - p[0], q[1] - p[1]);
    const d1 = cross3(r, s, p);
    const d2 = cross3(r, s, q);
    const d3 = cross3(p, q, r);
    const d4 = cross3(p, q, s);
    return ((d1 > e1 && d2 < -e1) || (d1 < -e1 && d2 > e1)) && ((d3 > e2 && d4 < -e2) || (d3 < -e2 && d4 > e2));
  }

  function distanceToSegment(x, y, p, q) {
    const ex = q[0] - p[0];
    const ey = q[1] - p[1];
    const lengthSq = ex * ex + ey * ey;
    const t = lengthSq > 0 ? Math.max(0, Math.min(1, ((x - p[0]) * ex + (y - p[1]) * ey) / lengthSq)) : 0;
    return Math.hypot(x - (p[0] + t * ex), y - (p[1] + t * ey));
  }

  // whether a point is inside an outline of any shape, by more than a hair: one on an edge isn't
  function strictlyInside(outline, x, y) {
    let inside = false;
    for (let i = 0, j = outline.length - 1; i < outline.length; j = i++) {
      const p = outline[i];
      const q = outline[j];
      if (distanceToSegment(x, y, q, p) <= 1e-4) return false;
      if ((p[1] > y) !== (q[1] > y) && x < ((q[0] - p[0]) * (y - p[1])) / (q[1] - p[1]) + p[0]) inside = !inside;
    }
    return inside;
  }

  /**
   * Whether two outlines overlap, either of any shape (overlaps() is for convex ones; the aligner's
   * notch isn't): an edge of one crosses an edge of the other, or a corner of one is inside the
   * other. Touching isn't overlapping, so a Goal resting in the aligner is fine.
   */
  function outlinesOverlap(a, b) {
    for (let i = 0; i < a.length; ++i) {
      const p = a[i];
      const q = a[(i + 1) % a.length];
      for (let j = 0; j < b.length; ++j) {
        if (segmentsCross(p, q, b[j], b[(j + 1) % b.length])) return true;
      }
    }
    return a.some(([x, y]) => strictlyInside(b, x, y)) || b.some(([x, y]) => strictlyInside(a, x, y));
  }

  // the middle of an outline's corners, and how far its farthest corner is: a quick rule-out
  function circleAround(outline) {
    const cx = outline.reduce((sum, p) => sum + p[0], 0) / outline.length;
    const cy = outline.reduce((sum, p) => sum + p[1], 0) / outline.length;
    return { cx, cy, r: Math.max(...outline.map(([x, y]) => Math.hypot(x - cx, y - cy))) };
  }

  /**
   * What a robot outline (robotOutline(), or footprint()'s corners) hits: the names of the Goals
   * and Loaders it overlaps, and 'wall' if a corner is past one. A robot flush against a wall, or
   * with a Goal resting in its aligner, is fine.
   */
  function footprintHits(outline, field) {
    const hits = [];
    const limit = field.halfIn + 0.05;
    if (outline.some(([x, y]) => Math.abs(x) > limit || Math.abs(y) > limit)) hits.push('wall');
    const robot = circleAround(outline);
    for (const e of [...field.goals, ...field.loaders]) {
      if (!e.around) e.around = circleAround(e.outline);
      if (Math.hypot(robot.cx - e.around.cx, robot.cy - e.around.cy) >= robot.r + e.around.r) continue;
      if (outlinesOverlap(outline, e.outline)) hits.push(e.name);
    }
    return hits;
  }

  // (shape, field) or the older (widthIn, lengthIn, field): a plain box
  function shapeAndField(args) {
    return typeof args[0] === 'object' ? { shape: args[0], field: args[1] } : { shape: boxShape(args[0], args[1]), field: args[2] };
  }

  /**
   * Everything a plan's footprint runs into: [{ name, tS, pose }], the first moment it hits each
   * one, in the order it gets there. `samples` are trajectory samples ({ tS, xIn, yIn, headingDeg }).
   * planHits(samples, shape, field) with a robotShape(), or planHits(samples, widthIn, lengthIn,
   * field) for a plain box centered on the tracking center.
   */
  function planHits(samples, ...rest) {
    const { shape, field } = shapeAndField(rest);
    const first = new Map();
    for (const s of samples) {
      for (const name of footprintHits(robotOutline(s, shape), field)) {
        if (!first.has(name)) first.set(name, { name, tS: s.tS, pose: { xIn: s.xIn, yIn: s.yIn, headingDeg: s.headingDeg } });
      }
    }
    return [...first.values()].sort((a, b) => a.tS - b.tS);
  }

  /**
   * Where a routine starts, against SG1 (at most 18 × 18, touching the tiles and the perimeter on
   * its alliance's side of the Autonomous Line, clear of the Load Zones, one robot per Quadrant):
   * { side: 'red' | 'blue' | null (across the line), quadrant, touchingWall, loadZone (the name of
   * one it's in, or null), oversize }. Goals and Loaders are planHits()'s, at 0 s. Takes a shape
   * or a width and length, as planHits() does.
   */
  function startCheck(pose, ...rest) {
    const { shape, field } = shapeAndField(rest);
    const corners = robotOutline(pose, shape);
    const sides = new Set(corners.map(([x, y]) => sideOf(x, y)));
    const touchingWall = corners.some(([x, y]) => Math.max(Math.abs(x), Math.abs(y)) >= field.halfIn - 0.5);
    const zone = field.zones.find((z) => z.alliance && outlinesOverlap(corners, z.outline));
    return {
      side: sides.size === 1 ? [...sides][0] : null,
      quadrant: quadrantOf(pose.xIn, pose.yIn),
      touchingWall,
      loadZone: zone ? zone.name : null,
      oversize: shape.widthIn > 18 || shape.lengthIn > 18,
    };
  }

  // -- the goal aligner --

  /**
   * What can sit in the goal aligner: every Goal, and the Cups and standing Pins a match starts
   * with, as { name, xIn, yIn, outline }.
   */
  function seatables(field) {
    const circle = (xIn, yIn, r) => Array.from({ length: 16 }, (_, k) => {
      const t = (2 * Math.PI * k) / 16;
      return [xIn + r * Math.cos(t), yIn + r * Math.sin(t)];
    });
    const out = field.goals.map((g) => ({ name: g.name, xIn: g.xIn, yIn: g.yIn, outline: g.outline }));
    for (const o of field.objects) {
      if (o.kind === 'pin') out.push({ name: `${o.color || ''} Pin`.trim(), xIn: o.xIn, yIn: o.yIn, outline: circle(o.xIn, o.yIn, field.pinIn / 2) });
      if (o.kind === 'cup') out.push({ name: 'Cup', xIn: o.xIn, yIn: o.yIn, outline: circle(o.xIn, o.yIn, field.cupIn / 2) });
    }
    return out;
  }

  /**
   * Where the tracking center goes, facing headingDeg, for `object` (a seatables() entry) to sit in
   * the goal aligner: on the robot's centerline, in as far as it goes, touching. { xIn, yIn,
   * headingDeg, aheadIn } with aheadIn how far ahead of the tracking center the object's middle is.
   * An object wider than the aligner rests on its corners; a narrower one at the back of its arc.
   */
  function seatPose(object, headingDeg, shape) {
    const a = headingDeg * kDegToRad;
    const fx = Math.sin(a);
    const fy = Math.cos(a);
    const at = (s) => ({ xIn: object.xIn - s * fx, yIn: object.yIn - s * fy, headingDeg });
    const hits = (s) => outlinesOverlap(robotOutline(at(s), shape), object.outline);
    // from the object in the robot's middle, overlapping, to well clear ahead of it
    let lo = shape.frontIn - shape.lengthIn / 2;
    let hi = shape.frontIn + circleAround(object.outline).r + 1;
    for (let i = 0; i < 40; ++i) {
      const mid = (lo + hi) / 2;
      if (hits(mid)) lo = mid;
      else hi = mid;
    }
    return Object.assign(at(hi), { aheadIn: hi });
  }

  function inside(outline, xIn, yIn) {
    let sign = 0;
    for (let i = 0; i < outline.length; ++i) {
      const p = outline[i];
      const q = outline[(i + 1) % outline.length];
      const cross = (q[0] - p[0]) * (yIn - p[1]) - (q[1] - p[1]) * (xIn - p[0]);
      if (cross === 0) continue;
      if (sign === 0) sign = Math.sign(cross);
      else if (Math.sign(cross) !== sign) return false;
    }
    return true;
  }

  // -- distance resets against the real field --

  // where a ray from (ox, oy) along (dx, dy) first meets a segment, a circle, or the walls
  function raySegmentIn(ox, oy, dx, dy, ax, ay, bx, by) {
    const ex = bx - ax;
    const ey = by - ay;
    const den = dx * ey - dy * ex;
    if (Math.abs(den) < 1e-12) return Infinity;
    const t = ((ax - ox) * ey - (ay - oy) * ex) / den;
    const u = ((ax - ox) * dy - (ay - oy) * dx) / den;
    return t > 1e-9 && u >= 0 && u <= 1 ? t : Infinity;
  }

  function rayCircleIn(ox, oy, dx, dy, cx, cy, r) {
    const fx = ox - cx;
    const fy = oy - cy;
    const b = fx * dx + fy * dy;
    const disc = b * b - (fx * fx + fy * fy - r * r);
    if (disc < 0) return Infinity;
    const t = -b - Math.sqrt(disc);
    return t > 1e-9 ? t : Infinity;
  }

  // the wall a ray meets: how far, which, and where along it (x on the near and far walls, y on
  // the left and right)
  function rayWall(field, ox, oy, dx, dy) {
    const h = field.halfIn;
    const tx = dx > 1e-9 ? (h - ox) / dx : dx < -1e-9 ? (-h - ox) / dx : Infinity;
    const ty = dy > 1e-9 ? (h - oy) / dy : dy < -1e-9 ? (-h - oy) / dy : Infinity;
    const xWall = tx < ty;
    const t = xWall ? tx : ty;
    return {
      t, xWall,
      name: xWall ? (dx > 0 ? 'right wall' : 'left wall') : (dy > 0 ? 'far wall' : 'near wall'),
      alongIn: xWall ? oy + t * dy : ox + t * dx,
    };
  }

  /**
   * Whether a distance reset (the auton functions' resetFront() and friends) from one sensor at
   * `pose` would read the wall itself, on this field: { ok, axis ('x' | 'y'), wallIn, alongIn,
   * sees, shortIn, why }.
   *
   * wallFix() (wall_reset.cpp) only knows the perimeter. It checks what it can: the beam no more
   * than maxAngleDeg off square, landing cornerMarginIn clear of the corners. This checks those the
   * same way, then what it can't: a V5 Distance Sensor reads the nearest thing anywhere in its
   * beam's cone (BeamModel::coneHalfAngleDeg, 3 degrees either side), so a Goal, a Loader, a Cup
   * or a standing Pin anywhere in the cone reads short of the wall, and a reading a couple of
   * inches short passes maxJumpIn and moves the robot by that much. The Toggles count too: the
   * Triple Pin routine's back sensor read the wall about 3in long off one (SL000040), so a cone
   * reaching any of a Toggle's stretch of wall is skipped. Pins lying down are left out (a sensor
   * mounted higher than one sees over it), and so is anything the map doesn't hold, other robots
   * included.
   *
   * `mount` is { forwardIn, rightIn, facingDeg } (DistanceSensorMount). `options`: maxAngleDeg (30)
   * and cornerMarginIn (0) as in WallResetConfig, coneHalfAngleDeg (3), maxRangeIn (the sensor's
   * 2000mm), toleranceIn (how much short still counts as the wall, 0.25), and objects: the Cups
   * and Pins on the field now (field.objects, the ones the robot has picked up taken out).
   */
  function wallResetCheck(field, pose, mount, options = {}) {
    const o = Object.assign({ maxAngleDeg: 30, cornerMarginIn: 0, coneHalfAngleDeg: 3, maxRangeIn: 2000 / 25.4,
      toleranceIn: 0.25, objects: field.objects }, options);
    const fail = (why, extra = {}) => Object.assign({ ok: false, axis: null, why }, extra);
    const a = pose.headingDeg * kDegToRad;
    const sx = pose.xIn + mount.forwardIn * Math.sin(a) + mount.rightIn * Math.cos(a);
    const sy = pose.yIn + mount.forwardIn * Math.cos(a) - mount.rightIn * Math.sin(a);
    const facing = (pose.headingDeg + mount.facingDeg) * kDegToRad;
    if (Math.abs(sx) >= field.halfIn || Math.abs(sy) >= field.halfIn) return fail('sensor outside the field');
    // the center ray, as wallFix() takes it
    const center = rayWall(field, sx, sy, Math.sin(facing), Math.cos(facing));
    const axis = center.xWall ? 'x' : 'y';
    const across = Math.abs(center.xWall ? Math.sin(facing) : Math.cos(facing));
    const where = { wallIn: center.t, alongIn: center.alongIn, wall: center.name };
    if (across < Math.cos(o.maxAngleDeg * kDegToRad)) return fail('too steep', where);
    if (Math.abs(center.alongIn) > field.halfIn - o.cornerMarginIn) return fail('near a corner', where);
    if (center.t > o.maxRangeIn) return fail('out of range', where);

    const solids = [...field.goals, ...field.loaders].map((e) => ({ name: e.name, outline: e.outline }));
    for (const obj of o.objects) {
      if (obj.kind === 'cup') solids.push({ name: 'cup', circle: [obj.xIn, obj.yIn, field.cupIn / 2] });
      if (obj.kind === 'pin') solids.push({ name: 'pin', circle: [obj.xIn, obj.yIn, field.pinIn / 2] });
    }
    const toggles = field.toggles.map((t) => ({ vertical: t.angleDeg === 90, xIn: t.xIn, yIn: t.yIn, half: t.lengthIn / 2 }));
    let nearest = { t: Infinity, name: '' };
    let onToggle = false;
    const steps = Math.max(1, Math.ceil(o.coneHalfAngleDeg / 0.25));
    for (let k = -steps; k <= steps; ++k) {
      const f = facing + (k / steps) * o.coneHalfAngleDeg * kDegToRad;
      const dx = Math.sin(f);
      const dy = Math.cos(f);
      const wall = rayWall(field, sx, sy, dx, dy);
      let hit = { t: wall.t, name: wall.name };
      for (const s of solids) {
        let t = Infinity;
        if (s.outline) {
          for (let i = 0; i < s.outline.length; ++i) {
            const p = s.outline[i];
            const q = s.outline[(i + 1) % s.outline.length];
            t = Math.min(t, raySegmentIn(sx, sy, dx, dy, p[0], p[1], q[0], q[1]));
          }
        } else {
          t = rayCircleIn(sx, sy, dx, dy, ...s.circle);
        }
        if (t < hit.t) hit = { t, name: s.name };
      }
      if (hit.t < nearest.t) nearest = hit;
      if (hit.t === wall.t) {
        // the wall itself: on a Toggle's stretch of it?
        const px = sx + wall.t * dx;
        const py = sy + wall.t * dy;
        for (const t of toggles) {
          const onWall = t.vertical ? Math.abs(px - t.xIn) < 0.5 : Math.abs(py - t.yIn) < 0.5;
          const along = t.vertical ? Math.abs(py - t.yIn) : Math.abs(px - t.xIn);
          if (onWall && along <= t.half) onToggle = true;
        }
      }
    }
    const shortIn = center.t - nearest.t;
    const extra = Object.assign({ sees: nearest.name, shortIn }, where);
    if (nearest.name !== center.name && shortIn > o.toleranceIn) {
      return fail(`its cone sees the ${nearest.name}, ${shortIn.toFixed(1)}in short of the wall`, extra);
    }
    if (shortIn > o.toleranceIn) return fail(`its cone reads the wall ${shortIn.toFixed(1)}in short at this angle`, extra);
    if (onToggle) return fail('its cone reaches a Toggle', extra);
    return Object.assign({ ok: true, axis, why: '' }, extra);
  }

  /** What's at a point, in a few words, for the field's cursor readout. */
  function describe(field, xIn, yIn) {
    if (Math.abs(xIn) > field.halfIn || Math.abs(yIn) > field.halfIn) return '';
    for (const e of [...field.goals, ...field.loaders]) if (inside(e.outline, xIn, yIn)) return e.name;
    for (const z of field.zones) if (inside(z.outline, xIn, yIn)) return z.name;
    return `${quadrantOf(xIn, yIn)} quadrant, ${sideOf(xIn, yIn)} side`;
  }

  return {
    kTilePitchIn,
    override,
    obstacleBoxes,
    quadrantOf,
    sideOf,
    footprint,
    overlaps,
    robotShape,
    robotOutlineLocal,
    robotOutline,
    outlinesOverlap,
    footprintHits,
    planHits,
    startCheck,
    seatables,
    seatPose,
    wallResetCheck,
    describe,
  };
});
