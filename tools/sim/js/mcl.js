/*
 * SapphireLib simulator: mcl.js
 *
 * The robot's localization math, ported line for line so the simulator runs
 * exactly what the robot runs:
 *
 *   the random numbers     include/sapphirelib/util/random.hpp
 *   lookup tables          include/sapphirelib/util/lookup_table.hpp
 *   the field map          src/sapphirelib/localization/field_map.cpp
 *   the sensor model       src/sapphirelib/localization/sensor_model.cpp
 *   the particle filter    src/sapphirelib/localization/particle_filter.cpp
 *   odometry's math        src/sapphirelib/odom/odometry_math.cpp
 *   angle wrapping         src/sapphirelib/util/angle.cpp, sensors/imu_scale_math.cpp
 *
 * Each port keeps the C++'s order of operations, so the same seed and inputs
 * give the same particles (only libm's exp, log, sin and cos may differ in
 * their last bit). That includes the C++'s speedups: predict() draws its noise
 * from the ziggurat (Rng.fastGaussian()), and weigh() casts with a
 * ParallelRayCaster and scores with a ReadingScorer's lookup table.
 * test/mcl.test.js holds it to the golden values in
 * tests/util/random_test.cpp and tests/localization/*_test.cpp. Change one
 * side, change the other.
 *
 * On top of the ports, for the visualizer only: every particle carries the
 * score its last weigh() gave it, and whether recovery just scattered it.
 * Neither changes a single number the filter produces.
 *
 * Plain script: window.SIM.mcl in a browser, require('./mcl.js') in Node.
 *
 * Team 96671H: Hitmen
 */
(function (factory) {
  if (typeof module === 'object' && module.exports) {
    module.exports = factory();
  } else {
    const root = typeof self !== 'undefined' ? self : this;
    root.SIM = root.SIM || {};
    root.SIM.mcl = factory();
  }
})(function () {
  'use strict';

  const kPi = 3.14159265358979323846;
  const kDegToRad = kPi / 180.0;
  const kInvSqrtTwoPi = 0.39894228040143267794;
  const kMmPerIn = 25.4;
  const kVrcFieldSizeIn = 140.5;

  // --- Angles (angle.cpp, imu_scale_math.cpp) ---------------------------------

  /** C's fmod: the result takes the sign of the dividend, like JavaScript's %. */
  function wrapDegrees180(degrees) {
    let wrapped = degrees % 360.0;
    if (wrapped <= -180.0) wrapped += 360.0;
    if (wrapped > 180.0) wrapped -= 360.0;
    return wrapped;
  }

  function wrapDegrees360(degrees) {
    let wrapped = degrees % 360.0;
    if (wrapped < 0.0) wrapped += 360.0;
    return wrapped;
  }

  // --- Random numbers (util/random.hpp) ---------------------------------------

  // the ziggurat behind fastGaussian(): ZigguratTables
  const kZigTailStart = 3.442619855899;
  const kZigLayerArea = 9.91256303526217e-3;
  const kZigScale = 16777216.0;
  let ziggurat = null;

  /** ZigguratTables: built once, on the first call. */
  function zigguratTables() {
    if (ziggurat) return ziggurat;
    const k = new Uint32Array(128);
    const w = new Float64Array(128);
    const f = new Float64Array(128);
    let outer = kZigTailStart;
    let previous = outer;
    const q = kZigLayerArea / Math.exp(-0.5 * outer * outer);
    // static_cast<std::uint32_t> truncates
    k[0] = Math.trunc((outer / q) * kZigScale);
    k[1] = 0;
    w[0] = q / kZigScale;
    w[127] = outer / kZigScale;
    f[0] = 1.0;
    f[127] = Math.exp(-0.5 * outer * outer);
    for (let i = 126; i >= 1; --i) {
      outer = Math.sqrt(-2.0 * Math.log(kZigLayerArea / outer + Math.exp(-0.5 * outer * outer)));
      k[i + 1] = Math.trunc((outer / previous) * kZigScale);
      previous = outer;
      f[i] = Math.exp(-0.5 * outer * outer);
      w[i] = outer / kZigScale;
    }
    ziggurat = { k, w, f };
    return ziggurat;
  }

  /** xoshiro128**, seeded through splitmix32. All arithmetic is uint32. */
  class Rng {
    constructor(seed = 1) {
      this.state = new Uint32Array(4);
      this.reseed(seed);
    }

    reseed(seed) {
      let z = seed >>> 0;
      for (let i = 0; i < 4; ++i) {
        z = (z + 0x9e3779b9) >>> 0;
        let mixed = z;
        mixed = Math.imul(mixed ^ (mixed >>> 16), 0x85ebca6b) >>> 0;
        mixed = Math.imul(mixed ^ (mixed >>> 13), 0xc2b2ae35) >>> 0;
        this.state[i] = (mixed ^ (mixed >>> 16)) >>> 0;
      }
    }

    next() {
      const s = this.state;
      const result = Math.imul(rotl(Math.imul(s[1], 5) >>> 0, 7), 9) >>> 0;
      const t = (s[1] << 9) >>> 0;
      s[2] ^= s[0];
      s[3] ^= s[1];
      s[1] ^= s[2];
      s[0] ^= s[3];
      s[2] ^= t;
      s[3] = rotl(s[3], 11);
      return result;
    }

    uniform() {
      return this.next() * (1.0 / 4294967296.0);
    }

    gaussian() {
      let u = 0;
      let v = 0;
      let s = 0;
      do {
        u = 2.0 * this.uniform() - 1.0;
        v = 2.0 * this.uniform() - 1.0;
        s = u * u + v * v;
      } while (s >= 1.0 || s === 0.0);
      return u * Math.sqrt((-2.0 * Math.log(s)) / s);
    }

    /** The ziggurat: gaussian()'s distribution, a different sequence, no log() or sqrt() 99% of the time. */
    fastGaussian() {
      const z = zigguratTables();
      for (;;) {
        // independent bits for the layer (7), the sign (1) and the position across it (24)
        const bits = this.next();
        const layer = bits & 127;
        const negative = (bits & 128) !== 0;
        const across = bits >>> 8;
        let x = across * z.w[layer];
        if (across < z.k[layer]) return negative ? -x : x;
        if (layer === 0) {
          let tailX = 0.0;
          let tailY = 0.0;
          do {
            tailX = -Math.log(1.0 - this.uniform()) / kZigTailStart;
            tailY = -Math.log(1.0 - this.uniform());
          } while (tailY + tailY < tailX * tailX);
          x = kZigTailStart + tailX;
          return negative ? -x : x;
        }
        if (z.f[layer] + this.uniform() * (z.f[layer - 1] - z.f[layer]) < Math.exp(-0.5 * x * x)) {
          return negative ? -x : x;
        }
      }
    }
  }

  // --- Lookup tables (util/lookup_table.hpp) -----------------------------------

  /** A function sampled at even steps, read back along a straight line between samples. */
  class LookupTable {
    constructor(minX, maxX, stepsPerUnit, fn) {
      this.minX = minX;
      this.maxX = maxX;
      this.stepsPerUnit = stepsPerUnit;
      this.steps = Math.trunc((maxX - minX) * stepsPerUnit);
      this.values = new Float64Array(this.steps + 1);
      for (let i = 0; i <= this.steps; ++i) this.values[i] = fn(minX + i / stepsPerUnit);
    }

    at(x) {
      const position = (x - this.minX) * this.stepsPerUnit;
      if (!(position > 0.0)) return this.values[0];
      if (position >= this.steps) return this.values[this.steps];
      const i = Math.trunc(position);
      const fraction = position - i;
      return this.values[i] + fraction * (this.values[i + 1] - this.values[i]);
    }
  }

  function rotl(x, k) {
    return ((x << k) | (x >>> (32 - k))) >>> 0;
  }

  // --- The field map (field_map.cpp) ------------------------------------------

  const kParallelEpsilon = 1e-12;

  class FieldMap {
    constructor(minXIn, minYIn, maxXIn, maxYIn) {
      this.minXIn = minXIn;
      this.minYIn = minYIn;
      this.maxXIn = maxXIn;
      this.maxYIn = maxYIn;
      this.segments = [
        { x1In: minXIn, y1In: minYIn, x2In: maxXIn, y2In: minYIn },
        { x1In: maxXIn, y1In: minYIn, x2In: maxXIn, y2In: maxYIn },
        { x1In: maxXIn, y1In: maxYIn, x2In: minXIn, y2In: maxYIn },
        { x1In: minXIn, y1In: maxYIn, x2In: minXIn, y2In: minYIn },
      ];
      this.blindStretches = [];
    }

    static centered(sizeIn = kVrcFieldSizeIn) {
      const half = sizeIn / 2.0;
      return new FieldMap(-half, -half, half, half);
    }

    clone() {
      const copy = new FieldMap(this.minXIn, this.minYIn, this.maxXIn, this.maxYIn);
      copy.segments = this.segments.map((s) => Object.assign({}, s));
      copy.blindStretches = this.blindStretches.map((s) => Object.assign({}, s));
      return copy;
    }

    addSegment(segment) {
      this.segments.push(Object.assign({}, segment));
    }

    addBox(minXIn, minYIn, maxXIn, maxYIn) {
      this.segments.push({ x1In: minXIn, y1In: minYIn, x2In: maxXIn, y2In: minYIn });
      this.segments.push({ x1In: maxXIn, y1In: minYIn, x2In: maxXIn, y2In: maxYIn });
      this.segments.push({ x1In: maxXIn, y1In: maxYIn, x2In: minXIn, y2In: maxYIn });
      this.segments.push({ x1In: minXIn, y1In: maxYIn, x2In: minXIn, y2In: minYIn });
    }

    castRayIn(xIn, yIn, dirX, dirY) {
      let nearest = Infinity;
      const segments = this.segments;
      for (let i = 0; i < segments.length; ++i) {
        const s = segments[i];
        const ex = s.x2In - s.x1In;
        const ey = s.y2In - s.y1In;
        const denom = dirX * ey - dirY * ex;
        if (Math.abs(denom) < kParallelEpsilon) continue;
        const wx = s.x1In - xIn;
        const wy = s.y1In - yIn;
        const t = (wx * ey - wy * ex) / denom;
        const u = (wx * dirY - wy * dirX) / denom;
        if (t >= 0.0 && u >= 0.0 && u <= 1.0 && t < nearest) nearest = t;
      }
      return nearest;
    }

    /** field_map.cpp's addBlindStretch(): a stretch of wall readings aren't trusted on (a Toggle). */
    addBlindStretch(stretch) {
      this.blindStretches.push(Object.assign({}, stretch));
    }

    /**
     * field_map.cpp's landsOnBlindStretch(): the center ray meets the walls within the cone's
     * half-width at that range of a blind stretch
     */
    landsOnBlindStretch(xIn, yIn, dirX, dirY, halfAngleDeg) {
      if (this.blindStretches.length === 0) return false;
      const { wall, distanceIn: wallIn } = this.wallHit(xIn, yIn, dirX, dirY);
      if (wall < 0) return false;
      const hitX = xIn + wallIn * dirX;
      const hitY = yIn + wallIn * dirY;
      const reachIn = halfAngleDeg > 0 ? wallIn * Math.tan(Math.min(halfAngleDeg, 80) * kDegToRad) : 0;
      for (const s of this.blindStretches) {
        const ex = s.x2In - s.x1In;
        const ey = s.y2In - s.y1In;
        const lengthSquared = ex * ex + ey * ey;
        const t = lengthSquared > 0 ? Math.min(1, Math.max(0, ((hitX - s.x1In) * ex + (hitY - s.y1In) * ey) / lengthSquared)) : 0;
        if (Math.hypot(hitX - (s.x1In + t * ex), hitY - (s.y1In + t * ey)) <= reachIn) return true;
      }
      return false;
    }

    /**
     * field_map.cpp's wallHit(): which wall a ray meets first, nothing added counted: { wall,
     * distanceIn }, wall 0 near, 1 right, 2 far, 3 left, -1 none
     */
    wallHit(xIn, yIn, dirX, dirY) {
      let nearest = Infinity;
      let wall = -1;
      for (let i = 0; i < 4; ++i) {
        const s = this.segments[i];
        const ex = s.x2In - s.x1In;
        const ey = s.y2In - s.y1In;
        const denom = dirX * ey - dirY * ex;
        if (Math.abs(denom) < kParallelEpsilon) continue;
        const wx = s.x1In - xIn;
        const wy = s.y1In - yIn;
        const t = (wx * ey - wy * ex) / denom;
        const u = (wx * dirY - wy * dirX) / denom;
        if (t >= 0.0 && u >= 0.0 && u <= 1.0 && t < nearest) {
          nearest = t;
          wall = i;
        }
      }
      return { wall, distanceIn: nearest };
    }

    castRayAtHeadingIn(xIn, yIn, headingDeg) {
      const headingRad = headingDeg * kDegToRad;
      return this.castRayIn(xIn, yIn, Math.sin(headingRad), Math.cos(headingRad));
    }

    contains(xIn, yIn) {
      return xIn >= this.minXIn && xIn <= this.maxXIn && yIn >= this.minYIn && yIn <= this.maxYIn;
    }
  }

  /** castRayIn() for many rays pointing one way: no division per ray, two multiplies for the walls. */
  class ParallelRayCaster {
    constructor() {
      this.edges = [];
      this.perimeterEdges = 0;
      this.dirX = 0;
      this.dirY = 0;
    }

    aim(map, dirX, dirY) {
      this.dirX = dirX;
      this.dirY = dirY;
      this.minXIn = map.minXIn;
      this.minYIn = map.minYIn;
      this.maxXIn = map.maxXIn;
      this.maxYIn = map.maxYIn;
      const reachesX = Math.abs(dirX * (this.maxYIn - this.minYIn)) >= kParallelEpsilon;
      const reachesY = Math.abs(dirY * (this.maxXIn - this.minXIn)) >= kParallelEpsilon;
      this.wallXIn = dirX > 0.0 ? this.maxXIn : this.minXIn;
      this.wallYIn = dirY > 0.0 ? this.maxYIn : this.minYIn;
      this.inverseDirX = reachesX ? 1.0 / dirX : 0.0;
      this.inverseDirY = reachesY ? 1.0 / dirY : 0.0;
      this.edges.length = 0;
      this.perimeterEdges = 0;
      const segments = map.segments;
      for (let i = 0; i < segments.length; ++i) {
        const s = segments[i];
        const ex = s.x2In - s.x1In;
        const ey = s.y2In - s.y1In;
        const denom = dirX * ey - dirY * ex;
        if (Math.abs(denom) < kParallelEpsilon) continue;
        this.edges.push({ ex, ey, inverseDenominator: 1.0 / denom, crossT: s.x1In * ey - s.y1In * ex,
          crossU: s.x1In * dirY - s.y1In * dirX });
        if (i < 4) ++this.perimeterEdges;
      }
    }

    castIn(xIn, yIn) {
      let nearest = Infinity;
      let first = 0;
      if (xIn >= this.minXIn && xIn <= this.maxXIn && yIn >= this.minYIn && yIn <= this.maxYIn) {
        if (this.inverseDirX !== 0.0) nearest = (this.wallXIn - xIn) * this.inverseDirX;
        if (this.inverseDirY !== 0.0) nearest = Math.min(nearest, (this.wallYIn - yIn) * this.inverseDirY);
        first = this.perimeterEdges;
      }
      const startCrossDir = xIn * this.dirY - yIn * this.dirX;
      const edges = this.edges;
      for (let i = first; i < edges.length; ++i) {
        const e = edges[i];
        const t = (e.crossT - (xIn * e.ey - yIn * e.ex)) * e.inverseDenominator;
        const u = (e.crossU - startCrossDir) * e.inverseDenominator;
        if (t >= 0.0 && u >= 0.0 && u <= 1.0 && t < nearest) nearest = t;
      }
      return nearest;
    }
  }

  // --- The sensor model (sensor_model.cpp) ------------------------------------

  const kNoObjectMm = 9999;
  const kMinRangeMm = 20;
  const kConfidenceMinMm = 200;

  /**
   * BeamModel defaults. coneHalfAngleDeg is the robot's beam cone (FieldMap::castBeamIn()), carried
   * so a config round-trips, but not modeled here yet: this port reads along the center ray alone.
   */
  function beamModel(overrides = {}) {
    return Object.assign(
      { maxRangeIn: 78.0, minSigmaIn: 0.6, sigmaFraction: 0.05, outlierProbability: 0.1, coneHalfAngleDeg: 3.0 },
      overrides,
    );
  }

  function mount(forwardIn = 0, rightIn = 0, facingDeg = 0) {
    return { forwardIn, rightIn, facingDeg };
  }

  function reading(distanceIn = 0, valid = false, extraSigmaIn = 0) {
    return { distanceIn, valid, extraSigmaIn };
  }

  function sensorRay(robotXIn, robotYIn, headingDeg, m) {
    const headingRad = headingDeg * kDegToRad;
    const sinHeading = Math.sin(headingRad);
    const cosHeading = Math.cos(headingRad);
    const facingRad = (headingDeg + m.facingDeg) * kDegToRad;
    return {
      xIn: robotXIn + m.forwardIn * sinHeading + m.rightIn * cosHeading,
      yIn: robotYIn + m.forwardIn * cosHeading - m.rightIn * sinHeading,
      dirX: Math.sin(facingRad),
      dirY: Math.cos(facingRad),
    };
  }

  function readingSigmaIn(beam, r) {
    const sensorSigma = Math.max(beam.minSigmaIn, beam.sigmaFraction * r.distanceIn);
    return Math.hypot(sensorSigma, r.extraSigmaIn);
  }

  function readingLogLikelihood(measuredIn, expectedIn, sigmaIn, beam) {
    const z = (measuredIn - expectedIn) / sigmaIn;
    const hit = (Math.exp(-0.5 * z * z) * kInvSqrtTwoPi) / sigmaIn;
    const density = (1.0 - beam.outlierProbability) * hit + beam.outlierProbability / beam.maxRangeIn;
    return Math.log(density);
  }

  // softplus(x) = log(1 + e^x) from -16 to 16, 64 samples to the unit: built by the first ReadingScorer
  let softplus = null;

  function softplusTable() {
    if (!softplus) softplus = new LookupTable(-16.0, 16.0, 64, (x) => Math.log1p(Math.exp(x)));
    return softplus;
  }

  /** readingLogLikelihood() for one reading against many expected distances, by lookup table; within 1e-5. */
  class ReadingScorer {
    constructor(measuredIn = 0, sigmaIn = Infinity, beam = null) {
      this.measuredIn = measuredIn;
      this.invSigma = beam ? 1.0 / sigmaIn : 0.0;
      this.logFloor = 0.0;
      this.logPeak = 0.0;
      this.noOutliers = true;
      this.softplus = null;
      if (!beam) return; // like the C++ default: everything scores 0
      this.softplus = softplusTable();
      const peak = ((1.0 - beam.outlierProbability) * kInvSqrtTwoPi) / sigmaIn;
      const floor = beam.outlierProbability / beam.maxRangeIn;
      this.noOutliers = !(floor > 0.0);
      this.logFloor = this.noOutliers ? 0.0 : Math.log(floor);
      this.logPeak = this.noOutliers ? Math.log(peak) : Math.log(peak) - this.logFloor;
    }

    logLikelihood(expectedIn) {
      const z = (this.measuredIn - expectedIn) * this.invSigma;
      const x = this.logPeak - 0.5 * z * z;
      if (this.noOutliers) return x;
      if (!(x > this.softplus.minX)) return this.logFloor;
      if (x >= this.softplus.maxX) return this.logFloor + x;
      return this.logFloor + this.softplus.at(x);
    }
  }

  function distanceReadingFromMm(millimeters, confidence, minConfidence, beam) {
    const r = reading();
    if (millimeters < kMinRangeMm || millimeters >= kNoObjectMm) return r;
    if (millimeters > kConfidenceMinMm && confidence < minConfidence) return r;
    r.distanceIn = millimeters / kMmPerIn;
    r.valid = r.distanceIn <= beam.maxRangeIn;
    return r;
  }

  /**
   * sensor_model.cpp's objectSizeAccepted(): whether a reading is off something big enough to be a
   * wall (pros::Distance::get_object_size() at least minObjectSize). A size the sensor couldn't
   * give (-1, or past 400) passes; minObjectSize 0 accepts everything.
   */
  function objectSizeAccepted(objectSize, minObjectSize) {
    if (!(objectSize >= 0) || objectSize > 400) return true;
    return objectSize >= minObjectSize;
  }

  function compensateLatency(r, closingSpeedInPerS, latencyS) {
    if (!r.valid) return r;
    const out = Object.assign({}, r);
    const shiftIn = closingSpeedInPerS * latencyS;
    out.distanceIn -= shiftIn;
    out.extraSigmaIn = Math.hypot(out.extraSigmaIn, 0.5 * shiftIn);
    if (out.distanceIn <= 0.0) out.valid = false;
    return out;
  }

  // headingBlurIn()'s cap on tan(incidence): 3 is 72 degrees off square
  const kMaxBlurTangent = 3.0;

  /**
   * wall_reset.cpp's headingBlurIn(): how far a heading error moves a reading off a perimeter wall,
   * as one standard deviation in inches. A beam meeting a wall at incidence a reads d / cos(a) for a
   * perpendicular distance d, so a heading off by e moves the reading by about range * tan(a) * e:
   * nothing square on, as much as the range at 45 degrees. e is the heading's own uncertainty and
   * the turn rate times the reading's timing jitter. 0 for a beam that meets no wall.
   */
  function headingBlurIn(map, xIn, yIn, beamHeadingDeg, mount, rangeIn, headingSigmaDeg, turnRateDegPerS, jitterMs) {
    const ray = sensorRay(xIn, yIn, beamHeadingDeg, mount);
    const hit = map.wallHit(ray.xIn, ray.yIn, ray.dirX, ray.dirY);
    if (hit.wall < 0) return 0.0;
    const across = hit.wall === 1 || hit.wall === 3 ? Math.abs(ray.dirX) : Math.abs(ray.dirY);
    const tangent = across > 1e-9 ? Math.min(Math.sqrt(Math.max(0.0, 1.0 - across * across)) / across, kMaxBlurTangent)
      : kMaxBlurTangent;
    const headingRad = Math.max(headingSigmaDeg, 0.0) * kDegToRad;
    const turnRad = Math.abs(turnRateDegPerS) * kDegToRad * Math.max(jitterMs, 0.0) / 1000.0;
    return rangeIn * tangent * Math.hypot(headingRad, turnRad);
  }

  // --- Distance resets (wall_reset.cpp) ---------------------------------------

  /** WallResetConfig's defaults. */
  function wallResetConfig(overrides = {}) {
    return Object.assign({ maxAngleDeg: 30.0, cornerMarginIn: 0.0, maxJumpIn: 0.0 }, overrides);
  }

  /**
   * wallFix(): the robot's x or y from one reading against the perimeter walls.
   * { ok, axis: 'x' | 'y' | null, valueIn, shiftIn, why }.
   */
  function wallFix(map, xIn, yIn, headingDeg, m, readingIn, config = wallResetConfig()) {
    const skipped = (why) => ({ ok: false, axis: null, valueIn: 0, shiftIn: 0, why });
    if (!Number.isFinite(readingIn) || readingIn < 0.0) return skipped('no reading');
    const ray = sensorRay(xIn, yIn, headingDeg, m);
    if (!map.contains(ray.xIn, ray.yIn)) return skipped('sensor outside the field');
    const toWall = (p, dir, lo, hi) => (dir > 1e-9 ? (hi - p) / dir : dir < -1e-9 ? (lo - p) / dir : Infinity);
    const toXWallIn = toWall(ray.xIn, ray.dirX, map.minXIn, map.maxXIn);
    const toYWallIn = toWall(ray.yIn, ray.dirY, map.minYIn, map.maxYIn);
    const xWall = toXWallIn < toYWallIn;
    const t = xWall ? toXWallIn : toYWallIn;
    if (!Number.isFinite(t)) return skipped('no wall ahead');
    const across = Math.abs(xWall ? ray.dirX : ray.dirY);
    if (across < Math.cos(config.maxAngleDeg * kDegToRad)) return skipped('too steep');
    const along = xWall ? ray.yIn + t * ray.dirY : ray.xIn + t * ray.dirX;
    const lo = xWall ? map.minYIn : map.minXIn;
    const hi = xWall ? map.maxYIn : map.maxXIn;
    if (along < lo + config.cornerMarginIn || along > hi - config.cornerMarginIn) return skipped('near a corner');
    const dir = xWall ? ray.dirX : ray.dirY;
    const wall = xWall ? (dir > 0.0 ? map.maxXIn : map.minXIn) : (dir > 0.0 ? map.maxYIn : map.minYIn);
    const shiftIn = wall - readingIn * dir - (xWall ? ray.xIn : ray.yIn);
    if (config.maxJumpIn > 0.0 && Math.abs(shiftIn) > config.maxJumpIn) return skipped('too far from odometry');
    return { ok: true, axis: xWall ? 'x' : 'y', valueIn: (xWall ? xIn : yIn) + shiftIn, shiftIn, why: '' };
  }

  // --- The particle filter (particle_filter.cpp) ------------------------------

  const kOutsideLogPenalty = -30.0;

  // sensor resetting (particle_filter.cpp): how closely an axis's fixes must agree, in inches, and
  // how many sigmas off the map a reading may be and still say the estimate hasn't lost the robot.
  // Tighter than LocalizerConfig::agreementSigmas' 3: a reading's noise is 5% of its range, so at 3
  // sigmas a 60in reading still agrees with an estimate 9in off
  const kSensorFixAgreeIn = 3.0;
  const kSensorResetAgreeSigmas = 1.5;

  // e^x for recovery's fit, which only takes x <= 0: below -32 a particle counts as 0
  let fitExp = null;

  function fitExpTable() {
    if (!fitExp) fitExp = new LookupTable(-32.0, 0.0, 64, (x) => Math.exp(x));
    return fitExp;
  }

  /** ParticleFilterConfig defaults; nested objects merge. */
  function filterConfig(overrides = {}) {
    const config = {
      particleCount: 300,
      motionNoise: { baseIn: 0.02, perInch: 0.05, perDegreeIn: 0.005 },
      beam: beamModel(),
      resampleThreshold: 0.5,
      recovery: { enabled: true, slowRate: 0.01, fastRate: 0.2, triggerRatio: 0.8, radiusIn: 18.0, maxFraction: 0.1,
        fromSensors: false, sensorMaxAngleDeg: 30.0, sensorMinSigmaIn: 1.0 },
      wheelScale: { spread: 0.0, jitterPerIn: 0.0 },
      seed: 1,
    };
    for (const key of Object.keys(overrides)) {
      const value = overrides[key];
      if (value && typeof value === 'object' && !Array.isArray(value)) {
        config[key] = Object.assign({}, config[key], value);
      } else {
        config[key] = value;
      }
    }
    return config;
  }

  class ParticleFilter {
    constructor(map, sensors, config = {}) {
      this.map = map;
      this.sensors = sensors.map((s) => Object.assign({}, s));
      this.config = filterConfig(config);
      this.config.particleCount = Math.max(1, this.config.particleCount | 0);
      this.rng = new Rng(this.config.seed);
      const count = this.config.particleCount;
      this.particles = [];
      for (let i = 0; i < count; ++i) this.particles.push(this.makeParticle(0, 0, 1.0 / count));
      this.resampled = [];
      for (let i = 0; i < count; ++i) this.resampled.push(this.makeParticle(0, 0, 0));
      // each weight as a log, kept between updates; unused while uniformWeights
      this.logWeights = new Float64Array(count);
      this.uniformWeights = true;
      this.logLikelihoods = new Float64Array(count);
      this.rays = this.sensors.map(() => ({ xIn: 0, yIn: 0, dirX: 0, dirY: 0 }));
      this.casters = this.sensors.map(() => new ParallelRayCaster());
      this.scorers = this.sensors.map(() => new ReadingScorer());
      this.usedSensors = [];
      this.slowAverage = 0;
      this.fastAverage = 0;
      this.averagesPrimed = false;
      this.lastRecovered = 0;
    }

    makeParticle(xIn, yIn, weight) {
      // score: how well the last weigh() explained this particle's readings,
      // relative to the best (1). For drawing only
      return { xIn, yIn, weight, scale: 1, score: 1, recovered: false };
    }

    reset(xIn, yIn, spreadIn) {
      const weight = 1.0 / this.particles.length;
      const scaleSpread = this.config.wheelScale.spread;
      for (const p of this.particles) {
        p.xIn = xIn + spreadIn * this.rng.gaussian();
        p.yIn = yIn + spreadIn * this.rng.gaussian();
        p.scale = scaleSpread > 0.0 ? 1.0 + scaleSpread * this.rng.gaussian() : 1.0;
        p.weight = weight;
        p.score = 1;
        p.recovered = false;
      }
      this.uniformWeights = true;
      this.averagesPrimed = false;
      this.lastRecovered = 0;
    }

    resetUniform() {
      const weight = 1.0 / this.particles.length;
      const width = this.map.maxXIn - this.map.minXIn;
      const height = this.map.maxYIn - this.map.minYIn;
      const scaleSpread = this.config.wheelScale.spread;
      for (const p of this.particles) {
        p.xIn = this.map.minXIn + this.rng.uniform() * width;
        p.yIn = this.map.minYIn + this.rng.uniform() * height;
        p.scale = scaleSpread > 0.0 ? 1.0 + scaleSpread * this.rng.gaussian() : 1.0;
        p.weight = weight;
        p.score = 1;
        p.recovered = false;
      }
      this.uniformWeights = true;
      this.averagesPrimed = false;
      this.lastRecovered = 0;
    }

    predict(dxIn, dyIn, turnedDeg) {
      const noise = this.config.motionNoise;
      const travelIn = Math.hypot(dxIn, dyIn);
      const sigmaIn = noise.baseIn + noise.perInch * travelIn + noise.perDegreeIn * Math.abs(turnedDeg);
      const jitter = this.config.wheelScale.jitterPerIn * travelIn;
      for (const p of this.particles) {
        p.xIn += p.scale * dxIn + sigmaIn * this.rng.fastGaussian();
        p.yIn += p.scale * dyIn + sigmaIn * this.rng.fastGaussian();
        if (jitter > 0.0) p.scale += jitter * this.rng.fastGaussian();
      }
    }

    weigh(headingDeg, readings) {
      // sensor resetting's: what the next resample's fresh particles are placed from
      this.lastHeadingDeg = headingDeg;
      this.lastReadings = readings;
      const sensorCount = Math.min(readings.length, this.sensors.length);
      const beam = this.config.beam;
      const used = this.usedSensors;
      used.length = 0;
      let logPerfectFit = 0.0;
      for (let s = 0; s < sensorCount; ++s) {
        if (!readings[s].valid) continue;
        this.rays[s] = sensorRay(0.0, 0.0, headingDeg, this.sensors[s]);
        this.casters[s].aim(this.map, this.rays[s].dirX, this.rays[s].dirY);
        this.scorers[s] = new ReadingScorer(readings[s].distanceIn, readingSigmaIn(beam, readings[s]), beam);
        logPerfectFit += this.scorers[s].logLikelihood(readings[s].distanceIn);
        used.push(s);
      }
      const validCount = used.length;
      if (validCount === 0) return false;

      const particles = this.particles;
      const map = this.map;
      const uniformLogWeight = -Math.log(particles.length);
      let maxLogWeight = -Infinity;
      let maxLogLikelihood = -Infinity;
      for (let i = 0; i < particles.length; ++i) {
        const p = particles[i];
        let logLikelihood = map.contains(p.xIn, p.yIn) ? 0.0 : kOutsideLogPenalty;
        for (let k = 0; k < validCount; ++k) {
          const s = used[k];
          const ray = this.rays[s];
          logLikelihood += this.scorers[s].logLikelihood(this.casters[s].castIn(p.xIn + ray.xIn, p.yIn + ray.yIn));
        }
        this.logLikelihoods[i] = logLikelihood;
        this.logWeights[i] = (this.uniformWeights ? uniformLogWeight : this.logWeights[i]) + logLikelihood;
        maxLogWeight = Math.max(maxLogWeight, this.logWeights[i]);
        maxLogLikelihood = Math.max(maxLogLikelihood, logLikelihood);
      }

      const fitExpLookup = fitExpTable();
      const inverseValid = 1.0 / validCount;
      let sum = 0.0;
      let average = 0.0;
      for (let i = 0; i < particles.length; ++i) {
        particles[i].weight = Math.exp(this.logWeights[i] - maxLogWeight);
        sum += particles[i].weight;
        const fit = (this.logLikelihoods[i] - logPerfectFit) * inverseValid;
        if (fit > fitExpLookup.minX) average += fitExpLookup.at(fit);
      }
      average /= particles.length;

      const inverseSum = 1.0 / sum;
      const logSum = Math.log(sum);
      for (let i = 0; i < particles.length; ++i) {
        particles[i].weight *= inverseSum;
        this.logWeights[i] = this.logWeights[i] - maxLogWeight - logSum;
      }
      this.uniformWeights = false;

      // visualizer only: each particle's fit against the best
      for (let i = 0; i < particles.length; ++i) {
        particles[i].score = Math.exp(this.logLikelihoods[i] - maxLogLikelihood);
        particles[i].recovered = false;
      }
      this.latestFit = average;

      if (!this.averagesPrimed) {
        this.slowAverage = average;
        this.fastAverage = average;
        this.averagesPrimed = true;
      } else {
        this.slowAverage += this.config.recovery.slowRate * (average - this.slowAverage);
        this.fastAverage += this.config.recovery.fastRate * (average - this.fastAverage);
      }
      return true;
    }

    recoveryFraction() {
      const recovery = this.config.recovery;
      if (!recovery.enabled || !this.averagesPrimed || !(this.slowAverage > 0.0) || !(recovery.triggerRatio > 0.0)) {
        return 0.0;
      }
      const ratio = this.fastAverage / this.slowAverage;
      return Math.min(Math.max(1.0 - ratio / recovery.triggerRatio, 0.0), recovery.maxFraction);
    }

    /** RecoveryFit: the last weigh()'s fit, and recovery's fast and slow averages of it. */
    recoveryFit() {
      return { latest: this.latestFit || 0, fast: this.fastAverage, slow: this.slowAverage };
    }

    effectiveParticles() {
      let sumSquares = 0.0;
      for (const p of this.particles) sumSquares += p.weight * p.weight;
      return 1.0 / sumSquares;
    }

    resampleIfNeeded() {
      const particles = this.particles;
      const count = particles.length;
      let sumSquares = 0.0;
      for (const p of particles) sumSquares += p.weight * p.weight;
      const effective = 1.0 / sumSquares;

      const fraction = this.recoveryFraction();
      // static_cast<std::size_t> truncates toward zero
      const recovered = Math.floor(fraction * count);
      if (effective >= this.config.resampleThreshold * count && recovered === 0) {
        this.lastRecovered = 0;
        return false;
      }

      const kept = count - recovered;
      const out = this.resampled;
      if (kept > 0) {
        const step = 1.0 / kept;
        const start = this.rng.uniform() * step;
        let cumulative = particles[0].weight;
        let source = 0;
        for (let j = 0; j < kept; ++j) {
          const target = start + j * step;
          while (target > cumulative && source + 1 < count) {
            ++source;
            cumulative += particles[source].weight;
          }
          copyParticle(out[j], particles[source]);
        }
      }

      if (recovered > 0) {
        const center = this.estimate();
        const radius = this.config.recovery.radiusIn;
        const wholeField = !(radius > 0.0);
        const map = this.map;
        const minX = wholeField ? map.minXIn : Math.max(map.minXIn, center.xIn - radius);
        const maxX = wholeField ? map.maxXIn : Math.min(map.maxXIn, center.xIn + radius);
        const minY = wholeField ? map.minYIn : Math.max(map.minYIn, center.yIn - radius);
        const maxY = wholeField ? map.maxYIn : Math.min(map.maxYIn, center.yIn + radius);
        // sensor resetting: placed where the readings put the robot, along each axis one fixes
        const fix = this.config.recovery.fromSensors ? this.sensorFix(center) : null;
        for (let j = kept; j < count; ++j) {
          out[j].xIn = minX + this.rng.uniform() * (maxX - minX);
          out[j].yIn = minY + this.rng.uniform() * (maxY - minY);
          if (fix && fix.x) out[j].xIn = fix.x.valueIn + fix.x.sigmaIn * this.rng.gaussian();
          if (fix && fix.y) out[j].yIn = fix.y.valueIn + fix.y.sigmaIn * this.rng.gaussian();
          out[j].scale = center.wheelScale;
          out[j].score = 0;
          out[j].recovered = true;
        }
      }

      const weight = 1.0 / count;
      for (const p of out) p.weight = weight;
      this.resampled = particles;
      this.particles = out;
      this.uniformWeights = true;
      this.lastRecovered = recovered;
      return true;
    }

    /**
     * Sensor resetting (particle_filter.cpp's sensorFix()): where the last weigh()'s readings put
     * the robot, from near `center`: each reading that meets a perimeter wall within
     * recovery.sensorMaxAngleDeg of square fixes x or y (wallFix()), the fixes along an axis
     * averaged by their noise. Only once the estimate has lost the robot (at most one reading within
     * kSensorResetAgreeSigmas of what the map says from `center`): a reading off something the map
     * doesn't have (another robot, an element) also drops the fit, but the others still agree, and
     * it would fix the robot in the wrong place. An axis whose fixes disagree by more than
     * kSensorFixAgreeIn, or land further than recovery.radiusIn from `center`, isn't fixed.
     * { x, y }, each { valueIn, sigmaIn } (at least sensorMinSigmaIn) or null.
     */
    sensorFix(center) {
      const fixes = { x: [], y: [] };
      const readings = this.lastReadings || [];
      const beam = this.config.beam;
      let agreeing = 0;
      for (let s = 0; s < Math.min(readings.length, this.sensors.length); ++s) {
        const r = readings[s];
        if (!r.valid) continue;
        const ray = sensorRay(center.xIn, center.yIn, this.lastHeadingDeg, this.sensors[s]);
        const expectedIn = this.map.castRayIn(ray.xIn, ray.yIn, ray.dirX, ray.dirY);
        if (Math.abs(r.distanceIn - expectedIn) <= kSensorResetAgreeSigmas * readingSigmaIn(beam, r)) ++agreeing;
      }
      if (agreeing > 1) return { x: null, y: null };
      for (let s = 0; s < Math.min(readings.length, this.sensors.length); ++s) {
        const r = readings[s];
        if (!r.valid) continue;
        const f = wallFix(this.map, center.xIn, center.yIn, this.lastHeadingDeg, this.sensors[s], r.distanceIn,
          wallResetConfig({ maxAngleDeg: this.config.recovery.sensorMaxAngleDeg }));
        if (!f.ok) continue;
        const sigma = readingSigmaIn(this.config.beam, r);
        fixes[f.axis].push({ valueIn: f.valueIn, weight: 1.0 / (sigma * sigma) });
      }
      const recovery = this.config.recovery;
      const axis = (list, centerIn) => {
        if (list.length === 0) return null;
        let lo = Infinity;
        let hi = -Infinity;
        let value = 0.0;
        let weight = 0.0;
        for (const f of list) {
          lo = Math.min(lo, f.valueIn);
          hi = Math.max(hi, f.valueIn);
          value += f.weight * f.valueIn;
          weight += f.weight;
        }
        value /= weight;
        if (hi - lo > kSensorFixAgreeIn) return null;
        if (recovery.radiusIn > 0.0 && Math.abs(value - centerIn) > recovery.radiusIn) return null;
        return { valueIn: value, sigmaIn: Math.max(recovery.sensorMinSigmaIn, 1.0 / Math.sqrt(weight)) };
      };
      return { x: axis(fixes.x, center.xIn), y: axis(fixes.y, center.yIn) };
    }

    estimate() {
      const out = {
        xIn: 0, yIn: 0, varianceXIn2: 0, varianceYIn2: 0, covarianceXYIn2: 0, spreadIn: 0,
        effectiveParticles: 0, wheelScale: 0,
      };
      let sumSquares = 0.0;
      for (const p of this.particles) {
        out.xIn += p.weight * p.xIn;
        out.yIn += p.weight * p.yIn;
        out.wheelScale += p.weight * p.scale;
        sumSquares += p.weight * p.weight;
      }
      for (const p of this.particles) {
        const dx = p.xIn - out.xIn;
        const dy = p.yIn - out.yIn;
        out.varianceXIn2 += p.weight * dx * dx;
        out.varianceYIn2 += p.weight * dy * dy;
        out.covarianceXYIn2 += p.weight * dx * dy;
      }
      out.spreadIn = Math.sqrt(out.varianceXIn2 + out.varianceYIn2);
      out.effectiveParticles = sumSquares > 0.0 ? 1.0 / sumSquares : 0.0;
      return out;
    }

    checkSensors(xIn, yIn, headingDeg, readings, agreementSigmas) {
      const checks = [];
      let agreeing = 0;
      const sensorCount = Math.min(readings.length, this.sensors.length);
      for (let s = 0; s < sensorCount; ++s) {
        const check = { used: readings[s].valid, measuredIn: 0, expectedIn: 0, sigmaIn: 0,
          residualSigmas: 0, agrees: false, measuresX: false, measuresY: false };
        if (check.used) {
          const ray = sensorRay(xIn, yIn, headingDeg, this.sensors[s]);
          check.measuredIn = readings[s].distanceIn;
          check.expectedIn = this.map.castRayIn(ray.xIn, ray.yIn, ray.dirX, ray.dirY);
          check.sigmaIn = readingSigmaIn(this.config.beam, readings[s]);
          check.residualSigmas = (check.measuredIn - check.expectedIn) / check.sigmaIn;
          check.agrees = Math.abs(check.residualSigmas) <= agreementSigmas;
          if (check.agrees) ++agreeing;
          // which way it pins the robot down (particle_filter.cpp's SensorCheck::measuresX)
          const hit = this.map.wallHit(ray.xIn, ray.yIn, ray.dirX, ray.dirY);
          if (check.expectedIn < hit.distanceIn || hit.wall < 0) {
            check.measuresX = Math.abs(ray.dirX) >= Math.abs(ray.dirY);
            check.measuresY = !check.measuresX;
          } else {
            check.measuresX = hit.wall === 1 || hit.wall === 3;
            check.measuresY = hit.wall === 0 || hit.wall === 2;
          }
        }
        checks.push(check);
      }
      return { agreeing, checks };
    }
  }

  /** sampleParticles(): out.length picks, evenly spaced along the cumulative weights. */
  function sampleParticles(particles, count) {
    const out = [];
    if (!particles.length || count <= 0) return out;
    let total = 0.0;
    for (const p of particles) total += p.weight;
    const step = total / count;
    let cumulative = particles[0].weight;
    let source = 0;
    for (let j = 0; j < count; ++j) {
      const target = (j + 0.5) * step;
      while (target > cumulative && source + 1 < particles.length) {
        ++source;
        cumulative += particles[source].weight;
      }
      out.push(particles[source]);
    }
    return out;
  }

  function copyParticle(to, from) {
    to.xIn = from.xIn;
    to.yIn = from.yIn;
    to.weight = from.weight;
    to.scale = from.scale;
    to.score = from.score;
    to.recovered = from.recovered;
  }

  // --- Odometry's math (odometry_math.cpp) ------------------------------------

  function computeOdometryDelta(lastHeadingDeg, headingDeg, verticalDeltaIn, horizontalDeltaIn,
    verticalOffsetIn, horizontalOffsetIn) {
    const dThetaDeg = wrapDegrees180(headingDeg - lastHeadingDeg);
    const dThetaRad = dThetaDeg * kDegToRad;
    const localForwardIn = verticalDeltaIn - verticalOffsetIn * dThetaRad;
    const localLateralIn = horizontalDeltaIn - horizontalOffsetIn * dThetaRad;
    const avgHeadingRad = (lastHeadingDeg + dThetaDeg / 2.0) * kDegToRad;
    const cosHeading = Math.cos(avgHeadingRad);
    const sinHeading = Math.sin(avgHeadingRad);
    return {
      dxIn: localForwardIn * sinHeading + localLateralIn * cosHeading,
      dyIn: localForwardIn * cosHeading - localLateralIn * sinHeading,
    };
  }

  function correctionStep(remainingXIn, remainingYIn, maxStepIn) {
    const remainingIn = Math.hypot(remainingXIn, remainingYIn);
    if (remainingIn <= maxStepIn) return { dxIn: remainingXIn, dyIn: remainingYIn };
    const scale = maxStepIn / remainingIn;
    return { dxIn: remainingXIn * scale, dyIn: remainingYIn * scale };
  }

  function velocityFromDelta(delta, dHeadingDeg, dtS) {
    if (!(dtS > 0.0)) return { xInPerS: 0, yInPerS: 0, headingDegPerS: 0 };
    return { xInPerS: delta.dxIn / dtS, yInPerS: delta.dyIn / dtS, headingDegPerS: dHeadingDeg / dtS };
  }

  return {
    kPi,
    kDegToRad,
    kVrcFieldSizeIn,
    wrapDegrees180,
    wrapDegrees360,
    Rng,
    zigguratTables,
    LookupTable,
    FieldMap,
    ParallelRayCaster,
    beamModel,
    mount,
    reading,
    sensorRay,
    readingSigmaIn,
    readingLogLikelihood,
    ReadingScorer,
    distanceReadingFromMm,
    objectSizeAccepted,
    compensateLatency,
    headingBlurIn,
    wallResetConfig,
    wallFix,
    filterConfig,
    ParticleFilter,
    sampleParticles,
    computeOdometryDelta,
    correctionStep,
    velocityFromDelta,
  };
});
