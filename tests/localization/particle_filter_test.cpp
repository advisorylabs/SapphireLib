// Host-side unit test for sapphirelib::localization::ParticleFilter, no
// PROS/embedded dependencies, so it builds and runs with a normal desktop
// compiler.
//
// Besides the unit checks, it drives a simulated robot around a field on
// odometry with a known bias and checks that the filter holds the true
// position while odometry alone drifts off, shrugs off a blocked sensor, and
// recovers from a bump odometry never saw. testGoldenRun pins one exact
// seeded run: the simulator's JavaScript port (tools/sim/js/mcl.js) is
// checked against the same numbers in tools/sim/test/mcl.test.js. Change one
// side, change the other.
//
// weigh() scores particles with lookup tables (ReadingScorer,
// ParallelRayCaster) instead of readingLogLikelihood() and castRayIn().
// testWeighMatchesTheExactModel keeps the exact version it replaced and checks
// the weights and the recovery fit against it.
//
// Build & run:
//   g++ -std=c++20 -Iinclude tests/localization/particle_filter_test.cpp src/sapphirelib/localization/particle_filter.cpp src/sapphirelib/localization/field_map.cpp src/sapphirelib/localization/sensor_model.cpp src/sapphirelib/localization/wall_reset.cpp -o particle_filter_test && ./particle_filter_test

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <span>
#include <vector>

#include "sapphirelib/localization/particle_filter.hpp"
#include "sapphirelib/util/random.hpp"

using namespace sapphirelib::localization;
using sapphirelib::Rng;

namespace {

constexpr double kPi = 3.14159265358979323846;

void expectNear(double actual, double expected, double tolerance, const char* label) {
    if (!(std::fabs(actual - expected) <= tolerance)) {
        std::printf("FAIL %s: got %.12f, expected %.12f (+-%g)\n", label, actual, expected,
                    tolerance);
        assert(false);
    }
}

void expectBelow(double actual, double limit, const char* label) {
    if (!(actual < limit)) {
        std::printf("FAIL %s: got %.4f, expected below %.4f\n", label, actual, limit);
        assert(false);
    }
}

// four sensors, one per side, 7in out from the tracking center
std::vector<DistanceSensorMount> fourSensors() {
    return {
        {.forwardIn = 7, .rightIn = 0, .facingDeg = 0},
        {.forwardIn = 0, .rightIn = 7, .facingDeg = 90},
        {.forwardIn = -7, .rightIn = 0, .facingDeg = 180},
        {.forwardIn = 0, .rightIn = -7, .facingDeg = 270},
    };
}

// what each sensor reads from a true pose: the map's distance plus Gaussian noise at half the
// sensor's spec, with nothing past maxRange. noise == nullptr for exact readings
std::array<DistanceReading, 4> readingsFrom(const FieldMap& world,
                                            const std::vector<DistanceSensorMount>& mounts,
                                            double xIn, double yIn, double headingDeg,
                                            Rng* noise) {
    std::array<DistanceReading, 4> readings{};
    const BeamModel beam;
    for (std::size_t s = 0; s < mounts.size(); ++s) {
        const SensorRay ray = sensorRay(xIn, yIn, headingDeg, mounts[s]);
        double distance = world.castRayIn(ray.xIn, ray.yIn, ray.dirX, ray.dirY);
        if (noise != nullptr) {
            distance += 0.5 * std::max(0.6, 0.05 * distance) * noise->gaussian();
        }
        readings[s].distanceIn = distance;
        readings[s].valid = distance <= beam.maxRangeIn;
    }
    return readings;
}

double distance(double x1, double y1, double x2, double y2) { return std::hypot(x1 - x2, y1 - y2); }

void testResetScattersAroundThePosition() {
    ParticleFilter filter(FieldMap::centered(), fourSensors(), {.particleCount = 4000});
    filter.reset(10, -5, 2.0);
    const Estimate e = filter.estimate();
    expectNear(e.xIn, 10, 0.1, "reset mean x");
    expectNear(e.yIn, -5, 0.1, "reset mean y");
    expectNear(e.spreadIn, 2.0 * std::sqrt(2.0), 0.1, "reset spread");
    expectNear(e.effectiveParticles, 4000, 1e-6, "equal weights");
}

void testPredictMovesTheCloud() {
    ParticleFilter filter(FieldMap::centered(), fourSensors(), {.particleCount = 4000});
    filter.reset(0, 0, 1.0);
    const Estimate before = filter.estimate();
    filter.predict(5, -3, 0);
    const Estimate after = filter.estimate();
    expectNear(after.xIn - before.xIn, 5, 0.05, "predict x");
    expectNear(after.yIn - before.yIn, -3, 0.05, "predict y");
    // and the noise grows the spread: 0.02 + 3% of 5.83in
    assert(after.spreadIn > before.spreadIn);
}

void testWeighPullsTowardTheTruth() {
    const FieldMap map = FieldMap::centered();
    ParticleFilter filter(map, fourSensors());
    filter.reset(0, 0, 8.0);
    const double trueX = 6;
    const double trueY = -4;
    const double heading = 30;
    const auto readings = readingsFrom(map, fourSensors(), trueX, trueY, heading, nullptr);

    const double startError = distance(filter.estimate().xIn, filter.estimate().yIn, trueX, trueY);
    for (int i = 0; i < 20; ++i) {
        filter.predict(0, 0, 0);
        assert(filter.weigh(heading, readings));
        filter.resampleIfNeeded();
    }
    const Estimate e = filter.estimate();
    const double endError = distance(e.xIn, e.yIn, trueX, trueY);
    assert(endError < startError);
    expectBelow(endError, 0.3, "converged on the truth");
    expectBelow(e.spreadIn, 1.0, "and tightened up");
}

void testNoValidReadingsChangesNothing() {
    ParticleFilter filter(FieldMap::centered(), fourSensors());
    filter.reset(0, 0, 3.0);
    const Estimate before = filter.estimate();
    const std::array<DistanceReading, 4> none{};
    assert(!filter.weigh(0, none));
    const Estimate after = filter.estimate();
    expectNear(after.xIn, before.xIn, 0, "x unchanged");
    expectNear(after.effectiveParticles, before.effectiveParticles, 0, "weights unchanged");
}

void testResamplingFollowsTheWeights() {
    // weigh a wide cloud with one sensor, then resample: the new, equally weighted cloud should
    // describe the same distribution the weights did
    ParticleFilter oneSensor(FieldMap(0, 0, 100, 100), {{.facingDeg = 90}},
                             {.particleCount = 1000,
                              .motionNoise = {.baseIn = 0, .perInch = 0, .perDegreeIn = 0},
                              .beam = {.outlierProbability = 0.0},
                              .resampleThreshold = 1.1,
                              .recovery = {.enabled = false}});
    oneSensor.reset(50, 50, 10.0);
    const DistanceReading reading{.distanceIn = 50, .valid = true};
    oneSensor.weigh(0, std::span(&reading, 1));
    const Estimate before = oneSensor.estimate();
    assert(oneSensor.resampleIfNeeded());
    const Estimate after = oneSensor.estimate();
    // same distribution, drawn again: the mean barely moves and weights are equal again
    expectNear(after.xIn, before.xIn, 0.15, "resampled mean x");
    expectNear(after.effectiveParticles, 1000, 1e-6, "equal weights after resampling");
    expectNear(std::sqrt(after.varianceXIn2), std::sqrt(before.varianceXIn2), 0.1,
               "resampled x spread");
}

void testCheckSensors() {
    const FieldMap map = FieldMap::centered(140);
    ParticleFilter filter(map, fourSensors());
    auto readings = readingsFrom(map, fourSensors(), 0, 0, 0, nullptr);
    readings[0].distanceIn = 20; // something in front of the robot
    readings[3].valid = false;   // and the left sensor saw nothing
    std::array<SensorCheck, 4> checks{};
    const std::size_t agreeing = filter.checkSensors(0, 0, 0, readings, 3.0, checks);
    assert(agreeing == 2);
    assert(checks[0].used && !checks[0].agrees);
    expectNear(checks[0].expectedIn, 63, 1e-9, "front expected");
    assert(checks[1].agrees && checks[2].agrees);
    assert(!checks[3].used);
}

void testSetSensorsMovesTheBeams() {
    const FieldMap map = FieldMap::centered(140);
    ParticleFilter filter(map, fourSensors());
    const auto readings = readingsFrom(map, fourSensors(), 0, 0, 0, nullptr);
    std::array<SensorCheck, 4> before{};
    std::array<SensorCheck, 4> after{};
    filter.checkSensors(0, 0, 0, readings, 3.0, before);

    // the front sensor really sits an inch further out, as a calibration found
    std::vector<DistanceSensorMount> calibrated = fourSensors();
    calibrated[0].forwardIn = 8.0;
    assert(filter.setSensors(calibrated));
    filter.checkSensors(0, 0, 0, readings, 3.0, after);
    expectNear(after[0].expectedIn, before[0].expectedIn - 1.0, 1e-9, "setSensors: front reads 1in less");
    expectNear(after[1].expectedIn, before[1].expectedIn, 0.0, "setSensors: the rest as they were");

    // a different number of sensors changes nothing
    const std::vector<DistanceSensorMount> tooFew(3);
    assert(!filter.setSensors(tooFew));
    expectNear(filter.sensors()[0].forwardIn, 8.0, 0.0, "setSensors: refused");
}

void testClosedLoopBeatsBiasedOdometry() {
    // odometry over-reads distance by 4%, the IMU is 1.5 degrees off, and a slipping wheel creeps
    // the pose 0.3in/s in +x; the sensors are noisy and drop 5% of readings. Drive laps of a 90in
    // square at 30in/s, turning as it goes. Scale and rotation errors mostly cancel over a lap, the
    // creep doesn't
    const FieldMap world = FieldMap::centered();
    const auto mounts = fourSensors();
    ParticleFilter filter(world, mounts, {.seed = 11});
    Rng noise(2024);

    const double corners[4][2] = {{-45, -45}, {45, -45}, {45, 45}, {-45, 45}};
    double x = -45;
    double y = -45;
    double heading = 0;
    double odomX = x;
    double odomY = y;
    filter.reset(x, y, 1.0);

    double worstMclError = 0;
    int corner = 1;
    const double dt = 0.05;
    for (int step = 0; step < 1600; ++step) { // 80s, 5+ laps
        const double tx = corners[corner][0];
        const double ty = corners[corner][1];
        const double toGo = distance(x, y, tx, ty);
        if (toGo < 1.0) {
            corner = (corner + 1) % 4;
            continue;
        }
        const double stepIn = std::min(30 * dt, toGo);
        const double dx = (tx - x) / toGo * stepIn;
        const double dy = (ty - y) / toGo * stepIn;
        const double turned = 45 * dt;
        x += dx;
        y += dy;
        heading += turned;

        // odometry's view of the same step
        const double biasRad = 1.5 * kPi / 180;
        const double odomDx = 1.04 * (dx * std::cos(biasRad) + dy * std::sin(biasRad)) + 0.3 * dt;
        const double odomDy = 1.04 * (-dx * std::sin(biasRad) + dy * std::cos(biasRad));
        odomX += odomDx;
        odomY += odomDy;

        filter.predict(odomDx, odomDy, turned);
        auto readings = readingsFrom(world, mounts, x, y, heading, &noise);
        for (DistanceReading& r : readings) {
            if (noise.uniform() < 0.05) r.valid = false;
        }
        filter.weigh(heading + 1.5, readings);
        const Estimate e = filter.estimate();
        filter.resampleIfNeeded();
        if (step > 20) worstMclError = std::max(worstMclError, distance(e.xIn, e.yIn, x, y));
    }

    const Estimate e = filter.estimate();
    const double odomError = distance(odomX, odomY, x, y);
    const double mclError = distance(e.xIn, e.yIn, x, y);
    std::printf("  closed loop: odometry off by %.1fin, MCL by %.2fin (worst %.2fin)\n", odomError,
                mclError, worstMclError);
    assert(odomError > 20);
    expectBelow(mclError, 1.5, "MCL final error");
    expectBelow(worstMclError, 3.5, "MCL worst error");
}

void testBlockedSensorDoesNotDragTheEstimate() {
    // a robot parks 15in in front of us for 5 seconds: the front sensor reads 15in the whole time
    const FieldMap world = FieldMap::centered();
    const auto mounts = fourSensors();
    ParticleFilter filter(world, mounts, {.seed = 3});
    Rng noise(8);
    filter.reset(10, 20, 1.0);
    for (int step = 0; step < 100; ++step) {
        filter.predict(0, 0, 0);
        auto readings = readingsFrom(world, mounts, 10, 20, 0, &noise);
        readings[0].distanceIn = 15 + 0.3 * noise.gaussian();
        filter.weigh(0, readings);
        filter.resampleIfNeeded();
    }
    const Estimate e = filter.estimate();
    expectBelow(distance(e.xIn, e.yIn, 10, 20), 1.0, "estimate with a blocked sensor");
}

// updates until the estimate is within 1in of where a bump left the robot, 200 if never
int updatesToRecover(bool recovery, std::uint32_t seed) {
    // a hard hit shoves the robot 8in sideways and the tracking wheels miss it
    const FieldMap world = FieldMap::centered();
    const auto mounts = fourSensors();
    ParticleFilter filter(world, mounts, {.recovery = {.enabled = recovery}, .seed = seed});
    Rng noise(seed * 7 + 2);
    filter.reset(0, 0, 1.0);
    for (int step = 0; step < 20; ++step) {
        filter.predict(0, 0, 0);
        filter.weigh(0, readingsFrom(world, mounts, 0, 0, 0, &noise));
        filter.resampleIfNeeded();
    }
    for (int step = 0; step < 200; ++step) {
        filter.predict(0, 0, 0);
        filter.weigh(0, readingsFrom(world, mounts, 8, 0, 0, &noise));
        const Estimate e = filter.estimate();
        filter.resampleIfNeeded();
        if (distance(e.xIn, e.yIn, 8, 0) < 1.0) return step;
    }
    return 200;
}

void testRecoveryAfterABump() {
    // how long recovery takes depends a lot on where the fresh particles happen to land, so judge
    // it by the median over several seeds rather than one draw
    for (const bool recovery : {true, false}) {
        std::vector<int> updates;
        for (std::uint32_t seed = 1; seed <= 15; ++seed) {
            updates.push_back(updatesToRecover(recovery, seed));
        }
        std::sort(updates.begin(), updates.end());
        std::printf("  bump: median %d updates to recover with recovery %s\n", updates[7],
                    recovery ? "on" : "off");
        if (recovery) expectBelow(updates[7], 20, "median updates to recover with recovery on");
    }
}

// weigh() as it was before the lookup tables: castBeamIn() (castRayIn() before the beam's cone)
// and readingLogLikelihood() per particle per sensor, and log(weight). Returns the normalized
// weights, and the fit recovery averages
struct ExactWeigh {
    std::vector<double> weights;
    double fit = 0.0;
};

ExactWeigh exactWeigh(const ParticleFilter& filter, double headingDeg,
                      std::span<const DistanceReading> readings) {
    const BeamModel& beam = filter.config().beam;
    const std::vector<Particle>& particles = filter.particles();
    ExactWeigh out;
    std::vector<double> logWeights(particles.size());
    std::vector<double> logLikelihoods(particles.size());
    double logPerfectFit = 0.0;
    int validCount = 0;
    for (std::size_t s = 0; s < readings.size(); ++s) {
        if (!readings[s].valid) continue;
        const double sigma = readingSigmaIn(beam, readings[s]);
        logPerfectFit +=
            readingLogLikelihood(readings[s].distanceIn, readings[s].distanceIn, sigma, beam);
        ++validCount;
    }
    double maxLogWeight = -std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < particles.size(); ++i) {
        const Particle& p = particles[i];
        double logLikelihood = filter.map().contains(p.xIn, p.yIn) ? 0.0 : -30.0;
        for (std::size_t s = 0; s < readings.size(); ++s) {
            if (!readings[s].valid) continue;
            const SensorRay ray = sensorRay(p.xIn, p.yIn, headingDeg, filter.sensors()[s]);
            const double expected = filter.map().castBeamIn(ray.xIn, ray.yIn, ray.dirX, ray.dirY,
                                                            beam.coneHalfAngleDeg);
            logLikelihood += readingLogLikelihood(readings[s].distanceIn, expected,
                                                  readingSigmaIn(beam, readings[s]), beam);
        }
        logLikelihoods[i] = logLikelihood;
        logWeights[i] = std::log(p.weight) + logLikelihood;
        maxLogWeight = std::max(maxLogWeight, logWeights[i]);
    }
    double sum = 0.0;
    for (const double logWeight : logWeights) {
        out.weights.push_back(std::exp(logWeight - maxLogWeight));
        sum += out.weights.back();
    }
    for (double& w : out.weights) w /= sum;
    for (const double logLikelihood : logLikelihoods) {
        out.fit += std::exp((logLikelihood - logPerfectFit) / validCount);
    }
    out.fit /= static_cast<double>(particles.size());
    return out;
}

void testWeighMatchesTheExactModel() {
    // a map with a box in it, a wide cloud with some particles outside the walls, and two weighs in
    // a row without resampling, so the second starts from the first's weights. The second has a
    // blocked sensor, so the fit drops. A slow average that never moves and a fast one that jumps
    // to each update's fit make the recovery fraction 1 - (second fit / first fit)
    FieldMap map = FieldMap::centered();
    map.addBox(-10, 25, 10, 35);
    ParticleFilter filter(
        map, fourSensors(),
        {.recovery = {.slowRate = 0.0, .fastRate = 1.0, .triggerRatio = 1.0, .maxFraction = 1.0},
         .seed = 21});
    filter.reset(55, 40, 12.0);
    double firstFit = 0.0;
    for (int step = 0; step < 2; ++step) {
        const double heading = 30 + 5 * step;
        auto readings = readingsFrom(map, fourSensors(), 50 + step, 40, heading, nullptr);
        if (step == 1) readings[1].distanceIn *= 0.5;
        const ExactWeigh exact = exactWeigh(filter, heading, readings);
        assert(filter.weigh(heading, readings));
        double worst = 0.0;
        for (std::size_t i = 0; i < exact.weights.size(); ++i) {
            const double w = filter.particles()[i].weight;
            if (exact.weights[i] > 1e-300) {
                worst = std::max(worst, std::fabs(w - exact.weights[i]) / exact.weights[i]);
            }
        }
        std::printf("  weigh %d: weights within %.1e of the exact model, relatively\n", step,
                    worst);
        expectBelow(worst, 1e-4, "weights against the exact model");
        if (step == 0) {
            firstFit = exact.fit;
        } else {
            expectNear(filter.recoveryFraction(), 1.0 - exact.fit / firstFit, 1e-4,
                       "recovery fraction against the exact model");
            assert(filter.recoveryFraction() > 0.1);
        }
    }
}

void testConeTellsTheLoaderFromTheWall() {
    // 96671H's SL000035, driving up to a loader: the front sensor reads the loader's face from
    // 21.6in out, its center ray 3.1in clear of the face. Along the center ray alone, the wall past
    // the loader explains that reading best from 2.7in nearer the wall, which is where the
    // localizer put the robot; with the beam's cone, only where the robot really was explains it
    FieldMap map = FieldMap::centered();
    map.addSegment({-66.51, -60.82, -66.51, -56.80});
    map.addSegment({-70.25, -60.82, -66.51, -60.82});
    map.addSegment({-70.25, -56.80, -66.51, -56.80});
    const std::vector<DistanceSensorMount> front{
        {.forwardIn = 0.59, .rightIn = 3.99, .facingDeg = 0}};
    const double heading = 270;
    const double trueX = -44.27;
    const double trueY = -57.66;
    const SensorRay ray = sensorRay(trueX, trueY, heading, front[0]);
    const DistanceReading reading{
        .distanceIn = map.castBeamIn(ray.xIn, ray.yIn, ray.dirX, ray.dirY, 15), .valid = true};
    // how well one particle at a spot explains the reading, as a fraction of a perfect fit
    const auto fitAt = [&](double x, double y, double coneHalfAngleDeg) {
        ParticleFilterConfig config{.particleCount = 1};
        config.beam.coneHalfAngleDeg = coneHalfAngleDeg;
        ParticleFilter filter(map, front, config);
        filter.reset(x, y, 0.0);
        assert(filter.weigh(heading, std::span(&reading, 1)));
        return filter.recoveryFit().latest;
    };
    expectNear(fitAt(trueX, trueY, 15), 1.0, 1e-3, "where it was, with the cone");
    expectBelow(fitAt(-47.01, -57.16, 15), 0.2, "where the localizer put it, with the cone");
    expectBelow(fitAt(trueX, trueY, 0), 0.2, "where it was, along the center ray alone");
    assert(fitAt(-47.01, -57.16, 0) > 0.5);
}

void testSampleParticlesFollowsTheWeights() {
    // ten particles, one carrying half the weight: half the picks land on it, and the rest are
    // spread evenly over the others in order
    std::vector<Particle> particles;
    for (int i = 0; i < 10; ++i) {
        particles.push_back({.xIn = static_cast<double>(i), .yIn = 0, .weight = 0.5 / 9});
    }
    particles[3].weight = 0.5;
    std::array<Particle, 8> picks{};
    sampleParticles(particles, picks);
    int heavy = 0;
    for (std::size_t j = 0; j < picks.size(); ++j) {
        if (picks[j].xIn == 3.0) ++heavy;
        if (j > 0) assert(picks[j].xIn >= picks[j - 1].xIn);
    }
    assert(heavy == 4);

    // equal weights: evenly spaced through the cloud
    for (Particle& p : particles) p.weight = 0.1;
    std::array<Particle, 5> even{};
    sampleParticles(particles, even);
    for (std::size_t j = 0; j < even.size(); ++j) {
        expectNear(even[j].xIn, 2.0 * static_cast<double>(j), 0, "evenly spaced picks");
    }

    // nothing to pick from leaves the output alone
    std::array<Particle, 2> untouched{Particle{.xIn = 7}, Particle{.xIn = 8}};
    sampleParticles(std::span<const Particle>(), untouched);
    expectNear(untouched[0].xIn, 7, 0, "empty input leaves the output alone");
}

void testRecoveryFitReportsTheLatestFit() {
    // the first weigh primes both averages to its fit; the cloud sits on the truth, so the fit is
    // high. Then a bump: the next fit drops, the fast average follows it and the slow one doesn't
    const FieldMap map = FieldMap::centered();
    ParticleFilter filter(map, fourSensors(), {.seed = 4});
    filter.reset(0, 0, 0.5);
    filter.weigh(0, readingsFrom(map, fourSensors(), 0, 0, 0, nullptr));
    const RecoveryFit first = filter.recoveryFit();
    assert(first.latest > 0.3 && first.latest <= 1.0);
    expectNear(first.fast, first.latest, 1e-15, "fast primed to the first fit");
    expectNear(first.slow, first.latest, 1e-15, "slow primed to the first fit");
    filter.weigh(0, readingsFrom(map, fourSensors(), 8, 0, 0, nullptr));
    const RecoveryFit bumped = filter.recoveryFit();
    assert(bumped.latest < 0.5 * first.latest);
    assert(bumped.fast < first.fast && bumped.slow < first.slow && bumped.fast < bumped.slow);
}

// --- The MCL tank work (tools/sim/test/mcl.test.js checks the same) ----------------------------

void testWheelScaleLearnsWornWheels() {
    // odometry reads 1in a step, the robot really goes 0.97in; front and back read every 10th step
    const auto run = [](WheelScaleConfig wheelScale, double& scale, double& errorIn) {
        const FieldMap map = FieldMap::centered();
        ParticleFilter filter(map, fourSensors(), {.wheelScale = wheelScale, .seed = 21});
        filter.reset(0, -40, 0.5);
        double y = -40;
        for (int step = 0; step < 60; ++step) {
            filter.predict(0, 1.0, 0);
            y += 0.97;
            auto readings = readingsFrom(map, fourSensors(), 0, y, 0, nullptr);
            if (step % 10 != 9) {
                readings[0].valid = false;
                readings[2].valid = false;
            }
            filter.weigh(0, readings);
            filter.resampleIfNeeded();
        }
        scale = filter.estimate().wheelScale;
        errorIn = std::fabs(filter.estimate().yIn - y);
    };
    double plainScale = 0.0;
    double plainError = 0.0;
    double learnedScale = 0.0;
    double learnedError = 0.0;
    run({}, plainScale, plainError);
    run({.spread = 0.03, .jitterPerIn = 0.001}, learnedScale, learnedError);
    std::printf("  wheel scale: learned %.4f, error %.3fin (plain %.3fin)\n", learnedScale,
                learnedError, plainError);
    assert(std::fabs(plainScale - 1.0) < 1e-12);
    assert(learnedScale < 0.995);
    assert(learnedError < 0.75 * plainError);
}

// settled at (0, -30), then bumped to (7, -35) without odometry seeing it
void runBumpedFilter(bool fromSensors, int& foundAfter, double& endIn) {
    const FieldMap map = FieldMap::centered();
    ParticleFilter filter(map, fourSensors(), {.recovery = {.fromSensors = fromSensors}, .seed = 5});
    filter.reset(0, -30, 0.5);
    for (int i = 0; i < 10; ++i) {
        filter.predict(0, 0, 0);
        filter.weigh(0, readingsFrom(map, fourSensors(), 0, -30, 0, nullptr));
        filter.resampleIfNeeded();
    }
    foundAfter = -1;
    for (int i = 1; i <= 60; ++i) {
        filter.predict(0, 0, 0);
        filter.weigh(0, readingsFrom(map, fourSensors(), 7, -35, 0, nullptr));
        filter.resampleIfNeeded();
        const Estimate e = filter.estimate();
        if (foundAfter < 0 && distance(e.xIn, e.yIn, 7, -35) < 1.0) foundAfter = i;
    }
    endIn = distance(filter.estimate().xIn, filter.estimate().yIn, 7, -35);
}

void testSensorResettingFindsABumpedRobot() {
    int resetFound = 0;
    double resetEnd = 0.0;
    int spreadFound = 0;
    double spreadEnd = 0.0;
    runBumpedFilter(true, resetFound, resetEnd);
    runBumpedFilter(false, spreadFound, spreadEnd);
    std::printf("  sensor resetting: found after %d updates, ends %.3fin (spreading: %.3fin)\n",
                resetFound, resetEnd, spreadEnd);
    assert(resetFound > 0 && resetFound <= 6);
    assert(resetEnd < 0.6);
    assert(spreadEnd > 1.0);
}

void testSensorResettingLeavesAnUnmappedObstacleAlone() {
    // two readings off something the map doesn't have: the fit drops and recovery runs, but the
    // other two still agree with the estimate, so nothing is placed from the readings
    const auto worst = [](bool fromSensors) {
        const FieldMap map = FieldMap::centered();
        ParticleFilter filter(map, fourSensors(),
                              {.recovery = {.fromSensors = fromSensors}, .seed = 9});
        filter.reset(10, -20, 0.5);
        for (int i = 0; i < 10; ++i) {
            filter.predict(0, 0, 0);
            filter.weigh(0, readingsFrom(map, fourSensors(), 10, -20, 0, nullptr));
            filter.resampleIfNeeded();
        }
        double out = 0.0;
        for (int i = 0; i < 40; ++i) {
            filter.predict(0, 0, 0);
            auto readings = readingsFrom(map, fourSensors(), 10, -20, 0, nullptr);
            readings[0] = DistanceReading{.distanceIn = 20, .valid = true};
            readings[1] = DistanceReading{.distanceIn = 15, .valid = true};
            filter.weigh(0, readings);
            filter.resampleIfNeeded();
            out = std::max(out, distance(filter.estimate().xIn, filter.estimate().yIn, 10, -20));
        }
        return out;
    };
    const double reset = worst(true);
    assert(reset < 1.0);
    assert(std::fabs(reset - worst(false)) < 1e-12);
}

void testGoldenRun() {
    // a fixed, seeded sequence. The JavaScript port must land on the same numbers
    const FieldMap map = FieldMap::centered();
    ParticleFilter filter(map, fourSensors(), {.particleCount = 64, .seed = 1234});
    filter.reset(-20, 15, 3.0);
    const double trueX = -18;
    const double trueY = 16;
    for (int step = 0; step < 6; ++step) {
        filter.predict(0.4, -0.2, 3.0);
        auto readings = readingsFrom(map, fourSensors(), trueX + 0.4 * step, trueY - 0.2 * step,
                                     25 + 3 * step, nullptr);
        readings[2].valid = step % 3 != 1;
        filter.weigh(25 + 3 * step, readings);
        filter.resampleIfNeeded();
    }
    const Estimate e = filter.estimate();
    std::printf("  golden: x=%.12f y=%.12f spread=%.12f neff=%.12f p0=(%.12f, %.12f)\n", e.xIn,
                e.yIn, e.spreadIn, e.effectiveParticles, filter.particles()[0].xIn,
                filter.particles()[0].yIn);
    expectNear(e.xIn, -16.107423809228, 1e-9, "golden x");
    expectNear(e.yIn, 14.987853574406, 1e-9, "golden y");
    expectNear(e.spreadIn, 1.075714917576, 1e-9, "golden spread");
    expectNear(e.effectiveParticles, 62.293936038009, 1e-9, "golden effective particles");
    expectNear(filter.particles()[0].xIn, -16.741012233836, 1e-9, "golden particle 0 x");
    expectNear(filter.particles()[0].yIn, 16.985146738946, 1e-9, "golden particle 0 y");
    // before predict() drew its noise from fastGaussian() and weigh() used lookup tables, the same
    // run ended at (-16.0743, 14.9508) with a spread of 1.0645in: a different draw of the noise,
    // the same answer
    expectNear(e.xIn, -16.074287648507, 0.1, "within 0.1in of the run before the lookup tables");
    expectNear(e.yIn, 14.950802327907, 0.1, "within 0.1in of the run before the lookup tables");
    expectNear(e.spreadIn, 1.064527667393, 0.05, "the same spread as before the lookup tables");
}

} // namespace

int main() {
    testResetScattersAroundThePosition();
    testPredictMovesTheCloud();
    testWeighPullsTowardTheTruth();
    testNoValidReadingsChangesNothing();
    testResamplingFollowsTheWeights();
    testCheckSensors();
    testSetSensorsMovesTheBeams();
    testClosedLoopBeatsBiasedOdometry();
    testBlockedSensorDoesNotDragTheEstimate();
    testRecoveryAfterABump();
    testWeighMatchesTheExactModel();
    testConeTellsTheLoaderFromTheWall();
    testSampleParticlesFollowsTheWeights();
    testRecoveryFitReportsTheLatestFit();
    testGoldenRun();
    testWheelScaleLearnsWornWheels();
    testSensorResettingFindsABumpedRobot();
    testSensorResettingLeavesAnUnmappedObstacleAlone();
    std::printf("particle_filter_test: all tests passed\n");
    return 0;
}
