// Host-side unit test for the tank's trajectories: sampleTankPath(), the TankAxisModels
// generateTrajectory(), and tank_tracking.cpp's laws and TankTrajectoryFollower. No PROS
// dependencies, so it builds and runs with a normal desktop compiler.
//
// The golden cases are shared with tools/sim/test/tank_trajectory.test.js, which holds the
// simulator's port to the same numbers.
//
// Build & run:
//   g++ -std=c++20 -Iinclude tests/motion/tank_trajectory_test.cpp \
//       src/sapphirelib/motion/tank_path.cpp src/sapphirelib/motion/tank_tracking.cpp \
//       src/sapphirelib/motion/holonomic_tracking.cpp \
//       src/sapphirelib/motion/holonomic_feedforward.cpp \
//       src/sapphirelib/motion/trajectory_generator.cpp src/sapphirelib/motion/trajectory.cpp \
//       src/sapphirelib/motion/trajectory_path.cpp src/sapphirelib/motion/pure_pursuit_math.cpp \
//       src/sapphirelib/motion/exit_tracker.cpp src/sapphirelib/control/pid.cpp \
//       src/sapphirelib/control/feedforward.cpp src/sapphirelib/util/angle.cpp \
//       -o tank_trajectory_test && ./tank_trajectory_test

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <vector>

#include "sapphirelib/motion/holonomic_feedforward.hpp"
#include "sapphirelib/motion/tank_tracking.hpp"
#include "sapphirelib/motion/trajectory_generator.hpp"
#include "sapphirelib/motion/trajectory_path.hpp"

using sapphirelib::PID;
using sapphirelib::chassis::AxisVolts;
using sapphirelib::chassis::HolonomicAxisModels;
using sapphirelib::chassis::TankAxisModels;
using sapphirelib::motion::DriveDirection;
using sapphirelib::motion::ExitReason;
using sapphirelib::motion::generateTrajectory;
using sapphirelib::motion::ltvUnicycleCommand;
using sapphirelib::motion::ramseteCommand;
using sapphirelib::motion::SampledPath;
using sapphirelib::motion::sampleTankPath;
using sapphirelib::motion::TankFeedback;
using sapphirelib::motion::TankTrackingConfig;
using sapphirelib::motion::TankTrajectoryFollower;
using sapphirelib::motion::TrackingErrors;
using sapphirelib::motion::TrackingTick;
using sapphirelib::motion::Trajectory;
using sapphirelib::motion::trajectoryFeedforward;
using sapphirelib::motion::TrajectoryResult;
using sapphirelib::motion::TrajectorySample;
using sapphirelib::motion::TrajectorySection;
using sapphirelib::motion::TrajectoryWaypoint;
using sapphirelib::motion::UnicycleCommand;

namespace {

constexpr double kPi = 3.14159265358979323846;

// the simulator's tank (tools/sim/js/world.js), forward and turn
const TankAxisModels kModels{
    .forward = {.kS = 1.0, .kV = 0.2, .kA = 0.045},
    .turn = {.kS = 0.6, .kV = 0.045, .kA = 0.0065},
};
const HolonomicAxisModels kFeedforwardModels{
    .forward = kModels.forward, .strafe = {}, .turn = kModels.turn};

// fast, a slower stop, then back up to a point behind
const std::vector<TrajectorySection> kChain{
    {.waypoints = {{.xIn = -48, .yIn = -60, .headingDeg = 0},
                   {.xIn = -40, .yIn = -30},
                   {.xIn = -20, .yIn = -10, .headingDeg = 90}}},
    {.waypoints = {{.xIn = 10, .yIn = -4}},
     .constraints = {.voltageBudget = 7.0, .maxLateralAccelInPerS2 = 60},
     .stopAtEnd = true},
    {.waypoints = {{.xIn = -10, .yIn = -20, .headingDeg = 45}}},
};

void expectNear(double actual, double expected, double tolerance, const char* label) {
    if (!(std::fabs(actual - expected) <= tolerance)) {
        std::printf("FAIL %s: got %.12g, expected %.12g (+-%g)\n", label, actual, expected,
                    tolerance);
        assert(false);
    }
}

void golden(double actual, double expected, const char* label) {
    expectNear(actual, expected, 1e-8 * std::max(1.0, std::fabs(expected)), label);
}

double wrap(double deg) { return std::fmod(std::fmod(deg, 360.0) + 540.0, 360.0) - 180.0; }

TrajectoryResult plan(const std::vector<TrajectorySection>& sections,
                      const sapphirelib::motion::TrajectoryOptions& options = {}) {
    TrajectoryResult result = generateTrajectory(sections, kModels, options);
    if (!result.ok) std::printf("plan failed: %s\n", result.error.c_str());
    assert(result.ok);
    return result;
}

struct Row {
    std::size_t k;
    double t, s, x, y, h, v, a, f, w, wa;
};

void goldenRows(const std::vector<TrajectorySample>& samples, const std::vector<Row>& rows) {
    for (const Row& row : rows) {
        const TrajectorySample& g = samples[row.k];
        golden(g.tS, row.t, "golden t");
        golden(g.sIn, row.s, "golden s");
        golden(g.xIn, row.x, "golden x");
        golden(g.yIn, row.y, "golden y");
        golden(g.headingDeg, row.h, "golden heading");
        golden(g.speedInPerS, row.v, "golden speed");
        golden(g.accelInPerS2, row.a, "golden accel");
        golden(g.forwardInPerS, row.f, "golden forward");
        golden(g.omegaDegPerS, row.w, "golden turn rate");
        golden(g.turnAccelDegPerS2, row.wa, "golden turn accel");
    }
}

// --- The golden cases (keep in step with tools/sim/test/tank_trajectory.test.js) --------------

void testGoldenChain() {
    const TrajectoryResult result = plan(kChain);
    const Trajectory& t = result.trajectory;
    assert(t.samples().size() == 240);
    golden(t.durationS(), 4.47274039057, "golden duration");
    golden(t.lengthIn(), 118.386187465, "golden length");
    golden(t.sectionStart(1).tS, 2.06909475075, "golden section 1 start");
    golden(t.sectionStart(2).tS, 3.45875643397, "golden section 2 start");
    const double waypoints[5] = {0, 31.5360069546, 61.4199697771, 92.5019701097, 118.386187465};
    assert(result.waypointIn.size() == 5);
    for (int i = 0; i < 5; ++i) golden(result.waypointIn[i], waypoints[i], "golden waypoint");
    goldenRows(t.samples(),
               {
                   {30, 0.601318242541, 14.9196725983, -46.5647363432, -45.1912147365,
                    13.7662367464, 33.0976548878, 7.35436535487, 33.0976548878, 40.8003325964,
                    12.4987928199},
                   {90, 1.41966303873, 44.759017795, -33.2488442434, -18.6313986141,
                    32.9949033581, 35.9133396331, -38.0066081849, 35.9133396331, 37.85243627,
                    256.715895917},
                   {150, 2.64510817936, 74.5983629917, -6.85075454967, -9.91485548099,
                    80.8267941707, 20.685477018, 1.24720110243, 20.685477018, -38.2827517867,
                    10.3908731904},
                   {220, 4.14759791805, 108.928492662, -3.4138833536, -13.2128836698,
                    44.225155078, 36.0094410793, 20.749282076, -36.0094410793, -17.3105580083,
                    247.222934862},
               });
    // the last section backs up: its point is behind the robot where it stops
    std::size_t reversed = 0;
    std::size_t first = t.samples().size();
    for (std::size_t k = 0; k < t.samples().size(); ++k) {
        if (t.samples()[k].forwardPerIn < 0.0) {
            ++reversed;
            first = std::min(first, k);
        }
    }
    assert(reversed == 53);
    assert(first == 187);
}

void testGoldenBranch() {
    const Trajectory trunk = plan({kChain[0]}, {.endSpeedInPerS = 25}).trajectory;
    const Trajectory branch =
        plan({{.waypoints = {{.xIn = 10, .yIn = 0}, {.xIn = 20, .yIn = 24, .headingDeg = 0}},
               .constraints = {.voltageBudget = 8}}},
             {.from = &trunk})
            .trajectory;
    assert(trunk.samples().size() == 125);
    assert(branch.samples().size() == 120);
    golden(trunk.durationS(), 2.1209682481, "golden branch: trunk duration");
    golden(branch.durationS(), 2.43131775797, "golden branch: duration");
    golden(branch.lengthIn(), 59.2832335341, "golden branch: length");
    goldenRows(branch.samples(),
               {
                   {0, 0, 0, -20, -10, 90, 25, 18.5525348615, 25, 0, -162.501676125},
                   {1, 0.0197819359126, 0.498178433059, -19.501821612, -9.99990775914,
                    89.9683215235, 25.3670050556, 14.2029429717, 25.3670050556, -3.19590600185,
                    -159.874174758},
                   {20, 0.381631344875, 9.96356866119, -10.061039724, -9.45844566453,
                    81.6945716041, 26.1776452748, -0.852740011897, 26.1776452748,
                    -33.6998660441, -24.8852100827},
                   {60, 1.1684085397, 29.8907059836, 8.0623794117, -1.78886841884, 50.0037141544,
                    23.7284258186, -3.78499911781, 23.7284258186, -48.2928053838,
                    -14.5044306943},
               });
    assert(sapphirelib::motion::endsMoving(trunk));
    assert(sapphirelib::motion::continuesFrom(branch, trunk));
}

void testLaws() {
    const TankTrackingConfig config;
    const TrackingErrors errors{.forwardIn = 1.5, .strafeIn = -0.8, .headingDeg = 6};
    TrajectorySample ahead;
    ahead.forwardInPerS = 30;
    ahead.omegaDegPerS = 40;
    TrajectorySample back;
    back.forwardInPerS = -20;
    back.omegaDegPerS = -30;
    const auto expect = [](UnicycleCommand command, double v, double w) {
        golden(command.forwardInPerS, v, "law speed");
        golden(command.turnDegPerS, w, "law turn");
    };
    expect(ramseteCommand(ahead, errors, config.ramseteB, config.ramseteZeta), 37.1406131351,
           51.5089921018);
    expect(ltvUnicycleCommand(ahead, errors, config), 54.006097561, 45.0664084211);
    expect(ramseteCommand(back, errors, config.ramseteB, config.ramseteZeta), -14.9944842327,
           1.3910366949);
    expect(ltvUnicycleCommand(back, errors, config), 4.00609756098, 42.0075780101);

    // no error: the reference itself
    for (TankFeedback law : {TankFeedback::ramsete, TankFeedback::ltvUnicycle}) {
        const UnicycleCommand command =
            sapphirelib::motion::unicycleCommand(ahead, TrackingErrors{}, {.feedback = law});
        expectNear(command.forwardInPerS, 30, 1e-12, "no error: speed");
        expectNear(command.turnDegPerS, 40, 1e-12, "no error: turn");
    }
    // at rest RAMSETE has no gain; the LTV law still corrects ahead and the heading, not sideways
    const TrajectorySample rest;
    const UnicycleCommand r = ramseteCommand(rest, errors, config.ramseteB, config.ramseteZeta);
    expectNear(r.forwardInPerS, 0, 1e-12, "ramsete at rest");
    expectNear(r.turnDegPerS, 0, 1e-12, "ramsete at rest");
    const UnicycleCommand l =
        ltvUnicycleCommand(rest, TrackingErrors{.forwardIn = 1, .strafeIn = 5}, config);
    assert(l.forwardInPerS > 10);
    expectNear(l.turnDegPerS, 0, 1e-12, "ltv sideways at rest");
}

// --- The path's claims -------------------------------------------------------------------------

void testFacesAlongPath() {
    const Trajectory t = plan(kChain).trajectory;
    for (const TrajectorySample& s : t.samples()) {
        assert(s.strafeInPerS == 0.0);
        expectNear(std::fabs(s.forwardPerIn), 1.0, 1e-12, "forward per inch");
        if (s.speedInPerS > 0.5) {
            const double travel = std::atan2(s.vxInPerS, s.vyInPerS) * 180.0 / kPi;
            const double facing = s.forwardPerIn > 0 ? travel : travel + 180.0;
            expectNear(wrap(s.headingDeg - facing), 0.0, 1e-6, "heading along the path");
        }
        const AxisVolts v = trajectoryFeedforward(kFeedforwardModels, s);
        const double budget = s.section == 1 ? 7.0 : 10.0;
        assert(std::fabs(v.forward) + std::fabs(v.turn) <= budget + 0.05);
    }
    expectNear(t.samples().front().headingDeg, 0.0, 1e-9, "start heading");
    expectNear(wrap(t.samples().back().headingDeg - 45.0), 0.0, 1e-6, "final heading");
}

void testCurvatureContinuous() {
    const SampledPath path = sampleTankPath({{.waypoints = {{.xIn = 0, .yIn = 0, .headingDeg = 0},
                                                            {.xIn = 10, .yIn = 30},
                                                            {.xIn = 30, .yIn = 40},
                                                            {.xIn = 40, .yIn = 70, .headingDeg = 0}}}});
    assert(path.ok);
    const auto& s = path.samples;
    for (std::size_t k = 1; k < s.size(); ++k) {
        assert(std::fabs(s[k].headingRateDegPerIn - s[k - 1].headingRateDegPerIn) < 0.3);
    }
    expectNear(s.front().curvatureRadPerIn, 0.0, 1e-12, "curvature at the start");
    expectNear(s.back().curvatureRadPerIn, 0.0, 1e-12, "curvature at the end");
    for (std::size_t k = 1; k + 1 < s.size(); ++k) {
        bool nearKnot = false;
        for (double w : path.waypointIn) nearKnot = nearKnot || std::fabs(w - s[k].sIn) < 1.0;
        if (nearKnot) continue;
        const double numeric = (s[k + 1].headingRateDegPerIn - s[k - 1].headingRateDegPerIn) /
                               (s[k + 1].sIn - s[k - 1].sIn);
        expectNear(s[k].headingAccelDegPerIn2, numeric, 0.005, "dk/ds");
    }
}

void testLateralCap() {
    const std::vector<TrajectoryWaypoint> leg{{.xIn = 0, .yIn = 0, .headingDeg = 0},
                                              {.xIn = 24, .yIn = 24, .headingDeg = 90},
                                              {.xIn = 60, .yIn = 24}};
    const auto lateral = [](const TrajectorySample& s) {
        return s.speedInPerS * s.speedInPerS * std::fabs(s.turnDegPerIn) * kPi / 180.0;
    };
    const Trajectory free = plan({{.waypoints = leg}}).trajectory;
    double most = 0.0;
    for (const TrajectorySample& s : free.samples()) most = std::max(most, lateral(s));
    const double cap = most / 2.0;
    const Trajectory capped =
        plan({{.waypoints = leg, .constraints = {.maxLateralAccelInPerS2 = cap}}}).trajectory;
    assert(capped.durationS() > free.durationS());
    for (const TrajectorySample& s : capped.samples()) assert(lateral(s) <= cap + 1e-6);
}

void testChangesEndsOnlyAtStops() {
    const TrajectoryResult twoWays = generateTrajectory(
        std::vector<TrajectorySection>{
            {.waypoints = {{.xIn = 0, .yIn = 0, .headingDeg = 0}, {.xIn = 0, .yIn = 24}},
             .direction = DriveDirection::forward},
            {.waypoints = {{.xIn = 0, .yIn = 48}}, .direction = DriveDirection::reverse}},
        kModels);
    assert(!twoWays.ok);
    assert(twoWays.error.find("without a stop") != std::string::npos);
    // an automatic section goes along with the rest of its run: this one backs up the whole way
    const Trajectory along =
        plan({{.waypoints = {{.xIn = 0, .yIn = 0, .headingDeg = 0}, {.xIn = 0, .yIn = -24}}},
              {.waypoints = {{.xIn = 0, .yIn = -48}}, .direction = DriveDirection::reverse}})
            .trajectory;
    for (const TrajectorySample& s : along.samples()) assert(s.forwardPerIn == -1.0);
    // carrying on at speed can't change ends
    const Trajectory trunk =
        plan({{.waypoints = {{.xIn = 0, .yIn = 0, .headingDeg = 0}, {.xIn = 0, .yIn = 24}}}},
             {.endSpeedInPerS = 20})
            .trajectory;
    const TrajectoryResult back = generateTrajectory(
        std::vector<TrajectorySection>{
            {.waypoints = {{.xIn = 0, .yIn = 0}}, .direction = DriveDirection::reverse}},
        kModels, {.from = &trunk});
    assert(!back.ok);
    assert(back.error.find("still moving") != std::string::npos);
    // and needs both models
    assert(!generateTrajectory(kChain, TankAxisModels{.forward = kModels.forward}).ok);
}

// --- The follower, on a unicycle whose real models are a little off the plan's -------------------

// one axis: kA a = V - kS sign(v) - kV v, stuck at rest while |V| <= kS
double axisStep(const sapphirelib::MotorFeedforward& m, double v, double volts, double dtS) {
    if (v == 0.0 && std::fabs(volts) <= m.kS) return 0.0;
    const double sign = v != 0.0 ? (v > 0.0 ? 1.0 : -1.0) : (volts > 0.0 ? 1.0 : -1.0);
    const double next = v + (volts - m.kS * sign - m.kV * v) / m.kA * dtS;
    if (v != 0.0 && (next > 0.0) != (v > 0.0)) return 0.0;
    return next;
}

void testFollowerOnAUnicycle() {
    const TankAxisModels truth{.forward = {.kS = 1.15, .kV = 0.21, .kA = 0.05},
                               .turn = {.kS = 0.75, .kV = 0.048, .kA = 0.007}};
    const Trajectory trajectory = plan(kChain).trajectory;
    for (TankFeedback law : {TankFeedback::ramsete, TankFeedback::ltvUnicycle}) {
        for (double offsetIn : {0.0, 2.0}) {
            PID forwardHold(PID::Config{.gains = {.kP = 1.2, .kI = 0.0, .kD = 0.1}, .outputLimit = 12});
            PID turnHold(PID::Config{.gains = {.kP = 0.35, .kI = 0.0, .kD = 0.02}, .outputLimit = 12});
            TankTrajectoryFollower follower(forwardHold, turnHold);
            follower.begin(trajectory, kModels, {}, {.feedback = law}, 0);
            double x = -48 + offsetIn;
            double y = -60;
            double heading = 0;
            double v = 0;
            double w = 0;
            double forwardVolts = 0;
            double turnVolts = 0;
            for (std::uint32_t ms = 0; ms < 12000; ++ms) {
                if (ms % 10 == 0) {
                    const double r = heading * kPi / 180.0;
                    const TrackingTick tick = follower.update(
                        {.xIn = x, .yIn = y, .headingDeg = heading},
                        {.xInPerS = v * std::sin(r), .yInPerS = v * std::cos(r), .headingDegPerS = w},
                        ms);
                    if (follower.reason() != ExitReason::running) break;
                    // arcadeVolts(): neither side past 12V, keeping the ratio
                    const double left = tick.volts.forward + tick.volts.turn;
                    const double right = tick.volts.forward - tick.volts.turn;
                    const double scale =
                        std::max({std::fabs(left), std::fabs(right), 12.0}) / 12.0;
                    forwardVolts = (left + right) / 2.0 / scale;
                    turnVolts = (left - right) / 2.0 / scale;
                }
                v = axisStep(truth.forward, v, forwardVolts, 0.001);
                w = axisStep(truth.turn, w, turnVolts, 0.001);
                const double mid = (heading + w * 0.0005) * kPi / 180.0;
                x += v * std::sin(mid) * 0.001;
                y += v * std::cos(mid) * 0.001;
                heading += w * 0.001;
            }
            const auto result = follower.result();
            if (result.reason != ExitReason::settled || result.finalError > 1.0) {
                std::printf("FAIL follower law %d offset %.1f: reason %d, %.3fin off\n",
                            static_cast<int>(law), offsetIn, static_cast<int>(result.reason),
                            result.finalError);
                assert(false);
            }
            assert(std::fabs(wrap(heading - 45.0)) < 2.5);
        }
    }
}

// the follower fed a pose of the test's own each 10ms tick: on the reference while onPlan(tS) says
// so, otherwise standing still at stuck. tools/sim/test/tank_trajectory.test.js's feedFollower()
struct Fed {
    sapphirelib::motion::MotionResult result;
    TrackingTick last;
};

template <typename OnPlan>
Fed feedFollower(const Trajectory& trajectory, OnPlan onPlan, TrajectorySample stuck,
                 std::uint32_t untilMs, sapphirelib::motion::TrajectoryFollowConfig config = {}) {
    PID forwardHold(PID::Config{.gains = {.kP = 1.2, .kI = 0.0, .kD = 0.001}, .outputLimit = 12});
    PID turnHold(PID::Config{.gains = {.kP = 0.35, .kI = 0.0, .kD = 0.0002}, .outputLimit = 12});
    TankTrajectoryFollower follower(forwardHold, turnHold);
    follower.begin(trajectory, kModels, config, {}, 0);
    Fed fed;
    double referenceS = 0.0;
    for (std::uint32_t ms = 0; ms <= untilMs; ms += 10) {
        TrajectorySample at = stuck;
        double vx = 0.0;
        double vy = 0.0;
        double w = 0.0;
        if (onPlan(referenceS)) {
            at = trajectory.sample(referenceS);
            const double r = at.headingDeg * kPi / 180.0;
            vx = at.forwardInPerS * std::sin(r);
            vy = at.forwardInPerS * std::cos(r);
            w = at.omegaDegPerS;
        }
        fed.last = follower.update({.xIn = at.xIn, .yIn = at.yIn, .headingDeg = at.headingDeg},
                                   {.xInPerS = vx, .yInPerS = vy, .headingDegPerS = w}, ms);
        referenceS = fed.last.referenceTimeS;
        if (follower.reason() != ExitReason::running) break;
    }
    fed.result = follower.result();
    return fed;
}

void testHoldGivesUpStandingStill() {
    // pressed against a goal 2in short of the point (SL000173-179's scoring legs)
    const Trajectory straight =
        plan({{.waypoints = {{.xIn = 0, .yIn = 0, .headingDeg = 0}, {.xIn = 0, .yIn = 24}}}})
            .trajectory;
    const double durationMs = straight.durationS() * 1000.0;
    const auto onPlan = [&](double tS) { return straight.sample(tS).yIn < 22.0; };
    const TrajectorySample shortOf{.xIn = 0, .yIn = 22, .headingDeg = 0};
    const Fed stalled = feedFollower(straight, onPlan, shortOf, 8000);
    assert(stalled.result.reason == ExitReason::timedOut);
    expectNear(stalled.result.elapsedMs, durationMs + 300, 40, "gives up 300ms after it stops");
    expectNear(stalled.result.finalError, 2.0, 1e-9, "finalError");
    // stallMs 0 holds to the overtime
    const Fed held = feedFollower(straight, onPlan, shortOf, 8000, {.stallMs = 0});
    expectNear(held.result.elapsedMs, durationMs + 1500, 20, "to the overtime");
    // on the point it settles
    const Fed settled = feedFollower(
        straight, [&](double tS) { return tS < straight.durationS(); },
        {.xIn = 0, .yIn = 24, .headingDeg = 0}, 8000);
    assert(settled.result.reason == ExitReason::settled);
}

void testPausedPlanGivesUpOnABlockedRobot() {
    // stopped by a goal partway along, 4in behind the plan (maxLagIn): the plan pauses for it and
    // never reaches its hold, so it gives up stallMs after the robot stops closing in, not at the
    // timeout (SL000244's first score). tank_trajectory.test.js has the same case
    const Trajectory straight =
        plan({{.waypoints = {{.xIn = 0, .yIn = 0, .headingDeg = 0}, {.xIn = 0, .yIn = 48}}}})
            .trajectory;
    const double durationMs = straight.durationS() * 1000.0;
    const auto onPlan = [&](double tS) { return straight.sample(tS).yIn < 12.0; };
    const TrajectorySample blocked{.xIn = 0, .yIn = 12, .headingDeg = 0};
    const Fed stalled = feedFollower(straight, onPlan, blocked, 8000);
    assert(stalled.result.reason == ExitReason::timedOut);
    assert(stalled.last.paused);
    assert(!stalled.last.holding);
    assert(stalled.result.elapsedMs < durationMs);
    // stallMs 0 waits to the overtime, as before
    const Fed held = feedFollower(straight, onPlan, blocked, 8000, {.stallMs = 0});
    expectNear(held.result.elapsedMs, durationMs + 1500, 20, "to the overtime");
}

void testHoldGivesUpRockingOnAGoal() {
    // pressed on a goal, odometry rocks it +-0.1in at 5 in/s and +-0.5 deg at 10 deg/s (SL000224):
    // a speed test never saw it still. tank_trajectory.test.js has the same case
    const Trajectory straight =
        plan({{.waypoints = {{.xIn = 0, .yIn = 0, .headingDeg = 0}, {.xIn = 0, .yIn = 24}}}})
            .trajectory;
    const double durationMs = straight.durationS() * 1000.0;
    PID forwardHold(PID::Config{.gains = {.kP = 1.2, .kI = 0.0, .kD = 0.001}, .outputLimit = 12});
    PID turnHold(PID::Config{.gains = {.kP = 0.35, .kI = 0.0, .kD = 0.0002}, .outputLimit = 12});
    TankTrajectoryFollower follower(forwardHold, turnHold);
    follower.begin(straight, kModels, {}, {}, 0);
    double referenceS = 0.0;
    for (std::uint32_t ms = 0; ms <= 8000; ms += 10) {
        TrajectorySample at = straight.sample(referenceS);
        double vy = at.forwardInPerS;
        double w = 0.0;
        if (at.yIn >= 22.0) {
            const double s = (ms / 40) % 2 ? 1.0 : -1.0;
            at = {.xIn = 0, .yIn = 22.0 + 0.1 * s, .headingDeg = 0.5 * s};
            vy = 5.0 * s;
            w = 10.0 * s;
        }
        referenceS = follower
                         .update({.xIn = at.xIn, .yIn = at.yIn, .headingDeg = at.headingDeg},
                                 {.xInPerS = 0.0, .yInPerS = vy, .headingDegPerS = w}, ms)
                         .referenceTimeS;
        if (follower.reason() != ExitReason::running) break;
    }
    assert(follower.reason() == ExitReason::timedOut);
    expectNear(follower.result().elapsedMs, durationMs + 300, 60,
               "gives up 300ms after it stops closing in");
}

void testChainedFollowEndsAtThePlansEnd() {
    // 2in short and 20 degrees off at the end: chained, it ends into the next motion at once;
    // further out than chainErrorIn it holds until it gets there
    const Trajectory straight =
        plan({{.waypoints = {{.xIn = 0, .yIn = 0, .headingDeg = 0}, {.xIn = 0, .yIn = 24}}}})
            .trajectory;
    const auto onPlan = [&](double tS) { return tS < straight.durationS(); };
    const Fed chained = feedFollower(straight, onPlan, {.xIn = 0, .yIn = 22, .headingDeg = 20},
                                     8000, {.chain = true});
    assert(chained.result.reason == ExitReason::settled);
    expectNear(chained.result.elapsedMs, straight.durationS() * 1000.0, 15,
               "ends as the plan does");
    const Fed far =
        feedFollower(straight, [&](double tS) { return straight.sample(tS).yIn < 20.0; },
                     {.xIn = 0, .yIn = 20, .headingDeg = 0}, 8000, {.chain = true});
    assert(far.result.reason == ExitReason::timedOut);
}

void testPlanRunsOnAtAStop() {
    // out, stop, and back, the robot left 4.5in short of the stop: paused there, RAMSETE's gain is
    // 0 and the robot never closes the gap (SL000173, SL000177). The plan runs on, and waits again
    // once the moving reference on the way back is 4in past the robot
    const Trajectory outAndBack =
        plan({{.waypoints = {{.xIn = 0, .yIn = 0, .headingDeg = 0}, {.xIn = 0, .yIn = 24}},
               .stopAtEnd = true},
              {.waypoints = {{.xIn = 0, .yIn = 6}}}})
            .trajectory;
    const double stopS = outAndBack.sectionStart(1).tS;
    const Fed run = feedFollower(
        outAndBack, [&](double tS) { return tS < stopS; }, {.xIn = 0, .yIn = 19.5, .headingDeg = 0},
        static_cast<std::uint32_t>(1000 + stopS * 1000));
    assert(run.last.referenceTimeS > stopS + 0.2);
    assert(run.last.paused);
    expectNear(run.last.reference.yIn, 15.5, 0.6, "waiting 4in past it on the way back");
}

} // namespace

int main() {
    testGoldenChain();
    testGoldenBranch();
    testLaws();
    testFacesAlongPath();
    testCurvatureContinuous();
    testLateralCap();
    testChangesEndsOnlyAtStops();
    testFollowerOnAUnicycle();
    testHoldGivesUpStandingStill();
    testHoldGivesUpRockingOnAGoal();
    testPausedPlanGivesUpOnABlockedRobot();
    testPlanRunsOnAtAStop();
    testChainedFollowEndsAtThePlansEnd();
    std::printf("tank_trajectory_test: all passed\n");
    return 0;
}
