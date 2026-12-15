// Host-side unit test for motion::TurnProfile, the plan a turn in place follows. No PROS
// dependencies, so it builds and runs with a normal desktop compiler.
//
// The golden case is shared with tools/sim/test/trajectory.test.js, which holds the simulator's
// port to the same numbers.
//
// Build & run:
//   g++ -std=c++20 -Iinclude tests/motion/turn_profile_test.cpp
//       src/sapphirelib/motion/turn_profile.cpp src/sapphirelib/control/feedforward.cpp
//       -o turn_profile_test && ./turn_profile_test

#include <cassert>
#include <cmath>
#include <cstdio>

#include "sapphirelib/motion/turn_profile.hpp"

using sapphirelib::MotorFeedforward;
using sapphirelib::motion::TurnProfile;
using sapphirelib::motion::TurnProfileConfig;
using sapphirelib::motion::TurnProfileState;

namespace {

// the tank's Auto-Tune turn model (devices.cpp) and its plan's limits
const MotorFeedforward kRobotTurn{.kS = 1.207, .kV = 0.01855, .kA = 0.00271};
const TurnProfileConfig kRobotLimits{.enabled = true,
                                     .voltageBudget = 10.0,
                                     .maxVelocityDegPerS = 360.0,
                                     .maxAccelDegPerS2 = 1500.0,
                                     .maxDecelDegPerS2 = 1500.0};

void expectNear(double actual, double expected, double tolerance, const char* label) {
    if (!(std::fabs(actual - expected) <= tolerance)) {
        std::printf("FAIL %s: got %.12g, expected %.12g (+-%g)\n", label, actual, expected,
                    tolerance);
        assert(false);
    }
}

void testTrapezoidWhereOnlyTheCapsBind() {
    // a model so light the budget never binds: speeds up at 1000, cruises at 200, brakes at 1000.
    // 20 degrees each way, 50 at 200 deg/s: 0.2 + 0.25 + 0.2 seconds
    const MotorFeedforward light{.kS = 0.1, .kV = 0.001, .kA = 0.0001};
    const TurnProfile turn(90.0, light, {.maxVelocityDegPerS = 200.0, .maxAccelDegPerS2 = 1000.0});
    assert(turn.ok());
    expectNear(turn.durationS(), 0.65, 0.004, "trapezoid's time");
    expectNear(turn.distanceDeg(), 90.0, 1e-12, "distance");
    expectNear(turn.at(0.1).velocityDegPerS, 100.0, 1.0, "speeding up");
    expectNear(turn.at(0.1).accelDegPerS2, 1000.0, 1e-6, "at the cap");
    expectNear(turn.at(0.325).velocityDegPerS, 200.0, 1e-6, "cruising");
    expectNear(turn.at(0.325).angleDeg, 45.0, 0.5, "half way at half time");
    expectNear(turn.at(0.55).accelDegPerS2, -1000.0, 1e-6, "braking");
    // a harder brake: the same start, a shorter stop, 0.2 - 0.1 seconds sooner
    const TurnProfile harder(
        90.0, light,
        {.maxVelocityDegPerS = 200.0, .maxAccelDegPerS2 = 1000.0, .maxDecelDegPerS2 = 2000.0});
    expectNear(turn.durationS() - harder.durationS(), 0.05, 0.004, "braking harder");
}

void testEveryMomentWithinTheLimits() {
    const TurnProfile turn(175.0, kRobotTurn, kRobotLimits);
    assert(turn.ok());
    double last = 0.0;
    double fastest = 0.0;
    for (double t = 0.0; t <= turn.durationS() + 0.05; t += 0.002) {
        const TurnProfileState s = turn.at(t);
        assert(s.angleDeg >= last - 1e-9); // never back
        last = s.angleDeg;
        fastest = std::fmax(fastest, s.velocityDegPerS);
        assert(s.velocityDegPerS >= -1e-9 && s.velocityDegPerS <= 360.0 + 1e-6);
        assert(std::fabs(s.accelDegPerS2) <= 1500.0 + 1e-6);
        // the budget, to within what a half-degree step's change in speed adds
        assert(std::fabs(kRobotTurn.volts(s.velocityDegPerS, s.accelDegPerS2)) <= 10.0 + 0.1);
    }
    assert(fastest > 300.0);
    expectNear(turn.at(turn.durationS()).angleDeg, 175.0, 1e-9, "on the target at the end");
    expectNear(turn.at(turn.durationS() + 1.0).velocityDegPerS, 0.0, 0.0, "at rest after it");
    // at the start it already speeds up, so the feedforward breaks static friction
    assert(turn.at(0.0).accelDegPerS2 > 1000.0);
    assert(kRobotTurn.volts(0.0, turn.at(0.0).accelDegPerS2) > kRobotTurn.kS);
}

void testTheOtherWayIsTheMirror() {
    const TurnProfile right(90.0, kRobotTurn, kRobotLimits);
    const TurnProfile left(-90.0, kRobotTurn, kRobotLimits);
    expectNear(left.durationS(), right.durationS(), 1e-12, "same time");
    for (double t : {0.0, 0.1, 0.2, 0.3, 0.4}) {
        expectNear(left.at(t).angleDeg, -right.at(t).angleDeg, 1e-12, "mirrored angle");
        expectNear(left.at(t).velocityDegPerS, -right.at(t).velocityDegPerS, 1e-12, "speed");
        expectNear(left.at(t).accelDegPerS2, -right.at(t).accelDegPerS2, 1e-12, "accel");
    }
}

void testNoPlan() {
    assert(!TurnProfile(90.0, MotorFeedforward{}, kRobotLimits).ok()); // not measured
    // a budget that can't break static friction
    assert(!TurnProfile(90.0, kRobotTurn, {.voltageBudget = 1.0}).ok());
    assert(!TurnProfile(NAN, kRobotTurn, kRobotLimits).ok());
    const TurnProfile none;
    assert(!none.ok() && none.durationS() == 0.0 && none.at(0.5).angleDeg == 0.0);
    // no turn at all: a plan that's already over
    const TurnProfile still(0.0, kRobotTurn, kRobotLimits);
    assert(still.ok() && still.durationS() == 0.0 && still.at(0.1).angleDeg == 0.0);
}

void testGolden() {
    // shared with trajectory.test.js
    const TurnProfile turn(90.0, kRobotTurn, kRobotLimits);
    expectNear(turn.durationS(), 0.492071385889, 1e-9, "golden 90 duration");
    expectNear(turn.at(0.2).angleDeg, 29.955516696152, 1e-9, "golden angle at 0.2s");
    expectNear(turn.at(0.2).velocityDegPerS, 295.652389214263, 1e-9, "golden speed at 0.2s");
}

} // namespace

int main() {
    testTrapezoidWhereOnlyTheCapsBind();
    testEveryMomentWithinTheLimits();
    testTheOtherWayIsTheMirror();
    testNoPlan();
    testGolden();
    std::puts("turn_profile_test: all assertions passed");
    return 0;
}
