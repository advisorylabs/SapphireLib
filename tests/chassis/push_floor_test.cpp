// Host-side unit test for sapphirelib::chassis::pushFloorReached and withPushFloor, no
// PROS/embedded dependencies, so it builds and runs with a normal desktop compiler.
//
// Build & run:
//   g++ -std=c++20 -Iinclude tests/chassis/push_floor_test.cpp src/sapphirelib/chassis/push_floor.cpp -o push_floor_test && ./push_floor_test

#include <cassert>
#include <cmath>
#include <cstdio>

#include "sapphirelib/chassis/push_floor.hpp"

using sapphirelib::chassis::pushFloorReached;
using sapphirelib::chassis::withPushFloor;

namespace {

void expectNear(double actual, double expected, const char* label) {
    if (std::fabs(actual - expected) >= 1e-9) {
        std::printf("FAIL %s: got %.9f, expected %.9f\n", label, actual, expected);
        assert(false);
    }
}

void expectTrue(bool value, const char* label) {
    if (!value) {
        std::printf("FAIL %s\n", label);
        assert(false);
    }
}

void testReachedWithinThresholdAndLatchedToTwice() {
    expectTrue(!pushFloorReached(false, 5.0, 1.0), "far off: on");
    expectTrue(pushFloorReached(false, 0.5, 1.0), "within: off");
    expectTrue(pushFloorReached(false, -0.5, 1.0), "within, negative: off");
    // between the threshold and twice it, it keeps what it had
    expectTrue(pushFloorReached(true, 1.5, 1.0), "drifted just past: still off");
    expectTrue(!pushFloorReached(false, 1.5, 1.0), "not there yet: still on");
    expectTrue(!pushFloorReached(true, 2.5, 1.0), "knocked well off: on again");
}

void testRaisesTowardTheError() {
    expectNear(withPushFloor(0.4, 3.0, 1.0, false), 1.0, "small push raised");
    expectNear(withPushFloor(-0.4, -3.0, 1.0, false), -1.0, "small push back raised");
    expectNear(withPushFloor(0.0, -3.0, 1.0, false), -1.0, "nothing raised toward the error");
    expectNear(withPushFloor(5.0, 3.0, 1.0, false), 5.0, "already over the floor");
}

void testLightBrakingEasedOffWithoutAStep() {
    // braking under the floor is eased off by as much as it's under: no step where the PID's
    // output crosses 0, which pulsed the tank's motors at its stops (SL000124-136)
    expectNear(withPushFloor(-0.4, 3.0, 1.0, false), 0.2, "light braking eased off");
    expectNear(withPushFloor(0.4, -3.0, 1.0, false), -0.2, "light braking eased off, backing up");
    expectNear(withPushFloor(-0.5, 3.0, 1.0, false), 0.0, "braking at half the floor: nothing");
    expectNear(withPushFloor(-1.0, 3.0, 1.0, false), -1.0, "braking at the floor left alone");
    expectNear(withPushFloor(-4.0, 3.0, 1.0, false), -4.0, "hard braking left alone");
    // continuous either side of 0
    const double below = withPushFloor(-1e-6, 3.0, 2.5, false);
    const double above = withPushFloor(1e-6, 3.0, 2.5, false);
    expectTrue(std::fabs(above - below) < 1e-5, "no step across 0");
    expectTrue(std::fabs(withPushFloor(-2.5 - 1e-6, 3.0, 2.5, false) -
                         withPushFloor(-2.5 + 1e-6, 3.0, 2.5, false)) < 1e-5,
               "no step at the floor's edge");
}

void testOffWhenReachedOrUnset() {
    expectNear(withPushFloor(0.4, 3.0, 1.0, true), 0.4, "reached");
    expectNear(withPushFloor(0.4, 3.0, 0.0, false), 0.4, "no floor");
    expectNear(withPushFloor(0.4, 3.0, std::nan(""), false), 0.4, "NaN floor");
}

} // namespace

int main() {
    testReachedWithinThresholdAndLatchedToTwice();
    testRaisesTowardTheError();
    testLightBrakingEasedOffWithoutAStep();
    testOffWhenReachedOrUnset();
    std::printf("push_floor_test: all passed\n");
    return 0;
}
