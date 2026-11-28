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

void testRaisesTowardTheErrorOnly() {
    expectNear(withPushFloor(0.4, 3.0, 1.0, false), 1.0, "small push raised");
    expectNear(withPushFloor(-0.4, -3.0, 1.0, false), -1.0, "small push back raised");
    expectNear(withPushFloor(0.0, -3.0, 1.0, false), -1.0, "nothing raised toward the error");
    expectNear(withPushFloor(-0.4, 3.0, 1.0, false), -0.4, "braking left alone");
    expectNear(withPushFloor(5.0, 3.0, 1.0, false), 5.0, "already over the floor");
}

void testOffWhenReachedOrUnset() {
    expectNear(withPushFloor(0.4, 3.0, 1.0, true), 0.4, "reached");
    expectNear(withPushFloor(0.4, 3.0, 0.0, false), 0.4, "no floor");
    expectNear(withPushFloor(0.4, 3.0, std::nan(""), false), 0.4, "NaN floor");
}

} // namespace

int main() {
    testReachedWithinThresholdAndLatchedToTwice();
    testRaisesTowardTheErrorOnly();
    testOffWhenReachedOrUnset();
    std::printf("push_floor_test: all passed\n");
    return 0;
}
