/**
 * \file half_turn.cpp
 *
 * Y's half turn (see robot/half_turn.hpp), on the motor's own position loop:
 * move_absolute() to a target that's always a whole number of half turns from
 * where the motor was at the first press, and move_velocity() while Y is held.
 * A's toggle grab drives the same motor by voltage (move_voltage()) until it
 * hands it back to the position loop at a whole half turn.
 *
 * Team 96671H: Hitmen
 */

#include "robot/half_turn.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <optional>

#include "pros/error.h"
#include "pros/motors.hpp"
#include "pros/rtos.hpp"
#include "robot/config.hpp"
#include "robot/devices.hpp"
#include "sapphirelib/telemetry/event.hpp"

namespace robot::halfturn {

using sapphirelib::input::Button;
using sapphirelib::input::Controller;

namespace {

constexpr Button kButton = Button::y;
// A's toggle grab (see half_turn.hpp)
constexpr Button kGrabButton = Button::a;

constexpr std::int32_t kFullMillivolts = 12000;

static_assert(kHalfTurnCartridgeRpm == 100 || kHalfTurnCartridgeRpm == 200 ||
                  kHalfTurnCartridgeRpm == 600,
              "kHalfTurnCartridgeRpm is a cartridge's free speed: 100, 200 or 600");

constexpr pros::MotorGears kCartridge = kHalfTurnCartridgeRpm == 100   ? pros::MotorGears::red
                                        : kHalfTurnCartridgeRpm == 600 ? pros::MotorGears::blue
                                                                       : pros::MotorGears::green;

// Built on first use, not at namespace scope: the constructor sets the
// cartridge, a PROS call, and static initialization runs too early for one.
pros::Motor& motor() {
    static pros::Motor m(ports::kHalfTurnMotor, kCartridge, pros::MotorUnits::degrees);
    return m;
}

// Where the motor is headed, in motor degrees: always a whole number of half
// turns from where it was at the first press. Empty until then.
std::optional<double> target;
// Whether a held Y has it turning nonstop.
bool spinning = false;
// Whether the press of Y in progress may still turn it nonstop: set as Y goes
// down, cleared as it's let go and by stop().
bool spinArmed = false;

void moveToTarget() { motor().move_absolute(*target, kHalfTurnRpm); }

// Whether the last half turn has finished: the motor within kHalfTurnDoneDeg
// of its end. Never while it turns nonstop, nor with no reading (unplugged).
bool turnDone() {
    if (spinning) return false;
    const double position = motor().get_position();
    return std::isfinite(position) && std::fabs(position - *target) <= kHalfTurnDoneDeg;
}

// Ends a nonstop turn: on to the next whole half turn at or ahead of where the
// motor is, and never short of the one its press asked for.
void finishSpin() {
    spinning = false;
    const double position = motor().get_position();
    if (std::isfinite(position)) {
        const double halfTurns = std::ceil((position - *target) / kHalfTurnStepDeg);
        *target = std::max(*target, *target + halfTurns * kHalfTurnStepDeg);
    }
    moveToTarget();
}

// --- A's toggle grab ---

// Where A's grab is: idle (the motor on its half turn target, as Y leaves it), reversing (full
// power backward until the current tops out) or holding (kToggleHoldPct backward until the robot
// has driven kToggleReleaseForwardIn forward).
enum class Grab { idle, reversing, holding };
Grab grab = Grab::idle;
// When the phase in progress began (Controller::now()).
std::uint32_t grabSinceMs = 0;
// Since when the current has been at the limit while reversing, or empty while it isn't.
std::optional<std::uint32_t> atLimitSinceMs;
// The vertical tracking wheel's reading as the hold began.
double holdStartWheelIn = 0.0;

// The whole half turn at or ahead of where the motor is: where a finished grab (or a Y over it)
// turns back to. Half turns count from *target, as everywhere here.
void targetRestAhead() {
    const double position = motor().get_position();
    if (!std::isfinite(position)) return;
    *target += std::ceil((position - *target) / kHalfTurnStepDeg) * kHalfTurnStepDeg;
}

// Ends the grab: forward to the next whole half turn (the toggles at rest), on the position loop.
void releaseGrab(const char* why) {
    if (grab == Grab::idle) return;
    sapphirelib::telemetry::event("halfturn", "grab_release,why=%s,phase=%s", why,
                                  grab == Grab::reversing ? "reverse" : "hold");
    grab = Grab::idle;
    atLimitSinceMs.reset();
    targetRestAhead();
    moveToTarget();
}

void startGrab(std::uint32_t nowMs) {
    if (!target) {
        const double position = motor().get_position();
        // Unplugged: nothing to turn, and nowhere to count half turns from.
        if (!std::isfinite(position)) return;
        target = position;
    }
    grab = Grab::reversing;
    grabSinceMs = nowMs;
    atLimitSinceMs.reset();
    motor().move_voltage(-kFullMillivolts);
    sapphirelib::telemetry::event("halfturn", "grab_reverse");
}

void startHold(std::uint32_t nowMs, const char* why) {
    grab = Grab::holding;
    holdStartWheelIn = verticalWheel().getDistanceIn();
    sapphirelib::telemetry::event("halfturn", "grab_hold,why=%s,ms=%u,ma=%d", why,
                                  static_cast<unsigned>(nowMs - grabSinceMs),
                                  static_cast<int>(motor().get_current_draw()));
    grabSinceMs = nowMs;
    motor().move_voltage(-static_cast<std::int32_t>(kToggleHoldPct / 100.0 * kFullMillivolts));
}

// Whether the motor's current is at its limit (kToggleStallFraction of it). False with no reading.
bool currentAtLimit() {
    const std::int32_t limit = motor().get_current_limit();
    const std::int32_t draw = motor().get_current_draw();
    if (limit == PROS_ERR || draw == PROS_ERR || limit <= 0) return false;
    return std::abs(draw) >= kToggleStallFraction * limit;
}

// One tick of the grab in progress.
void updateGrab(std::uint32_t nowMs) {
    if (grab == Grab::reversing) {
        const std::uint32_t elapsedMs = nowMs - grabSinceMs;
        // Starting from rest draws the limit too, so the spin-up doesn't count.
        if (elapsedMs < kToggleSpinUpMs || !currentAtLimit()) {
            atLimitSinceMs.reset();
        } else if (!atLimitSinceMs) {
            atLimitSinceMs = nowMs;
        }
        if (atLimitSinceMs && nowMs - *atLimitSinceMs >= kToggleStallMs) {
            startHold(nowMs, "stall");
        } else if (elapsedMs >= kToggleReverseTimeoutMs) {
            startHold(nowMs, "timeout");
        }
    } else if (grab == Grab::holding) {
        if (verticalWheel().getDistanceIn() - holdStartWheelIn >= kToggleReleaseForwardIn) {
            releaseGrab("forward");
        }
    }
}

} // namespace

void update(Controller& controller) {
    // After a disable, X+UP's routine or autonomous: a Y still held needs a
    // fresh press to turn nonstop, and A's grab goes back to rest.
    if (controller.resumed()) stop();

    // Y beats A: a press of Y ends A's grab, the toggles' way back to rest
    // counting as part of its half turn.
    if (controller.pressed(kButton) && grab != Grab::idle) releaseGrab("y");

    // Every press counts, even while the half turn before it is still going:
    // two quick presses turn it two half turns.
    if (controller.pressed(kButton)) {
        if (!target) {
            const double position = motor().get_position();
            // Unplugged: nothing to turn, and nowhere to count half turns from.
            if (!std::isfinite(position)) return;
            target = position;
        }
        *target += kHalfTurnStepDeg;
        spinArmed = true;
        moveToTarget();
    }

    // A dropped controller keeps its buttons' last state (see
    // Controller::update()), so it counts as letting go.
    const bool held = controller.connected() && controller.held(kButton);
    if (spinning) {
        if (!held) finishSpin();
    } else if (spinArmed && held && controller.heldFor(kButton, kHalfTurnHoldDelayMs)) {
        spinning = true;
        motor().move_velocity(kHalfTurnSpinRpm);
    }
    if (!held) spinArmed = false;

    // A: starts the grab, or during one (before the robot has driven its
    // kToggleReleaseForwardIn) turns the toggles back to rest early. Nothing
    // while Y is down, which beats it.
    if (controller.pressed(kGrabButton) && !held) {
        if (grab == Grab::idle) {
            startGrab(controller.now());
        } else {
            releaseGrab("button");
        }
    }
    updateGrab(controller.now());
}

void stop() {
    spinArmed = false;
    if (spinning) finishSpin();
    releaseGrab("stop");
}

bool turn(int halfTurns) {
    if (!target) {
        const double position = motor().get_position();
        // Unplugged: nothing to turn, and nowhere to count half turns from.
        if (!std::isfinite(position)) return false;
        target = position;
    }
    // Driver control's grab, if one somehow outlived it: back to rest first.
    if (grab != Grab::idle) {
        grab = Grab::idle;
        atLimitSinceMs.reset();
        targetRestAhead();
    }
    if (spinning) finishSpin();
    if (halfTurns > 0) *target += halfTurns * kHalfTurnStepDeg;
    moveToTarget();
    return true;
}

bool waitForTurn(std::uint32_t timeoutMs) {
    const std::uint32_t start = pros::millis();
    while (target && !turnDone()) {
        if (pros::millis() - start >= timeoutMs) return false;
        pros::delay(10);
    }
    return true;
}

} // namespace robot::halfturn
