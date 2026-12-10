/**
 * \file half_turn.cpp
 *
 * Y's half turn (see robot/half_turn.hpp), on the motor's own position loop:
 * move_absolute() to a target that's always a whole number of half turns from
 * where the motor was at the first press, and move_velocity() while Y is held.
 *
 * Team 96671H: Hitmen
 */

#include "robot/half_turn.hpp"

#include <algorithm>
#include <cmath>
#include <optional>

#include "pros/motors.hpp"
#include "pros/rtos.hpp"
#include "robot/config.hpp"

namespace robot::halfturn {

using sapphirelib::input::Button;
using sapphirelib::input::Controller;

namespace {

constexpr Button kButton = Button::y;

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

} // namespace

void update(Controller& controller) {
    // After a disable, X+UP's routine or autonomous: a Y still held needs a
    // fresh press to turn nonstop.
    if (controller.resumed()) stop();

    // A press only counts once the half turn before it has finished, so
    // presses on a jammed mechanism don't pile up half turns for it to spin
    // through once it's free. An ignored press can't turn it nonstop either.
    if (controller.pressed(kButton) && (!target || turnDone())) {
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
}

void stop() {
    spinArmed = false;
    if (spinning) finishSpin();
}

bool turn(int halfTurns) {
    if (!target) {
        const double position = motor().get_position();
        // Unplugged: nothing to turn, and nowhere to count half turns from.
        if (!std::isfinite(position)) return false;
        target = position;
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
