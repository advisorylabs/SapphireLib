/**
 * \file robot/half_turn.hpp
 *
 * Y's half turn, for the motor on config.hpp's kHalfTurnMotor (port 4).
 *
 *   Y tap    Turns the motor half a turn (kHalfTurnStepDeg, 180 degrees).
 *            A press while it's still turning is ignored: Y only takes the
 *            next press once the half turn before it has finished (within
 *            kHalfTurnDoneDeg of its end), so pressing Y on a jammed
 *            mechanism doesn't line up half turns for it to spin through
 *            once it's free.
 *   Y hold   Held kHalfTurnHoldDelayMs (config.hpp) or longer, it turns
 *            nonstop at kHalfTurnSpinRpm for as long as Y stays down. Let go
 *            and it finishes the half turn it's in: it stops at the next
 *            whole half turn ahead, never going back.
 *
 * Half turns count from where the motor was at the first press, so it always
 * stops at one of the same two places, and holds there on the motor's own
 * position loop. It only turns one way: negate kHalfTurnMotor to turn the
 * other way.
 *
 * Driver control only: nothing in autonomous moves it. A Y held through a
 * disable, X+UP's routine or a dropped controller finishes its half turn
 * there, and only a fresh press of Y turns it nonstop again.
 *
 * Team 96671H: Hitmen
 */

#pragma once

#include "sapphirelib/input/controller.hpp"

namespace robot::halfturn {

/// Call every opcontrol() loop tick, after controller.update(). Reads Y and
/// drives the motor.
void update(sapphirelib::input::Controller& controller);

/// Ends a nonstop turn at the next whole half turn, as letting go of Y does,
/// and makes Y need a fresh press to turn nonstop again. For disabled(), and
/// for just before something runs a blocking routine from opcontrol() (X+UP),
/// where nothing calls update() to see Y let go. A half turn in progress
/// carries on to its end.
void stop();

} // namespace robot::halfturn
