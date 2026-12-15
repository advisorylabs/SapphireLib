/**
 * \file robot/half_turn.hpp
 *
 * Y's half turn and A's toggle grab, for the motor on config.hpp's
 * kHalfTurnMotor (port 4), which turns the toggles.
 *
 *   Y tap    Turns the motor half a turn (kHalfTurnStepDeg). Presses add
 *            up: one while it's still turning adds another half turn, so
 *            two quick taps turn it two half turns (and taps on a jammed
 *            mechanism line up for it to turn once it's free).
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
 *   A tap    The toggle grab (user 2026-12-15), driver control only:
 *              1. The motor runs backward at full power until its current
 *                 tops out (the toggles stopped on something; see
 *                 kToggleStallFraction in config.hpp), or for
 *                 kToggleReverseTimeoutMs at most.
 *              2. It keeps pushing backward at kToggleHoldPct (20%) until the
 *                 vertical tracking wheel has seen the robot drive
 *                 kToggleReleaseForwardIn (4in) forward from there.
 *              3. It turns forward to the next whole half turn ahead, the
 *                 toggles back at rest, as a half turn ends.
 *            A again before step 3 skips to it at once; A after that starts
 *            a new grab.
 *   Y beats A: a press of Y ends a grab on the spot (its half turn counting
 *            from the rest the grab turns back to), and A does nothing while
 *            Y is held.
 *
 * Autonomous turns it with turn(), counting the same half turns, so driver
 * control's Y carries on from where a routine left it. A Y held through a
 * disable, X+UP's routine or a dropped controller finishes its half turn
 * there, and only a fresh press of Y turns it nonstop again; a grab turns back
 * to rest. Every grab logs "halfturn" events (grab_reverse, grab_hold with
 * why=stall|timeout and the current, grab_release with why=).
 *
 * Team 96671H: Hitmen
 */

#pragma once

#include <cstdint>

#include "sapphirelib/input/controller.hpp"

namespace robot::halfturn {

/// For autonomous: turns the motor `halfTurns` more half turns on from where
/// it's headed, without waiting (waitForTurn() waits). Ends a nonstop turn
/// first. False with the motor unplugged, which turns nothing.
///
///   halfturn::turn(2);   // a full turn
bool turn(int halfTurns = 1);

/// Waits until the motor has finished its half turns (within
/// kHalfTurnDoneDeg of the end), or `timeoutMs` passes. True if it finished.
bool waitForTurn(std::uint32_t timeoutMs);

/// Call every opcontrol() loop tick, after controller.update(). Reads Y and A
/// and drives the motor.
void update(sapphirelib::input::Controller& controller);

/// Ends a nonstop turn at the next whole half turn, as letting go of Y does,
/// and makes Y need a fresh press to turn nonstop again; A's grab turns back
/// to rest. For disabled(), and for just before something runs a blocking
/// routine from opcontrol() (X+UP), where nothing calls update() to see Y let
/// go. A half turn in progress carries on to its end.
void stop();

} // namespace robot::halfturn
