/**
 * \file driver.cpp
 *
 * Driver control: stick shaping, split arcade driving, the X+UP testing
 * shortcut, and the LED buttons (X, UP, DOWN). The claw and
 * lift buttons are in macros.cpp.
 *
 * Team 96671H: Hitmen
 */

#include "robot/driver.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>

#include "pros/misc.hpp"
#include "robot/autocycle.hpp"
#include "robot/config.hpp"
#include "robot/devices.hpp"
#include "robot/half_turn.hpp"
#include "robot/leds.hpp"
#include "robot/macros.hpp"
#include "robot/screen.hpp"
#include "sapphirelib/control/joystick_curve.hpp"

namespace robot {

using sapphirelib::input::Axis;
using sapphirelib::input::Button;
using sapphirelib::input::Controller;

namespace {

constexpr double kJoystickCurve = 0.3; // 0 = linear, 1 = full cubic

// Sampled once per opcontrol tick. At namespace scope (not a local in
// opcontrol()) so its button history survives opcontrol() restarting, as
// PROS's own new-press flags do. The controller drops text sent faster than
// about every 50ms across all its lines, so writes are spaced 60ms; and
// opcontrol ticks every 20ms (kDriverLoopMs), so a gap over 100ms means it
// stopped and restarted in between. Constructing it makes no PROS calls, so
// static initialization is safe.
Controller master(pros::E_CONTROLLER_MASTER, {.resumeGapMs = 100, .screenIntervalMs = 60});

double stick(const Controller& controller, Axis axis) {
    return sapphirelib::curveJoystick(controller.axis(axis), kJoystickCurve);
}

// Practice mode, set from the Home page's button on the GUI's task, read here
// on opcontrol's. Off at startup.
std::atomic<bool> practice{false};
// Whether practice mode has the drive's power cut right now.
bool practiceCut = false;

// Whether practice mode cuts the drive this tick: any drive stick past
// kPracticeMaxThrottlePct, after the curve, so it's the power the motors
// would have been asked for. Rumbles once as it cuts.
bool practiceCutsPower(Controller& controller) {
    if (!practice.load()) {
        practiceCut = false;
        return false;
    }
    const double largest = std::max(std::fabs(stick(controller, Axis::leftY)),
                                    std::fabs(stick(controller, Axis::rightX)));
    const bool over = largest * 100.0 > kPracticeMaxThrottlePct;
    if (over && !practiceCut) controller.rumble(".");
    practiceCut = over;
    return over;
}

// Split arcade: the left stick drives forward and back, the right stick
// turns.
//
// axis() reads 0 while the controller is disconnected, so a dropped
// controller stops the chassis instead of leaving it on its last reading.
void driveArcade(const Controller& controller, double maxVolts) {
    drivetrain().arcade(stick(controller, Axis::leftY), stick(controller, Axis::rightX), maxVolts);
}

// X and UP on their own work the LEDs, but together they're X+UP's auton
// shortcut. So each acts as it's let go, and only if the other didn't go down
// at any point while it was held: whether it has, for the press in progress.
bool xSpoiled = false;
bool upSpoiled = false;

/// Whether `button` was tapped on its own: let go this tick, with `other` not
/// held at the same time at any point since it went down.
bool tappedAlone(const Controller& controller, Button button, Button other, bool& spoiled) {
    if (controller.pressed(button)) spoiled = false;
    if (controller.held(button) && controller.held(other)) spoiled = true;
    return controller.released(button) && !spoiled;
}

// Controller line 1 (macros.cpp has 0 and 2): the drive's state. Written
// every tick, so it also replaces the auto cycle's leg label once it ends.
void showDriveMode(Controller& controller) {
    controller.screen().setLine(1, practiceCut ? "PRACTICE: SLOW" : "DRIVE");
}

} // namespace

Controller& controller() { return master; }

void setPracticeMode(bool on) { practice.store(on); }

bool practiceMode() { return practice.load(); }

void drive(Controller& controller) {
    // Every tick, since anything that ran a motion (an auton, X+UP, the auto
    // cycle, a GUI routine) ended in stop(), which leaves the motors on brake.
    // A motor brakes whenever it's sent exactly 0V, and a side gets exactly 0V
    // whenever the sticks rest so its mix cancels (the right side when left Y
    // and right X read the same), so one side would stop dead and the other
    // coast.
    drivetrain().setBrakeMode(sapphirelib::chassis::BrakeMode::coast);

    if (practiceCutsPower(controller)) {
        // Zero volts, so the drive coasts, as with the power off.
        drivetrain().arcadeVolts(0.0, 0.0);
    } else {
        driveArcade(controller, macros::driveMaxVolts());
    }
    showDriveMode(controller);
}

void shortcuts(Controller& controller) {
    // The LEDs: X all off or back on, UP the white strobe, DOWN the showcase.
    // Ahead of X+UP below, so the tick it fires already counts X and UP as
    // spoiled.
    if (tappedAlone(controller, Button::x, Button::up, xSpoiled)) leds::toggleLeds();
    if (tappedAlone(controller, Button::up, Button::x, upSpoiled)) leds::toggleStrobe();
    if (controller.pressed(Button::down)) leds::toggleShowcase();

    // Both buttons, pressed in either order: combo() is true on the one tick
    // the second of them goes down while the other is held. On their own,
    // each only works the LEDs (above), so this can't fire by accident
    // mid-drive.
    if (!controller.combo(Button::x, Button::up)) return;

    // Only on the bench. On a competition switch or field, autonomous()
    // runs the routine for real, and this would block the driver period for
    // as long as the routine takes.
    if (pros::competition::is_connected()) return;

    // Nor on top of a GUI routine that's driving the chassis (a PID tuner
    // test or Auto-Tune run, the Odom page's calibration spin): the two would
    // fight over the drivetrain, spoiling both.
    if (screenBusy()) return;

    // Nor alongside the auto cycle: the routine's first motion would wait
    // for the cycle's to finish, and the cycle waits on the driver's buttons,
    // which nothing reads until the routine returns.
    autocycle::cancel();

    // Nothing calls macros::update() until the routine returns, and the
    // lift would otherwise keep its last command the whole time, and a held
    // Y's nonstop turn would never see Y let go.
    macros::stop();
    halfturn::stop();
    runSelectedAuton();
}

} // namespace robot
