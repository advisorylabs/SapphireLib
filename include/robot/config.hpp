/**
 * \file robot/config.hpp
 *
 * Where everything on 96671H's robot is plugged in, plus the drivetrain and
 * odometry geometry. Each port is written here and nowhere else: the
 * drivetrain, the tracking wheels, the driver macros, the Lift Testing auton,
 * the telemetry and the Diagnostics page all read these, so moving a cable
 * means changing one number, and adding or removing a lift motor one entry in
 * kLiftMotors. As everywhere in PROS, a negative smart port reverses the
 * device on it.
 *
 * Team 96671H: Hitmen
 */

#pragma once

#include <array>
#include <cstdint>

namespace robot::ports {

// --- Drivetrain (see devices.cpp) ---
// A six-wheel tank on four motors: two a side, front and back, driven
// together (TankDrivetrain), geared to all three of their side's wheels. The
// right side is reversed, as the holonomic drive's was.
//
// TODO: these are the old holonomic drive's four corner ports (its 11W
// motors; the 5.5W middle pair on 5 and 7 is gone), kept for the tank as a
// starting point; check them on this robot before it drives. A side's two
// motors are geared to each other, so one with the wrong sign doesn't just
// spin backward: it fights the other, stalls them both, and heats up. So
// check them one at a time first: with the wheels off the ground, unplug one
// of a side's two motors and push the left stick gently forward. That side's
// wheels must spin forward; if they don't, flip the sign of the one still
// plugged in. Then the other one. With all four in, full forward on the left
// stick must spin every wheel forward.
// 2026-11-28 port list from the team (signs as given; still check them as above).
constexpr std::int8_t kFrontLeft = -11;
constexpr std::int8_t kFrontRight = 19;
constexpr std::int8_t kBackLeft = -18;
constexpr std::int8_t kBackRight = 6;
constexpr std::uint8_t kImu = 7;

// --- Odometry tracking wheels (rotation sensors) ---
// Vertical is reversed, as it had to be on the test chassis; see its
// constructor in devices.cpp. TODO: confirm both on this robot: on the Odom
// page, facing 0, driving forward must raise Y, and pushing the robot to its
// right by hand must raise X (a tank can't strafe). Negate whichever one goes
// the wrong way.
// The horizontal wheel read positive moving left on 2026-11-28, so it was
// reversed (-10). By SL000154-157 (2026-12-09) it read the other way round:
// every in-place turn put 6.5in of sideways travel per radian into the pose
// (0.4in in SL000121-138), and the robot ended the Triple Pin's first leg
// 12in past where odometry had it. With it unreversed, the wall readings fit
// odometry alone to 0.8in (median, all four logs) instead of 6.6in. Something
// on the robot changed in between (the sensor remounted or swapped?): if
// it's put back, this goes back to -10. Check with the push test above.
constexpr std::int8_t kVerticalTracking = 13;
constexpr std::int8_t kHorizontalTracking = 10;

// --- Lift and claw (macros.cpp) ---
// The lift's motors, all driven together, as many as the lift has: add or
// remove one here and the lift, the Diagnostics page, the telemetry and the
// controller's motor readouts (LEFT) all follow. They're lettered A, B, C...
// in this order everywhere. + must be up for every one: motors geared
// straight to each other spin opposite ways, so one of each such pair is
// reversed, and with the signs wrong they fight each other and lock up. If L1
// in debug mode drives the lift down, negate them all.
//
// There's no lift sensor: the position is these motors' own encoders, in
// motor degrees, zeroed by the bottom switch below.
//
// After moving one, check each motor on its own (Diagnostics, then the LEFT
// readout's volts in debug mode).
// A on 16 spins clockwise to lift, B on 12 and C on 20 counterclockwise: the
// same pattern as before (A forward, B and C reversed). Check with L1 in debug.
constexpr std::array<std::int8_t, 3> kLiftMotors{16, -12, -20};
// A limit switch the lift presses at the bottom of its travel, on a 3-wire
// port. Each press zeroes the lift's encoders, and a lift heading for the
// bottom creeps down until it's pressed (only so far past where the encoders
// put the bottom, see macros.cpp).
constexpr char kLiftBottomSwitch = 'H';
// Sees a pin in the claw: autoClaw closes on it at the bottom, and the Branch
// autons pick their branch by it.
// TODO: not plugged in yet (2026-11-28); set the port when it is.
constexpr std::uint8_t kClawDistance = 14;
// The claw's piston, on a 3-wire port (not a smart port). R1 opens and closes
// the claw, a score opens it, and autoClaw closes it.
// On A since 2026-12-04.
constexpr char kClawPiston = 'A';

// --- Y's half turn (half_turn.hpp) ---
// The motor Y turns half a turn at a time. Its sign sets the way it turns: if
// Y turns it the wrong way, negate it.
constexpr std::int8_t kHalfTurnMotor = 4;

// --- Localization distance sensors (devices.cpp) ---
// One per side, for Monte Carlo localization. The team calls them by
// compass point, with north the robot's front.
constexpr std::uint8_t kDistanceFront = 5; // north
constexpr std::uint8_t kDistanceRight = 9; // east
constexpr std::uint8_t kDistanceBack = 8;  // south
constexpr std::uint8_t kDistanceLeft = 1;  // west

// --- LED strands (leds.cpp) ---
// ADI ports by number (1 = A ... 8 = H). Each side's Toggle strip (13 LEDs)
// and Brace strip (14) are chained into one strand on the ADI expander, the
// Toggle first, as on the old robot (2026-12-12). Which of a side's two ports
// is its Toggle, and which strip runs reversed, are unchecked: swap the pair,
// or flip kToggleReversed/kBraceReversed in leds.cpp, as the robot shows.
constexpr std::uint8_t kLedExpander = 17;
constexpr std::uint8_t kToggleLeftAdi = 4;
constexpr std::uint8_t kBraceLeftAdi = 5;
constexpr std::uint8_t kToggleRightAdi = 7;
constexpr std::uint8_t kBraceRightAdi = 8;
// The underglow, one 9-LED strip a side on the brain's own ADI ports.
constexpr std::uint8_t kUnderglowRightAdi = 3;
constexpr std::uint8_t kUnderglowLeftAdi = 4;

} // namespace robot::ports

namespace robot {

// --- Practice mode (the Home page's Practice button, driver.cpp) ---
// While practice mode is on, pushing either drive stick (forward or turn)
// past this percent of full power cuts the drive motors' power, and it
// comes back once every drive stick is under it again. The percent is of
// the power the stick asks for, after the joystick curve, so it's what the
// motors would get. 100 never cuts.
constexpr double kPracticeMaxThrottlePct = 60.0;

// --- Y's half turn (half_turn.hpp, on ports::kHalfTurnMotor) ---
// How long Y has to be held before the motor turns nonstop, in milliseconds.
// A press let go sooner is one half turn. 300 is L1 and L2's repeat delay.
constexpr std::uint32_t kHalfTurnHoldDelayMs = 0;
// How far one press turns it, in degrees of the motor's shaft. For half a
// turn of something geared off the motor, multiply by the gear ratio: 360 for
// a 2:1 reduction.
constexpr double kHalfTurnStepDeg = 90;
// How close to the end of its half turns the motor has to be, in degrees, for
// halfturn::waitForTurn() (autonomous) to count them finished. Y's presses
// don't wait for it: each one adds a half turn.
constexpr double kHalfTurnDoneDeg = 10.0;
// The motor's cartridge, by its free speed in rpm: 100 red, 200 green, 600
// blue. The motor counts its degrees by it, so the wrong one turns it the
// wrong amount (a blue cartridge set as green turns three times too far).
// TODO: check which cartridge is in the port 4 motor.
constexpr int kHalfTurnCartridgeRpm = 200;
// Speeds, in rpm of the motor's shaft, at most kHalfTurnCartridgeRpm: a half
// turn (and the end of a nonstop turn), and the nonstop turn while Y is held.
constexpr std::int32_t kHalfTurnRpm = 400;
constexpr std::int32_t kHalfTurnSpinRpm = 400;

// --- A's toggle grab (half_turn.hpp, the same motor as Y) ---
// A runs the toggles backward at full power until the motor's current tops out (it's stopped on
// something): at least this fraction of the motor's own current limit (get_current_limit(), 2.5A
// for an 11W motor), for kToggleStallMs in a row. The first kToggleSpinUpMs don't count: a motor
// starting from rest at 12V draws its limit too. If it never tops out, it holds anyway after
// kToggleReverseTimeoutMs.
constexpr double kToggleStallFraction = 0.9;
constexpr std::uint32_t kToggleStallMs = 60;
constexpr std::uint32_t kToggleSpinUpMs = 150;
constexpr std::uint32_t kToggleReverseTimeoutMs = 1500;
// Then it keeps pushing backward at this percent of full power (12V) until the vertical tracking
// wheel has seen the robot drive kToggleReleaseForwardIn forward from where the hold began, and
// turns the toggles forward to rest.
constexpr double kToggleHoldPct = 20.0;
constexpr double kToggleReleaseForwardIn = 4.0;

// --- Drivetrain and odometry geometry ---
// All six drive wheels: omnis on the four corners, traction wheels on the
// middle pair. The PID page's Wheel calibration (Fwd) measures it; nominal
// until then.
constexpr double kDriveWheelDiameterIn = 3.263;
// Motor turns per wheel turn: blue 600rpm cartridges geared down to 450rpm at
// the wheels, about 65in/s at free speed. forwardTravelIn() turns the motors'
// encoder degrees into inches by it.
constexpr double kDriveGearRatio = 600.0 / 450.0;

// Each tracking wheel's diameter: odometry distance along that wheel is
// directly proportional to it. The PID page's Wheel calibration (Fwd)
// measures the vertical one; it applies it until the program restarts, and
// the terminal logs it to copy here. A tank can't strafe, so nothing
// measures the horizontal one: it only rolls as the robot turns (which its
// offset, below, accounts for) or gets shoved sideways. Give it the
// vertical's number if they're the same wheel.
constexpr double kVerticalWheelDiameterIn = 1.968;
constexpr double kHorizontalWheelDiameterIn = 1.969;

// Each tracking wheel's mounting offset from the tracking center, in inches
// (see OdometryConfig). TODO: these are the test chassis's numbers, so they're
// wrong for the competition robot until it's measured: run the Odom page's
// "Calibrate Offsets", which applies what it measures to the running odometry
// and shows the numbers, but doesn't change this file: copy them in here to
// keep them.
//
// Mind the vertical wheel's sign, which is the opposite of what you'd guess
// (see OdometryConfig): positive is LEFT of center. A vertical wheel on the
// robot's right side rolls backward on a right turn, so it needs a negative
// offset. The horizontal wheel is the intuitive way round: positive is
// ahead. So 3.59 below says the vertical wheel is 3.59in left of center.
// Nothing records whether it was calibrated (which gets the sign right on
// its own) or measured by hand; if the wheel is really on the right, it
// should be -3.59, and every 90 degree turn is putting about 11in of
// phantom travel into the pose. TODO: check once on the robot: on the Odom
// page, spin in place a few turns and watch x/y, which should barely move;
// or run "Calibrate Offsets" and compare its signs with these.
// The horizontal one's 3.05 is from the logs, not Calibrate Offsets: the
// in-place turns of SL000121-138 (3.0) and SL000155-156 (3.1, its sign
// corrected).
constexpr double kVerticalWheelOffsetIn = 1.081640550823353;
constexpr double kHorizontalWheelOffsetIn = 3.410359314017805;

// Where each localization distance sensor's face sits, measured from the
// tracking center (see DistanceSensorMount): inches forward (negative is
// behind) and right (negative is left). Measure to the face of the sensor,
// the spot its reading starts from; an inch off here is an inch of bias in
// the localizer's estimate along that sensor's direction. These are from
// "Calibrate Sensors" in a corner (along the beam; sideways kept as measured).
// To redo them, measure roughly and let the Odom page's "Calibrate Sensors"
// find them: it applies what it finds until the program restarts, and the terminal
// logs each sensor's {.forwardIn, .rightIn} to copy here. From a wall or a
// corner (no full field) it keeps one length from here, so measure it across
// the robot, face to face: front to back (kFrontSensorForwardIn -
// kBackSensorForwardIn) plus right to left (kRightSensorRightIn -
// kLeftSensorRightIn). It finds everything else, the tracking center too.
// In a box (kSensorCalibrationBox*In below) it finds that length as well.
constexpr double kFrontSensorForwardIn = 2.18;
constexpr double kFrontSensorRightIn = 3.99;
constexpr double kRightSensorForwardIn = -0.22;
constexpr double kRightSensorRightIn = 3.60;
constexpr double kBackSensorForwardIn = 1.01;
constexpr double kBackSensorRightIn = -4.49;
constexpr double kLeftSensorForwardIn = -0.85;
constexpr double kLeftSensorRightIn = -5.35;

// Where "Calibrate Sensors" spins: 0 and 0 for a wall or a corner (keeping
// the one length above), or the inside of a box, wall to wall each way, in
// inches, which it measures that length against instead, so nothing on the
// robot needs a tape measure (see MountCalibrationConfig::boxWidthIn). The
// robot has to spin inside it a few inches off center, with the sensors
// mostly 8in or more from the walls: 36 to 48in suits most robots. A 20in
// box is too small (an 18in robot can't turn in it). Measure the box to the
// sixteenth: every 1/16in off moves every sensor 1/32in. Depth 0 with a
// width is two parallel walls that far apart, e.g. two field perimeter
// pieces facing each other.
constexpr double kSensorCalibrationBoxWidthIn = 0.0;
constexpr double kSensorCalibrationBoxDepthIn = 0.0;

} // namespace robot
