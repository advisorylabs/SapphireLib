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
constexpr std::int8_t kFrontLeft = 9;
constexpr std::int8_t kFrontRight = -19;
constexpr std::int8_t kBackLeft = 2;
constexpr std::int8_t kBackRight = -20;
constexpr std::uint8_t kImu = 4;

// --- Odometry tracking wheels (rotation sensors) ---
// Vertical is reversed, as it had to be on the test chassis; see its
// constructor in devices.cpp. TODO: confirm both on this robot: on the Odom
// page, facing 0, driving forward must raise Y, and pushing the robot to its
// right by hand must raise X (a tank can't strafe). Negate whichever one goes
// the wrong way.
constexpr std::int8_t kVerticalTracking = -6;
constexpr std::int8_t kHorizontalTracking = 3;

// --- Lift, claw, and side piston (macros.cpp) ---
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
constexpr std::array<std::int8_t, 3> kLiftMotors{14, -13, -10};
// A limit switch the lift presses at the bottom of its travel, on a 3-wire
// port. Each press zeroes the lift's encoders, and a lift heading for the
// bottom creeps down until it's pressed (only so far past where the encoders
// put the bottom, see macros.cpp).
constexpr char kLiftBottomSwitch = 'A';
// Sees a pin in the claw: autoClaw closes on it at the bottom, and the Branch
// autons pick their branch by it.
constexpr std::uint8_t kClawDistance = 15;
// The pistons, on 3-wire ports (not smart ports). R1 opens and closes the
// claw, a score opens it, and autoClaw closes it. Y pushes both side toggles
// out and pulls them back in, and each one out also fires on its own when its
// sensors see something (see Side toggles below, and macros.hpp).
constexpr char kClawPiston = 'B';
constexpr char kLeftTogglePiston = 'H';
constexpr char kRightTogglePiston = 'G';

// --- Localization distance sensors (devices.cpp) ---
// One per side, for Monte Carlo localization. The team calls them by
// compass point, with north the robot's front.
constexpr std::uint8_t kDistanceFront = 21;  // north
constexpr std::uint8_t kDistanceRight = 8; // east
constexpr std::uint8_t kDistanceBack = 11;  // south
constexpr std::uint8_t kDistanceLeft = 12;   // west

// --- Side toggles (macros.cpp) ---
// Each side's toggle fires when its distance sensor reads close enough and
// its optical sensor sees red, yellow or blue (macros.cpp's kToggle*). The
// distance sensors are the localizer's west and east ones above; give a
// toggle its own here if it gets one.
constexpr std::uint8_t kLeftToggleOptical = 17;
constexpr std::uint8_t kRightToggleOptical = 1; // on 18 until the AI Vision sensor took it
constexpr std::uint8_t kLeftToggleDistance = kDistanceLeft;
constexpr std::uint8_t kRightToggleDistance = kDistanceRight;

// --- AI Vision sensor (vision.cpp) ---
// Sees the yellow/yellow Pins with its own AI model of the game elements, for
// a routine's run onto one to steer by (vision.hpp). No routine does now: the
// Triple Pin's runs end in an approach() without a camera. Driver control
// never reads it, autoClaw included. It has to be
// running the competition model (VEXcode's AI Vision Utility sets that). The
// Diagnostics page checks it ("AI Vision sensor").
constexpr std::uint8_t kVision = 18;

} // namespace robot::ports

namespace robot {

// --- Practice mode (the Home page's Practice button, driver.cpp) ---
// While practice mode is on, pushing either drive stick (forward or turn)
// past this percent of full power cuts the drive motors' power, and it
// comes back once every drive stick is under it again. The percent is of
// the power the stick asks for, after the joystick curve, so it's what the
// motors would get. 100 never cuts.
constexpr double kPracticeMaxThrottlePct = 80.0;

// --- Drivetrain and odometry geometry ---
// All six drive wheels: omnis on the four corners, traction wheels on the
// middle pair. The PID page's Wheel calibration (Fwd) measures it; nominal
// until then.
constexpr double kDriveWheelDiameterIn = 2.75;
// Motor turns per wheel turn: blue 600rpm cartridges geared down to 450rpm at
// the wheels, about 65in/s at free speed. driveDistance() turns the motors'
// encoder degrees into inches by it.
constexpr double kDriveGearRatio = 600.0 / 450.0;

// Each tracking wheel's diameter: odometry distance along that wheel is
// directly proportional to it. The PID page's Wheel calibration (Fwd)
// measures the vertical one; it applies it until the program restarts, and
// the terminal logs it to copy here. A tank can't strafe, so nothing
// measures the horizontal one: it only rolls as the robot turns (which its
// offset, below, accounts for) or gets shoved sideways. Give it the
// vertical's number if they're the same wheel.
constexpr double kVerticalWheelDiameterIn = 2.043;
constexpr double kHorizontalWheelDiameterIn = 2.043;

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
constexpr double kVerticalWheelOffsetIn = -0.003365817853497911;
constexpr double kHorizontalWheelOffsetIn = 0.613249175547692;

// Where each localization distance sensor's face sits, measured from the
// tracking center (see DistanceSensorMount): inches forward (negative is
// behind) and right (negative is left). Measure to the face of the sensor,
// the spot its reading starts from; an inch off here is an inch of bias in
// the localizer's estimate along that sensor's direction. TODO: measure them;
// these are placeholders for sensors centered on each side of a ~14in chassis.
// Or measure them roughly and let the Odom page's "Calibrate Sensors" find
// them: it applies what it finds until the program restarts, and the terminal
// logs each sensor's {.forwardIn, .rightIn} to copy here. From a wall or a
// corner (no full field) it keeps one length from here, so measure it across
// the robot, face to face: front to back (kFrontSensorForwardIn -
// kBackSensorForwardIn) plus right to left (kRightSensorRightIn -
// kLeftSensorRightIn). It finds everything else, the tracking center too.
// In a box (kSensorCalibrationBox*In below) it finds that length as well.
constexpr double kFrontSensorForwardIn = 0.59;
constexpr double kFrontSensorRightIn = 3.99;
constexpr double kRightSensorForwardIn = -0.22;
constexpr double kRightSensorRightIn = 4.82;
constexpr double kBackSensorForwardIn = -1.86;
constexpr double kBackSensorRightIn = -4.49;
constexpr double kLeftSensorForwardIn = -0.85;
constexpr double kLeftSensorRightIn = -4.88;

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

// Where the AI Vision sensor's lens sits, from the tracking center: inches
// forward and right (as the distance sensors above), and which way it looks,
// degrees off the robot's front (positive turned right). With right and yaw
// both 0 the camera is on the robot's centerline looking straight ahead, so a
// Pin centered in its image is a Pin centered on the claw, which is what the
// steering aims for (vision.cpp). Mounted off the centerline or turned, set
// them and it still aims the claw, not the image's middle, at the Pin.
// TODO: measure all three; these are the centerline guess.
constexpr double kVisionForwardIn = -6.0;
constexpr double kVisionRightIn = 0.0;
constexpr double kVisionYawDeg = 0.0;

} // namespace robot
