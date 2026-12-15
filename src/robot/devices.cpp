/**
 * \file devices.cpp
 *
 * Construction of the drivetrain, tracking wheels, and odometry, in the order
 * initialize() needs it. Ports and geometry come from config.hpp.
 *
 * Team 96671H: Hitmen
 */

#include "robot/devices.hpp"

#include "robot/config.hpp"
#include "robot/macros.hpp"
#include "robot/tune.hpp"
#include "sapphirelib/auton/auton.hpp"
#include "sapphirelib/util/log.hpp"

namespace robot {

using sapphirelib::PID;
using sapphirelib::chassis::DrivetrainConfig;
using sapphirelib::chassis::Gearset;
using sapphirelib::chassis::TankDrivetrain;
using sapphirelib::localization::DistanceSensorConfig;
using sapphirelib::localization::FieldMap;
using sapphirelib::localization::MonteCarloLocalizer;
using sapphirelib::odom::Odometry;
using sapphirelib::odom::OdometryConfig;
using sapphirelib::odom::Pose;
using sapphirelib::odom::RotationTrackingWheel;

TankDrivetrain& drivetrain() {
    // A six-wheel tank on four motors: two a side, front and back, driven
    // together. 2.75in wheels, omnis on the four corners and traction wheels
    // in the middle, so it turns about the middle pair and the traction wheels
    // keep it from being pushed sideways. Blue 600rpm cartridges geared down
    // to 450rpm at the wheels (kDriveGearRatio): the gearset must match the
    // cartridges, since forwardTravelIn() turns their encoder degrees into
    // inches by it and the ratio.
    static TankDrivetrain instance(
        {ports::kFrontLeft, ports::kBackLeft}, {ports::kFrontRight, ports::kBackRight},
        Gearset::blue, ports::kImu,
        // The min*Volts push a motion on until it's first within its exit
        // threshold, over what starts the robot moving that way from rest
        // (more than the axis model's kS, measured moving). Forward is 1.5V,
        // over the tank's Fwd kS of 1.18V; turn is the holonomic drive's (a
        // turn sat 5.5 degrees short at 1.5V until it timed out, SL000028, and
        // 2.5V finished 90 degree turns 1 degree short), over the tank's Turn
        // kS of 1.21V. TODO: check both on the tank. Lower one if its motions
        // overshoot the threshold, raise it if they still stall short.
        DrivetrainConfig{.wheelDiameterIn = kDriveWheelDiameterIn,
                         .externalGearRatio = kDriveGearRatio,
                         .headingCorrectionKP = 0.4,
                         .minForwardVolts = 1.5,
                         .minTurnVolts = 2.5},
        // The PID page's Drive and Turn entries: Auto-Tune's gains for the
        // tank, designed from its Fwd and Turn models (initDevices()) for a
        // 0.6s and 0.5s settle. kI/kD are continuous-time gains (per second),
        // not per control tick, see PIDGains' comment. approach()'s tracking
        // PIDs start from these too, and initDevices() gives them their own.
        /*drivePIDConfig=*/
        PID::Config{.gains = {.kP = 2.962, .kI = 0.0, .kD = 0.4453}, .outputLimit = 12.0},
        /*turnPIDConfig=*/
        PID::Config{.gains = {.kP = 0.3685, .kI = 0.0, .kD = 0.04463}, .outputLimit = 12.0},
        /*imuHeadingScale=*/1.00351229302558);
    return instance;
}

RotationTrackingWheel& verticalWheel() {
    // Dedicated tracking wheels on their own rotation sensors, the "IMU +
    // both wheels" odometry config (see Odometry's class comment).
    //
    // Vertical is reversed (negative port): on the test chassis, the
    // sensor's raw positive direction was backward, confirmed by driving
    // forward and watching Y decrease instead of increase on the Odom page,
    // so this negation isn't a stylistic choice, it's required for
    // Odometry's forward/backward sign to actually match the chassis's
    // forward direction. The competition robot keeps it until checked the
    // same way (see config.hpp); re-check it whenever this sensor is
    // re-mounted or swapped.
    static RotationTrackingWheel instance(ports::kVerticalTracking, kVerticalWheelDiameterIn);
    return instance;
}

RotationTrackingWheel& horizontalWheel() {
    static RotationTrackingWheel instance(ports::kHorizontalTracking, kHorizontalWheelDiameterIn);
    return instance;
}

Odometry& odometry() {
    // Calls drivetrain() and the wheel accessors itself, so the devices it
    // reads always exist first, even if something asks for odometry() before
    // initDevices() has run.
    static Odometry instance(
        Odometry::Sensors{
            .imu = &drivetrain().imu(), .vertical = &verticalWheel(), .horizontal = &horizontalWheel()},
        OdometryConfig{.verticalOffsetIn = kVerticalWheelOffsetIn,
                       .horizontalOffsetIn = kHorizontalWheelOffsetIn},
        // Also sets the shared IMU's field heading, so whichever way the
        // chassis faces at startup is heading 0 for turns too. An autonomous
        // routine that starts elsewhere calls odometry().setPose() first.
        Pose{.xIn = 0.0, .yIn = 0.0, .headingDeg = 0.0});
    return instance;
}

namespace {

// What the localizer's sensors can see: the perimeter, and Override's four
// loaders, fixed to red's and blue's walls. Each reaches 3.74in in from its
// wall, is 4.02in wide, and is centered 11.44in from an end wall (the
// manual's Appendix A). With only the walls to explain the front sensor
// reading a loader's face, the localizer put the robot 3.7in nearer the wall
// than it was (SL000028). A sensor sees a loader a little off its beam's center,
// which the localizer models as the beam's cone (BeamModel::coneHalfAngleDeg).
// Only the faces a sensor out on the field can see: the back one is the
// wall's.
//
// And what else the sensors see that stays put through autonomous, from the
// field as measured: the center goal (8.77in tall, so the sensors see the
// goal itself), the Pin standing in each medium (neutral) goal and in each
// of the Midfield's four Cups, and the Pins stacked on the alliance goal the
// Triple Pin routine scores on, which hold its preload from its first score
// on. The sensors are mounted above an empty alliance or medium goal, so a
// goal is seen only by the Pin in it, and a goal without one is left out.
// Each of them is a believable wall in the wrong place to a localizer that
// doesn't know it's there. The Cups and Pins standing on their own, and the
// wall groups, get picked up and pushed around, and stay out.
//
// The Toggles, on top of the middle of every wall, read the wall 3 to 4in
// long, not short (SL000040 head on; SL000070's back sensor 4in long at a
// slant, which pulled the pose 1.2in east and 3.8in south on the drive to
// the second Pin): blind stretches, so the localizer leaves out a reading
// whose beam lands on one (FieldMap::addBlindStretch()).
FieldMap fieldMap() {
    constexpr double kHalfIn = sapphirelib::localization::kVrcFieldSizeIn / 2.0;
    constexpr double kLoaderDepthIn = 3.74;
    constexpr double kLoaderFromEndWallIn = 11.44;
    constexpr double kLoaderHalfWidthIn = 4.02 / 2.0;
    FieldMap map = FieldMap::centered();
    for (const double side : {-1.0, 1.0}) {    // red's wall, then blue's
        for (const double end : {-1.0, 1.0}) { // the near end, then the far one
            const double wallX = side * kHalfIn;
            const double faceX = side * (kHalfIn - kLoaderDepthIn);
            const double nearY = end * (kHalfIn - kLoaderFromEndWallIn) - kLoaderHalfWidthIn;
            const double farY = nearY + 2.0 * kLoaderHalfWidthIn;
            map.addSegment({faceX, nearY, faceX, farY});
            map.addSegment({wallX, nearY, faceX, nearY});
            map.addSegment({wallX, farY, faceX, farY});
        }
    }
    // Goals and Cups sit on tile corners, 23.545in apart (the manual's Appendix A)
    constexpr double kTileIn = 23.545;
    const auto square = [&map](double xIn, double yIn, double acrossIn) {
        const double half = acrossIn / 2.0;
        map.addBox(xIn - half, yIn - half, xIn + half, yIn + half);
    };
    constexpr double kGoalAcrossIn = 5.61; // across the flats
    constexpr double kCupAcrossIn = 3.15;
    constexpr double kPinAcrossIn = 1.6;
    square(0.0, 0.0, kGoalAcrossIn); // the center goal
    constexpr double kMediumGoals[][2] = {{-1.0, 2.0}, {-2.0, 1.0}, {2.0, -1.0}, {1.0, -2.0}};
    for (const auto& goal : kMediumGoals) {
        square(goal[0] * kTileIn, goal[1] * kTileIn, kPinAcrossIn); // a medium goal's Pin
    }
    constexpr double kMidfieldCups[][2] = {{-1.0, 0.0}, {0.0, -1.0}, {0.0, 1.0}, {1.0, 0.0}};
    for (const auto& cup : kMidfieldCups) {
        square(cup[0] * kTileIn, cup[1] * kTileIn, kCupAcrossIn); // a Midfield Cup and its Pin
    }
    square(-2.0 * kTileIn, -kTileIn, kPinAcrossIn); // the Triple Pin's stack, on red's goal
    constexpr double kToggleHalfIn = 25.99 / 2.0;
    map.addBlindStretch({-kHalfIn, -kToggleHalfIn, -kHalfIn, kToggleHalfIn}); // red's wall
    map.addBlindStretch({kHalfIn, -kToggleHalfIn, kHalfIn, kToggleHalfIn});   // blue's
    map.addBlindStretch({-kToggleHalfIn, -kHalfIn, kToggleHalfIn, -kHalfIn}); // the near wall
    map.addBlindStretch({-kToggleHalfIn, kHalfIn, kToggleHalfIn, kHalfIn});   // the far wall
    return map;
}

} // namespace

MonteCarloLocalizer& localizer() {
    // Four distance sensors, one per side, watching the field walls. The
    // localizer moves its particles by odometry's own measured travel, weighs
    // them by how well they explain the four readings, and eases odometry's
    // pose toward the answer (Odometry::setPositionCorrection()), so every
    // moveToPoint()/moveToPose()/followPath() drives by the corrected pose
    // with the same Auto-Tuned PIDs. Heading stays the IMU's.
    //
    // The map is the perimeter, the four loaders, the center goal, the Midfield
    // Cups and the Pins the sensors can see (fieldMap() above), origin in the
    // middle of the field. Game elements get pushed around, and one in
    // the map where it no longer is does more harm than one missing from it:
    // a reading off something that isn't in the map is treated as an outlier,
    // and the other sensors carry on. Try a change in the simulator
    // (tools/sim) before the robot.
    //
    // The settings are LocalizerConfig's defaults with TUNE.CFG's mcl.* lines
    // on top (see tune.hpp): what the simulator's tuner found, and what the
    // telemetry analyzer refined from real matches, without a rebuild.
    static MonteCarloLocalizer instance(
        odometry(),
        {
            DistanceSensorConfig{.port = ports::kDistanceFront,
                                 .mount = {.forwardIn = kFrontSensorForwardIn,
                                           .rightIn = kFrontSensorRightIn,
                                           .facingDeg = 0.0}},
            DistanceSensorConfig{.port = ports::kDistanceRight,
                                 .mount = {.forwardIn = kRightSensorForwardIn,
                                           .rightIn = kRightSensorRightIn,
                                           .facingDeg = 90.0}},
            DistanceSensorConfig{.port = ports::kDistanceBack,
                                 .mount = {.forwardIn = kBackSensorForwardIn,
                                           .rightIn = kBackSensorRightIn,
                                           .facingDeg = 180.0}},
            DistanceSensorConfig{.port = ports::kDistanceLeft,
                                 .mount = {.forwardIn = kLeftSensorForwardIn,
                                           .rightIn = kLeftSensorRightIn,
                                           .facingDeg = 270.0}},
        },
        fieldMap(), localizerSettings());
    return instance;
}

void initDevices() {
    // Blocks until the IMU finishes calibrating (~2-3s).
    TankDrivetrain& chassis = drivetrain();
    if (chassis.imu().calibrated()) {
        SAPPHIRELIB_LOG_INFO("init", "chassis ready (IMU calibrated)");
    } else {
        // Headings read 0 until the IMU answers, so turns, heading hold and
        // odometry would all be quietly wrong. Say so here, in the one place
        // anyone reading the terminal at startup will look.
        SAPPHIRELIB_LOG_ERROR("init", "chassis ready, but the IMU on port %u didn't calibrate",
                              static_cast<unsigned>(ports::kImu));
    }
    odometry().startTask();
    SAPPHIRELIB_LOG_INFO("init", "odometry task started");

    // After odometry, which it reads. It corrects nothing until an auton's
    // setPose() puts the pose in field coordinates (LocalizerConfig::
    // waitForSetPose): before that, the pose is relative to wherever the robot
    // sat at startup, and the particles can only hunt for the robot, which in
    // the simulator briefly latched onto the wrong spot on the way.
    localizer().startTask(localizerPeriodMs());
    SAPPHIRELIB_LOG_INFO("init", "localizer task started");

    // The pose source for moveToPoint(x, y) and the other motions that don't
    // take one. Set here, before anything can run a motion, because it isn't
    // synchronized.
    chassis.setOdometry(&odometry());

    // The auton functions autons.cpp writes routines with (drive(),
    // moveToPoint(), resetBack(), ..., sapphirelib/auton/auton.hpp) drive
    // this drivetrain by this odometry, and reset off the walls with the
    // localizer's sensors. Override's loaders sit near the corners, on the
    // side walls, 3.74in deep, so a wall reset stays 16in clear of a corner:
    // the Triple Pin's back sensor, below the goal, landed its beam 18.7in from
    // the bottom-left corner when that routine reset there, and the 18in this
    // was dropped it a degree or an inch off (the simulator finds that cone clean, loader and all, an
    // inch and 3 degrees either way, at 16). A reset may move the robot up
    // to 60in, near enough no cap: odometry can drift past 8in over a
    // routine (SL000066, about 13in by the third Pin), and the old 8in cap
    // then threw out the very reset meant to fix it. Only a reading no drift
    // could explain is skipped, so keep a game element out of the beam.
    //
    // Autonomous's turns in place (turnTo(), turnToPoint()) run on a plan (2026-12-15): up to 360
    // deg/s, speeding up and slowing down at 1500 deg/s^2, on the turn model's feedforward with the
    // turn PID correcting, then the usual hold. The models say 3200 deg/s^2 at 10V from rest, but
    // the tank sped up about half as fast as its models on the bench (SL000117-123), so 1500
    // leaves it headroom. The lead is Auto-Tune's 21ms Turn delay. Simulator (the robot's turn
    // model): 90 deg settles in 0.63s (0.72 on the PID), 175 in 0.87 (0.91), 45 in 0.48 (0.57), at
    // most 0.3 deg past. Unchecked on the robot: compare each turnToHeading start's profile_ms with
    // its end's ms. If a turn lags its plan, lower the accel; turnProfile.enabled = false is the
    // PID. The PID page and Auto-Tune still turn on the PID alone.
    sapphirelib::auton::use(chassis, odometry(), &localizer(),
                            {.wallReset = {.cornerMarginIn = 16.0, .maxJumpIn = 60.0},
                             .turnProfile = {.enabled = true,
                                             .voltageBudget = 10.0,
                                             .maxVelocityDegPerS = 360.0,
                                             .maxAccelDegPerS2 = 1500.0,
                                             .maxDecelDegPerS2 = 1500.0,
                                             .feedforwardLeadS = 0.021}});

    // Lift and claw driver macros, see macros.hpp. Zeroes the lift's
    // encoders here, and driver control zeroes them again on every press of
    // the bottom switch.
    macros::initialize();

    // Auto-Tune's measured axis models for the tank (its readout and the SD
    // log print them), for velocity sticks and approach(): Fwd R2 0.998 with
    // 13ms of delay, Turn R2 0.999 with 21ms.
    // TUNE.CFG's model.* lines override them below.
    chassis.setAxisModels({
        .forward = {.kS = 1.178, .kV = 0.1641, .kA = 0.0313},
        .turn = {.kS = 1.207, .kV = 0.01855, .kA = 0.00271},
    });

    // approach()'s tracking PIDs (the PID page's Track F and Track T):
    // Auto-Tune's gains for the tank, for a 0.4s settle.
    // TUNE.CFG's pid.* lines override these below.
    chassis.trackingForwardPID().setGains({.kP = 6.665, .kI = 0.0, .kD = 0.7500});
    chassis.trackingTurnPID().setGains({.kP = 0.5758, .kI = 0.0, .kD = 0.06042});

    // TUNE.CFG's gains, axis models and lift gravity, over the values above
    // and in macros.cpp, now that everything it sets exists and before any
    // task runs a PID. A missing or rejected file changes nothing.
    applyTuneProfile();
}

} // namespace robot
