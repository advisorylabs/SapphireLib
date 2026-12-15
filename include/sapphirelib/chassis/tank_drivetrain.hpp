#pragma once

#include <atomic>
#include <cstdint>
#include <initializer_list>

#include "pros/rtos.hpp"
#include "sapphirelib/chassis/competition_watch.hpp"
#include "sapphirelib/chassis/drivetrain_config.hpp"
#include "sapphirelib/chassis/motor_group.hpp"
#include "sapphirelib/control/pid.hpp"
#include "sapphirelib/motion/boomerang_math.hpp"
#include "sapphirelib/motion/exit_tracker.hpp"
#include "sapphirelib/motion/holonomic_tracking.hpp"
#include "sapphirelib/motion/motion_config.hpp"
#include "sapphirelib/motion/path.hpp"
#include "sapphirelib/motion/tank_tracking.hpp"
#include "sapphirelib/motion/target_approach.hpp"
#include "sapphirelib/motion/trajectory.hpp"
#include "sapphirelib/motion/trajectory_config.hpp"
#include "sapphirelib/motion/turn_math.hpp"
#include "sapphirelib/motion/turn_profile.hpp"
#include "sapphirelib/odom/odometry.hpp"
#include "sapphirelib/sensors/imu.hpp"

namespace sapphirelib::chassis {

/**
 * @brief Tank (differential) drivetrain
 *
 * Works with just the IMU and drive encoders. For mecanum or X-drive, see HolonomicDrivetrain.
 * Every side motor on one side is driven together, however many there are: a six-motor drive
 * passes three ports a side
 *
 * The measured axis models (setAxisModels(), from Auto-Tune or TUNE.CFG) add velocity sticks
 * (setDriverInputMode()), approach() and followTrajectory()
 *
 * Every blocking motion returns a motion::MotionResult and logs a motion start/end event to the
 * running telemetry::Logger, if there is one
 */
class TankDrivetrain {
public:
    /**
     * @brief Construct a new TankDrivetrain
     *
     * @note blocks for about 2-3 seconds while the IMU calibrates, so build it from initialize(),
     * not at namespace scope
     *
     * @param leftPorts left motor ports. Negative reverses a motor
     * @param rightPorts right motor ports
     * @param gearset the drive motors' cartridge
     * @param imuPort IMU port
     * @param config wheel size, gear ratio, and driveDistance() heading correction
     * @param drivePIDConfig PID settings for distance motions
     * @param turnPIDConfig PID settings for turns
     * @param imuHeadingScale correction for the IMU's multi-turn drift. 1 by default; see
     * sensors::calibrateHeadingScale()
     *
     * @b Example
     * @code {.cpp}
     * sapphirelib::chassis::TankDrivetrain& drivetrain() {
     *     static sapphirelib::chassis::TankDrivetrain instance(
     *         {1, -2, 3}, // left motors
     *         {-4, 5, -6}, // right motors
     *         sapphirelib::chassis::Gearset::blue,
     *         10, // IMU port
     *         {.wheelDiameterIn = 3.25, .externalGearRatio = 1.0, .headingCorrectionKP = 0.4},
     *         {.gains = {.kP = 1.2, .kI = 0.0, .kD = 0.001}, .outputLimit = 12.0},   // drive
     *         {.gains = {.kP = 0.35, .kI = 0.0, .kD = 0.0002}, .outputLimit = 12.0}); // turn
     *     return instance;
     * }
     * @endcode
     */
    TankDrivetrain(std::initializer_list<std::int8_t> leftPorts,
                   std::initializer_list<std::int8_t> rightPorts, Gearset gearset,
                   std::uint8_t imuPort, DrivetrainConfig config, PID::Config drivePIDConfig,
                   PID::Config turnPIDConfig, double imuHeadingScale = 1.0);

    /**
     * @brief Drive with tank controls
     *
     * @param left left side, -1 to 1
     * @param right right side, -1 to 1
     *
     * @b Example
     * @code {.cpp}
     * drivetrain().tank(master.get_analog(ANALOG_LEFT_Y) / 127.0,
     *                   master.get_analog(ANALOG_RIGHT_Y) / 127.0);
     * @endcode
     */
    void tank(double left, double right);

    /**
     * @brief Drive with arcade controls
     *
     * The mix is scaled so neither side goes past maxVolts, keeping the ratio between them, so a
     * full stick turning still curves rather than flattening into a straight line. How each stick
     * becomes volts depends on setDriverInputMode()
     *
     * @param throttle forward/backward, -1 to 1
     * @param turn rotation, -1 to 1. Positive turns right (clockwise)
     * @param maxVolts the most either side gets, for a slower drive: past it, more stick doesn't
     * go any faster. Clamped to 12
     *
     * @b Example
     * @code {.cpp}
     * drivetrain().arcade(master.get_analog(ANALOG_LEFT_Y) / 127.0,
     *                     master.get_analog(ANALOG_RIGHT_X) / 127.0);
     * @endcode
     */
    void arcade(double throttle, double turn, double maxVolts = 12.0);

    /**
     * @brief Drive each axis at a voltage, before side mixing: left = forward + turn, right =
     * forward - turn
     *
     * Not affected by setDriverInputMode(), so it's for characterization runs, calibration spins,
     * and custom controllers. Scaled like arcade() so neither side goes past maxVolts
     *
     * @param forwardVolts forward/backward, in volts
     * @param turnVolts rotation, in volts. Positive turns right (clockwise)
     * @param maxVolts the most either side gets. Clamped to 12
     */
    void arcadeVolts(double forwardVolts, double turnVolts, double maxVolts = 12.0);

    /**
     * @brief Get the forward and turn voltage last commanded
     *
     * forward = (left + right) / 2, turn = (left - right) / 2, strafe is always 0. Covers driver
     * control and every autonomous motion. Before each motor's own 12V clamp. All zero after stop()
     *
     * @note safe to call from any task. The values are separate atomics, so a read can mix two
     * consecutive ticks
     *
     * @return AxisVolts forward, strafe, and turn volts
     */
    AxisVolts appliedAxisVolts() const;

    /**
     * @brief Set how arcade() turns stick input into motor output. Safe to call from any task
     *
     * @param mode voltage or velocity
     */
    void setDriverInputMode(DriverInputMode mode);

    /**
     * @brief Get the driver input mode
     */
    DriverInputMode driverInputMode() const;

    /**
     * @brief Set the measured axis models, for DriverInputMode::velocity and approach()
     *
     * Safe to call from any task, e.g. when a tuning run finishes during driver control
     *
     * @param models forward and turn models
     *
     * @b Example
     * @code {.cpp}
     * drivetrain().setAxisModels({
     *     .forward = {.kS = 0.30, .kV = 0.185, .kA = 0.035},
     *     .turn = {.kS = 0.90, .kV = 0.020, .kA = 0.0015},
     * });
     * @endcode
     */
    void setAxisModels(TankAxisModels models);

    /**
     * @brief Get the axis models
     */
    TankAxisModels axisModels() const;

    /**
     * @brief Drive straight forward or backward a distance
     *
     * Measures by the tracking wheels when setOdometry() has given it odometry: the distance along
     * the way the robot faced at the start, from odometry's raw pose (no localizer correction).
     * Without odometry, by the drive encoders, from where they read when it starts, without taring
     * them. The encoders also count the gears' backlash, which the PID chases at the stop. IMU
     * heading correction either way
     *
     * @param inches distance to drive, in inches. Negative drives backward
     * @param exit when the motion ends. errorThreshold is in inches
     * @return motion::MotionResult how the motion ended
     *
     * @b Example
     * @code {.cpp}
     * // drive forward 24 inches
     * drivetrain().driveDistance(24);
     * // back up 12 inches, giving up after 1.5 seconds
     * drivetrain().driveDistance(-12, {.timeoutMs = 1500});
     * @endcode
     */
    motion::MotionResult driveDistance(double inches, ExitConditions exit = ExitConditions{1.0});

    /**
     * @brief How far the drive wheels have rolled forward, by their encoders. Thread-safe
     *
     * What driveDistance() measures with when it has no odometry: both sides' average, in inches by
     * the drive wheel diameter and gear ratio. Cumulative since the motors were last tared, so take
     * the difference over a run
     *
     * @return double distance, in inches. Negative is backward
     */
    double forwardTravelIn() const;

    /**
     * @brief Get the drive wheel diameter distances are measured with. Thread-safe
     *
     * DrivetrainConfig::wheelDiameterIn, until setWheelDiameterIn()
     *
     * @return double diameter, in inches
     */
    double wheelDiameterIn() const;

    /**
     * @brief Change the drive wheel diameter, e.g. after calibrating it. Thread-safe
     *
     * forwardTravelIn() measures with it from its next reading. Not saved: put it in
     * DrivetrainConfig::wheelDiameterIn to keep it. See odom::calibrateWheelDiameterIn()
     *
     * @param wheelDiameterIn the new diameter, in inches. Ignored unless above 0
     */
    void setWheelDiameterIn(double wheelDiameterIn);

    /**
     * @brief Turn in place to a heading
     *
     * @param headingDeg target field heading, 0-360 degrees
     * @param exit when the motion ends. errorThreshold is in degrees, 2 by default
     * @param direction which way to turn. The short way by default; a turn of about 180 degrees
     * that has to go one way says so (see motion::DirectedTurn)
     * @return motion::MotionResult how the motion ended
     *
     * @b Example
     * @code {.cpp}
     * // turn to face 90 degrees
     * drivetrain().turnToHeading(90);
     * // turn around to 180, to the right even if left is a little shorter
     * drivetrain().turnToHeading(180, {2.0}, sapphirelib::motion::TurnDirection::clockwise);
     * @endcode
     */
    motion::MotionResult
    turnToHeading(double headingDeg, ExitConditions exit = ExitConditions{2.0},
                  motion::TurnDirection direction = motion::TurnDirection::shortest);

    /**
     * @brief Turn in place to a heading on a plan (see motion::TurnProfileConfig): the turn model's
     * feedforward along a motion::TurnProfile, plus the turn PID on how far the robot is off it,
     * then the target held as the turn above holds it. auton::turnTo() and turnToPoint() turn this
     * way with auton::Settings::turnProfile enabled; the PID page and Auto-Tune keep the PID alone
     *
     * The push floor and exit.minVolts wait for the plan's end: the feedforward already carries
     * kS, and either would undo its braking. exit.maxVolts lowers the plan's voltage budget too.
     * Without the turn model (setAxisModels()), or with the profile disabled, it's the turn above.
     * The start event logs the plan's length, profile_ms (0 for none)
     *
     * @param headingDeg target field heading, 0-360 degrees
     * @param exit when the motion ends. errorThreshold is in degrees
     * @param direction which way to turn
     * @param profile how to plan it
     * @return motion::MotionResult how the motion ended
     */
    motion::MotionResult turnToHeading(double headingDeg, ExitConditions exit,
                                       motion::TurnDirection direction,
                                       const motion::TurnProfileConfig& profile);

    /**
     * @brief Set the odometry used by the motions that don't take one
     *
     * @note set it once in initialize(), before any motion runs. The odometry must outlive the
     * drivetrain
     *
     * @param odometry the odometry. nullptr unsets it
     */
    void setOdometry(const odom::Odometry* odometry);

    /**
     * @brief Drive to a point on the field
     *
     * Turns toward the point while driving, driving only as hard as it faces the point (the cosine
     * of the turn left), so a point well off to the side is turned onto before it's driven to,
     * not circled. By default it backs up instead of spinning around when the point is more than
     * 90 degrees behind; a forward or reverse direction turns that end toward the point however
     * far round it is, and gives way to the shorter one within a few inches so an overshoot backs
     * (or creeps) onto the point instead of turning around. Once it's within
     * motion::kPointHoldRadiusIn and aimed to pass close by, it stops steering and drives straight
     * on along the heading it has there, backing up if it goes past (see
     * motion::holdsHeadingAtPoint()). Doesn't control the final heading; see moveToPose()
     *
     * @param xIn target x, in inches
     * @param yIn target y, in inches
     * @param odometry where to read the pose from
     * @param exit when the motion ends. errorThreshold is the distance to the point, in inches
     * @param direction which end leads. Whichever needs less turning by default
     * @return motion::MotionResult how the motion ended
     */
    motion::MotionResult
    moveToPoint(double xIn, double yIn, const odom::Odometry& odometry,
                ExitConditions exit = ExitConditions{1.0},
                motion::DriveDirection direction = motion::DriveDirection::automatic);

    /**
     * @brief Drive to a point on the field, using the odometry from setOdometry()
     *
     * @param xIn target x, in inches
     * @param yIn target y, in inches
     * @param exit when the motion ends. errorThreshold is the distance to the point, in inches
     * @param direction which end leads. Whichever needs less turning by default
     * @return motion::MotionResult how the motion ended. Aborted if no odometry was set
     *
     * @b Example
     * @code {.cpp}
     * // drive to (24, 24), and stop the routine if it didn't get there
     * if (!drivetrain().moveToPoint(24, 24).settled()) return;
     * // back up to (0, 0), even if it's ahead
     * drivetrain().moveToPoint(0, 0, {1.0}, sapphirelib::motion::DriveDirection::reverse);
     * @endcode
     */
    motion::MotionResult
    moveToPoint(double xIn, double yIn, ExitConditions exit = ExitConditions{1.0},
                motion::DriveDirection direction = motion::DriveDirection::automatic);

    /**
     * @brief Drive to a pose on the field with the boomerang controller
     *
     * Aims at a carrot point behind the target along its heading (see
     * motion::PoseExitConditions::boomerangLeadPct), so the chassis curves into the final heading
     * instead of turning in place most of the way. Whether it drives forward or backs in is picked
     * once, at the start, unless direction says which. Backing in, it still ends facing
     * headingDeg. Within exit.settleRadiusIn it settles: it heads for the point itself, then turns
     * in place to the final heading, which the exit also requires. See motion::boomerangStep()
     *
     * @param xIn target x, in inches
     * @param yIn target y, in inches
     * @param headingDeg target heading, in degrees
     * @param odometry where to read the pose from
     * @param exit when the motion ends
     * @param direction drive in forward or back in. Whichever needs less turning by default
     * @return motion::MotionResult how the motion ended. finalError is the distance to the point
     */
    motion::MotionResult
    moveToPose(double xIn, double yIn, double headingDeg, const odom::Odometry& odometry,
               motion::PoseExitConditions exit = {},
               motion::DriveDirection direction = motion::DriveDirection::automatic);

    /**
     * @brief Drive to a pose on the field, using the odometry from setOdometry()
     *
     * @param xIn target x, in inches
     * @param yIn target y, in inches
     * @param headingDeg target heading, in degrees
     * @param exit when the motion ends
     * @param direction drive in forward or back in. Whichever needs less turning by default
     * @return motion::MotionResult how the motion ended. Aborted if no odometry was set
     *
     * @b Example
     * @code {.cpp}
     * // curve into (24, 48) facing 90 degrees, with a tighter curve than the default
     * drivetrain().moveToPose(24, 48, 90, {.boomerangLeadPct = 0.4});
     * // back into (0, -24), ending facing 0
     * drivetrain().moveToPose(0, -24, 0, {}, sapphirelib::motion::DriveDirection::reverse);
     * @endcode
     */
    motion::MotionResult
    moveToPose(double xIn, double yIn, double headingDeg, motion::PoseExitConditions exit = {},
               motion::DriveDirection direction = motion::DriveDirection::automatic);

    /**
     * @brief Follow a path with pure pursuit
     *
     * Steers toward a point lookaheadIn ahead on the path at a constant voltage, then switches to
     * moveToPoint() for the last waypoint so it slows down and settles there. The path may end
     * where it starts, for a lap
     *
     * @param path the waypoints to follow
     * @param odometry where to read the pose from
     * @param config lookahead, speed, and exit settings
     * @return motion::MotionResult how the final approach ended. Timed out if the pursuit ran past
     * config.timeoutMs; aborted for an empty path
     */
    motion::MotionResult followPath(const motion::Path& path, const odom::Odometry& odometry,
                                    motion::PursuitConfig config);

    /**
     * @brief Follow a path with pure pursuit, using the odometry from setOdometry()
     *
     * @param path the waypoints to follow
     * @param config lookahead, speed, and exit settings
     * @return motion::MotionResult how the motion ended. Aborted if no odometry was set
     *
     * @b Example
     * @code {.cpp}
     * const sapphirelib::motion::Path path({{0, 0}, {0, 24}, {24, 48}});
     * drivetrain().followPath(path, {.lookaheadIn = 8.0, .cruiseVoltage = 8.0});
     * @endcode
     */
    motion::MotionResult followPath(const motion::Path& path, motion::PursuitConfig config);

    /**
     * @brief Drive onto a target, turning to face it, at a steady speed through it to an end a
     * little past it (see motion/target_approach.hpp)
     *
     * Takes over at the speed the robot already has. Every tick, refine (if given) may move the
     * target, a camera that sees it, say. Forward is the forward axis model's feedforward plus
     * trackingForwardPID() on how far the robot lags its speed reference; turn is
     * trackingTurnPID() on the heading error to the target, plus the turn model's static friction
     *
     * @note needs the forward axis model (setAxisModels()). Like every motion, it ends
     * (interrupted) if the competition mode changes under it
     *
     * @param target where the target is, as best known now
     * @param odometry where to read the pose and velocity from
     * @param config speeds, where it ends, and its timeout
     * @param refine called every tick with the pose, to move the target. Empty keeps it still
     * @return motion::MotionResult how the motion ended. finalError is the distance to the end.
     * Aborted without the forward model
     */
    motion::MotionResult approach(motion::FieldPoint target, const odom::Odometry& odometry,
                                  motion::ApproachConfig config = {},
                                  motion::ApproachRefiner refine = {});

    /**
     * @brief approach(), using the odometry from setOdometry()
     *
     * @return motion::MotionResult how the motion ended. Aborted if no odometry was set
     */
    motion::MotionResult approach(motion::FieldPoint target, motion::ApproachConfig config = {},
                                  motion::ApproachRefiner refine = {});

    /**
     * @brief Follow a planned trajectory (the TankAxisModels motion::generateTrajectory())
     *
     * Drives the plan's feedforward from the axis models plus the feedback law's correction
     * (setTrajectoryTracking(): RAMSETE by default, or the LTV unicycle law), so it turns back
     * onto the path when knocked off it. While the robot is more than config.maxLagIn behind, the
     * plan waits for it. At the end it holds the last point with drivePID() along its heading and
     * turnPID() on the heading, until both settle or config.overtimeMs past the plan's duration.
     * What's left to the side of the point can't be driven out, so it doesn't hold up the settle;
     * it's in finalError. Start it from the trajectory's first point (see Odometry::setPose())
     *
     * Chains carry on (TrajectoryFollowConfig::next) and hand off (until) as on
     * HolonomicDrivetrain::followTrajectory()
     *
     * @note needs the axis models (setAxisModels()). The trajectory must outlive the motion. Like
     * every motion, it ends (interrupted) if the competition mode changes under it
     *
     * @param trajectory the plan
     * @param odometry where to read the pose and velocity from
     * @param config thresholds, overtime, maxLagIn and the chain
     * @return motion::MotionResult how the motion ended. finalError is the distance to the last
     * point. Aborted for an empty trajectory or unmeasured axis models
     */
    motion::MotionResult followTrajectory(const motion::Trajectory& trajectory,
                                          const odom::Odometry& odometry,
                                          motion::TrajectoryFollowConfig config = {});

    /**
     * @brief Follow a planned trajectory, using the odometry from setOdometry()
     *
     * @return motion::MotionResult how the motion ended. Aborted if no odometry was set
     *
     * @b Example
     * @code {.cpp}
     * static const auto out =
     *     sapphirelib::motion::generateTrajectory(kOut, drivetrain().axisModels());
     * if (!out.ok) return; // the terminal and SD log say why
     * odometry().setPose({.xIn = 0, .yIn = 0, .headingDeg = 0});
     * drivetrain().followTrajectory(out.trajectory);
     * @endcode
     */
    motion::MotionResult followTrajectory(const motion::Trajectory& trajectory,
                                          motion::TrajectoryFollowConfig config = {});

    /**
     * @brief Get how far along the trajectory being followed is. Safe to call from any task; see
     * HolonomicDrivetrain::trajectoryProgress()
     */
    motion::TrajectoryProgress trajectoryProgress() const;

    /**
     * @brief Attach an observer that receives every trajectory and every tick of following it
     *
     * @note not synchronized: attach it before any motion runs
     *
     * @param observer the observer. nullptr detaches
     */
    void setTrajectoryObserver(motion::TrajectoryObserver* observer);

    /**
     * @brief Set followTrajectory()'s feedback law and its gains. Safe to call from any task; a
     * motion reads it as it starts
     *
     * @param tracking the law and gains
     */
    void setTrajectoryTracking(motion::TankTrackingConfig tracking);

    /**
     * @brief Get followTrajectory()'s feedback law and its gains
     */
    motion::TankTrackingConfig trajectoryTracking() const;

    /**
     * @brief Stop the drivetrain
     *
     * The mode stays set afterwards: a motor sent exactly 0V brakes by it, so driving from the
     * sticks after a motion should setBrakeMode(BrakeMode::coast) first
     *
     * @param mode brake mode to stop with. brake by default
     */
    void stop(BrakeMode mode = BrakeMode::brake);

    /**
     * @brief Set the brake mode every drive motor uses at exactly 0V, without stopping them
     *
     * @param mode coast, brake, or hold
     */
    void setBrakeMode(BrakeMode mode);

    /**
     * @brief Get the drivetrain's IMU, to share with an odom::Odometry instead of opening a second
     * one on the same port
     */
    sensors::Imu& imu();

    /**
     * @brief Get the PID used by distance motions, for live tuning (see gui::PidTunerPage)
     */
    PID& drivePID();

    /**
     * @brief Get the PID used by turns
     */
    PID& turnPID();

    /**
     * @brief Get approach()'s forward PID: volts per inch the robot lags its speed reference (D:
     * per in/s). Starts from the drive PID's settings
     */
    PID& trackingForwardPID();

    /**
     * @brief Get approach()'s turn PID: volts per degree of heading error. Starts from the turn
     * PID's settings
     */
    PID& trackingTurnPID();

private:
    MotorGroup left_;
    MotorGroup right_;
    sensors::Imu imu_;
    DrivetrainConfig config_;
    // config_.wheelDiameterIn, until setWheelDiameterIn(): an atomic, since motions on other tasks
    // read it while a calibration writes it
    std::atomic<double> wheelDiameterIn_;
    PID drivePID_;
    PID turnPID_;
    PID trackingForwardPID_;
    PID trackingTurnPID_;

    std::atomic<DriverInputMode> driverInputMode_{DriverInputMode::voltage};
    mutable pros::MutexVar<TankAxisModels> axisModels_;
    mutable pros::MutexVar<motion::TankTrackingConfig> trajectoryTracking_;

    // see setTrajectoryObserver()
    motion::TrajectoryObserver* trajectoryObserver_ = nullptr;

    // see trajectoryProgress(). Atomics for the same reason as the applied volts below
    std::atomic<bool> progressRunning_{false};
    std::atomic<std::size_t> progressSection_{0};
    std::atomic<double> progressDistanceIn_{0.0};
    std::atomic<double> progressTimeS_{0.0};
    std::atomic<bool> progressPaused_{false};
    std::atomic<std::size_t> progressPiece_{0};
    std::atomic<std::uint32_t> progressMotion_{0};

    // publish the follower's progress for trajectoryProgress()
    void publishProgress(const motion::TrajectoryProgress& progress);

    // see setOdometry()
    const odom::Odometry* odometry_ = nullptr;

    // see appliedAxisVolts(). Atomics, not a mutex, since PROS deletes competition tasks on every
    // mode change and a mutex held at that moment would stay locked
    std::atomic<double> appliedForwardVolts_{0.0};
    std::atomic<double> appliedTurnVolts_{0.0};

    // one stick, -1 to 1, to axis volts for the current DriverInputMode
    double stickVolts(double input, const MotorFeedforward& model) const;

    double degreesToInches(double degrees) const;

    // the IMU's rotation since construction, wrapped to 0-360. setPose() never shifts it, so
    // driveDistance()'s heading correction uses it
    double rotationHeadingDeg();

    // the one place the drive motors get a voltage, so appliedAxisVolts() sees every command
    void setSideVoltages(double leftVolts, double rightVolts);

    // mean of the two sides' encoders, in motor degrees
    double sideAverageDegrees() const;

    // moveToPoint()'s loop. Logs no events of its own, so followPath()'s final approach shows up
    // as part of the path
    motion::MotionResult approachPoint(double xIn, double yIn, const odom::Odometry& odometry,
                                       ExitConditions exit, motion::DriveDirection direction,
                                       const CompetitionWatch& watch);
};

} // namespace sapphirelib::chassis
