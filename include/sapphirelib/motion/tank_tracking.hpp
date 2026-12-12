#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>

#include "sapphirelib/chassis/drivetrain_config.hpp"
#include "sapphirelib/control/pid.hpp"
#include "sapphirelib/motion/exit_tracker.hpp"
#include "sapphirelib/motion/holonomic_tracking.hpp"
#include "sapphirelib/motion/trajectory.hpp"
#include "sapphirelib/motion/trajectory_config.hpp"
#include "sapphirelib/odom/pose.hpp"

/**
 * @brief Following a planned trajectory on a tank: a feedback law on the unicycle (a speed and a
 * turn rate, since a tank can't move sideways), turned into volts through the axis models
 *
 * Each tick the law takes the reference's speed and turn rate and the robot's error from it (in
 * the robot's frame: ahead, to the right, and heading) and gives the speed and turn rate to drive
 * at. A lateral error is taken out by turning toward the path, so it shrinks only while the
 * robot moves. The volts are the plan's feedforward, plus the correction times the models' kV,
 * plus an optional proportional term on the measured speed and turn rate.
 *
 * Everything here is plain math, unit-tested on a desktop. chassis::TankDrivetrain::
 * followTrajectory() runs it.
 */
namespace sapphirelib::motion {

/**
 * @brief Which feedback law steers a tank onto its trajectory
 */
enum class TankFeedback : std::uint8_t {
    /**
     * RAMSETE (WPILib's RamseteController): gains that scale with the reference's speed and turn
     * rate, so it corrects hard at speed and not at all at rest
     */
    ramsete,
    /**
     * the linear time-varying unicycle LQR (WPILib's LTVUnicycleController), with the
     * continuous-time gains in closed form: a forward gain that holds at rest, a lateral gain with
     * the reference's direction, and a heading gain that grows with speed
     */
    ltvUnicycle,
};

/**
 * @brief How TankDrivetrain::followTrajectory() corrects onto the plan
 *
 * @b Example
 * @code {.cpp}
 * // the LTV controller, letting 1in of lateral error ask for 60 deg/s of turning
 * drivetrain().setTrajectoryTracking({.feedback = sapphirelib::motion::TankFeedback::ltvUnicycle,
 *                                     .ltvMaxLateralErrorIn = 1.0,
 *                                     .ltvMaxTurnCorrectionDegPerS = 60.0});
 * @endcode
 */
struct TankTrackingConfig {
    /** the feedback law. RAMSETE by default */
    TankFeedback feedback = TankFeedback::ramsete;

    /**
     * RAMSETE's b, how hard it corrects, in rad^2 per square inch. 20 per square meter by default,
     * 10 times WPILib's 2, which is sized for an FRC robot: in the simulator's tank, WPILib's left
     * 2.5in at the end of a test path and this 0.75in. Above 0
     */
    double ramseteB = 20.0 / (39.37 * 39.37);
    /** RAMSETE's zeta, its damping, 0 to 1. 0.7 by default */
    double ramseteZeta = 0.7;

    /**
     * the LTV law's weights by Bryson's rule: the error each axis may have before its correction
     * is as costly as these. WPILib's defaults in inches and degrees (0.0625m, 2 rad; 1m/s, 2
     * rad/s), but the lateral error's halved to 2.46in (0.0625m), which halved the simulator's end
     * error. Each above 0
     */
    double ltvMaxForwardErrorIn = 2.46;
    /** see ltvMaxForwardErrorIn: the lateral error, in inches */
    double ltvMaxLateralErrorIn = 2.46;
    /** see ltvMaxForwardErrorIn: the heading error, in degrees */
    double ltvMaxHeadingErrorDeg = 114.6;
    /** see ltvMaxForwardErrorIn: the speed correction, in inches per second */
    double ltvMaxSpeedCorrectionInPerS = 39.37;
    /** see ltvMaxForwardErrorIn: the turn rate correction, in degrees per second */
    double ltvMaxTurnCorrectionDegPerS = 114.6;

    /**
     * volts per inch per second the robot's measured forward speed is short of the law's, on top
     * of the feedforward: makes up for a model that's off. 0.1 by default; 0 trusts the model
     */
    double forwardVelocityKP = 0.1;
    /** volts per degree per second the measured turn rate is short of the law's. 0.01 by default */
    double turnVelocityKP = 0.01;
};

/**
 * @brief What a tank's feedback law asks for: a forward speed and a turn rate
 */
struct UnicycleCommand {
    /** forward speed, in inches per second. Negative backs up */
    double forwardInPerS = 0.0;
    /** turn rate, in degrees per second, clockwise positive */
    double turnDegPerS = 0.0;
};

/**
 * @brief RAMSETE: the speed and turn rate to get back onto the reference
 *
 * v = vr cos(e_heading) + k e_ahead; w = wr + k e_heading + b vr sinc(e_heading) e_right, with
 * k = 2 zeta sqrt(wr^2 + b vr^2)
 *
 * @param reference the planned state (its forwardInPerS and omegaDegPerS)
 * @param errors the robot's error from it (trackingErrors())
 * @param b how hard it corrects, in rad^2/in^2
 * @param zeta its damping
 * @return UnicycleCommand the speed and turn rate
 */
UnicycleCommand ramseteCommand(const TrajectorySample& reference, const TrackingErrors& errors,
                               double b, double zeta);

/**
 * @brief The LTV unicycle law: the speed and turn rate to get back onto the reference
 *
 * v = vr + kx e_ahead; w = wr + ky e_right + kh e_heading, with kx = maxSpeed/maxForward,
 * ky = sign(vr) maxTurn/maxLateral, kh = sqrt((maxTurn/maxHeading)^2 + 2 |vr| maxTurn/maxLateral):
 * the continuous-time LQR gains of the unicycle linearized about the reference
 *
 * @param reference the planned state
 * @param errors the robot's error from it
 * @param config the ltv weights
 * @return UnicycleCommand the speed and turn rate
 */
UnicycleCommand ltvUnicycleCommand(const TrajectorySample& reference, const TrackingErrors& errors,
                                   const TankTrackingConfig& config);

/**
 * @brief Whichever law config.feedback names
 */
UnicycleCommand unicycleCommand(const TrajectorySample& reference, const TrackingErrors& errors,
                                const TankTrackingConfig& config);

/**
 * @brief TankDrivetrain::followTrajectory()'s control loop, without the hardware
 *
 * Each tick: advance the plan's clock (holding it while the robot is more than maxLagIn behind),
 * sample the reference, and command the plan's feedforward plus the feedback law's correction
 * (unicycleCommand()). After the plan ends it holds the last point, a PD on the error along its
 * heading and one on its heading, until both settle, they stop closing in (stallMs) or the
 * overtime runs out. A tank can't move sideways, so what's left to the side of the last point
 * doesn't hold up the settle (but it is in the result's finalError). The clock only waits for
 * the robot while the reference is moving: RAMSETE's feedback fades out at a stop
 *
 * Chains of trajectories (TrajectoryFollowConfig::next) carry on as TrajectoryFollower's do.
 * The PIDs are borrowed for the motion; it resets them in begin()
 */
class TankTrajectoryFollower {
public:
    /**
     * @brief Construct a new TankTrajectoryFollower
     *
     * @param forwardHold the PID that holds the last point along the heading: volts per inch
     * @param turnHold the PID that holds the last heading: volts per degree
     */
    TankTrajectoryFollower(PID& forwardHold, PID& turnHold);

    /**
     * @brief Start following a trajectory
     *
     * @param trajectory the plan, from the TankAxisModels generateTrajectory(). Must outlive the
     * motion, and must not be empty
     * @param models the chassis's axis models, for the feedforward
     * @param config thresholds, overtime, maxLagIn and the chain
     * @param tracking the feedback law
     * @param nowMs the time, in milliseconds
     */
    void begin(const Trajectory& trajectory, const chassis::TankAxisModels& models,
               TrajectoryFollowConfig config, TankTrackingConfig tracking, std::uint32_t nowMs);

    /**
     * @brief Run one tick
     *
     * @param pose the robot's pose
     * @param velocity the robot's measured field velocity
     * @param nowMs the time, in milliseconds
     * @return TrackingTick what to command (volts: forward and turn, before side mixing), and why
     */
    TrackingTick update(const odom::Pose& pose, const odom::Velocity& velocity,
                        std::uint32_t nowMs);

    /** @brief Get why the motion should stop: running until it should */
    ExitReason reason() const;

    /** @brief Get how the motion went: its reason, the distance to the last point, how long */
    MotionResult result() const;

    /**
     * @brief Whether it ended into the next motion (TrajectoryFollowConfig::chain): the motors
     * stay on, for that motion to take over
     */
    bool chainedOut() const;

    /** @brief Get how far along the plan the follower is */
    TrajectoryProgress progress() const;

    /** @brief Get the trajectory being followed (the one a chain carried on into, if it has) */
    const Trajectory& trajectory() const;

    /** @brief Get when the trajectory being followed starts on the plan's clock, in seconds */
    double pieceStartS() const;

    /** @brief Get the number the first section of the trajectory being followed has */
    std::size_t pieceFirstSection() const;

private:
    PID& forwardHold_;
    PID& turnHold_;
    const Trajectory* trajectory_ = nullptr;
    chassis::HolonomicAxisModels models_;
    TrajectoryFollowConfig config_;
    TankTrackingConfig tracking_;
    std::optional<ExitTracker> tracker_;
    ExitReason reason_ = ExitReason::running;
    double referenceTimeS_ = 0.0;
    double lastAlongTrackIn_ = 0.0;
    std::uint32_t lastMs_ = 0;
    bool started_ = false;
    bool wasHolding_ = false;
    // holding, or the plan paused waiting for the robot: where stallMs watches it
    bool wasStuck_ = false;
    double finalErrorIn_ = 0.0;
    TrajectoryProgress progress_;
    std::size_t piece_ = 0;
    double pieceStartS_ = 0.0;
    std::size_t pieceFirstSection_ = 0;
    double pieceStartIn_ = 0.0;
    bool chainEnded_ = false;
    // when the hold last saw the robot closing in, and its errors then
    // (TrajectoryFollowConfig::stallMs)
    std::uint32_t holdMovingMs_ = 0;
    double holdBestForwardIn_ = 0.0;
    double holdBestHeadingDeg_ = 0.0;
    bool chainedOut_ = false;
};

} // namespace sapphirelib::motion
