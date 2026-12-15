#include "sapphirelib/chassis/tank_drivetrain.hpp"

#include <algorithm>
#include <cmath>
#include <optional>
#include <utility>

#include "pros/rtos.hpp"
#include "sapphirelib/chassis/competition_watch.hpp"
#include "sapphirelib/chassis/push_floor.hpp"
#include "sapphirelib/motion/boomerang_math.hpp"
#include "sapphirelib/motion/pure_pursuit_math.hpp"
#include "sapphirelib/motion/turn_math.hpp"
#include "sapphirelib/sensors/imu_scale_math.hpp"
#include "sapphirelib/telemetry/event.hpp"
#include "sapphirelib/util/angle.hpp"
#include "sapphirelib/util/log.hpp"

namespace sapphirelib::chassis {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;
constexpr std::uint32_t kLoopDelayMs = 10;

// how close moveToPoint()'s forced direction gives way to the shorter one, in inches: right by the
// point the bearing to it is noise, and an overshoot would otherwise turn the robot round to come
// back
constexpr double kFreeSteerRadiusIn = 3.0;

constexpr const char* kNoOdometry = "no odometry - call setOdometry() first, or pass one";

// full motor voltage: the scale between -1 to 1 sticks and volts in DriverInputMode::voltage
constexpr double kFullScaleVolts = 12.0;

// stick magnitude that counts as centered in DriverInputMode::velocity, see stickVolts()
constexpr double kVelocityModeDeadband = 0.03;

// one tick's side volts, scaled down together (never up) so neither side goes past maxVolts,
// keeping the ratio between them. At 12V or more they're left alone: each motor's own clamp has
// always done that job
struct SideVolts {
    double left;
    double right;
};

SideVolts capSides(double leftVolts, double rightVolts, double maxVolts) {
    if (!(maxVolts < kFullScaleVolts)) return {leftVolts, rightVolts};
    const double largest = std::max(std::fabs(leftVolts), std::fabs(rightVolts));
    const double ceiling = std::max(maxVolts, 0.0);
    if (largest <= ceiling) return {leftVolts, rightVolts};
    return {leftVolts * ceiling / largest, rightVolts * ceiling / largest};
}

// volts raised to at least minVolts toward the error, braking or not, until the motion has got
// within its threshold (reached, as of the tick before: the tick it gets there still sends
// minVolts, which a chained motion leaves running into the next). See ExitConditions::minVolts
double keepSpeed(double volts, double error, double minVolts, bool reached) {
    if (reached || !(minVolts > 0.0) || (volts * error > 0.0 && std::fabs(volts) >= minVolts)) {
        return volts;
    }
    return std::copysign(minVolts, error);
}

// how long the error must stay within threshold: no time at all for a chained motion, which ends
// on the first tick it's there (see ExitConditions::chain)
template <class Exit> std::uint32_t settleMs(const Exit& exit) {
    return exit.chain ? 0 : exit.settleTimeMs;
}

// whether a motion leaves the motors running for the next one: a chained one that got there
template <class Exit> bool chainsOn(const Exit& exit, motion::ExitReason reason) {
    return exit.chain && reason == motion::ExitReason::settled;
}

// log a motion's end event and return its result
motion::MotionResult finishMotion(const char* kind, const motion::MotionResult& result) {
    telemetry::event("motion", "end,%s,reason=%s,error=%.3f,ms=%u", kind,
                     motion::exitReasonName(result.reason), result.finalError,
                     static_cast<unsigned>(result.elapsedMs));
    return result;
}

// for a motion that can't start (no odometry, an empty path): print why, and still log a
// start/end pair so the log shows it was asked for
motion::MotionResult abortMotion(const char* kind, const char* why) {
    SAPPHIRELIB_LOG_ERROR("motion", "%s: %s", kind, why);
    telemetry::event("motion", "start,%s", kind);
    return finishMotion(kind, motion::MotionResult{.reason = motion::ExitReason::aborted});
}

// how far the robot has driven along the way it faced when this was made, by odometry's raw pose:
// the tracking wheels, which only roll when the chassis does. driveDistance() measures with it.
// The drive motors' encoders also count the gears' backlash: at a stop they rocked +-0.15in at
// 14Hz while the chassis glided to rest (SL000133-136), and the PID's derivative chasing that sent
// up to +-11V. Raw, so a localizer correction easing in isn't travel. A setPose() part way (a wall
// reset from another task) keeps what had been driven and measures on from the new pose
class RawTravel {
public:
    explicit RawTravel(const odom::Odometry& odometry) : odometry_(odometry) {
        const odom::Odometry::Snapshot first = odometry.snapshot();
        start_ = first.rawPose;
        last_ = first.rawPose;
        headingDeg_ = first.rawPose.headingDeg;
        resetCount_ = first.resetCount;
    }

    double inches() {
        const odom::Odometry::Snapshot snapshot = odometry_.snapshot();
        if (snapshot.resetCount != resetCount_) {
            // a new frame, which may be turned from the old: the way it measures along turns with
            // it (by the jump in heading, since the robot hardly turns in a tick)
            bankedIn_ += along(last_);
            headingDeg_ += snapshot.rawPose.headingDeg - last_.headingDeg;
            start_ = snapshot.rawPose;
            resetCount_ = snapshot.resetCount;
        }
        last_ = snapshot.rawPose;
        return bankedIn_ + along(last_);
    }

private:
    double along(const odom::Pose& pose) const {
        const double headingRad = headingDeg_ * kDegToRad;
        return (pose.xIn - start_.xIn) * std::sin(headingRad) +
               (pose.yIn - start_.yIn) * std::cos(headingRad);
    }

    const odom::Odometry& odometry_;
    odom::Pose start_;
    odom::Pose last_;
    double headingDeg_ = 0.0;
    double bankedIn_ = 0.0;
    std::uint32_t resetCount_ = 0;
};

} // namespace

TankDrivetrain::TankDrivetrain(std::initializer_list<std::int8_t> leftPorts,
                               std::initializer_list<std::int8_t> rightPorts, Gearset gearset,
                               std::uint8_t imuPort, DrivetrainConfig config,
                               PID::Config drivePIDConfig, PID::Config turnPIDConfig,
                               double imuHeadingScale)
    : left_(leftPorts, gearset), right_(rightPorts, gearset), imu_(imuPort, imuHeadingScale),
      config_(config), wheelDiameterIn_(config.wheelDiameterIn), drivePID_(drivePIDConfig),
      turnPID_(turnPIDConfig), trackingForwardPID_(drivePIDConfig),
      trackingTurnPID_(turnPIDConfig) {}

sensors::Imu& TankDrivetrain::imu() { return imu_; }

PID& TankDrivetrain::drivePID() { return drivePID_; }

PID& TankDrivetrain::turnPID() { return turnPID_; }

PID& TankDrivetrain::trackingForwardPID() { return trackingForwardPID_; }

PID& TankDrivetrain::trackingTurnPID() { return trackingTurnPID_; }

void TankDrivetrain::setDriverInputMode(DriverInputMode mode) { driverInputMode_.store(mode); }

DriverInputMode TankDrivetrain::driverInputMode() const { return driverInputMode_.load(); }

void TankDrivetrain::setAxisModels(TankAxisModels models) { *axisModels_.lock() = models; }

TankAxisModels TankDrivetrain::axisModels() const { return *axisModels_.lock(); }

void TankDrivetrain::setOdometry(const odom::Odometry* odometry) { odometry_ = odometry; }

AxisVolts TankDrivetrain::appliedAxisVolts() const {
    return AxisVolts{
        .forward = appliedForwardVolts_.load(), .strafe = 0.0, .turn = appliedTurnVolts_.load()};
}

void TankDrivetrain::setSideVoltages(double leftVolts, double rightVolts) {
    left_.moveVoltage(leftVolts);
    right_.moveVoltage(rightVolts);

    // every caller mixes left = forward + turn, right = forward - turn, so this gets back exactly
    // what was asked for
    appliedForwardVolts_.store((leftVolts + rightVolts) / 2.0);
    appliedTurnVolts_.store((leftVolts - rightVolts) / 2.0);
}

void TankDrivetrain::tank(double left, double right) { setSideVoltages(left * 12.0, right * 12.0); }

void TankDrivetrain::arcadeVolts(double forwardVolts, double turnVolts, double maxVolts) {
    const double left = forwardVolts + turnVolts;
    const double right = forwardVolts - turnVolts;

    // scale both sides down (never up) so neither goes past the ceiling, keeping the ratio
    const double ceiling = std::clamp(maxVolts, 1e-6, kFullScaleVolts);
    const double largest = std::max({std::fabs(left), std::fabs(right), ceiling}) / ceiling;
    setSideVoltages(left / largest, right / largest);
}

double TankDrivetrain::stickVolts(double input, const MotorFeedforward& model) const {
    if (driverInputMode_.load() != DriverInputMode::velocity || !model.valid()) {
        return input * kFullScaleVolts;
    }

    // a resting stick still reads a count or two, which would add all of kS and creep the chassis,
    // so centered has to mean exactly zero
    if (std::fabs(input) < kVelocityModeDeadband) return 0.0;

    // full stick asks for the speed 12V reaches, so this mode never costs top speed
    const double clamped = std::clamp(input, -1.0, 1.0);
    return model.volts(clamped * model.maxVelocity(kFullScaleVolts));
}

void TankDrivetrain::arcade(double throttle, double turn, double maxVolts) {
    const TankAxisModels models = axisModels();
    arcadeVolts(stickVolts(throttle, models.forward), stickVolts(turn, models.turn), maxVolts);
}

double TankDrivetrain::rotationHeadingDeg() {
    return sensors::wrapDegrees360(imu_.getCumulativeHeadingDeg());
}

double TankDrivetrain::degreesToInches(double degrees) const {
    const double wheelCircumferenceIn = wheelDiameterIn_.load() * kPi;
    return (degrees / 360.0 / config_.externalGearRatio) * wheelCircumferenceIn;
}

double TankDrivetrain::forwardTravelIn() const { return degreesToInches(sideAverageDegrees()); }

double TankDrivetrain::wheelDiameterIn() const { return wheelDiameterIn_.load(); }

void TankDrivetrain::setWheelDiameterIn(double wheelDiameterIn) {
    // the negated comparison also turns away NaN
    if (!(wheelDiameterIn > 0.0)) return;
    wheelDiameterIn_.store(wheelDiameterIn);
}

double TankDrivetrain::sideAverageDegrees() const {
    return (left_.getPositionDegrees() + right_.getPositionDegrees()) / 2.0;
}

motion::MotionResult TankDrivetrain::driveDistance(double inches, ExitConditions exit) {
    // the tracking wheels when there's odometry (see RawTravel), the drive encoders without
    const odom::Odometry* odometry = odometry_;
    telemetry::event("motion",
                     "start,driveDistance,target_in=%.3f,threshold=%.3f,settle_ms=%u,timeout_ms=%u,"
                     "by=%s",
                     inches, exit.errorThreshold, static_cast<unsigned>(exit.settleTimeMs),
                     static_cast<unsigned>(exit.timeoutMs),
                     odometry != nullptr ? "odometry" : "encoders");

    // rotation frame, so a setPose() from another task doesn't look like a heading error
    const double startHeading = rotationHeadingDeg();

    // measure from where the encoders read now instead of taring them. A tare would also zero
    // any MotorGroupTrackingWheel on these motors and make odometry jump
    const CompetitionWatch watch;
    const double startDegrees = sideAverageDegrees();
    std::optional<RawTravel> tracked;
    if (odometry != nullptr) tracked.emplace(*odometry);
    drivePID_.reset();

    motion::ExitTracker tracker(settleMs(exit), exit.timeoutMs, pros::millis());
    motion::ExitReason reason = motion::ExitReason::running;
    double finalErrorIn = 0.0;
    // whether the push floor is off, see pushFloorReached(); whether it has been within its
    // threshold yet, see keepSpeed()
    bool reached = false;
    bool everReached = false;

    while (true) {
        const double traveledInches =
            tracked ? tracked->inches() : degreesToInches(sideAverageDegrees() - startDegrees);
        const double error = inches - traveledInches;
        reached = pushFloorReached(reached, error, exit.errorThreshold);

        const double output = keepSpeed(withPushFloor(drivePID_.update(inches, traveledInches),
                                                      error, config_.minForwardVolts, reached),
                                        error, exit.minVolts, everReached);
        everReached = everReached || std::fabs(error) <= exit.errorThreshold;

        double correction = 0.0;
        if (config_.headingCorrectionKP != 0.0) {
            const double headingError = wrapDegrees180(startHeading - rotationHeadingDeg());
            correction = config_.headingCorrectionKP * headingError;
        }

        // a turn like any other (left = forward + turn): the robot drifting clockwise makes the
        // error, and so the correction, negative, which turns it back counterclockwise. The other
        // way round (output - correction on the left), it turned further into the drift
        const SideVolts sides = capSides(output + correction, output - correction, exit.maxVolts);
        setSideVoltages(sides.left, sides.right);

        finalErrorIn = std::fabs(error);
        // autonomous ended (or a disable) under it: stop, rather than drive on into driver control
        if (watch.changed()) {
            reason = motion::ExitReason::interrupted;
            break;
        }
        reason = tracker.update(std::fabs(error) <= exit.errorThreshold, pros::millis());
        if (reason != motion::ExitReason::running) break;

        pros::delay(kLoopDelayMs);
    }

    if (!chainsOn(exit, reason)) stop();
    return finishMotion("driveDistance", motion::MotionResult{.reason = reason,
                                                              .finalError = finalErrorIn,
                                                              .elapsedMs = tracker.elapsedMs()});
}

motion::MotionResult TankDrivetrain::turnToHeading(double headingDeg, ExitConditions exit,
                                                   motion::TurnDirection direction) {
    return turnToHeading(headingDeg, exit, direction, motion::TurnProfileConfig{});
}

motion::MotionResult TankDrivetrain::turnToHeading(double headingDeg, ExitConditions exit,
                                                   motion::TurnDirection direction,
                                                   const motion::TurnProfileConfig& profile) {
    motion::DirectedTurn turn(headingDeg, imu_.getHeadingDeg(), direction);
    // the plan, from the error at the start: how far, and which way, the turn goes
    const double startErrorDeg = turn.errorDeg(imu_.getHeadingDeg());
    const MotorFeedforward turnModel = axisModels().turn;
    std::optional<motion::TurnProfile> plan;
    if (profile.enabled) {
        motion::TurnProfileConfig limits = profile;
        limits.voltageBudget = std::min(limits.voltageBudget, exit.maxVolts);
        motion::TurnProfile planned(startErrorDeg, turnModel, limits);
        if (planned.ok()) plan = std::move(planned);
    }
    const double planS = plan ? plan->durationS() : 0.0;

    telemetry::event("motion",
                     "start,turnToHeading,target_deg=%.3f,threshold=%.3f,settle_ms=%u,"
                     "timeout_ms=%u,profile_ms=%u",
                     headingDeg, exit.errorThreshold, static_cast<unsigned>(exit.settleTimeMs),
                     static_cast<unsigned>(exit.timeoutMs),
                     static_cast<unsigned>(std::lround(planS * 1000.0)));

    const CompetitionWatch watch;
    turnPID_.reset();
    const std::uint32_t startMs = pros::millis();

    motion::ExitTracker tracker(settleMs(exit), exit.timeoutMs, pros::millis());
    motion::ExitReason reason = motion::ExitReason::running;
    double finalErrorDeg = 0.0;
    // whether the push floor is off, see pushFloorReached(); whether it has been within its
    // threshold yet, see keepSpeed()
    bool reached = false;
    bool everReached = false;

    while (true) {
        const double error = turn.errorDeg(imu_.getHeadingDeg());
        const double elapsedS = static_cast<double>(pros::millis() - startMs) / 1000.0;

        double output = 0.0;
        if (plan && elapsedS < planS) {
            // on the plan: its feedforward, plus the PID on how far the robot is off it (the error
            // to where the plan is now, which becomes the error to the target as the plan ends,
            // so the PID carries straight on into the hold)
            const motion::TurnProfileState ref = plan->at(elapsedS);
            // wrapped: a turn of about 180 degrees that starts the other way flips its error
            // across +-180, and unwrapped that read as 355 degrees off the plan
            const double offPlan = wrapDegrees180(error - (startErrorDeg - ref.angleDeg));
            const motion::TurnProfileState ahead = plan->at(elapsedS + profile.feedforwardLeadS);
            output = turnModel.volts(ahead.velocityDegPerS, ahead.accelDegPerS2) +
                     turnPID_.update(offPlan, 0.0);
        } else {
            // on into the threshold, see kTurnFloorReach
            reached = pushFloorReached(reached, error, kTurnFloorReach * exit.errorThreshold);

            // the PID doesn't know heading wraps at 360, so pass the wrapped error as the target
            // and 0 as the measurement. derivativeOnMeasurement must stay false for this
            output = keepSpeed(
                withPushFloor(turnPID_.update(error, 0.0), error, config_.minTurnVolts, reached),
                error, exit.minVolts, everReached);
        }
        everReached = everReached || std::fabs(error) <= exit.errorThreshold;

        const SideVolts sides = capSides(output, -output, exit.maxVolts);
        setSideVoltages(sides.left, sides.right);

        finalErrorDeg = std::fabs(error);
        // autonomous ended (or a disable) under it: stop, rather than drive on into driver control
        if (watch.changed()) {
            reason = motion::ExitReason::interrupted;
            break;
        }
        reason = tracker.update(std::fabs(error) <= exit.errorThreshold, pros::millis());
        if (reason != motion::ExitReason::running) break;

        pros::delay(kLoopDelayMs);
    }

    if (!chainsOn(exit, reason)) stop();
    return finishMotion("turnToHeading", motion::MotionResult{.reason = reason,
                                                              .finalError = finalErrorDeg,
                                                              .elapsedMs = tracker.elapsedMs()});
}

motion::MotionResult TankDrivetrain::moveToPoint(double xIn, double yIn,
                                                 const odom::Odometry& odometry,
                                                 ExitConditions exit,
                                                 motion::DriveDirection direction) {
    // no hold_deg, unlike the holonomic drivetrain: a tank drive steers to face the point
    telemetry::event("motion",
                     "start,moveToPoint,x=%.3f,y=%.3f,threshold=%.3f,settle_ms=%u,timeout_ms=%u,"
                     "direction=%s",
                     xIn, yIn, exit.errorThreshold, static_cast<unsigned>(exit.settleTimeMs),
                     static_cast<unsigned>(exit.timeoutMs), motion::driveDirectionName(direction));
    return finishMotion("moveToPoint",
                        approachPoint(xIn, yIn, odometry, exit, direction, CompetitionWatch()));
}

motion::MotionResult TankDrivetrain::moveToPoint(double xIn, double yIn, ExitConditions exit,
                                                 motion::DriveDirection direction) {
    if (odometry_ == nullptr) return abortMotion("moveToPoint", kNoOdometry);
    return moveToPoint(xIn, yIn, *odometry_, exit, direction);
}

motion::MotionResult TankDrivetrain::approachPoint(double xIn, double yIn,
                                                   const odom::Odometry& odometry,
                                                   ExitConditions exit,
                                                   motion::DriveDirection direction,
                                                   const CompetitionWatch& watch) {
    drivePID_.reset();
    turnPID_.reset();

    motion::ExitTracker tracker(settleMs(exit), exit.timeoutMs, pros::millis());
    motion::ExitReason reason = motion::ExitReason::running;
    double finalErrorIn = 0.0;
    // whether a forced direction has given way to the shorter one (see kFreeSteerRadiusIn).
    // Latched until a bump takes it twice as far out, so it doesn't flap at the edge
    bool freeSteering = false;
    // whether it's holding its heading onto the point (motion::holdsHeadingAtPoint()), and which
    bool holding = false;
    double heldHeadingDeg = 0.0;
    // whether the push floor is off, see pushFloorReached(); whether it has been within its
    // threshold yet, see keepSpeed()
    bool reached = false;
    bool everReached = false;

    while (true) {
        const odom::Pose pose = odometry.getPose();
        const double dxIn = xIn - pose.xIn;
        const double dyIn = yIn - pose.yIn;
        const double distanceIn = std::hypot(dxIn, dyIn);
        const double targetBearingDeg = std::atan2(dxIn, dyIn) / kPi * 180.0;

        if (direction != motion::DriveDirection::automatic) {
            const bool nowFree = freeSteering ? distanceIn <= 2.0 * kFreeSteerRadiusIn
                                              : distanceIn <= kFreeSteerRadiusIn;
            // the turn error can jump to something new: no derivative kick from the jump
            if (nowFree != freeSteering) turnPID_.reset();
            freeSteering = nowFree;
        }
        const bool forced = direction != motion::DriveDirection::automatic && !freeSteering;
        const motion::SteeringError steer = motion::steerToward(
            targetBearingDeg, pose.headingDeg,
            forced ? direction : motion::DriveDirection::automatic);
        // right by the point, straight on along the heading it has there instead of steering
        // after a bearing that swings round as it passes
        const bool nowHolding = motion::holdsHeadingAtPoint(
            holding, distanceIn, steer.headingErrorDeg, exit.errorThreshold);
        if (nowHolding != holding) {
            turnPID_.reset(); // the turn error jumps: no derivative kick
            heldHeadingDeg = pose.headingDeg;
        }
        holding = nowHolding;
        reached = pushFloorReached(reached, distanceIn, exit.errorThreshold);
        double forwardOutput = 0.0;
        double turnOutput = 0.0;
        if (holding) {
            // what's left along the way it faces, backing up if it's gone past
            const double aheadIn =
                distanceIn *
                std::cos(wrapDegrees180(targetBearingDeg - pose.headingDeg) * kDegToRad);
            forwardOutput = withPushFloor(
                keepSpeed(drivePID_.update(aheadIn, 0.0), aheadIn, exit.minVolts, everReached),
                aheadIn, config_.minForwardVolts, reached);
            turnOutput = turnPID_.update(wrapDegrees180(heldHeadingDeg - pose.headingDeg), 0.0);
        } else {
            // a point well off to the side turns before it drives, rather than arcing round it:
            // none of the drive at 90 degrees off and past, and the push floor scaled the same
            // way. Whichever the direction: left at full drive in automatic, a point 90 degrees
            // to the side was circled in the simulator, the robot arriving 65 degrees past it
            const double alignment = std::max(0.0, std::cos(steer.headingErrorDeg * kDegToRad));
            const double floorVolts = alignment * config_.minForwardVolts;
            const double drive =
                withPushFloor(alignment * keepSpeed(drivePID_.update(distanceIn, 0.0), distanceIn,
                                                    exit.minVolts, everReached),
                              distanceIn, floorVolts, reached);
            forwardOutput = steer.direction * drive;
            turnOutput = turnPID_.update(steer.headingErrorDeg, 0.0);
        }
        everReached = everReached || distanceIn <= exit.errorThreshold;

        const SideVolts sides =
            capSides(forwardOutput + turnOutput, forwardOutput - turnOutput, exit.maxVolts);
        setSideVoltages(sides.left, sides.right);

        finalErrorIn = distanceIn;
        // autonomous ended (or a disable) under it: stop, rather than drive on into driver control
        if (watch.changed()) {
            reason = motion::ExitReason::interrupted;
            break;
        }
        reason = tracker.update(distanceIn <= exit.errorThreshold, pros::millis());
        if (reason != motion::ExitReason::running) break;

        pros::delay(kLoopDelayMs);
    }

    if (!chainsOn(exit, reason)) stop();
    return motion::MotionResult{
        .reason = reason, .finalError = finalErrorIn, .elapsedMs = tracker.elapsedMs()};
}

motion::MotionResult TankDrivetrain::moveToPose(double xIn, double yIn, double headingDeg,
                                                const odom::Odometry& odometry,
                                                motion::PoseExitConditions exit,
                                                motion::DriveDirection direction) {
    telemetry::event("motion",
                     "start,moveToPose,x=%.3f,y=%.3f,heading_deg=%.3f,pos_threshold=%.3f,"
                     "heading_threshold=%.3f,settle_ms=%u,timeout_ms=%u,direction=%s",
                     xIn, yIn, headingDeg, exit.positionErrorThresholdIn,
                     exit.headingErrorThresholdDeg, static_cast<unsigned>(exit.settleTimeMs),
                     static_cast<unsigned>(exit.timeoutMs), motion::driveDirectionName(direction));

    const CompetitionWatch watch;
    drivePID_.reset();
    turnPID_.reset();

    // the boomerang (motion::boomerangStep()): curve in toward a carrot behind the target, then
    // settle, onto the point and turning in place to the final heading once within half the
    // position threshold
    const double turnRadiusIn = 0.5 * exit.positionErrorThresholdIn;
    motion::BoomerangStep step;

    motion::ExitTracker tracker(settleMs(exit), exit.timeoutMs, pros::millis());
    motion::ExitReason reason = motion::ExitReason::running;
    double finalErrorIn = 0.0;
    // whether position's and the final turn's push floors are off, see pushFloorReached();
    // whether the position has been within its threshold yet, see keepSpeed()
    bool positionReached = false;
    bool headingReached = false;
    bool positionEverReached = false;

    while (true) {
        const odom::Pose pose = odometry.getPose();
        const motion::BoomerangStep next =
            motion::boomerangStep(pose, xIn, yIn, headingDeg, exit.boomerangLeadPct,
                                  exit.settleRadiusIn, turnRadiusIn, step, direction);
        // the turn error jumps to something new: no derivative kick from the jump
        if (next.settling != step.settling || next.turning != step.turning) turnPID_.reset();
        step = next;

        // forward floored as far as the robot faces where it's going (driveScale), and not at all
        // once it's on the point turning in place; the turn floored only then, since while it
        // drives, the turn is steering and the drive moves it
        positionReached =
            pushFloorReached(positionReached, step.distanceIn, exit.positionErrorThresholdIn);
        const double drive = withPushFloor(
            step.driveScale * keepSpeed(drivePID_.update(step.driveErrorIn, 0.0), step.driveErrorIn,
                                        exit.minVolts, positionEverReached),
            step.driveErrorIn, step.turning ? 0.0 : step.driveScale * config_.minForwardVolts,
            positionReached);
        positionEverReached =
            positionEverReached || step.distanceIn <= exit.positionErrorThresholdIn;
        const double forwardOutput = step.direction * drive;
        double turnOutput = turnPID_.update(step.turnErrorDeg, 0.0);
        if (step.turning) {
            headingReached =
                pushFloorReached(headingReached, step.turnErrorDeg, exit.headingErrorThresholdDeg);
            turnOutput =
                withPushFloor(turnOutput, step.turnErrorDeg, config_.minTurnVolts, headingReached);
        }

        const SideVolts sides =
            capSides(forwardOutput + turnOutput, forwardOutput - turnOutput, exit.maxVolts);
        setSideVoltages(sides.left, sides.right);

        const double headingErrorToFinalDeg =
            std::fabs(wrapDegrees180(headingDeg - pose.headingDeg));
        const bool withinThreshold = step.distanceIn <= exit.positionErrorThresholdIn &&
                                     headingErrorToFinalDeg <= exit.headingErrorThresholdDeg;
        finalErrorIn = step.distanceIn;
        // autonomous ended (or a disable) under it: stop, rather than drive on into driver control
        if (watch.changed()) {
            reason = motion::ExitReason::interrupted;
            break;
        }
        reason = tracker.update(withinThreshold, pros::millis());
        if (reason != motion::ExitReason::running) break;

        pros::delay(kLoopDelayMs);
    }

    if (!chainsOn(exit, reason)) stop();
    return finishMotion("moveToPose", motion::MotionResult{.reason = reason,
                                                           .finalError = finalErrorIn,
                                                           .elapsedMs = tracker.elapsedMs()});
}

motion::MotionResult TankDrivetrain::moveToPose(double xIn, double yIn, double headingDeg,
                                                motion::PoseExitConditions exit,
                                                motion::DriveDirection direction) {
    if (odometry_ == nullptr) return abortMotion("moveToPose", kNoOdometry);
    return moveToPose(xIn, yIn, headingDeg, *odometry_, exit, direction);
}

motion::MotionResult TankDrivetrain::followPath(const motion::Path& path,
                                                const odom::Odometry& odometry,
                                                motion::PursuitConfig config) {
    // Path doesn't reject an empty list, and back() below would be undefined on one
    if (path.waypoints().empty()) return abortMotion("followPath", "empty path");

    telemetry::event("motion",
                     "start,followPath,waypoints=%u,lookahead_in=%.3f,cruise_v=%.3f,timeout_ms=%u",
                     static_cast<unsigned>(path.waypoints().size()), config.lookaheadIn,
                     config.cruiseVoltage, static_cast<unsigned>(config.timeoutMs));

    const CompetitionWatch watch;
    turnPID_.reset();

    std::size_t segmentIndex = 0;
    const motion::Waypoint& finalPoint = path.waypoints().back();
    const std::uint32_t startMs = pros::millis();

    while (true) {
        const odom::Pose pose = odometry.getPose();
        const double distToFinalIn =
            std::hypot(finalPoint.xIn - pose.xIn, finalPoint.yIn - pose.yIn);
        // near the end and on the last segment, so a lap that ends where it started still runs
        if (motion::reachedFinalApproach(distToFinalIn, config.finalApproachIn, segmentIndex,
                                         path.waypoints().size())) {
            break;
        }

        // check the timeout after the distance, so reaching the final approach on the same tick
        // still gets the settled stop
        const std::uint32_t pursuitMs = pros::millis() - startMs;
        if (config.timeoutMs > 0 && pursuitMs >= config.timeoutMs) {
            stop();
            return finishMotion("followPath",
                                motion::MotionResult{.reason = motion::ExitReason::timedOut,
                                                     .finalError = distToFinalIn,
                                                     .elapsedMs = pursuitMs});
        }
        if (watch.changed()) {
            stop();
            return finishMotion("followPath",
                                motion::MotionResult{.reason = motion::ExitReason::interrupted,
                                                     .finalError = distToFinalIn,
                                                     .elapsedMs = pursuitMs});
        }

        const motion::LookaheadResult lookahead =
            motion::findLookaheadPoint(pose.xIn, pose.yIn, path, config.lookaheadIn, segmentIndex);
        segmentIndex = lookahead.segmentIndex;

        const double dxIn = lookahead.point.xIn - pose.xIn;
        const double dyIn = lookahead.point.yIn - pose.yIn;
        const double targetBearingDeg = std::atan2(dxIn, dyIn) / kPi * 180.0;
        const double headingError = wrapDegrees180(targetBearingDeg - pose.headingDeg);
        const double turnOutput = turnPID_.update(headingError, 0.0);

        setSideVoltages(config.cruiseVoltage + turnOutput, config.cruiseVoltage - turnOutput);

        pros::delay(kLoopDelayMs);
    }

    motion::MotionResult result =
        approachPoint(finalPoint.xIn, finalPoint.yIn, odometry, config.finalExit,
                      motion::DriveDirection::automatic, watch);
    // the final approach decides how the path ended, but the time covers the whole path
    result.elapsedMs = pros::millis() - startMs;
    return finishMotion("followPath", result);
}

motion::MotionResult TankDrivetrain::followPath(const motion::Path& path,
                                                motion::PursuitConfig config) {
    if (odometry_ == nullptr) return abortMotion("followPath", kNoOdometry);
    return followPath(path, *odometry_, config);
}

motion::MotionResult TankDrivetrain::approach(motion::FieldPoint target,
                                              const odom::Odometry& odometry,
                                              motion::ApproachConfig config,
                                              motion::ApproachRefiner refine) {
    // read once, so a tuning run finishing mid-approach doesn't change the model under it
    const TankAxisModels models = axisModels();
    if (!models.forward.valid()) {
        return abortMotion("approach",
                           "no forward axis model - run Auto-Tune, or setAxisModels() / TUNE.CFG");
    }
    config.maxVolts = std::clamp(config.maxVolts, 0.0, kFullScaleVolts);

    // the speed it takes over at: forward along the way it faces, as the claw's lead measures it
    const odom::Odometry::Snapshot first = odometry.snapshot();
    const double headingRad = first.pose.headingDeg * kDegToRad;
    const double startInPerS = first.rawVelocity.xInPerS * std::sin(headingRad) +
                               first.rawVelocity.yInPerS * std::cos(headingRad);
    telemetry::event("motion",
                     "start,approach,x=%.3f,y=%.3f,cruise_ips=%.1f,start_ips=%.1f,end_short_in=%.2f,"
                     "timeout_ms=%u",
                     target.xIn, target.yIn, config.cruiseInPerS, startInPerS, config.endShortIn,
                     static_cast<unsigned>(config.timeoutMs));

    const CompetitionWatch watch;
    bool interrupted = false;
    motion::TargetApproach controller(trackingForwardPID_, trackingTurnPID_);
    controller.begin(config, startInPerS, pros::millis());

    while (true) {
        const odom::Odometry::Snapshot snapshot = odometry.snapshot();
        if (refine) refine(snapshot.pose, target);
        const motion::ApproachTick tick =
            controller.update(snapshot.pose, snapshot.rawVelocity, target, models.forward,
                              models.turn, pros::millis());
        arcadeVolts(tick.forwardVolts, tick.turnVolts, config.maxVolts);
        if (controller.reason() != motion::ExitReason::running) break;
        // autonomous ended (or a disable) under it: stop, rather than drive on into driver control
        if (watch.changed()) {
            interrupted = true;
            break;
        }
        pros::delay(kLoopDelayMs);
    }

    stop();
    motion::MotionResult result = controller.result();
    if (interrupted) result.reason = motion::ExitReason::interrupted;
    return finishMotion("approach", result);
}

motion::MotionResult TankDrivetrain::approach(motion::FieldPoint target,
                                              motion::ApproachConfig config,
                                              motion::ApproachRefiner refine) {
    if (odometry_ == nullptr) return abortMotion("approach", kNoOdometry);
    return approach(target, *odometry_, config, std::move(refine));
}

void TankDrivetrain::setTrajectoryObserver(motion::TrajectoryObserver* observer) {
    trajectoryObserver_ = observer;
}

void TankDrivetrain::setTrajectoryTracking(motion::TankTrackingConfig tracking) {
    *trajectoryTracking_.lock() = tracking;
}

motion::TankTrackingConfig TankDrivetrain::trajectoryTracking() const {
    return *trajectoryTracking_.lock();
}

motion::TrajectoryProgress TankDrivetrain::trajectoryProgress() const {
    // the motion first: its start publishes the fresh progress before its number
    const std::uint32_t motion = progressMotion_.load();
    return motion::TrajectoryProgress{.running = progressRunning_.load(),
                                      .section = progressSection_.load(),
                                      .distanceIn = progressDistanceIn_.load(),
                                      .timeS = progressTimeS_.load(),
                                      .paused = progressPaused_.load(),
                                      .piece = progressPiece_.load(),
                                      .motion = motion};
}

void TankDrivetrain::publishProgress(const motion::TrajectoryProgress& progress) {
    progressSection_.store(progress.section);
    progressDistanceIn_.store(progress.distanceIn);
    progressTimeS_.store(progress.timeS);
    progressPaused_.store(progress.paused);
    progressPiece_.store(progress.piece);
    progressRunning_.store(progress.running);
}

motion::MotionResult TankDrivetrain::followTrajectory(const motion::Trajectory& trajectory,
                                                      const odom::Odometry& odometry,
                                                      motion::TrajectoryFollowConfig config) {
    if (trajectory.empty()) {
        return abortMotion("followTrajectory",
                           "empty trajectory - check generateTrajectory()'s result.error");
    }
    // read once: Auto-Tune finishing mid-motion shouldn't change the plan's feedforward under it
    const TankAxisModels models = axisModels();
    if (!models.forward.valid() || !models.turn.valid()) {
        return abortMotion("followTrajectory",
                           "no axis models - run Auto-Tune, or setAxisModels() / TUNE.CFG");
    }
    const motion::TankTrackingConfig tracking = trajectoryTracking();

    telemetry::event("motion",
                     "start,followTrajectory,sections=%u,samples=%u,length_in=%.3f,"
                     "duration_ms=%u,overtime_ms=%u,law=%s",
                     static_cast<unsigned>(trajectory.sectionCount()),
                     static_cast<unsigned>(trajectory.samples().size()), trajectory.lengthIn(),
                     static_cast<unsigned>(std::ceil(trajectory.durationS() * 1000.0)),
                     static_cast<unsigned>(config.overtimeMs),
                     tracking.feedback == motion::TankFeedback::ltvUnicycle ? "ltv" : "ramsete");

    const CompetitionWatch watch;
    bool interrupted = false;
    bool handedOff = false;
    motion::TankTrajectoryFollower follower(drivePID_, turnPID_);
    follower.begin(trajectory, models, config, tracking, pros::millis());
    publishProgress(follower.progress());
    progressMotion_.store(progressMotion_.load() + 1);
    if (trajectoryObserver_ != nullptr) trajectoryObserver_->onTrajectoryStart(trajectory);

    while (true) {
        // the velocity from the tracking wheels alone, so a localizer correction easing in isn't
        // mistaken for motion
        const odom::Odometry::Snapshot snapshot = odometry.snapshot();
        const motion::TrackingTick tick =
            follower.update(snapshot.pose, snapshot.rawVelocity, pros::millis());
        arcadeVolts(tick.volts.forward, tick.volts.turn);
        publishProgress(follower.progress());
        if (tick.chain == motion::ChainEvent::continued) {
            const motion::Trajectory& next = follower.trajectory();
            telemetry::event("motion",
                             "continue,followTrajectory,piece=%u,sections=%u,samples=%u,"
                             "length_in=%.3f,duration_ms=%u,start_ms=%u",
                             static_cast<unsigned>(tick.piece),
                             static_cast<unsigned>(next.sectionCount()),
                             static_cast<unsigned>(next.samples().size()), next.lengthIn(),
                             static_cast<unsigned>(std::ceil(next.durationS() * 1000.0)),
                             static_cast<unsigned>(std::lround(follower.pieceStartS() * 1000.0)));
            if (trajectoryObserver_ != nullptr) {
                trajectoryObserver_->onTrajectoryContinue(next, follower.pieceStartS(),
                                                          follower.pieceFirstSection());
            }
        } else if (tick.chain != motion::ChainEvent::none) {
            const char* why = tick.chain == motion::ChainEvent::noNext
                                  ? "it ended moving and next gave nothing to carry on into"
                                  : "next's trajectory doesn't start where it ended (plan it "
                                    "with TrajectoryOptions::from)";
            SAPPHIRELIB_LOG_WARN("motion", "followTrajectory: settling from speed: %s", why);
            telemetry::event("motion", "nocontinue,followTrajectory,piece=%u,why=%s",
                             static_cast<unsigned>(tick.piece),
                             tick.chain == motion::ChainEvent::noNext ? "none" : "mismatched");
        }
        if (trajectoryObserver_ != nullptr) trajectoryObserver_->onTrackingTick(tick);
        if (follower.reason() != motion::ExitReason::running) break;
        // autonomous ended (or a disable) under it: stop, rather than drive on into driver control
        if (watch.changed()) {
            interrupted = true;
            break;
        }
        // handed off: the volts above stay on for the next motion to take over from
        if (config.until && config.until()) {
            handedOff = true;
            break;
        }
        pros::delay(kLoopDelayMs);
    }

    // a chained end (TrajectoryFollowConfig::chain) leaves its volts on for the next motion too
    if (!handedOff && !follower.chainedOut()) stop();
    motion::MotionResult result = follower.result();
    if (handedOff) {
        result.reason = motion::ExitReason::settled;
        telemetry::event("motion", "handoff,followTrajectory,distance_in=%.3f",
                         follower.progress().distanceIn);
    }
    if (interrupted || handedOff) {
        if (interrupted) result.reason = motion::ExitReason::interrupted;
        // the follower still thinks it's running; nobody else will say otherwise
        publishProgress(motion::TrajectoryProgress{.running = false,
                                                   .section = follower.progress().section,
                                                   .distanceIn = follower.progress().distanceIn,
                                                   .timeS = follower.progress().timeS,
                                                   .piece = follower.progress().piece});
    }
    return finishMotion("followTrajectory", result);
}

motion::MotionResult TankDrivetrain::followTrajectory(const motion::Trajectory& trajectory,
                                                      motion::TrajectoryFollowConfig config) {
    if (odometry_ == nullptr) return abortMotion("followTrajectory", kNoOdometry);
    return followTrajectory(trajectory, *odometry_, config);
}

void TankDrivetrain::setBrakeMode(BrakeMode mode) {
    left_.setBrakeMode(mode);
    right_.setBrakeMode(mode);
}

void TankDrivetrain::stop(BrakeMode mode) {
    setBrakeMode(mode);
    left_.brake();
    right_.brake();

    // braking commands no voltage, so stop reporting the last motion's volts
    appliedForwardVolts_.store(0.0);
    appliedTurnVolts_.store(0.0);
}

} // namespace sapphirelib::chassis
