#include "sapphirelib/motion/tank_tracking.hpp"

#include <cmath>

#include "sapphirelib/motion/holonomic_feedforward.hpp"
#include "sapphirelib/util/angle.hpp"
#include "sapphirelib/util/timing.hpp"

namespace sapphirelib::motion {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;

// sin(x) / x, 1 at 0
double sinc(double x) { return std::fabs(x) < 1e-9 ? 1.0 - x * x / 6.0 : std::sin(x) / x; }

// a / b, or 0 for a weight that isn't above 0
double ratio(double a, double b) { return b > 0.0 ? a / b : 0.0; }

// the plan only waits for a lagging robot while its reference moves at least this fast, in in/s.
// RAMSETE's gain is the reference's speed, so a plan paused at a stop (or a cusp, where it backs
// up and then drives on) asks for next to nothing: the robot never closes the gap and the plan
// waits until the timeout (SL000173, SL000177: 0.5-0.7V for 2.5s, then the routine gave up). Run
// on, the reference leaves the stop and the feedback comes back
constexpr double kMinPauseSpeedInPerS = 6.0;

// the hold's robot is closing in while its error along the heading, or its heading error, gets at
// least this much smaller than its best so far: 1 in/s and 3 deg/s on average over stallMs's 300.
// Not by speed: pressed on a goal, odometry rocks it at 4-6 in/s while it gets no closer, which
// kept a speed test from ever seeing it still (0.45-0.65s holds on every goal, SL000224)
constexpr double kStallProgressIn = 0.3;
constexpr double kStallProgressDeg = 1.0;

} // namespace

UnicycleCommand ramseteCommand(const TrajectorySample& reference, const TrackingErrors& errors,
                               double b, double zeta) {
    const double vr = reference.forwardInPerS;
    const double wr = reference.omegaDegPerS * kDegToRad;
    const double eh = errors.headingDeg * kDegToRad;
    const double k = 2.0 * zeta * std::sqrt(wr * wr + b * vr * vr);
    const double v = vr * std::cos(eh) + k * errors.forwardIn;
    const double w = wr + k * eh + b * vr * sinc(eh) * errors.strafeIn;
    return UnicycleCommand{.forwardInPerS = v, .turnDegPerS = w / kDegToRad};
}

UnicycleCommand ltvUnicycleCommand(const TrajectorySample& reference, const TrackingErrors& errors,
                                   const TankTrackingConfig& config) {
    const double vr = reference.forwardInPerS;
    const double maxTurn = config.ltvMaxTurnCorrectionDegPerS * kDegToRad;
    const double kx = ratio(config.ltvMaxSpeedCorrectionInPerS, config.ltvMaxForwardErrorIn);
    // rad/s of turn per inch of lateral error, turning toward the path whichever way it's driven
    const double lateral = ratio(maxTurn, config.ltvMaxLateralErrorIn);
    const double ky = vr > 0.0 ? lateral : (vr < 0.0 ? -lateral : 0.0);
    const double heading = ratio(maxTurn, config.ltvMaxHeadingErrorDeg * kDegToRad);
    const double kh = std::sqrt(heading * heading + 2.0 * std::fabs(vr) * lateral);
    const double v = vr + kx * errors.forwardIn;
    const double w = reference.omegaDegPerS * kDegToRad + ky * errors.strafeIn +
                     kh * errors.headingDeg * kDegToRad;
    return UnicycleCommand{.forwardInPerS = v, .turnDegPerS = w / kDegToRad};
}

UnicycleCommand unicycleCommand(const TrajectorySample& reference, const TrackingErrors& errors,
                                const TankTrackingConfig& config) {
    if (config.feedback == TankFeedback::ltvUnicycle) {
        return ltvUnicycleCommand(reference, errors, config);
    }
    return ramseteCommand(reference, errors, config.ramseteB, config.ramseteZeta);
}

TankTrajectoryFollower::TankTrajectoryFollower(PID& forwardHold, PID& turnHold)
    : forwardHold_(forwardHold), turnHold_(turnHold) {}

void TankTrajectoryFollower::begin(const Trajectory& trajectory,
                                   const chassis::TankAxisModels& models,
                                   TrajectoryFollowConfig config, TankTrackingConfig tracking,
                                   std::uint32_t nowMs) {
    trajectory_ = &trajectory;
    models_ =
        chassis::HolonomicAxisModels{.forward = models.forward, .strafe = {}, .turn = models.turn};
    config_ = config;
    tracking_ = tracking;
    const auto durationMs = static_cast<std::uint32_t>(std::ceil(trajectory.durationS() * 1000.0));
    tracker_.emplace(config.settleTimeMs, durationMs + config.overtimeMs, nowMs);
    reason_ = ExitReason::running;
    referenceTimeS_ = 0.0;
    lastAlongTrackIn_ = 0.0;
    lastMs_ = nowMs;
    started_ = false;
    wasHolding_ = false;
    wasStuck_ = false;
    finalErrorIn_ = 0.0;
    progress_ = TrajectoryProgress{.running = true};
    piece_ = 0;
    pieceStartS_ = 0.0;
    pieceFirstSection_ = 0;
    pieceStartIn_ = 0.0;
    chainEnded_ = false;
    chainedOut_ = false;
    forwardHold_.reset();
    turnHold_.reset();
}

TrackingTick TankTrajectoryFollower::update(const odom::Pose& pose, const odom::Velocity& velocity,
                                            std::uint32_t nowMs) {
    const double dtS = started_ ? sapphirelib::elapsedMs(lastMs_, nowMs) / 1000.0 : 0.0;
    lastMs_ = nowMs;

    // the clock, and a chain's junctions, as TrajectoryFollower::update() does them, except that
    // it only waits while the reference is moving (kMinPauseSpeedInPerS)
    const bool referenceMoving =
        std::fabs(trajectory_->sample(referenceTimeS_).forwardInPerS) >= kMinPauseSpeedInPerS;
    const ClockStep clock = started_
                                ? advanceTrajectoryClock(referenceTimeS_, dtS, lastAlongTrackIn_,
                                                         referenceMoving ? config_.maxLagIn : 0.0)
                                : ClockStep{.tS = 0.0, .paused = false};
    started_ = true;
    referenceTimeS_ = clock.tS;

    ChainEvent chain = ChainEvent::none;
    while (!chainEnded_ && referenceTimeS_ >= trajectory_->durationS() &&
           endsMoving(*trajectory_)) {
        const Trajectory* next = config_.next ? config_.next(*trajectory_) : nullptr;
        if (next == nullptr || next->empty() || !continuesFrom(*next, *trajectory_)) {
            chain = next == nullptr || next->empty() ? ChainEvent::noNext : ChainEvent::mismatched;
            chainEnded_ = true;
            break;
        }
        referenceTimeS_ -= trajectory_->durationS();
        pieceStartS_ += trajectory_->durationS();
        pieceFirstSection_ += trajectory_->sectionCount();
        pieceStartIn_ += trajectory_->lengthIn();
        tracker_->extendTimeout(static_cast<std::uint32_t>(std::ceil(next->durationS() * 1000.0)));
        trajectory_ = next;
        ++piece_;
        chain = ChainEvent::continued;
    }

    const Trajectory& trajectory = *trajectory_;
    const bool holding = referenceTimeS_ >= trajectory.durationS();
    // the hold starts from scratch, not from whatever its PIDs last did
    if (holding && !wasHolding_) {
        forwardHold_.reset();
        turnHold_.reset();
    }
    wasHolding_ = holding;

    TrackingTick tick;
    tick.referenceTimeS = pieceStartS_ + referenceTimeS_;
    tick.reference =
        holding ? atRest(trajectory.sample(referenceTimeS_)) : trajectory.sample(referenceTimeS_);
    tick.errors = trackingErrors(tick.reference, pose, velocity);
    const double pidDtS = dtS > 0.0 ? dtS : 0.0;
    if (holding) {
        // along the heading and the heading: what a tank can still fix standing on the point
        tick.volts = chassis::AxisVolts{
            .forward = forwardHold_.updateWithRate(tick.errors.forwardIn, 0.0,
                                                   tick.errors.forwardRateInPerS, pidDtS),
            .strafe = 0.0,
            .turn = turnHold_.updateWithRate(tick.errors.headingDeg, 0.0,
                                             tick.errors.headingRateDegPerS, pidDtS),
        };
    } else {
        tick.feedforward = trajectoryFeedforward(models_, tick.reference);
        const UnicycleCommand command = unicycleCommand(tick.reference, tick.errors, tracking_);
        tick.commandInPerS = command.forwardInPerS;
        tick.commandDegPerS = command.turnDegPerS;
        const double headingRad = pose.headingDeg * kDegToRad;
        const double measuredInPerS =
            velocity.xInPerS * std::sin(headingRad) + velocity.yInPerS * std::cos(headingRad);
        tick.volts = chassis::AxisVolts{
            .forward = tick.feedforward.forward +
                       models_.forward.kV * (command.forwardInPerS - tick.reference.forwardInPerS) +
                       tracking_.forwardVelocityKP * (command.forwardInPerS - measuredInPerS),
            .strafe = 0.0,
            .turn = tick.feedforward.turn +
                    models_.turn.kV * (command.turnDegPerS - tick.reference.omegaDegPerS) +
                    tracking_.turnVelocityKP * (command.turnDegPerS - velocity.headingDegPerS),
        };
    }
    tick.paused = clock.paused;
    tick.holding = holding;
    tick.section = pieceFirstSection_ + trajectory.sectionAt(tick.reference.sIn);
    tick.piece = piece_;
    tick.chain = chain;
    lastAlongTrackIn_ = tick.errors.alongTrackIn;

    const TrajectorySample& last = trajectory.samples().back();
    finalErrorIn_ = std::hypot(last.xIn - pose.xIn, last.yIn - pose.yIn);
    const double headingErrorDeg = std::fabs(wrapDegrees180(last.headingDeg - pose.headingDeg));
    const bool within = holding &&
                        std::fabs(tick.errors.forwardIn) <= config_.positionErrorThresholdIn &&
                        headingErrorDeg <= config_.headingErrorThresholdDeg;
    reason_ = tracker_->update(within, nowMs);

    // chained: past the plan's end and close enough along the heading, it ends into the next
    // motion without settling (TrajectoryFollowConfig::chain)
    if (config_.chain && holding && reason_ == ExitReason::running &&
        std::fabs(tick.errors.forwardIn) <= config_.chainErrorIn) {
        reason_ = ExitReason::settled;
        chainedOut_ = true;
    }

    // a hold whose robot stops closing in short of settling gives up (stallMs), and so does a plan
    // paused for a robot that has stopped closing in on it: pressed on a goal 4in behind the plan
    // (maxLagIn), the plan waited, never reached its hold, and pushed at 1.7V to the timeout
    // (SL000244's first score, 1.5s)
    const bool stuck = holding || clock.paused;
    const bool stuckStarted = stuck && wasStuck_;
    wasStuck_ = stuck;
    if (stuck) {
        const double forwardErrorIn = std::fabs(tick.errors.forwardIn);
        if (!stuckStarted || forwardErrorIn <= holdBestForwardIn_ - kStallProgressIn ||
            headingErrorDeg <= holdBestHeadingDeg_ - kStallProgressDeg) {
            holdMovingMs_ = nowMs;
            holdBestForwardIn_ = forwardErrorIn;
            holdBestHeadingDeg_ = headingErrorDeg;
        }
        if (reason_ == ExitReason::running && !within && config_.stallMs > 0 &&
            sapphirelib::elapsedMs(holdMovingMs_, nowMs) >= config_.stallMs) {
            reason_ = ExitReason::timedOut;
        }
    }

    progress_ = TrajectoryProgress{.running = reason_ == ExitReason::running,
                                   .section = tick.section,
                                   .distanceIn = pieceStartIn_ + tick.reference.sIn,
                                   .timeS = tick.referenceTimeS,
                                   .paused = clock.paused,
                                   .piece = piece_};
    return tick;
}

ExitReason TankTrajectoryFollower::reason() const { return reason_; }

MotionResult TankTrajectoryFollower::result() const {
    return MotionResult{.reason = reason_,
                        .finalError = finalErrorIn_,
                        .elapsedMs = tracker_ ? tracker_->elapsedMs() : 0};
}

bool TankTrajectoryFollower::chainedOut() const { return chainedOut_; }

TrajectoryProgress TankTrajectoryFollower::progress() const { return progress_; }

const Trajectory& TankTrajectoryFollower::trajectory() const { return *trajectory_; }

double TankTrajectoryFollower::pieceStartS() const { return pieceStartS_; }

std::size_t TankTrajectoryFollower::pieceFirstSection() const { return pieceFirstSection_; }

} // namespace sapphirelib::motion
