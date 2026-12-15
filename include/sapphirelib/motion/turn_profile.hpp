#pragma once

#include <vector>

#include "sapphirelib/control/feedforward.hpp"

namespace sapphirelib::motion {

/**
 * @brief How a turn in place is planned (TankDrivetrain::turnToHeading() with a profile, which
 * auton::turnTo() and turnToPoint() use when auton::Settings::turnProfile is enabled)
 *
 * The turn speeds up, holds its top speed, and slows to a stop on the target, each as hard as the
 * turn model (kS, kV, kA) allows within voltageBudget and as hard as these caps allow. The
 * drivetrain follows that plan with the model's feedforward plus the turn PID on how far the robot
 * is off it, then holds the target on the PID as an unplanned turn does. A turn on the PID alone
 * brakes off its error, which leaves a slow tail, and kS stops it short (the push floor's job); the
 * plan's feedforward carries kS and brakes on time instead
 *
 * @b Example
 * @code {.cpp}
 * // up to 360 deg/s, speeding up and slowing down at 1500 deg/s^2
 * sapphirelib::motion::TurnProfileConfig turns{
 *     .enabled = true, .maxVelocityDegPerS = 360, .maxAccelDegPerS2 = 1500};
 * @endcode
 */
struct TurnProfileConfig {
    /** plan turns. False (the default) turns on the PID alone */
    bool enabled = false;

    /**
     * the most volts the plan may need, by the turn model. What's left of 12V is headroom for the
     * feedback. 10 by default; a motion's maxVolts lowers it
     */
    double voltageBudget = 10.0;

    /** top turn speed, in degrees per second. 0: the model's at voltageBudget */
    double maxVelocityDegPerS = 0.0;

    /**
     * top acceleration, in degrees per second squared. The turn model alone (0, no cap) assumes the
     * motors' full voltage turns into torque; at low speed their current limit holds them back
     * (the tank sped up about half as fast as its models said, SL000117-123), so cap it
     */
    double maxAccelDegPerS2 = 0.0;

    /** top deceleration, in degrees per second squared. 0: maxAccelDegPerS2 */
    double maxDecelDegPerS2 = 0.0;

    /**
     * how far ahead of the plan its feedforward is, in seconds: the motors' delay, so the volts
     * land when the plan wants them (Auto-Tune measures it with the turn model). Without it the
     * braking came late and the simulator's turns overshot 3 degrees; with it, under 1. 0 by
     * default
     */
    double feedforwardLeadS = 0.0;
};

/**
 * @brief Where a turn profile is at one moment, signed the way the turn goes
 */
struct TurnProfileState {
    /** how far it has turned since the start, in degrees */
    double angleDeg = 0.0;
    /** how fast it's turning, in degrees per second */
    double velocityDegPerS = 0.0;
    /** how hard it's speeding up, in degrees per second squared: against the turn as it slows */
    double accelDegPerS2 = 0.0;
};

/**
 * @brief A turn's plan, from rest to rest: the fastest the turn model and TurnProfileConfig allow
 *
 * Planned over half-degree steps as generateTrajectory() plans a path: as hard as the budget or
 * the cap allows from the start, then braking in time for the stop. Pure math, no PROS
 *
 * @b Example
 * @code {.cpp}
 * const sapphirelib::motion::TurnProfile turn(90.0, drivetrain().axisModels().turn, turns);
 * if (turn.ok()) printf("a 90 degree turn takes %.2fs\n", turn.durationS());
 * @endcode
 */
class TurnProfile {
public:
    TurnProfile() = default;

    /**
     * @brief Plan a turn
     *
     * @param distanceDeg how far to turn, in degrees: positive clockwise (heading increasing)
     * @param model the turn axis's model. Must be valid (kV and kA above 0)
     * @param config the limits. enabled is ignored here
     */
    TurnProfile(double distanceDeg, const MotorFeedforward& model, const TurnProfileConfig& config);

    /** whether there's a plan: false for an invalid model or a budget no more than kS */
    bool ok() const { return ok_; }

    /** how long the turn takes, in seconds. 0 without a plan */
    double durationS() const;

    /** how far it turns, signed, in degrees. 0 without a plan */
    double distanceDeg() const;

    /**
     * @brief Where the plan is at a time: at rest at the start before it, at rest on the end after
     * its duration. At the start it already has the first step's acceleration, so the feedforward
     * breaks static friction from the first tick
     *
     * @param tS seconds since the start
     */
    TurnProfileState at(double tS) const;

private:
    bool ok_ = false;
    double sign_ = 1.0;
    // per step boundary: how far along (degrees), how fast (deg/s) and when (s), all unsigned
    std::vector<double> angle_;
    std::vector<double> speed_;
    std::vector<double> time_;
};

} // namespace sapphirelib::motion
