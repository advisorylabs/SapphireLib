#pragma once

namespace sapphirelib::chassis {

/**
 * @brief Whether a motion's push floor is off this tick (see DrivetrainConfig::minForwardVolts)
 *
 * Off from when the error first gets within the threshold, until it's back past twice the
 * threshold. So a hold that drifts just past the threshold doesn't kick, but one knocked well off
 * it (a bump, or a robot twisted by what it's pressing on) gets pushed back
 *
 * @param reached whether it was off last tick. false on a motion's first tick
 * @param error this tick's error, in the motion's units
 * @param threshold the motion's exit threshold, in the same units
 * @return true if the floor is off
 */
bool pushFloorReached(bool reached, double error, double threshold);

/**
 * @brief A PID's output raised to at least minVolts toward the error, while the floor is on
 *
 * Never against the error: that's the PID braking, and flooring it would overshoot. Left alone
 * once reached (see pushFloorReached()), when minVolts isn't above 0, or when the output already
 * pushes harder
 *
 * @param volts the PID's output, in volts
 * @param error the error it's closing: its sign is the way toward the target
 * @param minVolts the floor, in volts
 * @param reached pushFloorReached()'s answer this tick
 * @return double the volts to command
 */
double withPushFloor(double volts, double error, double minVolts, bool reached);

} // namespace sapphirelib::chassis
