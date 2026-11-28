#pragma once

namespace sapphirelib::chassis {

/**
 * @brief How far into its exit threshold turnToHeading()'s push floor goes on pushing, as a
 * fraction of the threshold: pushFloorReached() is given this much of it
 *
 * Cut at the threshold, the tank's turns stopped 1.2 to 1.8 degrees short of a 2 degree one
 * (SL000120-123): the PID alone is below the turn's friction there. And the floor comes back
 * only past twice where it was cut, which at 0.5 is the threshold itself, so no turn is left
 * sitting just outside its threshold with nothing pushing it until its timeout
 */
inline constexpr double kTurnFloorReach = 0.5;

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
 * Braking (an output against the error) under minVolts is eased off by as much as it's under, so
 * the output crosses 0 without a step: 0 is minVolts toward the error, braking at minVolts/2 is 0,
 * and braking at minVolts or harder is left alone. Before 2026-11-28 braking was always left
 * alone, so every time the PID's derivative tipped its output across 0 the motors jumped by
 * minVolts: the tank's stops stuttered in pulses, 2.5V on and off at about 7Hz in its turns and
 * 1.5V in its drives (SL000124-136). Left alone once reached (see pushFloorReached()), when
 * minVolts isn't above 0, or when the output already pushes harder
 *
 * @param volts the PID's output, in volts
 * @param error the error it's closing: its sign is the way toward the target
 * @param minVolts the floor, in volts
 * @param reached pushFloorReached()'s answer this tick
 * @return double the volts to command
 */
double withPushFloor(double volts, double error, double minVolts, bool reached);

} // namespace sapphirelib::chassis
