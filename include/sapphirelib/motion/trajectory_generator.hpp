#pragma once

#include <string>
#include <vector>

#include "sapphirelib/chassis/drivetrain_config.hpp"
#include "sapphirelib/motion/trajectory.hpp"
#include "sapphirelib/motion/trajectory_config.hpp"

namespace sapphirelib::motion {

/**
 * @brief Result of generateTrajectory()
 */
struct TrajectoryResult {
    /** false if no trajectory could be planned; error says why */
    bool ok = false;

    /** what was wrong, e.g. "the Strafe model isn't measured: run Auto-Tune". Empty when ok */
    std::string error;

    /** the plan. Empty unless ok */
    Trajectory trajectory;

    /**
     * how far along the path each of the sections' waypoints is, in inches from the trajectory's
     * start, in order: the first section's, then each later one's. What to compare
     * TrajectoryProgress::distanceIn against to do something as the plan reaches a point.
     * Carrying on from another trajectory (TrajectoryOptions::from), the point it starts from
     * isn't one of the sections', so the first is the first point after it. Empty unless ok
     */
    std::vector<double> waypointIn;
};

/**
 * @brief Plan a trajectory through a chain of sections for a holonomic chassis (the
 * TankAxisModels overload below plans for a tank)
 *
 * Fits the path (see samplePath()), then plans the fastest speed along it that keeps every
 * section inside its constraints. The binding one is usually the voltage budget: at each point
 * the forward, strafe and turn volts the measured models need (friction shared between the axes,
 * see frictionVolts()) must add up to no more than the budget, since that sum is what the worst
 * wheel gets after mixing. That slows the plan for strafing (a slower axis), for corners, and for
 * turning while driving. Speed starts and ends at 0, and is 0 at every stopAtEnd point; between
 * sections without one it carries straight through
 *
 * With options, a trajectory can instead start where another one ends, at its speed and in its
 * direction of travel (TrajectoryOptions::from), or end moving for another to continue from
 * (endSpeedInPerS): the pieces of a branch, planned separately and driven through without
 * stopping (TrajectoryFollowConfig::next)
 *
 * @note allocates, and takes a few milliseconds for a long path: generate before the motion, not
 * inside a control loop
 *
 * @param sections the chain. See TrajectorySection
 * @param models the chassis's measured axis models (HolonomicDrivetrain::axisModels()). All three
 * must be valid
 * @param options where it starts and how it ends. By default, at rest at both
 * @return TrajectoryResult the trajectory, or why there isn't one
 *
 * @b Example
 * @code {.cpp}
 * const sapphirelib::motion::TrajectoryResult rush =
 *     sapphirelib::motion::generateTrajectory(kRush, drivetrain().axisModels());
 * if (!rush.ok) printf("rush: %s\n", rush.error.c_str());
 * else drivetrain().followTrajectory(rush.trajectory);
 * @endcode
 */
TrajectoryResult generateTrajectory(const std::vector<TrajectorySection>& sections,
                                    const chassis::HolonomicAxisModels& models,
                                    const TrajectoryOptions& options = {});

/**
 * @brief Plan a trajectory through waypoints, all with the same constraints
 *
 * One section; see the chain version above
 *
 * @param waypoints the points, in order. The first needs a heading
 * @param constraints how hard the trajectory may drive
 * @param models the chassis's measured axis models
 * @return TrajectoryResult the trajectory, or why there isn't one
 */
TrajectoryResult generateTrajectory(const std::vector<TrajectoryWaypoint>& waypoints,
                                    const TrajectoryConstraints& constraints,
                                    const chassis::HolonomicAxisModels& models);

/**
 * @brief Plan a trajectory through a chain of sections for a tank chassis
 *
 * The path is sampleTankPath()'s: quintic Hermite splines the robot faces along (or backs along,
 * TrajectorySection::direction), so a waypoint's heading is the way the path passes through it.
 * The speed is planned as for a holonomic chassis with no strafe: at each point the forward and
 * turn volts the measured models need must add up to no more than the budget, which is what the
 * faster-turning side gets (left = forward + turn, right = forward - turn). That slows the plan
 * on curves, harder the tighter they are; TrajectoryConstraints::maxLateralAccelInPerS2 can slow
 * it more. Driven by TankDrivetrain::followTrajectory()
 *
 * @param sections the chain. See TrajectorySection
 * @param models the chassis's measured axis models (TankDrivetrain::axisModels()). Both must be
 * valid
 * @param options where it starts and how it ends. By default, at rest at both
 * @return TrajectoryResult the trajectory, or why there isn't one
 *
 * @b Example
 * @code {.cpp}
 * // out 36in, curving onto 90, then back up to the start: the second section backs up because
 * // its point is behind the robot where it stops
 * const std::vector<sapphirelib::motion::TrajectorySection> kOut{
 *     {.waypoints = {{.xIn = 0, .yIn = 0, .headingDeg = 0}, {.xIn = 24, .yIn = 36, .headingDeg =
 * 90}}, .stopAtEnd = true},
 *     {.waypoints = {{.xIn = 0, .yIn = 0, .headingDeg = 0}}},
 * };
 * const auto out = sapphirelib::motion::generateTrajectory(kOut, drivetrain().axisModels());
 * @endcode
 */
TrajectoryResult generateTrajectory(const std::vector<TrajectorySection>& sections,
                                    const chassis::TankAxisModels& models,
                                    const TrajectoryOptions& options = {});

/**
 * @brief Plan a tank trajectory through waypoints, all with the same constraints. One section;
 * see the chain version above
 */
TrajectoryResult generateTrajectory(const std::vector<TrajectoryWaypoint>& waypoints,
                                    const TrajectoryConstraints& constraints,
                                    const chassis::TankAxisModels& models);

/**
 * @brief The range of path accelerations the voltage budget allows at one point
 *
 * The pure core of generateTrajectory(), for tests: each axis needs p + q * a volts for a path
 * acceleration a, and the sum of their sizes must stay within the budget
 *
 * @param p each axis's volts at zero path acceleration
 * @param q each axis's volts per unit of path acceleration
 * @param budgetVolts the voltage budget
 * @param lo set to the lowest allowed acceleration (possibly -infinity)
 * @param hi set to the highest allowed acceleration (possibly infinity)
 * @return true if any acceleration fits the budget
 */
bool voltageAccelRange(const double p[3], const double q[3], double budgetVolts, double& lo,
                       double& hi);

} // namespace sapphirelib::motion
