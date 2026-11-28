#include "sapphirelib/chassis/push_floor.hpp"

#include <cmath>

namespace sapphirelib::chassis {

bool pushFloorReached(bool reached, double error, double threshold) {
    const double size = std::fabs(error);
    if (size <= threshold) return true;
    if (size > 2.0 * threshold) return false;
    return reached;
}

double withPushFloor(double volts, double error, double minVolts, bool reached) {
    if (reached || !(minVolts > 0.0)) return volts;
    // what the output lacks of the floor either way, added toward the error: minVolts pushing, and
    // braking under minVolts eased off by as much, so a PID output crossing 0 doesn't jump the
    // motors by minVolts
    const double shortfall = minVolts - std::fabs(volts);
    if (!(shortfall > 0.0)) return volts;
    return volts + std::copysign(shortfall, error);
}

} // namespace sapphirelib::chassis
