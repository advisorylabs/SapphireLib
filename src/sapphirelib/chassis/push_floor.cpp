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
    if (reached || !(minVolts > 0.0) || volts * error < 0.0 || std::fabs(volts) >= minVolts) {
        return volts;
    }
    return std::copysign(minVolts, error);
}

} // namespace sapphirelib::chassis
