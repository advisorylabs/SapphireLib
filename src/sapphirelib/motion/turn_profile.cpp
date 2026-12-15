#include "sapphirelib/motion/turn_profile.hpp"

#include <algorithm>
#include <cmath>

namespace sapphirelib::motion {

namespace {

// the plan's step: half a degree, so a 180 degree turn is 360 steps
constexpr double kStepDeg = 0.5;
// and no more steps than this, however far the turn (several whole turns)
constexpr double kMaxSteps = 2000.0;

// the most volts there are
constexpr double kMaxVolts = 12.0;

// the most a turn at speed w (deg/s, >= 0) may speed up: the budget less friction and the
// model's speed term, over kA, and the cap
double accelAt(const MotorFeedforward& model, const TurnProfileConfig& config, double budget,
               double w) {
    double a = (budget - model.kS - model.kV * w) / model.kA;
    if (config.maxAccelDegPerS2 > 0.0) a = std::min(a, config.maxAccelDegPerS2);
    return a;
}

// and slow down: braking has friction and the speed term on its side, so the model allows more
double decelAt(const MotorFeedforward& model, const TurnProfileConfig& config, double budget,
               double w) {
    double d = (budget + model.kS + model.kV * w) / model.kA;
    const double cap =
        config.maxDecelDegPerS2 > 0.0 ? config.maxDecelDegPerS2 : config.maxAccelDegPerS2;
    if (cap > 0.0) d = std::min(d, cap);
    return d;
}

} // namespace

TurnProfile::TurnProfile(double distanceDeg, const MotorFeedforward& model,
                         const TurnProfileConfig& config) {
    const double budget = std::min(config.voltageBudget, kMaxVolts);
    if (!model.valid() || !(budget > model.kS) || !std::isfinite(distanceDeg)) return;
    sign_ = distanceDeg < 0.0 ? -1.0 : 1.0;
    const double total = std::fabs(distanceDeg);
    double top = model.maxVelocity(budget);
    if (config.maxVelocityDegPerS > 0.0) top = std::min(top, config.maxVelocityDegPerS);

    const std::size_t steps =
        static_cast<std::size_t>(std::clamp(std::ceil(total / kStepDeg), 1.0, kMaxSteps));
    const double ds = total / static_cast<double>(steps);
    angle_.resize(steps + 1);
    speed_.assign(steps + 1, 0.0);
    time_.assign(steps + 1, 0.0);
    for (std::size_t k = 0; k <= steps; ++k) angle_[k] = ds * static_cast<double>(k);

    // forward: as hard as it may. What it may falls as it speeds up, so each step takes the
    // average of its start's and its predicted end's (the trapezoid rule, as the trajectories)
    for (std::size_t k = 0; k < steps; ++k) {
        const double w = speed_[k];
        const double start = accelAt(model, config, budget, w);
        const double predicted = std::min(top, std::sqrt(std::max(0.0, w * w + 2.0 * start * ds)));
        const double a = std::min(start, 0.5 * (start + accelAt(model, config, budget, predicted)));
        speed_[k + 1] = std::min(top, std::sqrt(std::max(w * w, w * w + 2.0 * a * ds)));
    }
    // backward: braking in time for the stop, by what the slower end of each step allows
    speed_[steps] = 0.0;
    for (std::size_t k = steps; k-- > 0;) {
        const double w = speed_[k + 1];
        speed_[k] =
            std::min(speed_[k], std::sqrt(w * w + 2.0 * decelAt(model, config, budget, w) * ds));
    }
    speed_[0] = 0.0;

    if (total > 0.0) {
        for (std::size_t k = 0; k < steps; ++k) {
            const double sum = speed_[k] + speed_[k + 1];
            // a single step from rest to rest can't happen: total > 0 means both ends move it
            if (!(sum > 0.0)) return;
            time_[k + 1] = time_[k] + 2.0 * ds / sum;
        }
    }
    ok_ = true;
}

double TurnProfile::durationS() const { return ok_ ? time_.back() : 0.0; }

double TurnProfile::distanceDeg() const { return ok_ ? sign_ * angle_.back() : 0.0; }

TurnProfileState TurnProfile::at(double tS) const {
    if (!ok_ || angle_.size() < 2) return {};
    const auto stepAccel = [this](std::size_t k) {
        const double ds = angle_[k + 1] - angle_[k];
        return ds > 0.0 ? (speed_[k + 1] * speed_[k + 1] - speed_[k] * speed_[k]) / (2.0 * ds)
                        : 0.0;
    };
    if (!(tS > 0.0))
        return {.angleDeg = 0.0, .velocityDegPerS = 0.0, .accelDegPerS2 = sign_ * stepAccel(0)};
    if (tS >= time_.back()) return {.angleDeg = sign_ * angle_.back()};
    // the step tS is in: the last one starting at or before it
    const std::size_t k =
        static_cast<std::size_t>(std::upper_bound(time_.begin(), time_.end(), tS) - time_.begin()) -
        1;
    const double a = stepAccel(k);
    const double tau = tS - time_[k];
    return {.angleDeg = sign_ * (angle_[k] + speed_[k] * tau + 0.5 * a * tau * tau),
            .velocityDegPerS = sign_ * (speed_[k] + a * tau),
            .accelDegPerS2 = sign_ * a};
}

} // namespace sapphirelib::motion
