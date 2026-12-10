#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

#include "sapphirelib/localization/particle_filter.hpp"

namespace sapphirelib::localization {

/**
 * @brief Settings for a MonteCarloLocalizer
 *
 * The defaults suit a V5 robot with good tracking wheels and four distance sensors. The simulator
 * (tools/sim) runs the same settings, and its Tune tab searches for better ones, so try changes
 * there first. Every field can also be set by name (setLocalizerSetting()), which is how a
 * TUNE.CFG on the SD card overrides them without rebuilding
 */
struct LocalizerConfig {
    /**
     * the particle filter: particle count, noise, the sensor model, recovery. A bare
     * ParticleFilterConfig's, with wheel-scale particles (WheelScaleConfig: 2% spread, 0.1% per
     * inch) and sensor resetting (RecoveryConfig::fromSensors) on: in the simulator's tank they cut
     * the error along a worn-wheel tour by a third and a bump's recovery from 1.1s to 0.7s
     */
    ParticleFilterConfig filter{.recovery = {.fromSensors = true},
                                .wheelScale = {.spread = 0.02, .jitterPerIn = 0.001}};

    /**
     * how far odometry's pose may be off, in inches (1 standard deviation), when particles are
     * placed around it: at the first update and after every Odometry::setPose()
     */
    double startSpreadIn = 2.0;

    /**
     * how old a distance reading is by the time it's read, in milliseconds. The sensor measures
     * at about 30Hz, so a reading is on average a few tens of milliseconds old; at 60in/s that's
     * nearly 2in. Compensated for with odometry's velocity. 0 turns compensation off
     */
    double sensorLatencyMs = 30.0;

    /** readings past 200mm with a lower confidence (0 to 63) are skipped */
    std::int32_t minConfidence = 20;

    /**
     * readings off something smaller than this (pros::Distance::get_object_size(), 0 to 400) are
     * skipped: a Pin, a Cup, a Goal with a Pin in it. 96671H's field wall read 57 to 138, Goals
     * with a Pin and Cup stacks 32 to 39, and a lone Pin wasn't seen at all (SL000139-153). A
     * size the sensor can't give (-1) passes. Only update()'s readings: wall resets and
     * calibrateMounts() read a wall up close, which nothing measured yet. 45 by default; 0 is off
     */
    std::int32_t minObjectSize = 45;

    /**
     * skip the sensors while turning faster than this, in degrees per second. Mid-spin, a beam
     * sweeps across whatever it's pointed at while the sensor measures. Prediction keeps running
     */
    double maxTurnRateDegPerS = 200.0;

    /**
     * how far off the IMU's heading may be, in degrees (1 standard deviation): its drift, and its
     * scale error times every degree turned. A reading off a wall at a slant moves by its range
     * times tan(slant) per radian of heading error, so its noise widens by that much
     * (headingBlurIn()); one square on doesn't move. A tank faces where it drives, so it reads
     * walls at a slant far more than a holonomic drive holding a square heading. 0.5 by default: in
     * the simulator's tank, with worn wheels and a drifting IMU, the worst error fell from 3.0in
     * to 2.5
     */
    double headingSigmaDeg = 0.5;

    /**
     * how unsure a reading's age is, in milliseconds (1 standard deviation): the sensor measures
     * every 33ms or so, and the localizer reads whichever it measured last. Times the turn rate, it
     * adds to headingSigmaDeg: mid-turn a reading's beam points wherever the robot faced when it
     * was measured. 10 by default
     */
    double turnJitterMs = 10.0;

    /** whether to correct odometry's pose. See MonteCarloLocalizer::setCorrectionEnabled() */
    bool correctOdometry = true;

    /**
     * don't correct odometry until Odometry::setPose() has run once. Until then the pose is
     * relative to wherever the robot sat at startup, not the field the map describes, and the
     * particles can only hunt for the robot. True by default; set it false if the Odometry is
     * constructed with the robot's real field pose
     */
    bool waitForSetPose = true;

    /** only correct while the particles' spread is below this, in inches */
    double maxCorrectionSpreadIn = 3.0;

    /**
     * only correct when at least this many sensors agree with the estimate: a sensor blocked by
     * another robot disagrees, the walls the others see still agree
     */
    std::size_t minAgreeingSensors = 2;

    /** a sensor agrees when it's within this many sigmas of what the map says from the estimate */
    double agreementSigmas = 3.0;

    /**
     * the fastest a correction may move odometry's pose, in inches per second. A motion's
     * derivative term sees this as extra speed, so keep it well under the drive's top speed. With
     * correctionTimeS, the cap on the rate it works out; without, the rate. 0 or less jumps. 18 by
     * default (4 left odometry 10in behind on a drive to the goal, SL000021)
     */
    double maxCorrectionRateInPerS = 18.0;

    /** the slowest a correction moves odometry's pose, in inches per second. 4 by default */
    double minCorrectionRateInPerS = 4.0;

    /**
     * how long a correction takes to ease in, in seconds: the rate is the gap left over this,
     * between minCorrectionRateInPerS and maxCorrectionRateInPerS (correctionRateInPerS()), so the
     * small corrections of every update ease in gently and a bump's is taken out fast. 0.25 by
     * default; 0 always moves at maxCorrectionRateInPerS
     */
    double correctionTimeS = 0.25;

    /**
     * the furthest a correction may move from the last one taken, in inches, plus
     * correctionJumpPerIn of every inch odometry has driven since: a correction past that is
     * refused (LocalizationStatus::kTooBigJump), and odometry keeps the one it had. Drift builds
     * up a little at a time and every update takes it out, so only a sudden jump is refused. Off
     * the field (SL000121-136) the localizer matched room walls to field walls and jumped 8 to 28in
     * after 63 to 116in of driving; 6in plus 2% refuses all ten. A real error over the cap (a shove
     * the tracking wheels didn't feel) waits for the cap to grow: 50in of driving per inch over.
     * 6 by default; 0 turns the cap off
     */
    double maxCorrectionJumpIn = 6.0;

    /**
     * how much maxCorrectionJumpIn grows per inch odometry drives with no correction taken, for
     * the drift that builds up meanwhile. 0.02 by default (2%)
     */
    double correctionJumpPerIn = 0.02;
};

/**
 * @brief How fast odometry eases toward a correction (Odometry::setPositionCorrection())
 *
 * @param config maxCorrectionRateInPerS, minCorrectionRateInPerS and correctionTimeS
 * @param remainingIn how far odometry's pose is from the correction yet, in inches
 * @return double the rate, in inches per second: maxCorrectionRateInPerS without correctionTimeS,
 * else remainingIn / correctionTimeS held between the two
 */
double correctionRateInPerS(const LocalizerConfig& config, double remainingIn);

/**
 * @brief The furthest a correction may move from the last one taken (LocalizerConfig::
 * maxCorrectionJumpIn)
 *
 * @param config maxCorrectionJumpIn and correctionJumpPerIn
 * @param travelIn how far odometry has driven since the last correction taken, in inches
 * @return double the cap, in inches: maxCorrectionJumpIn + correctionJumpPerIn * travelIn, or
 * infinity with maxCorrectionJumpIn 0 (no cap)
 */
double correctionJumpLimitIn(const LocalizerConfig& config, double travelIn);

/**
 * @brief One LocalizerConfig field, by name
 *
 * The name is the field's path in LocalizerConfig, the same one the simulator's MCL tab and
 * TUNE.CFG use: "filter.motionNoise.perInch", "sensorLatencyMs". Switches are 0 or 1
 */
struct LocalizerSetting {
    /** the field's path, e.g. "filter.beam.outlierProbability" */
    const char* key;

    /** the smallest value accepted */
    double min;

    /** the largest value accepted */
    double max;

    /** whether the value must be a whole number: counts, and 0/1 switches */
    bool whole;
};

/**
 * @brief Why setLocalizerSetting() refused a value
 */
enum class SettingError : std::uint8_t {
    none,       // set
    unknownKey, // no field by that name
    notFinite,  // NaN or infinity
    outOfRange, // outside the setting's [min, max]
    notWhole,   // a fraction for a count or a switch
};

/**
 * @brief Get every setting setLocalizerSetting() knows, in a fixed order
 */
std::span<const LocalizerSetting> localizerSettings();

/**
 * @brief Find a setting by name
 *
 * @param key the field's path
 * @return const LocalizerSetting* the setting, or nullptr for an unknown name
 */
const LocalizerSetting* findLocalizerSetting(std::string_view key);

/**
 * @brief Set one field of a LocalizerConfig by name, checking it against the setting's range
 *
 * @param config the config to change. Left as it was when the value is refused
 * @param key the field's path, e.g. "filter.particleCount"
 * @param value the new value. Switches take 0 or 1
 * @return SettingError none if it was set
 *
 * @b Example
 * @code {.cpp}
 * sapphirelib::localization::LocalizerConfig config;
 * setLocalizerSetting(config, "filter.motionNoise.perInch", 0.08);
 * @endcode
 */
SettingError setLocalizerSetting(LocalizerConfig& config, std::string_view key, double value);

/**
 * @brief Read one field of a LocalizerConfig by name
 *
 * @param config the config
 * @param key the field's path
 * @param value set to the field's value. Switches read as 0 or 1
 * @return true the name is known
 */
bool getLocalizerSetting(const LocalizerConfig& config, std::string_view key, double& value);

/**
 * @brief Describe a SettingError in a few words, for a status line
 */
const char* settingErrorText(SettingError error);

} // namespace sapphirelib::localization
