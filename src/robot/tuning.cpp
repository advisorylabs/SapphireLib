/**
 * \file tuning.cpp
 *
 * PidTunerPage wiring: the round-trip test motions, the Auto-Tune
 * experiments, and what happens with their results. Every characterization
 * run is also mirrored into the SD log (char.fwd/char.turn/char.lift), so an
 * axis can be refit offline from real runs. The telemetry analyzer's Tune tab
 * (tools/analyzer) does exactly that.
 *
 * Team 96671H: Hitmen
 */

#include "robot/tuning.hpp"

#include <cmath>
#include <string>
#include <utility>

#include "robot/devices.hpp"
#include "robot/macros.hpp"
#include "robot/telemetry.hpp"
#include "sapphirelib/control/feedforward.hpp"
#include "sapphirelib/motion/pure_pursuit_math.hpp"
#include "sapphirelib/motion/target_approach.hpp"
#include "sapphirelib/telemetry/characterization_tap.hpp"
#include "sapphirelib/telemetry/event.hpp"
#include "sapphirelib/util/log.hpp"

namespace robot {

using sapphirelib::MotorFeedforward;
using sapphirelib::chassis::DriverInputMode;
using sapphirelib::chassis::TankAxisModels;
using sapphirelib::gui::PidTunerPage;
using sapphirelib::motion::ApproachConfig;
using sapphirelib::motion::FieldPoint;
using sapphirelib::motion::LocalOffset;
using sapphirelib::motion::toLocalFrame;
using sapphirelib::odom::Pose;
using sapphirelib::telemetry::Channel;
using sapphirelib::telemetry::ChannelOptions;
using sapphirelib::telemetry::tapCharacterization;
using sapphirelib::telemetry::tapMechanismCharacterization;
using sapphirelib::tuning::AxisCharacterization;
using sapphirelib::tuning::CharacterizationConfig;
using sapphirelib::tuning::MechanismCharacterization;
using sapphirelib::tuning::MechanismCharacterizationConfig;
using sapphirelib::tuning::ResponseSpec;

namespace {

constexpr double kPi = 3.14159265358979323846;

// The point `aheadIn` straight ahead of `from`, on the field.
FieldPoint ahead(const Pose& from, double aheadIn) {
    const double rad = from.headingDeg * kPi / 180.0;
    return {.xIn = from.xIn + aheadIn * std::sin(rad), .yIn = from.yIn + aheadIn * std::cos(rad)};
}

// A heading turned `byDeg` from `headingDeg`, wrapped to 0-360, as
// turnToHeading() takes it.
double turned(double headingDeg, double byDeg) {
    const double wrapped = std::fmod(headingDeg + byDeg, 360.0);
    return wrapped < 0.0 ? wrapped + 360.0 : wrapped;
}

// A Run Test that, off the field, logs to a file of its own (recordRun()).
std::function<void()> recorded(void (*test)()) {
    return [test] { recordRun(test); };
}

// Round-trip test motions for PidTunerPage: repeated "Run Test" taps don't
// walk the robot off the field, since each one returns to where it started.
void driveTuningTest() {
    drivetrain().driveDistance(24);
    // driveDistance() is relative; it measures from wherever the robot is
    // when it starts, so coming back is -24, not 0 (0 would settle instantly
    // where it already is).
    drivetrain().driveDistance(-24);
}

void turnTuningTest() {
    drivetrain().turnToHeading(90);
    drivetrain().turnToHeading(0);
}

// For the two Track controllers, approach()'s: an approach to a point 30in
// straight ahead, a turn around, an approach back to the start, and a turn
// back to the way it faced. approach() drives on the forward model, so it
// needs Auto-Tune's Fwd first. Needs about 3ft clear ahead.
constexpr double kTrackingTestIn = 30.0;
const ApproachConfig kTrackingTestApproach{.cruiseInPerS = 30.0, .timeoutMs = 3000};

void trackingTuningTest() {
    const Pose start = odometry().getPose();
    drivetrain().approach(ahead(start, kTrackingTestIn), odometry(), kTrackingTestApproach);
    drivetrain().turnToHeading(turned(start.headingDeg, 180.0));
    drivetrain().approach({.xIn = start.xIn, .yIn = start.yIn}, odometry(), kTrackingTestApproach);
    drivetrain().turnToHeading(turned(start.headingDeg, 0.0));
}

// --- Wheel size for PidTunerPage ---
//
// The Wheel panel's Fwd drives the robot straight ahead; you tape-measure how
// far it really went, and it corrects each wheel's diameter so an inch reads
// as an inch: the vertical tracking wheel (odometry, so every moveTo*() and
// approach()) and the drive wheels (driveDistance()). A tank can't strafe, so
// there's no Strafe: the horizontal tracking wheel keeps config.hpp's
// diameter. See PidTunerPage::enableWheelCalibration().

constexpr double kWheelCalibrationDistanceIn = 48.0;

// Gentle, so the drive wheels don't slip: their encoders would count the
// slip as travel and the drive wheels would come out too small. At most 6V,
// and 24in/s^2 up to 20in/s, about a second to get going.
const ApproachConfig kWheelCalibrationApproach{.cruiseInPerS = 20.0,
                                               .accelInPerS2 = 24.0,
                                               .decelInPerS2 = 24.0,
                                               .timeoutMs = 6000,
                                               .maxVolts = 6.0};

// The calibration's drive: an approach to the point aheadIn straight ahead,
// on the forward model. Without one (no Auto-Tune yet), driveDistance()
// instead, which measures by the vertical wheel it's calibrating: still fine,
// since the page only compares what each wheel read against the tape, however
// far that was.
void wheelCalibrationDrive(double aheadIn) {
    if (drivetrain().axisModels().forward.valid()) {
        drivetrain().approach(ahead(odometry().getPose(), aheadIn), odometry(),
                              kWheelCalibrationApproach);
        return;
    }
    SAPPHIRELIB_LOG_ERROR("tune", "wheel drive: no forward model; driveDistance() instead");
    drivetrain().driveDistance(aheadIn, {.errorThreshold = 1.0,
                                         .timeoutMs = kWheelCalibrationApproach.timeoutMs,
                                         .maxVolts = kWheelCalibrationApproach.maxVolts});
}

// A corrected diameter, over `pros terminal` and to the SD log, with where to
// put it: the page shows it only until the next run, and nothing saves it.
void logWheelDiameter(const char* wheel, const char* constant, double diameterIn) {
    SAPPHIRELIB_LOG_INFO("tune", "%s wheel diameter: %.4fin (applied; copy into %s in config.hpp)",
                         wheel, diameterIn, constant);
    sapphirelib::telemetry::event("tune", "wheel,%s,diameter_in=%.4f", wheel, diameterIn);
}

// --- Auto-Tune for PidTunerPage ---
//
// Auto-Tune measures each axis below (forward, turn) by driving it through
// short voltage ramps and steps, fits a model of it, and designs every
// controller's gains from those models, see PidTunerPage's class comment. It
// needs clear floor: each forward segment travels up to kForwardTravelIn from
// where it started (plus coasting), alternating direction so the robot ends
// up roughly where it began, and the turn axis spins in place for several
// seconds.
//
// Each experiment factory is called fresh every time Auto-Tune is tapped
// (not once at startup), so forward is measured along whichever way the
// chassis faces at the start of that run.
//
// TODO: the voltages and travel below are the holonomic drive's starting
// points, not measured for the tank. If an axis reports "no fit", first check
// its sensor sign (a positive voltage must make the measurement grow), then
// give it more travel or voltage.

constexpr double kForwardTravelIn = 30.0;
constexpr double kForwardStepVolts = 6.0;
constexpr double kTurnStepVolts = 6.0;

// How each controller should behave, see tuning::ResponseSpec. All are
// designed from the same axis measurements; only these specs differ.
constexpr ResponseSpec kDriveResponse{.settleTimeS = 0.6, .dampingRatio = 1.0};
constexpr ResponseSpec kTurnResponse{.settleTimeS = 0.5, .dampingRatio = 1.0};
// The lift, designed from its own measurement (with gravity), see
// macros::liftExperiment(). Its loop runs at the 20ms opcontrol tick, which
// the design allows for.
constexpr ResponseSpec kLiftResponse{.settleTimeS = 0.5, .dampingRatio = 1.0};
// approach()'s two PIDs only correct what the feedforward missed, so the
// errors stay small and they can be quicker than a step response. A starting
// point; the delay check slows it down if the axis can't take it.
constexpr ResponseSpec kTrackingResponse{.settleTimeS = 0.4, .dampingRatio = 1.0};

// The char.* channels' rows arrive every 10ms (the runner's sample period)
// during a run; 512 rows is 5s of them, far more than the logger's writer
// ever falls behind.
constexpr ChannelOptions kCharacterizationChannel{.capacity = 512};

CharacterizationConfig forwardExperiment() {
    // Captured by value into `measure` below, so every sample reads distance
    // along *this* run's starting heading. The open-loop voltages don't
    // hold heading, and the live heading can drift slightly over a run.
    //
    // The raw pose, not getPose(): a localizer correction easing in mid-run
    // moves getPose() by up to a few in/s the chassis never drove, which the
    // fit would read as speed. The tracking wheels' own travel is what the
    // model has to explain.
    const Pose reference = odometry().snapshot().rawPose;

    return CharacterizationConfig{
        .actuate = [](double volts) { drivetrain().arcadeVolts(volts, 0.0); },
        .measure =
            [reference] {
                const Pose pose = odometry().snapshot().rawPose;
                const LocalOffset local = toLocalFrame(pose.xIn - reference.xIn,
                                                       pose.yIn - reference.yIn, reference.headingDeg);
                return local.forwardIn;
            },
        .stepVolts = kForwardStepVolts,
        .maxTravel = kForwardTravelIn,
        .minSpeed = 2.0, // in/s
    };
}

CharacterizationConfig turnExperiment() {
    return CharacterizationConfig{
        .actuate = [](double volts) { drivetrain().arcadeVolts(0.0, volts); },
        // Cumulative (unwrapped) heading, so a multi-turn spin reads as one
        // continuous position instead of jumping at the 0/360 seam.
        .measure = [] { return drivetrain().imu().getCumulativeHeadingDeg(); },
        .stepVolts = kTurnStepVolts,
        .minSpeed = 5.0, // deg/s
    };
}

/// `experiment`, with every sample it takes also recorded into `channel`
/// (see tapCharacterization(), the run itself is unchanged), and a
/// `tune,start,<axis>` event marking where this axis's rows begin in the log.
/// Called on the tuning task, at the start of each axis's run.
CharacterizationConfig logged(const char* axis, CharacterizationConfig experiment,
                              Channel& channel) {
    sapphirelib::telemetry::event("tune", "start,%s", axis);
    return tapCharacterization(std::move(experiment), channel);
}

// Installs one freshly measured axis on the drivetrain, for
// DriverInputMode::velocity and approach(), and logs it over `pros terminal`
// and to the SD log. Not persisted; copy the logged numbers into the
// setAxisModels() call in initDevices() to keep them.
void installModel(MotorFeedforward TankAxisModels::*axis, const char* name,
                  const AxisCharacterization& result) {
    SAPPHIRELIB_LOG_INFO("tune", "%s: kS=%.4f kV=%.5f kA=%.5f R2=%.3f delay=%.0fms", name,
                         result.fit.model.kS, result.fit.model.kV, result.fit.model.kA,
                         result.fit.rSquared, result.delayS * 1000.0);
    // Next to the char.* rows it was fitted from, so an offline refit can be
    // checked against what the robot got.
    sapphirelib::telemetry::event("tune", "model,%s,kS=%.4f,kV=%.5f,kA=%.5f,r2=%.3f,delay_ms=%.0f",
                                  name, result.fit.model.kS, result.fit.model.kV,
                                  result.fit.model.kA, result.fit.rSquared, result.delayS * 1000.0);
    TankAxisModels models = drivetrain().axisModels();
    models.*axis = result.fit.model;
    drivetrain().setAxisModels(models);
}

// Installs the lift's measured gravity feedforward on the running lift, and
// logs its model the same way installModel() does. The Lift entry's gains are
// designed and set by the page itself. Not persisted: copy kG into
// kLiftGravityVolts in macros.cpp to keep it.
void installLiftModel(const MechanismCharacterization& result) {
    const auto& model = result.fit.model;
    SAPPHIRELIB_LOG_INFO("tune", "Lift: kS=%.4f kG=%.4f kV=%.5f kA=%.5f R2=%.3f delay=%.0fms",
                         model.motion.kS, model.kG, model.motion.kV, model.motion.kA,
                         result.fit.rSquared, result.delayS * 1000.0);
    sapphirelib::telemetry::event(
        "tune", "model,Lift,kS=%.4f,kV=%.5f,kA=%.5f,kG=%.4f,r2=%.3f,delay_ms=%.0f", model.motion.kS,
        model.motion.kV, model.motion.kA, model.kG, result.fit.rSquared, result.delayS * 1000.0);
    macros::liftMechanism().setGravity(model.gravityFeedforward());
}

} // namespace

void registerTuning(PidTunerPage& page) {
    // Each axis's samples, mirrored into the SD log as the run takes them,
    // the same (volts, position) pairs Auto-Tune fits on the robot, so the
    // app can refit offline from real runs. Only the experiment factories
    // are wrapped; tuning/ doesn't know. Created here, during initialize(),
    // because registering a channel takes a mutex.
    Channel& forwardLog = logger().channel("char.fwd", {"volts", "pos"}, kCharacterizationChannel);
    Channel& turnLog = logger().channel("char.turn", {"volts", "pos"}, kCharacterizationChannel);
    Channel& liftLog = logger().channel("char.lift", {"volts", "pos"}, kCharacterizationChannel);

    page.addAxis(
        "Fwd", [channel = &forwardLog] { return logged("Fwd", forwardExperiment(), *channel); },
        [](const AxisCharacterization& result) {
            installModel(&TankAxisModels::forward, "Fwd", result);
        });
    page.addAxis(
        "Turn", [channel = &turnLog] { return logged("Turn", turnExperiment(), *channel); },
        [](const AxisCharacterization& result) {
            installModel(&TankAxisModels::turn, "Turn", result);
        });
    // The lift: its own Auto-Tune group, so selecting Lift and tapping
    // Auto-Tune runs only this (and selecting Drive or Turn only the
    // drivetrain). Held samples are logged as NaN volts.
    page.addMechanismAxis(
        "Lift",
        [channel = &liftLog] {
            sapphirelib::telemetry::event("tune", "start,Lift");
            return tapMechanismCharacterization(macros::liftExperiment(), *channel);
        },
        &installLiftModel);
    page.addController("Drive", drivetrain().drivePID(), recorded(&driveTuningTest), "Fwd",
                       kDriveResponse);
    page.addController("Turn", drivetrain().turnPID(), recorded(&turnTuningTest), "Turn",
                       kTurnResponse);
    page.addController("Lift", macros::liftMechanism().pid(), recorded(&macros::liftTuningTest),
                       "Lift", kLiftResponse);
    // approach()'s two tracking PIDs, each designed from its own axis.
    page.addController("Track F", drivetrain().trackingForwardPID(), recorded(&trackingTuningTest),
                       "Fwd", kTrackingResponse);
    page.addController("Track T", drivetrain().trackingTurnPID(), recorded(&trackingTuningTest),
                       "Turn", kTrackingResponse);
    // Wheel: Fwd 48in, tape it, Apply (see the Wheel size section above). The
    // drive wheels and the vertical tracking wheel are both measured by it:
    // the drivetrain has one diameter for its wheels (forwardTravelIn()),
    // and the Fwd drive goes forward.
    page.enableWheelCalibration(
        {
            {.name = "Vertical",
             .distanceIn = [] { return verticalWheel().getDistanceIn(); },
             .diameterIn = [] { return verticalWheel().wheelDiameterIn(); },
             .setDiameterIn =
                 [](double diameterIn) {
                     verticalWheel().setWheelDiameterIn(diameterIn);
                     logWheelDiameter("Vertical", "kVerticalWheelDiameterIn", diameterIn);
                 }},
            {.name = "Drive",
             .distanceIn = [] { return drivetrain().forwardTravelIn(); },
             .diameterIn = [] { return drivetrain().wheelDiameterIn(); },
             .setDiameterIn =
                 [](double diameterIn) {
                     drivetrain().setWheelDiameterIn(diameterIn);
                     logWheelDiameter("Drive", "kDriveWheelDiameterIn", diameterIn);
                 }},
        },
        &wheelCalibrationDrive, kWheelCalibrationDistanceIn);
    // Driver stick mode - see DriverInputMode. Velocity needs Auto-Tune's
    // models; until an axis has one, that axis quietly keeps voltage behavior.
    page.setToggle(
        [] {
            if (drivetrain().driverInputMode() == DriverInputMode::voltage) {
                return std::string("Sticks: Voltage");
            }
            return std::string(drivetrain().axisModels().forward.valid()
                                   ? "Sticks: Velocity"
                                   : "Sticks: Velocity (no model)");
        },
        [] {
            drivetrain().setDriverInputMode(drivetrain().driverInputMode() == DriverInputMode::voltage
                                                ? DriverInputMode::velocity
                                                : DriverInputMode::voltage);
        });
}

} // namespace robot
