/**
 * \file telemetry.cpp
 *
 * Wires the robot's devices into the SD-card log. The char.* channels Auto-Tune
 * logs into are registered with the tuner, in tuning.cpp.
 *
 * Team 96671H: Hitmen
 */

#include "robot/telemetry.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <limits>

#include "pros/error.h"
#include "pros/misc.hpp"
#include "robot/config.hpp"
#include "robot/devices.hpp"
#include "robot/macros.hpp"
#include "robot/tune.hpp"
#include "sapphirelib/motion/holonomic_tracking.hpp"

namespace robot {

using sapphirelib::chassis::AxisVolts;
using sapphirelib::chassis::TankDrivetrain;
using sapphirelib::input::Axis;
using sapphirelib::input::Controller;
using sapphirelib::localization::BeamSample;
using sapphirelib::localization::LocalizerUpdate;
using sapphirelib::localization::Particle;
using sapphirelib::telemetry::Channel;
using sapphirelib::telemetry::Logger;

namespace {

// The "driver" channel, once startTelemetry() has made it.
Channel* driverLog = nullptr;

// "mcl.pts": a sample of the particles every kParticleEvery updates (4 a
// second at 50ms), kParticleRows rows of six particles each.
constexpr std::uint32_t kParticleEvery = 5;
constexpr std::size_t kParticleRows = 4;
constexpr std::size_t kParticlesPerRow = 6;

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

// A sensor reading as a log value: PROS_ERR_F (infinity) while the sensor
// can't answer, a gap in the column rather than a spike.
double reading(double value) { return std::isfinite(value) ? value : kNaN; }

// The same for a whole-number reading: PROS_ERR while the sensor can't answer.
double reading(std::int32_t value) { return value == PROS_ERR ? kNaN : static_cast<double>(value); }

// "traj.plan": at most about this many rows per trajectory (every few
// samples, about 2in apart on a long path), plus its stops and its last
// point. Written in one burst, so the channel's ring holds them all.
constexpr std::size_t kPlanRows = 180;

// followTrajectory()'s record, as the holonomic drive logged it so the
// analyzer's replay and tracking check read the tank's too: the plan once as
// it starts ("traj.plan"), and the reference every tick ("traj"), so the plan
// is drawn under a replay even when a match cut the motion short. A chain (a
// branch at speed) adds each trajectory's plan as the robot carries on into
// it, its times and sections running on from the one before. On the tank
// ref_vs and ff_s are always 0. Called on the motion's task; record() only
// copies into a ring.
class TrajectoryLog : public sapphirelib::motion::TrajectoryObserver {
public:
    TrajectoryLog(Channel& plan, Channel& ticks) : plan_(plan), ticks_(ticks) {}

    void onTrajectoryStart(const sapphirelib::motion::Trajectory& trajectory) override {
        recordPlan(trajectory, 0.0, 0);
    }

    void onTrajectoryContinue(const sapphirelib::motion::Trajectory& trajectory, double startTimeS,
                              std::size_t firstSection) override {
        recordPlan(trajectory, startTimeS, firstSection);
    }

    void onTrackingTick(const sapphirelib::motion::TrackingTick& tick) override {
        const auto& r = tick.reference;
        ticks_.record({tick.referenceTimeS, r.xIn, r.yIn, r.headingDeg, r.forwardInPerS,
                       r.strafeInPerS, r.omegaDegPerS, tick.feedforward.forward,
                       tick.feedforward.strafe, tick.feedforward.turn, tick.errors.alongTrackIn,
                       tick.paused ? 1.0 : 0.0, static_cast<double>(tick.section)});
    }

private:
    Channel& plan_;
    Channel& ticks_;

    void recordPlan(const sapphirelib::motion::Trajectory& trajectory, double startTimeS,
                    std::size_t firstSection) {
        const auto& samples = trajectory.samples();
        const std::size_t stride = (samples.size() + kPlanRows - 1) / kPlanRows;
        for (std::size_t i = 0; i < samples.size(); ++i) {
            const bool last = i + 1 == samples.size();
            if (i % stride != 0 && !samples[i].stop && !last) continue;
            const auto& s = samples[i];
            plan_.record({startTimeS + s.tS, s.xIn, s.yIn, s.headingDeg, s.speedInPerS,
                          static_cast<double>(firstSection + s.section), s.stop ? 1.0 : 0.0});
        }
    }
};

} // namespace

Logger& logger() {
    // A function-local static, like the devices: constructing a Logger only
    // sets up its tables, no tasks and no card access until start().
    //
    // Recording waits for the Home page's Start log button, so pit testing
    // doesn't fill the card with every power-on, and a match records itself:
    // plugging into a competition switch or the field starts a new file, and
    // it closes 5s after the tether comes out. Logging costs the control
    // loops nothing (rows are copied into rings; formatting and SD writes
    // happen on the lowest-priority task), and every file's H rows say what
    // the logger itself took (samp_us, fmt_us) next to the localizer's own
    // update time (mcl's "us"), to check that on the real brain.
    static Logger instance({.directory = "/usd/sl",
                            .robotName = "96671H",
                            .recordAtStart = false,
                            .recordUnderCompetition = true});
    return instance;
}

void startTelemetry() {
    Logger& log = logger();
    TankDrivetrain& chassis = drivetrain();

    // Every drivetrain controller, through the same accessors PidTunerPage
    // uses. Gains the tuner or Auto-Tune set later show up as G rows on their
    // own.
    log.pid("drive", chassis.drivePID());
    log.pid("turn", chassis.turnPID());
    log.pid("trackFwd", chassis.trackingForwardPID());
    log.pid("trackTurn", chassis.trackingTurnPID());

    // x, y, heading at 100Hz: the corrected pose, what every motion drives by.
    // And raw_x, raw_y, the tracking wheels and IMU alone: fitting the chassis
    // from a log needs those, since the localizer's correction easing in moves
    // the corrected pose without the motors doing anything. Logger::pose(),
    // plus the raw pose read in the same snapshot.
    log.poll("odom", {"x", "y", "heading", "raw_x", "raw_y"}, 10, [](double* values) {
        const sapphirelib::odom::Odometry::Snapshot snapshot = odometry().snapshot();
        values[0] = snapshot.pose.xIn;
        values[1] = snapshot.pose.yIn;
        values[2] = snapshot.pose.headingDeg;
        values[3] = snapshot.rawPose.xIn;
        values[4] = snapshot.rawPose.yIn;
    });

    // The localizer, one row per update (20Hz), recorded by the localizer's
    // own task as each update finishes:
    //  - "mcl": its estimate, how sure it is (spread in inches, effective
    //    particle count), how many of the four sensors gave a reading and how
    //    many of those agree with the walls, whether that update corrected
    //    odometry, the correction odometry is easing toward (how far raw
    //    odometry had drifted), how long the update took (us), and raw
    //    odometry's position, so drift can be measured against distance
    //    driven;
    //  - "mcl.beams": each sensor's reading (m, nan if it had none), what the
    //    map says it should read from the estimate (e, inf if nothing in
    //    range), and how fast it was closing on what it points at (v, in/s).
    //    What the simulator's Tune tab fits the sensor model, the latency and
    //    the tracking wheels' scale from it;
    //  - "mcl.state": what the analyzer's replay draws and explains: the
    //    particles' covariance (in^2, for the uncertainty ellipse), recovery's
    //    fit (1 is a perfect fit) and its fast average over its slow one,
    //    how many particles recovery replaced, 1/0 for whether it resampled,
    //    why it didn't correct (LocalizationStatus's k* flags, 0 when it
    //    did), and the heading the beams were cast at;
    //  - "mcl.pts": 24 particles picked by weight, as offsets from that
    //    update's estimate, every 5th update, in four rows of six;
    //  - "mcl.size": each sensor's raw reading (mm, 9999 for nothing seen),
    //    its confidence (0 to 63) and the size of what it sees (0 to 400, -1
    //    unknown), before any filtering. What a size filter's range comes
    //    from: tools/telemetry/size_digest.py sums it up.
    // mcl.state and mcl.pts add about a tenth to what the logger writes. Like the
    // poll() sources, nothing while disabled under competition control, when
    // the robot sits still in the queue.
    Channel& mclLog = log.channel("mcl",
                                  {"x", "y", "spread", "neff", "used", "agree", "correcting",
                                   "corr_x", "corr_y", "us", "raw_x", "raw_y"},
                                  {.capacity = 64, .decimals = 2});
    Channel& beamLog = log.channel("mcl.beams",
                                   {"m0", "e0", "v0", "m1", "e1", "v1", "m2", "e2", "v2", "m3",
                                    "e3", "v3"},
                                   {.capacity = 64, .decimals = 2});
    Channel& stateLog = log.channel(
        "mcl.state",
        {"sxx", "syy", "sxy", "fit", "fit_ratio", "recovered", "resampled", "blocked", "hdg"},
        {.capacity = 64, .decimals = 4});
    Channel& pointLog = log.channel(
        "mcl.pts",
        {"dx0", "dy0", "dx1", "dy1", "dx2", "dy2", "dx3", "dy3", "dx4", "dy4", "dx5", "dy5"},
        {.capacity = 32, .decimals = 2});
    Channel& sizeLog = log.channel(
        "mcl.size", {"mm0", "c0", "s0", "mm1", "c1", "s1", "mm2", "c2", "s2", "mm3", "c3", "s3"},
        {.capacity = 64, .decimals = 0});
    localizer().setUpdateCallback([mcl = &mclLog, beams = &beamLog, state = &stateLog,
                                   points = &pointLog, sizes = &sizeLog, updates = std::uint32_t{0},
                                   sample =
                                       std::array<Particle, kParticleRows * kParticlesPerRow>{}](
                                      const LocalizerUpdate& update) mutable {
        const std::uint8_t competition = pros::competition::get_status();
        if ((competition & COMPETITION_DISABLED) != 0 &&
            (competition & COMPETITION_CONNECTED) != 0) {
            return;
        }
        const sapphirelib::localization::LocalizationStatus& status = update.status;
        mcl->record({status.estimate.xIn, status.estimate.yIn, status.spreadIn,
                     status.effectiveParticles, static_cast<double>(status.sensorsUsed),
                     static_cast<double>(status.sensorsAgreeing), status.correcting ? 1.0 : 0.0,
                     status.correctionXIn, status.correctionYIn,
                     static_cast<double>(status.updateUs), update.rawPose.xIn,
                     update.rawPose.yIn});
        // four sensors fill 12 of a row's 13 columns
        double values[12];
        for (std::size_t i = 0; i < 4; ++i) {
            const bool present = i < update.beams.size();
            const BeamSample beam = present ? update.beams[i] : BeamSample{};
            constexpr double kNone = std::numeric_limits<double>::quiet_NaN();
            values[3 * i] = present ? beam.measuredIn : kNone;
            values[3 * i + 1] = present ? beam.expectedIn : kNone;
            values[3 * i + 2] = present ? beam.closingSpeedInPerS : kNone;
        }
        beams->record(values, 12);
        for (std::size_t i = 0; i < 4; ++i) {
            const bool present = i < update.beams.size();
            const BeamSample beam = present ? update.beams[i] : BeamSample{};
            values[3 * i] = present ? reading(beam.rawMm) : kNaN;
            values[3 * i + 1] = present ? reading(beam.confidence) : kNaN;
            values[3 * i + 2] = present ? reading(beam.objectSize) : kNaN;
        }
        sizes->record(values, 12);

        const sapphirelib::localization::Estimate& estimate = update.estimate;
        const sapphirelib::localization::RecoveryFit& fit = update.fit;
        state->record({estimate.varianceXIn2, estimate.varianceYIn2, estimate.covarianceXYIn2,
                       fit.latest, fit.slow > 0.0 ? fit.fast / fit.slow : 1.0,
                       static_cast<double>(update.recovered), update.resampled ? 1.0 : 0.0,
                       static_cast<double>(status.blockedBy), update.beamHeadingDeg});

        if (updates++ % kParticleEvery != 0) return;
        sapphirelib::localization::sampleParticles(update.particles, sample);
        for (std::size_t row = 0; row < kParticleRows; ++row) {
            double offsets[2 * kParticlesPerRow];
            for (std::size_t i = 0; i < kParticlesPerRow; ++i) {
                const Particle& p = sample[row * kParticlesPerRow + i];
                offsets[2 * i] = p.xIn - estimate.xIn;
                offsets[2 * i + 1] = p.yIn - estimate.yIn;
            }
            points->record(offsets, 2 * kParticlesPerRow);
        }
    });

    // What the drivetrain actually commanded on each axis (the PIDs' "out" is
    // only the loop's share, before mixing and heading correction): the
    // input side of the chassis's response, for fitting its model offline.
    // Read from the sampler task; appliedAxisVolts() is safe from any task.
    // strafe_v stays, always 0 on the tank, so the tools read old and new
    // logs alike.
    log.poll(
        "chassis", {"fwd_v", "strafe_v", "turn_v"}, 10,
        [drive = &chassis](double* values) {
            const AxisVolts volts = drive->appliedAxisVolts();
            values[0] = volts.forward;
            values[1] = volts.strafe;
            values[2] = volts.turn;
        },
        {.decimals = 3});

    // The IMU at 100Hz, as fast as the brain gets it: acceleration (g,
    // gravity included, so a flat IMU at rest reads 1 on az), rotation rates
    // (deg/s), and its pitch and roll (deg). A stop that's too hard is a
    // spike in the forward axis's g, and a wheelie a tilt and back in
    // whichever of pitch and roll is about the robot's left-right axis. In
    // the sensor's own axes, however it's mounted:
    // tools/telemetry/motion_digest.py works out which one is forward.
    log.poll(
        "imu", {"ax", "ay", "az", "gx", "gy", "gz", "pitch", "roll"}, 10,
        [imu = &chassis.imu()](double* values) {
            const pros::imu_accel_s_t accel = imu->getAccelG();
            const pros::imu_gyro_s_t gyro = imu->getGyroRateDegPerS();
            values[0] = reading(accel.x);
            values[1] = reading(accel.y);
            values[2] = reading(accel.z);
            values[3] = reading(gyro.x);
            values[4] = reading(gyro.y);
            values[5] = reading(gyro.z);
            values[6] = reading(imu->getPitchDeg());
            values[7] = reading(imu->getRollDeg());
        },
        {.decimals = 3});

    // followTrajectory(): the plan once per trajectory, then the reference,
    // the feedforward volts per axis, how far behind the robot was (lag, in),
    // whether the plan waited for it, and the section, every tick. ref_t is
    // the plan's clock, which stops while it waits. What the feedback added
    // is "chassis" minus the feedforward.
    Channel& planLog = log.channel("traj.plan", {"t_plan", "x", "y", "hdg", "v", "sec", "stop"},
                                   {.capacity = 256, .decimals = 3});
    Channel& trajLog = log.channel("traj",
                                   {"ref_t", "ref_x", "ref_y", "ref_hdg", "ref_vf", "ref_vs",
                                    "ref_w", "ff_f", "ff_s", "ff_t", "lag", "paused", "sec"},
                                   {.decimals = 3});
    static TrajectoryLog trajectoryLog(planLog, trajLog);
    chassis.setTrajectoryObserver(&trajectoryLog);

    // The battery: sag under load skews any kV fitted from this log, and a
    // deep sag under a burst of current is how a brownout starts. Volts,
    // charge, current drawn (A) and the pack's temperature, 5 times a second,
    // fast enough to catch a sag, slow enough to cost nothing.
    log.poll(
        "batt", {"volts", "pct", "amps", "temp"}, 200,
        [](double* values) {
            // The reads fail (PROS_ERR / PROS_ERR_F) while another task holds
            // the battery port: a gap in the column rather than a
            // 2-million-volt spike or an "inf" percent.
            constexpr double kNoReading = std::numeric_limits<double>::quiet_NaN();
            const std::int32_t millivolts = pros::battery::get_voltage();
            values[0] = millivolts == PROS_ERR ? kNoReading : millivolts / 1000.0;
            const double percent = pros::battery::get_capacity();
            values[1] = std::isfinite(percent) ? percent : kNoReading;
            const std::int32_t milliamps = pros::battery::get_current();
            values[2] = milliamps == PROS_ERR ? kNoReading : milliamps / 1000.0;
            const double tempC = pros::battery::get_temperature();
            values[3] = std::isfinite(tempC) ? tempC : kNoReading;
        },
        {.capacity = 32, .decimals = 2});

    // Every motor's volts, current, temperature, speed and fault bits, 10
    // times a second: the evidence for a mechanism that faded mid-match (V5
    // motors cut their own power as they heat, and nothing else says so),
    // one that stalled, and one that came unplugged (rows of NaN). On the
    // tank, a drive motor whose current runs far above its side's other one
    // while the side barely moves is fighting it: its sign is wrong.
    log.motor("motor.fl", ports::kFrontLeft);
    log.motor("motor.fr", ports::kFrontRight);
    log.motor("motor.bl", ports::kBackLeft);
    log.motor("motor.br", ports::kBackRight);
    // motor.liftA, liftB, ...: however many the lift has, lettered as the
    // controller's LEFT readout letters them.
    for (std::size_t i = 0; i < ports::kLiftMotors.size(); ++i) {
        char name[16];
        std::snprintf(name, sizeof(name), "motor.lift%c", static_cast<char>('A' + i));
        log.motor(name, ports::kLiftMotors[i]);
    }
    log.motor("motor.halfTurn", ports::kHalfTurnMotor);

    // The driver's sticks and buttons, recorded by logDriver() each opcontrol
    // tick. Capacity 128 is 2.5s at 20ms.
    driverLog = &log.channel("driver", {"lx", "ly", "rx", "ry", "buttons", "connected"},
                             {.capacity = 128, .decimals = 3});

    // "lift" PID, "lift.act" and "mech".
    macros::attachTelemetry(log);

    // #meta lines at the top of every file: which TUNE.CFG revision this run
    // used, and the localizer's settings and sensor mounts, so each log says
    // what produced it.
    describeTuning(log);

    log.start();
}

void logDriver(const Controller& controller) {
    if (driverLog == nullptr) return;
    driverLog->record({controller.axis(Axis::leftX), controller.axis(Axis::leftY),
                       controller.axis(Axis::rightX), controller.axis(Axis::rightY),
                       static_cast<double>(controller.buttons().heldMask()),
                       controller.connected() ? 1.0 : 0.0});
}

void recordRun(const std::function<void()>& routine) {
    // Off the field only: a match records itself, and PROS deletes the
    // autonomous task mid-routine at the end of the period, which would leave
    // a routine's recording running with nothing to stop it.
    const bool ownFile = !pros::competition::is_connected();
    if (ownFile) logger().startRoutineRecording();
    routine();
    if (ownFile) logger().stopRoutineRecording();
}

} // namespace robot
