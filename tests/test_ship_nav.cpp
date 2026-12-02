// 10 km flight navigation: MassEstimator, VerticalNavFilter, AttitudeAiding, NavComposer.
// Owner: navigation. Add test cases here; the file is already listed in tests/CMakeLists.txt.
// Physics, interfaces and determinism only (tests/CLAUDE.md).
#include <algorithm>
#include <cmath>
#include <cstdint>

#include <Eigen/Core>

#include "TestFramework.hpp"
#include "fsw/ship/AttitudeAiding.hpp"
#include "fsw/ship/MassEstimate.hpp"
#include "fsw/ship/NavComposer.hpp"
#include "fsw/ship/VerticalNavFilter.hpp"
#include "sim/core/Random.hpp"
#include "sim/env/Geodesy.hpp"
#include "sim/vehicle/RcsParams.hpp"

namespace {

namespace ship = fsw::ship;
using ship::kDeg;
using ship::Quat;
using ship::Vec3;

constexpr double kG = 9.80665;

double angleBetween(const Quat& a, const Quat& b) { return ship::norm(ship::attitudeError(a, b)); }

// ---------------------------------------------------------------------------------------------
// A synthetic flight with exact truth: pad, vertical ascent, a 90 deg pitchover, a belly glide,
// a 35 deg/s flip past vertical and a braking descent into radar range. The attitude is
// Rz(heading) Ry(beta); the IMU point acceleration and the pitch rate are jerk and acceleration
// limited, integrated at 1 kHz. Sensors are derived from that truth with the geometry of
// ShipConfig; GNSS fixes are valid half way between flight cycles and arrive 50 ms later.
// ---------------------------------------------------------------------------------------------
constexpr double kHeading = 0.3;       // [rad]
constexpr double kPadEnd = 24.0;       // [s] pad alignment ends (motion starts at 25 s)
constexpr double kFlipStart = 115.0;   // [s]
constexpr double kFlipEnd = 122.0;     // [s]
constexpr double kEnd = 136.0;         // [s]

struct Truth {
    int step = 0;  // [ms]
    double beta = 0.0;
    double betaRate = 0.0;
    Vec3 position{-1100.0, 40.0, 23.8};  // IMU point, upright on the ground
    Vec3 velocity;
    Vec3 accel;

    double time() const { return 0.001 * step; }
    Quat attitude() const { return ship::attitudeFromHeadingBetaRoll(kHeading, beta, 0.0); }
    Vec3 rate() const { return {0.0, betaRate, 0.0}; }

    void advance() {
        const double dt = 0.001;
        const double t = time();
        double target = 0.0;  // [rad] beta
        double maxRate = 6.0 * kDeg;
        double maxAccel = 3.0 * kDeg;
        if (t >= 60.0) {
            target = 90.0 * kDeg;
        }
        if (t >= kFlipStart) {
            target = -10.0 * kDeg;
            maxRate = 35.0 * kDeg;
            maxAccel = 30.0 * kDeg;
        }
        if (t >= kFlipStart + 5.0) {
            target = 0.0;
        }
        const double error = target - beta;
        const double wanted = std::copysign(std::min(maxRate, std::sqrt(1.6 * maxAccel * std::abs(error))), error);
        const double newRate = betaRate + std::clamp(wanted - betaRate, -maxAccel * dt, maxAccel * dt);
        beta += 0.5 * (betaRate + newRate) * dt;
        betaRate = newRate;

        double east = 0.0;
        double up = 0.0;
        if (t >= 25.0 && t < 40.0) {
            up = 10.0;
        } else if (t >= 45.0 && t < 60.0) {
            up = -10.0;
        } else if (t >= 80.0 && t < 90.0) {
            up = -8.0;
            east = 3.0;
        } else if (t >= 100.0 && t < 110.0) {
            east = -2.0;
        } else if (t >= kFlipStart && t < kFlipEnd) {
            up = 5.0;
            east = -2.0;
        } else if (t >= kFlipEnd && velocity.z < -2.0) {
            up = std::min(25.0, (velocity.z * velocity.z - 4.0) / (2.0 * std::max(5.0, position.z - 55.0)));
        }
        const double jerk = 30.0;  // [m/s^3]
        const Vec3 newAccel{accel.x + std::clamp(east - accel.x, -jerk * dt, jerk * dt), 0.0,
                            accel.z + std::clamp(up - accel.z, -jerk * dt, jerk * dt)};
        const Vec3 newVelocity = velocity + (0.5 * dt) * (accel + newAccel);
        position = position + (0.5 * dt) * (velocity + newVelocity);
        velocity = newVelocity;
        accel = newAccel;
        ++step;
    }
};

struct SensorErrors {
    bool noisy = false;
    Vec3 gyroBias;   // [rad/s]
    Vec3 accelBias;  // [m/s^2]
};

class Sensors {
public:
    Sensors(const ship::ShipConfig& config, SensorErrors errors, std::uint64_t seed)
        : ship_(config),
          errors_(errors),
          rng_(seed),
          site_(sim::env::Geodetic{config.target.latitude, config.target.longitude, config.target.height}) {}

    // Call every 1 ms step; returns true on flight cycles (100 Hz), with `input` filled.
    bool sample(const Truth& truth, ship::NavComposer::Input& input) {
        const double t = truth.time();
        const Quat q = truth.attitude();
        if (truth.step % 100 == 5) {  // a fix, valid now
            const Vec3 lever = ship_.sensors.gnssAntenna - ship_.sensors.imuPosition;
            Vec3 position = truth.position + ship::rotate(q, lever);
            Vec3 velocity = truth.velocity + ship::rotate(q, ship::cross(truth.rate(), lever));
            position = position + noise3(0.008, 0.008, 0.015);
            velocity = velocity + noise3(0.02, 0.02, 0.02);
            const sim::env::Geodetic g = site_.enuToGeodetic(Eigen::Vector3d(position.x, position.y, position.z));
            pending_ = fsw::GnssSample{};
            pending_.fixTime = t;
            pending_.valid = true;
            pending_.fixType = fsw::GnssFixType::RtkFixed;
            pending_.latitude = g.latitude;
            pending_.longitude = g.longitude;
            pending_.height = g.height;
            pending_.velocityEnu[0] = velocity.x;
            pending_.velocityEnu[1] = velocity.y;
            pending_.velocityEnu[2] = velocity.z;
            pending_.horizontalSigma = 0.015;
            pending_.verticalSigma = 0.03;
        }
        if (truth.step % 10 != 0) {
            return false;
        }
        input = ship::NavComposer::Input{};
        input.time = t;
        const Vec3 force = ship::rotateInverse(q, truth.accel + Vec3{0.0, 0.0, kG}) + errors_.accelBias +
                           noise3(0.022, 0.022, 0.022);
        const Vec3 rate = truth.rate() + errors_.gyroBias + noise3(0.00224, 0.00224, 0.00224);
        input.imu.stamp = t;
        input.imu.valid = true;
        input.imu.specificForce[0] = force.x;
        input.imu.specificForce[1] = force.y;
        input.imu.specificForce[2] = force.z;
        input.imu.angularRate[0] = rate.x;
        input.imu.angularRate[1] = rate.y;
        input.imu.angularRate[2] = rate.z;
        if (pending_.valid && t >= pending_.fixTime + 0.05 - 1e-9) {
            latest_ = pending_;
            latest_.stamp = t;
            pending_.valid = false;
        }
        input.gnss = latest_;
        if (truth.step % 20 == 0) {
            const double cosTilt = ship::rotate(q, {0.0, 0.0, 1.0}).z;
            const double base = truth.position.z - ship::rotate(q, ship_.sensors.imuPosition).z;
            altimeter_.stamp = t;
            altimeter_.range = cosTilt > 0.1 ? base / cosTilt : 1.0e4;
            altimeter_.valid = altimeter_.range <= ship_.sensors.radarMaxRange;
            if (errors_.noisy) {
                altimeter_.range += rng_.normal(0.0, 0.05);
            }
        }
        input.altimeter = altimeter_;
        input.padAlignment = t < kPadEnd;
        input.stationary = t < kPadEnd;
        input.levellingAllowed = t < kFlipStart || t >= kFlipEnd;
        return true;
    }

private:
    Vec3 noise3(double x, double y, double z) {
        if (!errors_.noisy) {
            return {};
        }
        const double a = rng_.normal(0.0, x);
        const double b = rng_.normal(0.0, y);
        const double c = rng_.normal(0.0, z);
        return {a, b, c};
    }

    ship::ShipConfig ship_;
    SensorErrors errors_;
    sim::Rng rng_;
    sim::env::LocalTangentFrame site_;
    fsw::GnssSample pending_;
    fsw::GnssSample latest_;
    fsw::AltimeterSample altimeter_;
};

ship::ShipConfig navShip() {
    ship::ShipConfig config;
    config.target = {25.996603 * kDeg, -97.158251 * kDeg, -22.0};
    return config;
}

ship::NavComposer::Config navConfig() {
    ship::NavComposer::Config config;
    config.attitude.initialHeading = kHeading;
    return config;
}

struct NavErrors {
    double position = 0.0;  // [m] largest
    double velocity = 0.0;  // [m/s]
    double attitude = 0.0;  // [rad]
    double flipPosition = 0.0;
    double baseAltitude = 0.0;  // [m] while the radar is blended
    bool radarUsed = false;
    bool radarUsedHighOrTilted = false;
    bool alwaysValid = true;
    int cycles = 0;
};

NavErrors flySynthetic(const SensorErrors& errors, std::uint64_t seed, ship::NavState* last = nullptr) {
    const ship::ShipConfig config = navShip();
    ship::NavComposer composer(config, navConfig());
    Sensors sensors(config, errors, seed);
    Truth truth;
    NavErrors worst;
    ship::NavComposer::Input input;
    while (truth.time() < kEnd) {
        if (sensors.sample(truth, input)) {
            const ship::NavState& nav = composer.update(input);
            if (truth.time() > 1.0) {
                ++worst.cycles;
                worst.alwaysValid = worst.alwaysValid && (truth.time() < 21.0 || nav.valid);
                const double position = ship::norm(nav.position - truth.position);
                worst.position = std::max(worst.position, position);
                worst.velocity = std::max(worst.velocity, ship::norm(nav.velocity - truth.velocity));
                worst.attitude = std::max(worst.attitude, angleBetween(nav.attitude, truth.attitude()));
                if (truth.time() >= kFlipStart && truth.time() < kFlipEnd) {
                    worst.flipPosition = std::max(worst.flipPosition, position);
                }
                if (nav.radarUsed) {
                    const double base =
                        truth.position.z - ship::rotate(truth.attitude(), config.sensors.imuPosition).z;
                    worst.radarUsed = true;
                    worst.baseAltitude = std::max(worst.baseAltitude, std::abs(nav.baseAltitude - base));
                    worst.radarUsedHighOrTilted = worst.radarUsedHighOrTilted || base > 301.0 ||
                                                  ship::tiltAngle(truth.attitude()) > 21.0 * kDeg;
                }
            }
        }
        truth.advance();
    }
    if (last != nullptr) {
        *last = composer.state();
    }
    return worst;
}

fsw::EngineFeedbackSample runningEngines(int count, double throttle) {
    fsw::EngineFeedbackSample engines;
    for (int i = 0; i < count; ++i) {
        engines.valid[i] = true;
        engines.throttle[i] = throttle;
        engines.state[i] = fsw::EngineState::Running;
    }
    return engines;
}

fsw::RcsFeedbackSample rcsAt(double headerPressure, double mainPressure) {
    fsw::RcsFeedbackSample rcs;
    for (int i = 0; i < fsw::kRcsThrusterCount; ++i) {
        rcs.thrusterValid[i] = true;
    }
    rcs.supplyValid[0] = rcs.supplyValid[1] = true;
    rcs.supplyPressure[0] = headerPressure;
    rcs.supplyPressure[1] = mainPressure;
    return rcs;
}

}  // namespace

TEST_CASE(ship_mass_estimator_burns_by_engine_feedback_and_follows_the_tank_law) {
    const ship::ShipConfig config;
    ship::MassEstimator estimator(config);
    estimator.reset(140000.0);
    const fsw::EngineFeedbackSample engines = runningEngines(3, 0.5);
    for (int i = 0; i < 1000; ++i) {
        estimator.update(0.01, engines, {}, {});
    }
    const double flow = 3.0 * 0.5 * config.engines.vacuumThrust / (config.engines.vacuumIsp * kG);  // [kg/s]
    const double expected = 140000.0 - 10.0 * flow;
    CHECK_NEAR(estimator.estimate().propellant, expected, 1e-6);
    const ship::MassEstimate law = ship::massFromPropellant(config.mass, expected);
    CHECK_NEAR(estimator.estimate().mass, law.mass, 1e-6);
    CHECK_NEAR(estimator.estimate().cgHeight, law.cgHeight, 1e-9);
    CHECK_NEAR(estimator.estimate().headerPropellant, law.headerPropellant, 1e-6);
    CHECK_NEAR(estimator.estimate().transverseInertia, law.transverseInertia, 1e-2);

    // The tank never goes negative.
    estimator.reset(10.0);
    estimator.update(1.0, engines, {}, {});
    CHECK(estimator.estimate().propellant == 0.0);

    // Off, starting and inhibited engines burn nothing, whatever was commanded.
    estimator.reset(100000.0);
    fsw::EngineFeedbackSample idle = engines;
    idle.state[0] = fsw::EngineState::Off;
    idle.state[1] = fsw::EngineState::Starting;
    idle.state[2] = fsw::EngineState::Inhibited;
    fsw::ActuatorCommand command;
    for (int i = 0; i < 3; ++i) {
        command.engines[i] = {true, 1.0};
    }
    estimator.update(1.0, idle, command, {});
    CHECK(estimator.estimate().propellant == 100000.0);
}

TEST_CASE(ship_mass_estimator_uses_the_command_when_throttle_feedback_is_invalid) {
    const ship::ShipConfig config;
    fsw::EngineFeedbackSample engines = runningEngines(1, 0.9);
    engines.valid[0] = false;
    fsw::ActuatorCommand command;
    command.engines[0] = {true, 0.4};
    ship::MassEstimator estimator(config);
    estimator.update(1.0, engines, command, {});
    const double flow = 0.4 * config.engines.vacuumThrust / (config.engines.vacuumIsp * kG);
    CHECK_NEAR(estimator.estimate().propellant, config.mass.initialPropellant - flow, 1e-6);
    ship::MassEstimator::Config without;
    without.useCommandWhenFeedbackInvalid = false;
    ship::MassEstimator strict(config, without);
    strict.update(1.0, engines, command, {});
    CHECK(strict.estimate().propellant == config.mass.initialPropellant);
}

TEST_CASE(ship_mass_estimator_counts_rcs_gas_and_repressurization_conserves_mass) {
    const ship::ShipConfig config;
    ship::MassEstimator estimator(config);
    estimator.reset(135000.0);
    const double initialMass = estimator.estimate().mass;
    // One 25 kN main-supply thruster at the reference pressure and one 10 kN nose vent at half of it.
    fsw::RcsFeedbackSample rcs = rcsAt(3.0e5, 6.0e5);
    rcs.open[0] = true;
    rcs.open[4] = true;
    for (int i = 0; i < 1000; ++i) {
        estimator.update(0.01, {}, {}, rcs);
    }
    const double used = (25.0e3 + 0.5 * 10.0e3) / (config.rcs.isp * kG) * 10.0;  // [kg]
    CHECK_NEAR(estimator.estimate().rcsGasVented, used, 1e-6);
    CHECK_NEAR(estimator.estimate().mass, initialMass - used, 1e-6);
    CHECK(estimator.estimate().propellant == 135000.0);

    // At or below the cutoff pressure nothing flows.
    fsw::RcsFeedbackSample empty = rcsAt(2.4e5, 2.0e5);
    empty.open[0] = true;
    empty.open[4] = true;
    estimator.update(1.0, {}, {}, empty);
    CHECK_NEAR(estimator.estimate().rcsGasVented, used, 1e-6);

    // A running engine (idle throttle here) refills both supplies from the liquid: the vehicle mass
    // does not change, the propellant does, and it stops when the supplies are full.
    const fsw::EngineFeedbackSample idle = runningEngines(1, 0.0);
    const double before = estimator.estimate().mass;
    estimator.update(1.0, idle, {}, rcsAt(5.0e5, 5.0e5));
    CHECK_NEAR(estimator.estimate().mass, before, 1e-6);
    CHECK(estimator.estimate().propellant < 135000.0);
    for (int i = 0; i < 100; ++i) {
        estimator.update(1.0, idle, {}, rcsAt(6.0e5, 6.0e5));
    }
    CHECK_NEAR(estimator.estimate().rcsGasVented, 0.0, 1e-6);
    CHECK_NEAR(estimator.estimate().propellant, 135000.0 - used, 1e-6);
    CHECK_NEAR(estimator.estimate().mass, before, 1e-6);

    // With a failed switch the command is counted; with a failed transducer the bookkept gas gives
    // the pressure (full: the reference).
    estimator.reset(135000.0);
    fsw::ActuatorCommand command;
    command.rcsCommanded = true;
    command.rcsOpen[1] = true;
    estimator.update(1.0, {}, command, {});
    CHECK_NEAR(estimator.estimate().rcsGasVented, 25.0e3 / (config.rcs.isp * kG), 1e-6);
}

TEST_CASE(ship_mass_estimator_gas_figures_match_sim_parameters) {
    const ship::MassEstimator::Config tuning;
    const sim::vehicle::RcsParams plant;
    for (int s = 0; s < fsw::kRcsSupplyCount; ++s) {
        CHECK(tuning.initialGasMass[s] == plant.initialGasMass[static_cast<std::size_t>(s)]);
        CHECK(tuning.repressRate[s] == plant.repressRate[static_cast<std::size_t>(s)]);
    }
}

TEST_CASE(ship_vertical_filter_fuses_delayed_gnss_without_latency_error) {
    const ship::ShipConfig config;
    ship::VerticalNavFilter filter(config);
    CHECK(!filter.initialized());
    CHECK(!filter.correctRadar({1.0, true, 10.0}, {}));
    filter.initialize(5000.0, 1.0, 0.0);
    const double accel = -6.0;  // [m/s^2] from rest
    const auto height = [accel](double t) { return 5000.0 + 0.5 * accel * t * t; };
    double worst = 0.0;
    for (int k = 1; k <= 2000; ++k) {
        const double t = 0.01 * k;
        filter.predict(accel, 0.01, t);
        if (k % 10 == 5) {
            const double fixTime = t - 0.05;
            if (fixTime > 0.0) {
                const auto result = filter.correctGnss(t, fixTime, height(fixTime), 0.03, accel * fixTime, 0.05);
                CHECK(result == fsw::HorizontalEstimator::DelayedResult::Applied);
            }
        }
        worst = std::max(worst, std::abs(filter.height() - height(t)));
    }
    CHECK(worst < 1e-6);
    CHECK_NEAR(filter.velocity(), accel * 20.0, 1e-6);
    CHECK(filter.heightSigma() > 0.0);
    CHECK(filter.heightSigma() < 0.03);
}

TEST_CASE(ship_vertical_filter_radar_gates) {
    const ship::ShipConfig config;
    const double imu = config.sensors.imuPosition.z;
    const Quat upright;
    ship::VerticalNavFilter filter(config);
    filter.initialize(100.0 + imu, 0.5, 0.0);
    CHECK(filter.correctRadar({0.0, true, 100.0}, upright));
    CHECK(filter.radarUsed());
    CHECK(!filter.correctRadar({0.0, true, 100.0}, upright));  // the same sample again
    CHECK(filter.radarUsed());
    filter.predict(0.0, 0.01, 0.01);
    CHECK(!filter.correctRadar({0.01, false, 100.0}, upright));  // invalid
    CHECK(!filter.radarUsed());
    filter.predict(0.0, 0.01, 0.02);
    CHECK(!filter.correctRadar({0.02, true, 140.0}, upright));  // innovation gate
    CHECK(filter.radarRejects() == 1);
    CHECK_NEAR(filter.height(), 100.0 + imu, 0.05);
    // Too tilted: 30 deg, with a consistent slant range.
    filter.predict(0.0, 0.01, 0.03);
    const Quat tilted = ship::attitudeFromHeadingBetaRoll(0.0, 30.0 * kDeg, 0.0);
    CHECK(!filter.correctRadar({0.03, true, 100.0 / std::cos(30.0 * kDeg)}, tilted));
    CHECK(filter.radarRejects() == 1);
    // Within the tilt gate the slant range and the IMU offset are resolved with the attitude.
    const Quat lean = ship::attitudeFromHeadingBetaRoll(0.0, 10.0 * kDeg, 0.0);
    ship::VerticalNavFilter leaning(config);
    leaning.initialize(100.0 + imu * std::cos(10.0 * kDeg), 5.0, 0.0);
    CHECK(leaning.correctRadar({0.0, true, 100.0 / std::cos(10.0 * kDeg)}, lean));
    CHECK_NEAR(leaning.height(), 100.0 + imu * std::cos(10.0 * kDeg), 1e-9);
    // Above the altitude gate.
    ship::VerticalNavFilter high(config);
    high.initialize(400.0 + imu, 1.0, 0.0);
    CHECK(!high.correctRadar({0.0, true, 400.0}, upright));
    CHECK(high.radarRejects() == 0);
    // A sample older than the newest state is moved there with the velocity.
    ship::VerticalNavFilter moving(config);
    moving.correctGnss(0.0, 0.0, 200.0 + imu, 0.05, -50.0, 0.01);  // starts in flight at -50 m/s
    CHECK_NEAR(moving.velocity(), -50.0, 1e-3);
    moving.predict(0.0, 0.01, 0.01);
    CHECK(moving.correctRadar({0.0, true, 200.0}, upright));
    CHECK_NEAR(moving.height(), 199.5 + imu, 0.02);
}

// A delayed GNSS update replays the history from the fix time; radar updates made after it must
// still count.
TEST_CASE(ship_vertical_filter_keeps_radar_updates_across_gnss_replay) {
    const ship::ShipConfig config;
    const double imu = config.sensors.imuPosition.z;
    ship::VerticalNavFilter filter(config);
    filter.initialize(100.0 + imu, 2.0, 0.0);
    for (int k = 1; k <= 10; ++k) {
        filter.predict(0.0, 0.01, 0.01 * k);
        if (k > 4) {
            CHECK(filter.correctRadar({0.01 * k, true, 101.0}, {}));
        }
    }
    const double before = filter.height();
    const double sigmaBefore = filter.heightSigma();
    CHECK(before > 100.9 + imu);
    // An uninformative fix valid before all the radar updates.
    const auto result = filter.correctGnss(0.10, 0.04, 100.0 + imu, 1000.0, 0.0, 1000.0);
    CHECK(result == fsw::HorizontalEstimator::DelayedResult::Applied);
    CHECK_NEAR(filter.height(), before, 0.01);
    CHECK_NEAR(filter.heightSigma(), sigmaBefore, 0.01);
}

TEST_CASE(ship_attitude_pad_calibration_levels_and_measures_gyro_bias) {
    const ship::ShipConfig config;
    ship::AttitudeAiding::Config tuning;
    tuning.initialHeading = 1.2;
    ship::AttitudeAiding aiding(config, tuning);
    // Standing 3 deg off vertical.
    const Quat truth = ship::fromAxisAngle({0.6, 0.8, 0.0}, 3.0 * kDeg) * ship::fromAxisAngle({0.0, 0.0, 1.0}, 1.2);
    const Vec3 force = ship::rotateInverse(truth, {0.0, 0.0, kG});
    const Vec3 bias{2.0e-4, -3.0e-4, 1.0e-4};
    fsw::ImuSample imu{0.0, true, {force.x, force.y, force.z}, {bias.x, bias.y, bias.z}};
    for (int k = 0; k < 1500; ++k) {
        aiding.calibrate(imu, 0.01);
    }
    CHECK(!aiding.calibrated());
    // A bump restarts the average.
    fsw::ImuSample bump = imu;
    bump.angularRate[0] = 0.5;
    aiding.calibrate(bump, 0.01);
    for (int k = 0; k < 1999; ++k) {
        aiding.calibrate(imu, 0.01);
    }
    CHECK(!aiding.calibrated());
    aiding.calibrate(imu, 0.01);
    CHECK(aiding.calibrated());
    aiding.calibrate(bump, 0.01);  // ignored afterwards
    CHECK(aiding.calibrated());
    CHECK_NEAR(ship::norm(aiding.gyroBias() - bias), 0.0, 1e-12);
    const Vec3 up = ship::rotate(aiding.attitude(), (1.0 / kG) * force);
    CHECK_NEAR(up.z, 1.0, 1e-12);
    // The heading is mission data; for a small tilt the shortest levelling keeps it.
    CHECK(angleBetween(aiding.attitude(), truth) < 0.1 * kDeg);

    // 90 deg of pitch with the bias removed: 9 deg/s for 10 s.
    const Quat start = aiding.attitude();
    const double rate[3] = {bias.x, bias.y + 9.0 * kDeg, bias.z};
    const double still[3] = {bias.x, bias.y, bias.z};
    aiding.propagate(still, 0.01);
    for (int k = 0; k < 1000; ++k) {
        aiding.propagate(rate, 0.01);
    }
    aiding.propagate(still, 0.01);
    const Quat expected = start * ship::fromAxisAngle({0.0, 1.0, 0.0}, 90.0 * kDeg);
    CHECK(angleBetween(aiding.attitude(), expected) < 1e-9);
}

TEST_CASE(ship_attitude_levelling_scales_with_world_up_force_and_is_gated) {
    const ship::ShipConfig config;
    ship::AttitudeAiding aiding(config);
    const Quat truth = ship::attitudeFromHeadingBetaRoll(0.4, 0.5 * ship::kPi, 0.0);
    const Vec3 phi{0.004, -0.003, 0.0};  // [rad] world-frame error of the estimate
    const Quat wrong = ship::fromAxisAngle((1.0 / ship::norm(phi)) * phi, ship::norm(phi)) * truth;
    const double up = 2.0 * kG;  // [m/s^2]
    // What the horizontal filter would call the apparent bias: rotated measurement minus truth.
    const Vec3 measured = ship::rotate(wrong, ship::rotateInverse(truth, {0.0, 0.0, up}));
    aiding.reset(wrong, {});
    for (int k = 1; k < 20; ++k) {
        CHECK(!aiding.level(measured.x, measured.y, up, true).applied);  // settling
    }
    const ship::AttitudeAiding::Levelling result = aiding.level(measured.x, measured.y, up, true);
    CHECK(result.applied);
    CHECK(angleBetween(aiding.attitude(), truth) < 2e-5);
    CHECK_NEAR(result.removedBiasEast, measured.x, 2e-4);
    CHECK_NEAR(result.removedBiasNorth, measured.y, 2e-4);
    CHECK(angleBetween(result.correction * wrong, aiding.attitude()) < 1e-9);
    // Gates; each restarts the settling.
    CHECK(!aiding.level(0.1, 0.1, up, false).applied);
    CHECK(!aiding.level(0.1, 0.1, up, true).applied);
    CHECK(!aiding.level(0.1, 0.1, 0.4 * kG, true).applied);
    const double fast[3] = {0.0, 0.2, 0.0};
    ship::AttitudeAiding::Config immediate;
    immediate.settleUpdates = 1;
    ship::AttitudeAiding quick(config, immediate);
    quick.reset({}, {});
    CHECK(quick.level(0.01, 0.0, up, true).applied);
    CHECK(!quick.level(0.01, 0.0, 0.4 * kG, true).applied);
    CHECK(!quick.level(0.01, 0.0, -up, true).applied);
    quick.propagate(fast, 0.01);
    CHECK(!quick.level(0.01, 0.0, up, true).applied);
    // The correction per update is limited.
    ship::AttitudeAiding limited(config, immediate);
    limited.reset({}, {});
    CHECK_NEAR(limited.level(100.0, 0.0, up, true).removedBiasEast, 0.01 * up, 1e-9);
}

// Noise-free sensors: lever arm, time alignment of the fix, the attitude history and the delayed
// fusion must reproduce the truth through the 90 deg pitchover and the flip. The antenna is 23 m from
// the IMU and fixes are 50 ms old, so a frame or timing error shows as meters.
TEST_CASE(ship_nav_composer_matches_exact_sensors_through_pitchover_and_flip) {
    const NavErrors worst = flySynthetic({}, 1);
    CHECK(worst.alwaysValid);
    CHECK(worst.cycles > 13000);
    CHECK(worst.position < 0.01);
    CHECK(worst.velocity < 0.01);
    CHECK(worst.attitude < 0.02 * kDeg);
    CHECK(worst.radarUsed);
    CHECK(!worst.radarUsedHighOrTilted);
    CHECK(worst.baseAltitude < 0.01);
}

// With a gyro and accelerometer bias and sensor noise of the modeled sizes the solution stays
// bounded. The limits are loose sanity bounds, not accuracy targets.
TEST_CASE(ship_nav_composer_stays_bounded_with_sensor_errors) {
    const SensorErrors errors{true, {1.0e-4, -1.5e-4, 0.8e-4}, {0.02, -0.015, 0.02}};
    const NavErrors worst = flySynthetic(errors, 7);
    CHECK(worst.alwaysValid);
    CHECK(worst.position < 1.0);
    CHECK(worst.velocity < 1.0);
    CHECK(worst.attitude < 1.5 * kDeg);
    CHECK(worst.radarUsed);
    CHECK(!worst.radarUsedHighOrTilted);
}

TEST_CASE(ship_nav_composer_is_deterministic) {
    const SensorErrors errors{true, {1.0e-4, -1.5e-4, 0.8e-4}, {0.02, -0.015, 0.02}};
    ship::NavState a;
    ship::NavState b;
    flySynthetic(errors, 3, &a);
    flySynthetic(errors, 3, &b);
    CHECK(a.position.x == b.position.x && a.position.y == b.position.y && a.position.z == b.position.z);
    CHECK(a.velocity.x == b.velocity.x && a.velocity.y == b.velocity.y && a.velocity.z == b.velocity.z);
    CHECK(a.attitude.w == b.attitude.w && a.attitude.x == b.attitude.x && a.attitude.y == b.attitude.y &&
          a.attitude.z == b.attitude.z);
    CHECK(a.positionSigma.z == b.positionSigma.z);
}

TEST_CASE(ship_nav_composer_starts_in_flight_and_reports_sensor_loss) {
    const ship::ShipConfig config = navShip();
    ship::NavComposer composer(config, navConfig());
    Sensors sensors(config, {}, 1);
    Truth truth;
    ship::NavComposer::Input input;
    while (truth.time() < 95.0) {  // gliding fast, nose horizontal
        sensors.sample(truth, input);
        truth.advance();
    }
    CHECK(ship::norm(truth.velocity) > 70.0);
    composer.reset(truth.attitude(), {});
    CHECK(!composer.state().valid);
    Truth atUpdate = truth;  // the truth of the latest flight cycle
    while (truth.time() < 98.0) {
        if (sensors.sample(truth, input)) {
            composer.update(input);
            atUpdate = truth;
        }
        truth.advance();
    }
    CHECK(composer.state().valid);
    CHECK(composer.state().gnssFix == fsw::GnssFixType::RtkFixed);
    CHECK(composer.state().gnssAge < 0.11);
    CHECK(ship::norm(composer.state().position - atUpdate.position) < 0.05);
    CHECK(ship::norm(composer.state().velocity - atUpdate.velocity) < 0.05);

    // GNSS lost: the IMU carries the solution, the age and the uncertainty grow.
    const double sigma = composer.state().positionSigma.x;
    while (truth.time() < 100.0) {
        if (sensors.sample(truth, input)) {
            input.gnss.valid = false;
            composer.update(input);
            atUpdate = truth;
        }
        truth.advance();
    }
    CHECK(composer.state().valid);
    CHECK(composer.state().gnssAge > 1.9);
    CHECK(composer.state().positionSigma.x > sigma);
    CHECK(ship::norm(composer.state().position - atUpdate.position) < 0.5);

    // IMU lost: invalid once older than maxImuAge.
    input.imu.valid = false;
    input.time += 0.5;
    CHECK(!composer.update(input).valid);
}

// headingSigma() against the spread of gyro-only attitude error about world up: 20 s of pad
// calibration and 200 s of propagation with white gyro noise (per 100 Hz sample), turn-on bias and
// bias random walk, over 100 seeds.
TEST_CASE(ship_nav_heading_sigma_matches_gyro_error_statistics) {
    const ship::ShipConfig config = navShip();
    const ship::NavComposer::Config tuning = navConfig();
    double sumSquares = 0.0;
    double predicted = 0.0;
    const int seeds = 100;
    for (int seed = 0; seed < seeds; ++seed) {
        sim::Rng rng(static_cast<std::uint64_t>(seed) + 100);
        const auto noise = [&rng](double s) {
            const double a = rng.normal(0.0, s);
            const double b = rng.normal(0.0, s);
            const double c = rng.normal(0.0, s);
            return Vec3{a, b, c};
        };
        ship::NavComposer composer(config, tuning);
        Vec3 bias = noise(1.0e-4);
        const Vec3 force = ship::rotateInverse(ship::fromAxisAngle({0.0, 0.0, 1.0}, kHeading), {0.0, 0.0, kG});
        ship::NavComposer::Input input;
        for (int k = 0; k <= 22000; ++k) {
            const Vec3 rate = bias + noise(tuning.gyroSampleNoiseSigma);
            bias = bias + noise(tuning.gyroBiasRandomWalk * 0.1);
            input.time = 0.01 * k;
            input.imu = {input.time, true, {force.x, force.y, force.z}, {rate.x, rate.y, rate.z}};
            input.padAlignment = k < 2000;
            composer.update(input);
        }
        const Vec3 error = ship::attitudeError(ship::fromAxisAngle({0.0, 0.0, 1.0}, kHeading),
                                               composer.attitudeAiding().attitude());
        sumSquares += error.z * error.z;  // upright: body z is world up
        predicted = composer.headingSigma();
    }
    const double rms = std::sqrt(sumSquares / seeds);
    CHECK(rms > 0.8 * predicted);
    CHECK(rms < 1.2 * predicted);
}
