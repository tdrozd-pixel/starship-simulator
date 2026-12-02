// 10 km flight control: AirData, FlapAllocator, RcsAllocator, BellyAttitudeController, GlideGuidance.
// Owner: control. Add test cases here; the file is already listed in tests/CMakeLists.txt.
// Physics, interfaces, signs, stability and determinism only (tests/CLAUDE.md).
//
// The closed-loop cases fly a test-local rigid body on the sim's ComponentAero (nominal), with
// first-order, rate limited flaps and an RCS that applies the allocator's commanded torque at once
// (no valve dynamics, full supply pressure). All vehicle figures are estimates.
#include <algorithm>
#include <array>
#include <cmath>
#include <iterator>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "TestFramework.hpp"
#include "fsw/ship/AirData.hpp"
#include "fsw/ship/BellyAttitudeController.hpp"
#include "fsw/ship/FlapAllocator.hpp"
#include "fsw/ship/GlideGuidance.hpp"
#include "fsw/ship/RcsAllocator.hpp"
#include "sim/env/Atmosphere.hpp"
#include "sim/vehicle/Rcs.hpp"
#include "sim/vehicle/aero/ComponentAero.hpp"

namespace {

namespace ship = fsw::ship;
namespace aero = sim::vehicle::aero;
using ship::kDeg;
using ship::Vec3;

constexpr double kGlidePropellant = 135000.0;  // [kg] the 285 t case

// Fills a navigation state at `height` with the given attitude and velocity (still air).
ship::NavState navAt(double height, const ship::Quat& attitude, const Vec3& velocity) {
    ship::NavState nav;
    nav.valid = true;
    nav.position = {0.0, 0.0, height};
    nav.baseAltitude = height;
    nav.velocity = velocity;
    nav.attitude = attitude;
    return nav;
}

ship::AirData airFor(const ship::NavState& nav) {
    ship::AirData air;
    air.valid = true;
    air.airVelocity = nav.velocity;
    air.dynamicPressure = std::max(500.0, ship::kinematicDynamicPressure(nav.position.z, nav.velocity));
    return air;
}

Eigen::Vector3d aeroMoment(const aero::ComponentAero& model, double alpha, double roll, const double (&fold)[4]) {
    aero::AeroInput in;
    const double speed = 100.0;
    in.airVelocity = speed * Eigen::Vector3d(std::sin(alpha) * std::cos(roll), std::sin(alpha) * std::sin(roll),
                                             std::cos(alpha));
    in.cgHeight = 23.81;
    in.density = 1.0;
    for (int i = 0; i < 4; ++i) {
        in.flapAngle[static_cast<std::size_t>(i)] = fold[i];
    }
    aero::AeroOutput out;
    model.evaluate(in, out);
    return out.moment;
}

struct BodyResult {
    double finalPitchError = 0.0;  // [rad]
    double finalRate = 0.0;        // [rad/s]
    double finalRoll = 0.0;        // [rad] |body y| axis tilt from level
    double largestPitchError = 0.0;  // after `judgeAfter`
    double largestBeta = 0.0;
};

// Rigid body on ComponentAero, flown by BellyAttitudeController and RcsAllocator toward
// heading 0 and the given beta. Still air.
BodyResult fly(double height, const Eigen::Vector3d& startVelocity, double startBeta, double startRoll,
               const Eigen::Vector3d& startRate, double seconds, double judgeAfter) {
    const ship::ShipConfig config;
    const aero::ComponentAero model;
    const sim::env::StandardAtmosphere1976 atmosphere;
    ship::BellyAttitudeController controller(config);
    ship::RcsAllocator rcs(config);
    const ship::MassEstimate mass = ship::massFromPropellant(config.mass, kGlidePropellant);

    const ship::Quat start = ship::attitudeFromHeadingBetaRoll(0.0, startBeta, startRoll);
    Eigen::Quaterniond q(start.w, start.x, start.y, start.z);
    Eigen::Vector3d position(0.0, 0.0, height);
    Eigen::Vector3d velocity = startVelocity;
    Eigen::Vector3d rate = startRate;
    double flap[4] = {config.flaps.trimForward, config.flaps.trimForward, config.flaps.trimAft,
                      config.flaps.trimAft};
    double command[4] = {flap[0], flap[1], flap[2], flap[3]};
    Vec3 rcsTorque;
    BodyResult result;
    const double dt = 0.002;
    const int steps = static_cast<int>(seconds / dt);
    for (int k = 0; k < steps; ++k) {
        const ship::Quat attitude{q.w(), q.x(), q.y(), q.z()};
        if (k % 5 == 0) {  // 100 Hz
            ship::BellyAttitudeController::Input in;
            in.nav = navAt(position.z(), attitude, {velocity.x(), velocity.y(), velocity.z()});
            in.nav.bodyRate = {rate.x(), rate.y(), rate.z()};
            in.mass = mass;
            in.air = airFor(in.nav);
            in.command.valid = true;
            in.command.rcsEnabled = true;
            in.command.attitude = ship::attitudeFromHeadingBetaRoll(0.0, 90.0 * kDeg, 0.0);
            for (int i = 0; i < 4; ++i) {
                in.flaps.valid[i] = true;
                in.flaps.angle[i] = flap[i];
            }
            const ship::BellyAttitudeController::Output out = controller.update(in);
            ship::RcsRequest request;
            request.enabled = out.rcsEnabled;
            request.torque = out.rcsTorqueRequest;
            request.essential = out.rcsEssential;
            request.cgHeight = mass.cgHeight;
            rcsTorque = rcs.update(request, 0.01).achievedTorque;
            for (int i = 0; i < 4; ++i) {
                command[i] = out.flapAngle[i];
            }
        }
        aero::AeroInput in;
        const Eigen::Matrix3d r = q.toRotationMatrix();
        const sim::env::AtmosphereSample air = atmosphere.at(position.z());
        in.airVelocity = r.transpose() * velocity;
        in.angularRate = rate;
        in.cgHeight = mass.cgHeight;
        in.density = air.density;
        in.speedOfSound = air.speedOfSound;
        double flapRate[4];
        for (int i = 0; i < 4; ++i) {
            flapRate[i] = std::clamp((command[i] - flap[i]) / config.flaps.timeConstant, -config.flaps.rateLimit,
                                     config.flaps.rateLimit);
            in.flapAngle[static_cast<std::size_t>(i)] = flap[i];
            in.flapRate[static_cast<std::size_t>(i)] = flapRate[i];
        }
        aero::AeroOutput out;
        model.evaluate(in, out);
        const Eigen::Vector3d inertia(mass.transverseInertia, mass.transverseInertia, mass.axialInertia);
        const Eigen::Vector3d moment = out.moment + Eigen::Vector3d(rcsTorque.x, rcsTorque.y, rcsTorque.z);
        const Eigen::Vector3d spin = (moment - rate.cross(inertia.cwiseProduct(rate))).cwiseQuotient(inertia);
        velocity += (r * out.force / mass.mass + Eigen::Vector3d(0.0, 0.0, -config.gravity)) * dt;
        position += velocity * dt;
        rate += spin * dt;
        if (rate.norm() > 1e-12) {
            q = (q * Eigen::Quaterniond(Eigen::AngleAxisd(rate.norm() * dt, rate.normalized()))).normalized();
        }
        for (int i = 0; i < 4; ++i) {
            flap[i] += flapRate[i] * dt;
        }
        const Eigen::Vector3d nose = q.toRotationMatrix().col(2);
        const double beta = std::acos(std::clamp(nose.z(), -1.0, 1.0));
        result.largestBeta = std::max(result.largestBeta, beta);
        if (k * dt > judgeAfter) {
            result.largestPitchError = std::max(result.largestPitchError, std::abs(beta - 90.0 * kDeg));
        }
        result.finalPitchError = std::abs(beta - 90.0 * kDeg);
        result.finalRoll = std::abs(std::asin(std::clamp(q.toRotationMatrix().col(1).z(), -1.0, 1.0)));
        result.finalRate = rate.norm();
    }
    return result;
}

}  // namespace

TEST_CASE(ship_air_data_estimates_q_and_alpha) {
    const ship::ShipConfig config;
    ship::AirDataEstimator estimator(config);
    const ship::MassEstimate mass = ship::massFromPropellant(config.mass, kGlidePropellant);
    // Belly flop falling at 150 m/s: the normal force is along body -x (up).
    ship::NavState nav = navAt(3000.0, ship::attitudeFromHeadingBetaRoll(0.0, 90.0 * kDeg, 0.0), {0.0, 0.0, -150.0});
    const double q = 8000.0;
    nav.specificForceBody = {-q * config.flaps.normalForceArea / mass.mass, 0.0, 0.0};
    ship::AirData air = estimator.update(nav, mass, false, 0.01);
    CHECK(air.valid);
    CHECK_NEAR(air.dynamicPressure, q, 20.0);
    CHECK_NEAR(air.angleOfAttack, 90.0 * kDeg, 1e-9);
    CHECK_NEAR(air.airVelocity.z, -150.0, 1e-9);
    // With engines running the estimate is held.
    nav.specificForceBody = {-40.0, 0.0, 0.0};
    air = estimator.update(nav, mass, true, 0.01);
    CHECK_NEAR(air.dynamicPressure, q, 20.0);
    // The floor, and an invalid navigation state.
    estimator.reset();
    nav.specificForceBody = {};
    CHECK_NEAR(estimator.update(nav, mass, false, 0.01).dynamicPressure, 500.0, 1e-9);
    nav.valid = false;
    CHECK(!estimator.update(nav, mass, false, 0.01).valid);
}

// The flight software's flap tables against the model they were derived from.
TEST_CASE(ship_flap_model_agrees_with_component_aero_and_config_gains) {
    const ship::ShipConfig config;
    const ship::FlapAllocator allocator(config);
    const aero::ComponentAero model;
    const double q = 0.5 * 1.0 * 100.0 * 100.0;
    const double trim[4] = {config.flaps.trimForward, config.flaps.trimForward, config.flaps.trimAft,
                            config.flaps.trimAft};
    const double cases[4][4] = {{80.0, 80.0, 30.0, 30.0}, {33.0, 33.0, 77.0, 77.0}, {50.0, 66.0, 52.0, 70.0},
                                {72.0, 47.0, 63.0, 44.0}};
    for (const auto& degrees : cases) {
        const double fold[4] = {degrees[0] * kDeg, degrees[1] * kDeg, degrees[2] * kDeg, degrees[3] * kDeg};
        const Eigen::Vector3d truth =
            aeroMoment(model, 90.0 * kDeg, 0.0, fold) - aeroMoment(model, 90.0 * kDeg, 0.0, trim);
        const Vec3 known = allocator.modelTorque(fold, q);
        const double tolerance = 0.03 * truth.norm() + 3.0 * q;
        CHECK_NEAR(known.x, truth.x(), tolerance);
        CHECK_NEAR(known.y, truth.y(), tolerance);
        CHECK_NEAR(known.z, truth.z(), tolerance);
    }
    // Near the trim the table's slopes are the shared config gains.
    const auto slope = [&](const double (&pattern)[4]) {
        double plus[4];
        double minus[4];
        for (int i = 0; i < 4; ++i) {
            plus[i] = trim[i] + 2.0 * kDeg * pattern[i];
            minus[i] = trim[i] - 2.0 * kDeg * pattern[i];
        }
        return (1.0 / (4.0 * kDeg)) * (allocator.modelTorque(plus, 1.0) - allocator.modelTorque(minus, 1.0));
    };
    const Vec3 pitch = slope(ship::ShipFlapConfig::kPitchPattern);
    const Vec3 yaw = slope(ship::ShipFlapConfig::kYawPattern);
    const Vec3 roll = slope(ship::ShipFlapConfig::kRollPattern);
    CHECK_NEAR(pitch.y, config.flaps.pitchGain, 0.08 * config.flaps.pitchGain);
    CHECK_NEAR(yaw.x, config.flaps.yawGain, 0.08 * config.flaps.yawGain);
    CHECK_NEAR(yaw.z, config.flaps.yawPatternRoll, 60.0);
    CHECK_NEAR(roll.z, config.flaps.rollGain, 0.08 * config.flaps.rollGain);
    CHECK_NEAR(roll.x, config.flaps.rollPatternYaw, 80.0);
}

TEST_CASE(ship_flap_allocator_signs_priority_and_limits) {
    const ship::ShipConfig config;
    const ship::FlapAllocator allocator(config);
    const double q = 8000.0;
    // Small requests on one axis are met, with the right sign and no other axis.
    for (int axis = 0; axis < 3; ++axis) {
        for (const double sign : {-1.0, 1.0}) {
            Vec3 wanted;
            (axis == 0 ? wanted.x : axis == 1 ? wanted.y : wanted.z) = sign * 3.0e5;
            const auto result = allocator.allocate(wanted, q);
            CHECK(ship::norm(result.achievedTorque - wanted) < 4.0e4);
            CHECK(!result.pitchSaturated && !result.rollSaturated && !result.yawSaturated);
        }
    }
    const auto noseDown = allocator.allocate({0.0, 1.0e6, 0.0}, q);
    CHECK(noseDown.angle[0] > config.flaps.trimForward && noseDown.angle[2] < config.flaps.trimAft);
    // Pitch is kept when roll and heading ask for everything.
    const auto crowded = allocator.allocate({5.0e7, 1.0e6, 5.0e7}, q);
    CHECK_NEAR(crowded.achievedTorque.y, 1.0e6, 2.0e5);
    CHECK(crowded.rollSaturated && crowded.yawSaturated);
    // Roll comes before heading.
    const auto rollFirst = allocator.allocate({5.0e7, 0.0, 3.0e5}, q);
    CHECK_NEAR(rollFirst.achievedTorque.z, 3.0e5, 1.0e3 + 0.03 * 3.0e5);
    CHECK(rollFirst.yawSaturated && !rollFirst.rollSaturated);
    // Limits hold for any request and pitch center.
    for (int k = 0; k < 400; ++k) {
        const Vec3 wanted{4.0e6 * std::sin(1.7 * k), 3.0e7 * std::sin(0.9 * k), 2.0e6 * std::cos(2.3 * k)};
        const auto result = allocator.allocate(wanted, q, 0.6 * std::sin(0.37 * k));
        double sum = 0.0;
        for (int i = 0; i < 4; ++i) {
            CHECK(result.angle[i] >= config.flaps.minFold - 1e-9);
            CHECK(result.angle[i] <= config.flaps.maxFold + 1e-9);
            sum += result.angle[i];
        }
        CHECK(sum / 4.0 >= config.flaps.minMeanFold - 1e-9);
    }
    // Below the minimum dynamic pressure: trim folds, everything left over.
    const auto thin = allocator.allocate({1.0e5, 1.0e5, 1.0e5}, 50.0);
    CHECK_NEAR(thin.angle[0], config.flaps.trimForward, 1e-9);
    CHECK_NEAR(thin.angle[2], config.flaps.trimAft, 1e-9);
    CHECK_NEAR(thin.residualTorque.y, 1.0e5, 1e-9);
    CHECK(ship::norm(allocator.authority(50.0)) == 0.0);
    const Vec3 authority = allocator.authority(q);
    CHECK(authority.x > 0.0 && authority.y > authority.x && authority.z > 0.0);
}

TEST_CASE(ship_rcs_allocator_average_follows_request_with_minimum_pulses) {
    const ship::ShipConfig config;
    const Vec3 requests[3] = {{3.0e5, 0.0, 0.0}, {0.0, -2.0e5, 0.0}, {2.0e5, 3.0e5, -1.0e5}};
    for (const Vec3& wanted : requests) {
        ship::RcsAllocator allocator(config);
        ship::RcsRequest request;
        request.enabled = true;
        request.torque = wanted;
        request.cgHeight = 23.81;
        Vec3 sum;
        Vec3 force;
        int length[fsw::kRcsThrusterCapacity] = {};
        int gap[fsw::kRcsThrusterCapacity] = {};
        std::fill(std::begin(gap), std::end(gap), 1000);
        // The plant's discrete valve at 1 kHz, to check what the commands really drive.
        sim::vehicle::RcsParams plant;
        sim::vehicle::RcsValveDriver valves;
        valves.reset();
        Vec3 delivered;
        long long tick = 0;
        const int cycles = 2000;
        for (int k = 0; k < cycles; ++k) {
            const ship::RcsAllocation out = allocator.update(request, 0.01);
            sum = sum + out.achievedTorque;
            force = force + out.netForceBody;
            CHECK(!out.saturated);
            for (int i = 0; i < fsw::kRcsThrusterCapacity; ++i) {
                CHECK(!out.open[i] || i < config.rcs.count);
                if (out.open[i]) {
                    CHECK(gap[i] == 0 || gap[i] >= 2);  // no gap the valve would not see
                    ++length[i];
                    gap[i] = 0;
                } else {
                    CHECK(length[i] == 0 || length[i] >= 5);  // never shorter than 50 ms
                    length[i] = 0;
                    ++gap[i];
                }
            }
            std::array<bool, sim::vehicle::kRcsThrusterCapacity> commanded = {};
            for (int i = 0; i < fsw::kRcsThrusterCapacity; ++i) {
                commanded[static_cast<std::size_t>(i)] = out.open[i];
            }
            for (int ms = 0; ms < 10; ++ms, ++tick) {
                valves.update(plant, static_cast<double>(tick) * 0.001, true, commanded, plant.fault);
                for (int i = 0; i < config.rcs.count; ++i) {
                    if (valves.driven(i)) {
                        delivered = delivered + 0.001 * config.rcs.torque(i, request.cgHeight);
                    }
                }
            }
        }
        CHECK(ship::norm((1.0 / (0.01 * cycles)) * delivered - wanted) < 0.08 * ship::norm(wanted));
        const Vec3 average = (1.0 / cycles) * sum;
        // Commands run a little longer than the drive (the valve opens later than it closes).
        CHECK(ship::norm(average - wanted) < 0.2 * ship::norm(wanted));
        CHECK(ship::norm((1.0 / cycles) * force) < 1.5e4);
    }
}

TEST_CASE(ship_rcs_allocator_deadband_health_supply_and_saturation) {
    const ship::ShipConfig config;
    ship::RcsAllocator allocator(config);
    ship::RcsRequest request;
    request.enabled = true;
    request.cgHeight = 23.81;
    const auto anyOpen = [](const ship::RcsAllocation& a) {
        return std::any_of(std::begin(a.open), std::end(a.open), [](bool b) { return b; });
    };
    // Inside the deadband nothing ever fires.
    request.torque = {2.5e4, -2.5e4, 0.9e4};
    for (int k = 0; k < 500; ++k) {
        CHECK(!anyOpen(allocator.update(request, 0.01)));
    }
    // What is available matches the design's pure torque table (net force free).
    ship::RcsAllocation out = allocator.update(request, 0.01);
    CHECK_NEAR(out.availablePositive.x, 1419.0e3, 5.0e3);
    CHECK_NEAR(out.availablePositive.y, 1167.0e3, 5.0e3);
    CHECK_NEAR(out.availableNegative.y, 1283.0e3, 5.0e3);
    CHECK_NEAR(out.availablePositive.z, 478.0e3, 5.0e3);
    // A single failure keeps both signs on every axis.
    for (int failed = 0; failed < config.rcs.count; ++failed) {
        ship::RcsRequest broken = request;
        broken.torque = {5.0e5, 5.0e5, 2.0e5};
        broken.unhealthy[failed] = true;
        ship::RcsAllocator fresh(config);
        for (int k = 0; k < 100; ++k) {
            const ship::RcsAllocation a = fresh.update(broken, 0.01);
            CHECK(!a.open[failed]);
            CHECK(a.availablePositive.x > 2.0e5 && a.availableNegative.x > 2.0e5);
            CHECK(a.availablePositive.y > 2.0e5 && a.availableNegative.y > 2.0e5);
            CHECK(a.availablePositive.z > 2.0e5 && a.availableNegative.z > 2.0e5);
        }
    }
    // Beyond what is there: saturated, and pitch is not given up for heading.
    request.torque = {5.0e6, 5.0e5, 0.0};
    Vec3 sum;
    for (int k = 0; k < 500; ++k) {
        out = allocator.update(request, 0.01);
        CHECK(out.saturated);
        sum = sum + out.achievedTorque;
    }
    CHECK_NEAR(sum.y / 500.0, 5.0e5, 1.0e5);
    CHECK(sum.x / 500.0 > 3.0e5);
    // Supply pressure: half the reference gives half the authority; below the reserve only
    // essential requests are served; at the cutoff nothing is.
    request.torque = {0.0, 3.0e5, 0.0};
    for (int s = 0; s < fsw::kRcsSupplyCount; ++s) {
        request.feedback.supplyValid[s] = true;
        request.feedback.supplyPressure[s] = 3.0e5;
    }
    allocator.reset();
    out = allocator.update(request, 0.01);
    CHECK(out.supplyLow[0] && out.supplyLow[1]);
    CHECK(out.availablePositive.y == 0.0);
    request.essential = true;
    out = allocator.update(request, 0.01);
    CHECK_NEAR(out.availablePositive.y, 0.5 * 1167.0e3, 5.0e3);
    for (int s = 0; s < fsw::kRcsSupplyCount; ++s) {
        request.feedback.supplyPressure[s] = 2.4e5;
    }
    for (int k = 0; k < 20; ++k) {
        CHECK(!anyOpen(allocator.update(request, 0.01)));
    }
    // Disabled: every valve closes at once.
    request.feedback = {};
    for (int k = 0; k < 20; ++k) {
        allocator.update(request, 0.01);
    }
    request.enabled = false;
    CHECK(!anyOpen(allocator.update(request, 0.01)));
    // apply() copies the commands.
    fsw::ActuatorCommand command;
    out = {};
    out.open[3] = true;
    ship::RcsAllocator::apply(out, command);
    CHECK(command.rcsCommanded && command.rcsOpen[3] && !command.rcsOpen[4]);
}

TEST_CASE(ship_belly_controller_signs_windward_leeward_and_no_air) {
    const ship::ShipConfig config;
    const ship::MassEstimate mass = ship::massFromPropellant(config.mass, kGlidePropellant);
    ship::BellyAttitudeController::Input in;
    in.mass = mass;
    in.command.valid = true;
    in.command.rcsEnabled = true;
    in.command.attitude = ship::attitudeFromHeadingBetaRoll(0.0, 90.0 * kDeg, 0.0);

    // Belly flop, 2 deg short of the target beta: wants +M_y, forward flaps folded more.
    in.nav = navAt(3000.0, ship::attitudeFromHeadingBetaRoll(0.0, 88.0 * kDeg, 0.0), {0.0, 0.0, -140.0});
    in.air = airFor(in.nav);
    ship::BellyAttitudeController controller(config);
    auto out = controller.update(in);
    CHECK(out.flapsCommanded && out.attitudeError.y > 0.0);
    CHECK(out.torqueDemand.y > 0.0 && out.flapTorque.y > 0.0);
    CHECK(out.flapAngle[0] > out.flapAngle[2]);
    CHECK(!out.rcsEssential);

    // Engine cutoff: climbing, nose 45 deg, the flow on the LEEWARD side. The trim folds would
    // push the nose over at about +2.8 MN m, so the flaps go forward-folded and aft-open, and
    // the RCS pushes the other way.
    in.nav = navAt(9500.0, ship::attitudeFromHeadingBetaRoll(0.0, 45.0 * kDeg, 0.0), {0.0, 0.0, 98.0});
    in.nav.bodyRate = {0.0, 0.15, 0.0};
    in.air = airFor(in.nav);
    out = controller.update(in);
    CHECK(out.flapAngle[0] > 70.0 * kDeg && out.flapAngle[2] < 40.0 * kDeg);
    CHECK(out.flapTorque.y < -1.0e6);
    CHECK(out.rcsEnabled && out.rcsEssential && out.rcsTorqueRequest.y < 0.0);

    // No air (apogee): trim folds, the RCS gets the whole demand.
    in.nav = navAt(9960.0, ship::attitudeFromHeadingBetaRoll(0.0, 70.0 * kDeg, 0.0), {0.0, 0.0, 1.0});
    in.air = airFor(in.nav);
    out = controller.update(in);
    CHECK_NEAR(out.flapAngle[0], config.flaps.trimForward, 1e-9);
    CHECK_NEAR(out.flapAngle[2], config.flaps.trimAft, 1e-9);
    CHECK_NEAR(out.rcsTorqueRequest.y, out.torqueDemand.y, 1e-6);
    CHECK(out.rcsTorqueRequest.y > 0.0);

    // RCS off, a flap preset, and no navigation.
    in.command.rcsEnabled = false;
    CHECK(!controller.update(in).rcsEnabled);
    in.command.flapPresetActive = true;
    for (double& fold : in.command.flapPreset) {
        fold = 90.0 * kDeg;
    }
    CHECK_NEAR(controller.update(in).flapAngle[1], config.flaps.maxFold, 1e-9);
    in.nav.valid = false;
    out = controller.update(in);
    CHECK(out.flapsCommanded && !out.rcsEnabled);
    CHECK_NEAR(out.flapAngle[3], config.flaps.trimAft, 1e-9);
}

// Stability on the real aero model (nominal): from engine cutoff to the belly flop, and recovery
// from a disturbance in the belly flop.
TEST_CASE(ship_belly_controller_captures_the_belly_flop_from_cutoff) {
    const BodyResult result = fly(9500.0, {15.0, 0.0, 98.0}, 45.0 * kDeg, 0.0, {0.0, 0.07, 0.0}, 40.0, 25.0);
    CHECK(result.largestBeta < 125.0 * kDeg);
    CHECK(result.largestPitchError < 15.0 * kDeg);
    CHECK(result.finalPitchError < 8.0 * kDeg);
    CHECK(result.finalRate < 0.05);
}

TEST_CASE(ship_belly_controller_damps_a_disturbed_belly_flop) {
    const BodyResult result =
        fly(8000.0, {0.0, 0.0, -140.0}, 80.0 * kDeg, 10.0 * kDeg, {0.0, 0.0, 0.0}, 30.0, 20.0);
    CHECK(result.largestPitchError < 5.0 * kDeg);
    CHECK(result.finalRoll < 3.0 * kDeg);
    CHECK(result.finalRate < 0.03);
    // Same inputs, same result.
    const BodyResult again =
        fly(8000.0, {0.0, 0.0, -140.0}, 80.0 * kDeg, 10.0 * kDeg, {0.0, 0.0, 0.0}, 30.0, 20.0);
    CHECK(again.finalRate == result.finalRate && again.finalPitchError == result.finalPitchError);
}

TEST_CASE(ship_glide_guidance_capture_steering_and_alpha_limit) {
    ship::ShipConfig config;
    const ship::MassEstimate mass = ship::massFromPropellant(config.mass, kGlidePropellant);
    ship::GlideGuidance::Input in;
    in.mass = mass;
    in.flip.valid = true;
    in.flip.ignitionAltitude = 1500.0;
    in.dt = 0.01;
    const ship::Quat belly = ship::attitudeFromHeadingBetaRoll(0.0, 90.0 * kDeg, 0.0);

    ship::GlideGuidance guidance(config);
    // Climbing: not captured however high q is; the belly attitude, RCS on, engines off.
    in.nav = navAt(8000.0, belly, {0.0, 0.0, 100.0});
    in.air = airFor(in.nav);
    in.air.dynamicPressure = 5000.0;
    auto out = guidance.update(in);
    CHECK(out.command.valid && out.command.rcsEnabled && !out.status.captured);
    CHECK(out.command.engineMask == ship::kNoEngines);
    CHECK_NEAR(out.status.theta, 0.0, 1e-12);
    CHECK_NEAR(ship::norm(ship::attitudeError(out.command.attitude, belly)), 0.0, 1e-9);

    // Steering directions, from a fall straight down. The aim is the seat (no flip travel).
    const auto steer = [&](double east, double north) {
        ship::GlideGuidance g(config);
        in.nav = navAt(7000.0, belly, {0.0, 0.0, -150.0});
        in.nav.position = {config.seat[0] + east, config.seat[1] + north, 7000.0};
        in.nav.specificForceBody = {-9.0, 0.0, 0.0};
        in.air = airFor(in.nav);
        ship::GlideGuidance::Output result;
        for (int k = 0; k < 800; ++k) {
            result = g.update(in);
            CHECK(std::abs(result.status.heading) <= 35.0 * kDeg + 1e-9);
            CHECK(std::abs(result.status.theta) <= 25.0 * kDeg + 1e-9);
        }
        CHECK(result.status.captured);
        return result.status;
    };
    CHECK(steer(-800.0, 0.0).theta > 1.0 * kDeg);   // target ahead: nose down
    CHECK(steer(800.0, 0.0).theta < -1.0 * kDeg);   // behind: nose up, no turning around
    const auto left = steer(-500.0, -500.0);        // target ahead and north
    CHECK(left.heading > 10.0 * kDeg && left.theta > 0.0);
    const auto right = steer(-500.0, 500.0);
    CHECK(right.heading < -10.0 * kDeg && right.theta > 0.0);
    CHECK(std::abs(steer(0.0, 0.0).theta) < 1.0 * kDeg);

    // The alpha limit wins: with a large forward speed the nose may not be lowered any further.
    ship::GlideGuidance limited(config);
    in.nav = navAt(7000.0, belly, {80.0, 0.0, -120.0});
    in.nav.position.x = -3000.0;
    in.nav.specificForceBody = {-9.0, 0.0, 0.0};
    in.air = airFor(in.nav);
    ship::GlideGuidance::Output result;
    for (int k = 0; k < 800; ++k) {
        result = limited.update(in);
    }
    CHECK(result.status.alphaLimited);
    CHECK(result.status.theta < -10.0 * kDeg);  // alpha at theta 0 would be 56 deg
    CHECK(result.status.alphaPredicted > 70.0 * kDeg);
    CHECK(result.status.alphaPredicted < 105.0 * kDeg);
}
