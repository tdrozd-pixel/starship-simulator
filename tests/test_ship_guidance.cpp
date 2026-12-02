// 10 km flight guidance: engine allocator, powered attitude, ascent, flip, landing burn.
// Owner: guidance. Add test cases here; the file is already listed in tests/CMakeLists.txt.
// Physics, interfaces and determinism only (tests/CLAUDE.md).
#include <cmath>

#include "TestFramework.hpp"
#include "fsw/ship/AscentGuidance.hpp"
#include "fsw/ship/FlipGuidance.hpp"
#include "fsw/ship/LandingBurnGuidance.hpp"
#include "fsw/ship/MaskedEngineAllocator.hpp"
#include "fsw/ship/PoweredAttitudeController.hpp"
#include "sim/vehicle/HopperParams.hpp"

namespace {

namespace ship = fsw::ship;
using ship::kDeg;
using ship::Quat;
using ship::Vec3;

constexpr double kSeaLevel = 101325.0;  // [Pa]

struct Wrench {
    Vec3 force;
    Vec3 torque;
    double thrust = 0.0;  // sum of magnitudes [N]
};

// Force and torque of the allocated engines from the sim's engine geometry and conventions
// (HopperDynamics), independent of the allocator's own bookkeeping.
Wrench simWrench(const ship::MaskedEngineAllocator::Result& r, double cg) {
    const sim::vehicle::HopperParams p;
    Wrench w;
    for (int i = 0; i < fsw::kSeaLevelEngineCount; ++i) {
        if (r.throttle[i] <= 0.0) {
            continue;
        }
        const double thrust = r.throttle[i] * p.vacuumThrust() - kSeaLevel * p.nozzleExitArea();
        const Vec3 dir{std::cos(r.pitch[i]) * std::sin(r.yaw[i]), -std::sin(r.pitch[i]),
                       std::cos(r.pitch[i]) * std::cos(r.yaw[i])};
        const double azimuth = p.engineAzimuth0 + 2.0 * ship::kPi * i / 3.0;
        const Vec3 position{p.engineClusterRadius * std::cos(azimuth), p.engineClusterRadius * std::sin(azimuth),
                            p.gimbalHeight - cg};
        w.force = w.force + thrust * dir;
        w.torque = w.torque + ship::cross(position, thrust * dir);
        w.thrust += thrust;
        CHECK(std::abs(r.pitch[i]) <= p.gimbalLimit + 1e-12);
        CHECK(std::abs(r.yaw[i]) <= p.gimbalLimit + 1e-12);
        CHECK(r.throttle[i] >= p.minThrottle - 1e-12 && r.throttle[i] <= 1.0 + 1e-12);
    }
    return w;
}

ship::MaskedEngineAllocator::Request request(ship::EngineMask mask, double thrust, const Vec3& torque) {
    ship::MaskedEngineAllocator::Request r;
    r.mask = mask;
    r.totalThrust = thrust;
    r.torque = torque;
    r.cgHeight = 23.81;
    r.ambientPressure = kSeaLevel;
    return r;
}

fsw::EngineFeedbackSample feedback(ship::EngineMask running, double throttle) {
    fsw::EngineFeedbackSample f;
    for (int i = 0; i < fsw::kEngineCount; ++i) {
        const bool on = i < fsw::kSeaLevelEngineCount && ship::engineInMask(running, i);
        f.valid[i] = true;
        f.state[i] = on ? fsw::EngineState::Running : fsw::EngineState::Off;
        f.throttle[i] = on ? throttle : 0.0;
    }
    return f;
}

ship::NavState navAt(double altitude, const Vec3& velocity, const Quat& attitude, double east = 0.0) {
    ship::NavState n;
    n.valid = true;
    n.position = {east, 0.0, altitude + 23.8};
    n.velocity = velocity;
    n.attitude = attitude;
    n.baseAltitude = altitude;
    n.gnssFix = fsw::GnssFixType::RtkFixed;
    n.gnssAge = 0.05;
    return n;
}

}  // namespace

TEST_CASE(ship_masked_allocator_makes_the_requested_torque_on_the_sim_geometry) {
    const ship::ShipConfig config;
    const ship::MaskedEngineAllocator allocator(config);
    for (const ship::EngineMask mask : {ship::kAllSeaLevelEngines, ship::kLandingEnginePair}) {
        const double thrust = 0.7 * allocator.maxThrust(mask, kSeaLevel);
        for (const Vec3& wanted : {Vec3{}, Vec3{2.0e6, 0.0, 0.0}, Vec3{0.0, -6.0e6, 0.0}, Vec3{0.0, 6.0e6, 0.0},
                                   Vec3{0.0, 0.0, 8.0e4}, Vec3{-1.0e6, 3.0e6, -6.0e4}}) {
            const auto r = allocator.allocate(request(mask, thrust, wanted));
            const Wrench w = simWrench(r, 23.81);
            CHECK(ship::norm(w.torque - wanted) < 3.0e4);
            CHECK(ship::norm(w.torque + r.residualTorque - wanted) < 1.0);  // the residual is exact
            CHECK_NEAR(w.thrust, thrust, 1.0);
            CHECK_NEAR(r.totalThrust, thrust, 1.0);
            CHECK(!r.gimbalSaturated && !r.rollSaturated && !r.thrustLimited);
        }
    }
}

TEST_CASE(ship_masked_allocator_pair_trims_its_offset_and_rolls_with_differential_gimbal) {
    const ship::ShipConfig config;
    const ship::MaskedEngineAllocator allocator(config);
    const double thrust = allocator.maxThrust(ship::kLandingEnginePair, kSeaLevel);
    const auto trim = allocator.allocate(request(ship::kLandingEnginePair, thrust, {}));
    CHECK(trim.throttle[0] == 0.0 && trim.pitch[0] == 0.0);
    CHECK_NEAR(trim.pitch[1], -2.19 * kDeg, 0.05 * kDeg);  // common trim of the pair's own moment
    CHECK_NEAR(trim.pitch[2], trim.pitch[1], 1e-9);
    CHECK_NEAR(trim.yaw[1], 0.0, 1e-9);
    const auto roll = allocator.allocate(request(ship::kLandingEnginePair, thrust, {0.0, 0.0, 1.0e5}));
    // Engine 1 is on -x: positive roll needs its force toward -y (positive pitch), engine 2 opposite.
    CHECK(roll.pitch[1] > trim.pitch[1] && roll.pitch[2] < trim.pitch[2]);
    CHECK_NEAR(simWrench(roll, 23.81).torque.z, 1.0e5, 2.0e3);
    // A pitch torque (+M_y) deflects the yaw gimbals negative; its roll coupling is cancelled.
    const auto pitch = allocator.allocate(request(ship::kLandingEnginePair, thrust, {0.0, 8.0e6, 0.0}));
    CHECK(pitch.yaw[1] < 0.0 && pitch.yaw[2] < 0.0);
    CHECK(std::abs(simWrench(pitch, 23.81).torque.z) < 2.0e3);
}

TEST_CASE(ship_masked_allocator_limits_report_residuals) {
    const ship::ShipConfig config;
    const ship::MaskedEngineAllocator allocator(config);
    const double high = allocator.maxThrust(ship::kLandingEnginePair, kSeaLevel);
    const double low = allocator.minThrust(ship::kLandingEnginePair, kSeaLevel);
    CHECK_NEAR(low / 9806.65, 207.5e0, 0.5);  // two engines at the 40 percent floor [tf]
    CHECK_NEAR(high / 9806.65, 560.0, 0.5);

    // Far more pitch than the gimbals can make: saturated, correct sign, the rest reported.
    const double mid = 0.7 * high;
    const auto big = allocator.allocate(request(ship::kLandingEnginePair, mid, {0.0, 5.0e7, 8.0e5}));
    CHECK(big.gimbalSaturated && big.rollSaturated && big.differentialThrottleUsed);
    const Wrench w = simWrench(big, 23.81);
    CHECK(w.torque.y > 1.5e7 && w.torque.y < 5.0e7);
    CHECK(ship::norm(w.torque + big.residualTorque - Vec3{0.0, 5.0e7, 8.0e5}) < 1.0);
    CHECK_NEAR(big.totalThrust, mid, 1.0e4);  // differential throttle keeps the total

    // One engine: no roll authority; the wanted roll is residual.
    const auto one = allocator.allocate(request(0x2, 0.5 * high, {0.0, 0.0, 5.0e4}));
    CHECK(one.rollSaturated);
    CHECK(one.residualTorque.z != 0.0);

    // Thrust outside the throttle range, and no engines.
    CHECK(allocator.allocate(request(ship::kLandingEnginePair, 0.5 * low, {})).thrustLimited);
    const auto none = allocator.allocate(request(ship::kNoEngines, high, {1.0, 2.0, 3.0}));
    CHECK(none.totalThrust == 0.0 && none.residualTorque.y == 2.0);
    CHECK(none.throttle[1] == 0.0);
}

TEST_CASE(ship_powered_attitude_signs_and_torque_arbitration) {
    const ship::ShipConfig config;
    const ship::PoweredAttitudeController controller(config);
    ship::PoweredAttitudeController::Input in;
    in.nav = navAt(5000.0, {}, Quat{});
    in.mass = ship::massFromPropellant(config.mass, 135000.0);
    in.command.valid = true;
    in.command.attitude = ship::attitudeFromHeadingBetaRoll(0.0, 2.0 * kDeg, 0.0);  // nose toward east
    in.command.engineMask = ship::kLandingEnginePair;
    in.command.totalThrust = 4.0e6;
    in.command.rcsEnabled = true;
    in.engines = feedback(ship::kLandingEnginePair, (2.0e6 + kSeaLevel * config.engines.nozzleExitArea) /
                                                        config.engines.vacuumThrust);

    const auto out = controller.update(in);
    CHECK_NEAR(out.attitudeError.y, 2.0 * kDeg, 1e-9);
    CHECK(out.torqueDemand.y > 0.0);
    CHECK(!out.engines[0].on && out.engines[1].on && out.engines[2].on);
    CHECK(out.gimbals[1].yaw < 0.0);
    CHECK(simWrench(out.allocation, in.mass.cgHeight).torque.y > 0.0);
    // Within gimbal authority: the RCS gets next to nothing.
    CHECK(out.rcsEnabled);
    CHECK(ship::norm(out.rcsTorqueRequest) < 5.0e4);

    // Start delay: no commanded engine runs, so the RCS gets the whole demand; the gimbals are pre-positioned.
    in.engines = feedback(ship::kNoEngines, 0.0);
    const auto starting = controller.update(in);
    CHECK(starting.engines[1].on);
    CHECK(starting.gimbals[1].yaw < 0.0);
    CHECK_NEAR(starting.rcsTorqueRequest.y, starting.torqueDemand.y, 1e-6);
    CHECK(starting.rcsEssential);

    // RCS only when the guidance allows it.
    in.command.rcsEnabled = false;
    const auto off = controller.update(in);
    CHECK(!off.rcsEnabled && ship::norm(off.rcsTorqueRequest) == 0.0);

    // One engine: roll goes to the RCS.
    in.command.rcsEnabled = true;
    in.command.engineMask = 0x2;
    in.command.attitude = ship::attitudeFromHeadingBetaRoll(0.0, 0.0, 5.0 * kDeg);
    in.engines = feedback(0x2, 0.7);
    const auto single = controller.update(in);
    CHECK(single.torqueDemand.z > 0.0);
    CHECK(single.rcsTorqueRequest.z > 0.5 * single.torqueDemand.z);

    // A throttle still ramping up gets a larger gimbal angle for the same torque.
    in.command.engineMask = ship::kLandingEnginePair;
    in.command.attitude = ship::attitudeFromHeadingBetaRoll(0.0, 2.0 * kDeg, 0.0);
    in.engines = feedback(ship::kLandingEnginePair, 0.45);
    const auto ramping = controller.update(in);
    CHECK(std::abs(ramping.gimbals[1].yaw) > 1.2 * std::abs(out.gimbals[1].yaw));
}

TEST_CASE(ship_ascent_drops_one_engine_pitches_over_and_cuts_off) {
    const ship::ShipConfig config;
    ship::AscentGuidance ascent(config);
    ship::AscentGuidance::Input in;
    in.mass = ship::massFromPropellant(config.mass, 270000.0);
    in.nav = navAt(0.0, {}, Quat{});
    in.engines = feedback(ship::kNoEngines, 0.0);
    auto out = ascent.update(in);
    CHECK(out.command.valid);
    CHECK(out.command.engineMask == ship::kAllSeaLevelEngines);
    CHECK(out.command.totalThrust <= 2.0 * in.mass.mass * config.gravity + 1.0);
    CHECK_NEAR(ship::tiltAngle(out.command.attitude), 0.0, 1e-12);

    // Light and fast: the demand is under the three-engine floor; after the delay the pair, for good.
    in.mass = ship::massFromPropellant(config.mass, 150000.0);
    in.engines = feedback(ship::kAllSeaLevelEngines, 0.4);
    in.nav = navAt(5000.0, {0.0, 0.0, 104.0}, Quat{});
    for (int i = 0; i < 100; ++i) {
        out = ascent.update(in);
    }
    CHECK(out.command.engineMask == ship::kLandingEnginePair);
    in.nav = navAt(5000.0, {0.0, 0.0, 20.0}, Quat{});  // slow again: no relight
    out = ascent.update(in);
    CHECK(out.command.engineMask == ship::kLandingEnginePair);
    CHECK(out.phase == ship::AscentGuidance::Phase::Climb);

    // Near the top: pitch the nose east (positive body y), then engines off.
    in.nav = navAt(9100.0, {0.0, 0.0, 100.0}, Quat{});
    out = ascent.update(in);
    CHECK(out.phase == ship::AscentGuidance::Phase::Pitchover);
    for (int i = 0; i < 100; ++i) {
        out = ascent.update(in);
    }
    CHECK(out.command.rateFeedforward.y > 0.0);
    CHECK(ship::rotate(out.command.attitude, {0.0, 0.0, 1.0}).x > 0.0);
    in.nav = navAt(9600.0, {0.0, 0.0, 95.0}, Quat{});
    out = ascent.update(in);
    CHECK(out.phase == ship::AscentGuidance::Phase::Meco);
    CHECK(out.command.engineMask == ship::kNoEngines);
    CHECK(out.command.totalThrust == 0.0);
    CHECK(out.command.rcsEnabled);
    CHECK(out.predictedApogee >= config.apogeeAltitude);

    ascent.reset();
    in.nav = navAt(0.0, {}, Quat{});
    CHECK(ascent.update(in).command.engineMask == ship::kAllSeaLevelEngines);
}

TEST_CASE(ship_flip_trigger_and_go_no_go_flags) {
    const ship::ShipConfig config;
    const ship::FlipGuidance flip(config);
    const auto mass = ship::massFromPropellant(config.mass, 135000.0);
    const Quat belly = ship::attitudeFromHeadingBetaRoll(0.0, 90.0 * kDeg, 0.0);
    const auto engines = feedback(ship::kNoEngines, 0.0);

    ship::NavState nav = navAt(5000.0, {0.0, 0.0, -120.0}, belly);
    const ship::FlipPrediction high = flip.predict(nav, mass);
    CHECK(high.valid);
    CHECK(high.ignitionAltitude > config.landingGate.altitude + high.heightLoss);
    CHECK(high.displacementEast > 0.0);
    CHECK_NEAR(high.displacementNorth, 0.0, 1e-9);
    CHECK(!flip.checkTrigger(nav, mass, engines).triggered);
    nav.velocity.z = -140.0;  // falling faster ignites higher
    CHECK(flip.predict(nav, mass).ignitionAltitude > high.ignitionAltitude);

    nav = navAt(1000.0, {0.0, 0.0, -120.0}, belly);
    nav.position.x = config.seat[0] - flip.predict(nav, mass).displacementEast;
    const auto go = flip.checkTrigger(nav, mass, engines);
    CHECK(go.triggered && go.go());

    ship::NavState bad = nav;
    bad.gnssFix = fsw::GnssFixType::Standalone;
    CHECK(!flip.checkTrigger(bad, mass, engines).rtkOk);
    bad = nav;
    bad.position.x -= 500.0;
    CHECK(!flip.checkTrigger(bad, mass, engines).positionOk);
    CHECK(!flip.checkTrigger(nav, ship::massFromPropellant(config.mass, 20000.0), engines).propellantOk);
    auto failed = engines;
    failed.valid[2] = false;
    CHECK(!flip.checkTrigger(nav, mass, failed).enginesOk);
}

TEST_CASE(ship_flip_profile_relights_three_rotates_upright_and_drops_engine_zero) {
    const ship::ShipConfig config;
    ship::FlipGuidance flip(config);
    const Quat belly = ship::attitudeFromHeadingBetaRoll(0.0, 90.0 * kDeg, 0.0);
    ship::FlipGuidance::Input in;
    in.mass = ship::massFromPropellant(config.mass, 135000.0);
    in.nav = navAt(1500.0, {0.0, 0.0, -120.0}, belly);
    in.engines = feedback(ship::kNoEngines, 0.0);
    flip.start(in.nav);

    auto out = flip.update(in);
    CHECK(out.command.engineMask == ship::kAllSeaLevelEngines);
    CHECK(out.command.flapPresetActive && out.command.rcsEnabled);
    CHECK(out.command.flapPreset[0] < out.command.flapPreset[2]);  // forward out, aft folded: nose up
    CHECK(out.command.accelFeedforward.y < 0.0);  // beta is to fall
    CHECK_NEAR(out.command.beta, 90.0 * kDeg, 1e-9);

    // Follow the profile exactly with running engines.
    in.engines = feedback(ship::kAllSeaLevelEngines, 0.7);
    double previous = out.command.beta;
    double lowest = previous;
    for (int i = 0; i < 1500 && !out.complete; ++i) {
        in.nav.attitude = out.command.attitude;
        in.nav.bodyRate = out.command.rateFeedforward;
        in.nav.velocity.x = out.command.beta > 0.0 ? 20.0 : 0.0;
        out = flip.update(in);
        CHECK(std::abs(out.command.rateFeedforward.y) <= ship::FlipGuidance::Config{}.maxRate + 1e-9);
        CHECK(std::abs(out.command.accelFeedforward.y) <= ship::FlipGuidance::Config{}.maxAccel + 1e-9);
        CHECK(std::abs(out.command.beta - previous) < 0.01);
        previous = out.command.beta;
        lowest = std::min(lowest, previous);
    }
    CHECK(out.complete);
    CHECK(out.elapsed < 10.0);
    CHECK(out.command.engineMask == ship::kLandingEnginePair);
    CHECK(lowest < 0.0 && lowest > -25.0 * kDeg);  // leans past vertical, boundedly
    CHECK_NEAR(out.command.flapPreset[0], out.command.flapPreset[2], 1e-12);  // settled after the preset

    flip.reset();
    flip.start(navAt(1500.0, {0.0, 0.0, -120.0}, belly));
    in.engines = feedback(ship::kNoEngines, 0.0);
    in.nav = navAt(1500.0, {0.0, 0.0, -120.0}, belly);
    CHECK_NEAR(flip.update(in).elapsed, in.dt, 1e-12);
}

TEST_CASE(ship_landing_burn_leans_toward_the_seat_with_keep_out_and_gate_checks) {
    const ship::ShipConfig config;
    ship::LandingBurnGuidance burn(config);
    ship::LandingBurnGuidance::Input in;
    in.mass = ship::massFromPropellant(config.mass, 115000.0);
    in.engines = feedback(ship::kLandingEnginePair, 0.7);
    in.nav = navAt(700.0, {0.0, 0.0, -75.0}, Quat{}, config.seat[0] - 100.0);
    auto out = burn.update(in);
    for (int i = 0; i < 200; ++i) {
        out = burn.update(in);
    }
    const Vec3 axis = ship::rotate(out.command.attitude, {0.0, 0.0, 1.0});
    CHECK(axis.x > 0.0);  // seat is east
    CHECK(ship::tiltAngle(out.command.attitude) <= ship::LandingBurnGuidance::Config{}.tiltLimitStart + 1e-6);
    CHECK(out.command.engineMask == ship::kLandingEnginePair);
    CHECK(out.command.totalThrust > in.mass.mass * config.gravity);  // braking
    CHECK(!out.atGate && !out.keepOutActive);
    CHECK(out.timeToGate > 0.0);
    CHECK_NEAR(out.horizontalError, 100.0, 1e-9);

    // Running at the mast: the keep-out leans west.
    burn.reset();
    in.nav = navAt(700.0, {20.0, 0.0, -75.0}, Quat{}, config.seat[0] - 5.0);
    for (int i = 0; i < 200; ++i) {
        out = burn.update(in);
    }
    CHECK(out.keepOutActive);
    CHECK(ship::rotate(out.command.attitude, {0.0, 0.0, 1.0}).x < 0.0);

    // At the gate every condition is checked.
    const auto passes = [&](const ship::NavState& nav) {
        ship::LandingBurnGuidance g(config);
        ship::LandingBurnGuidance::Input at = in;
        at.nav = nav;
        const auto o = g.update(at);
        CHECK(o.atGate);
        return o.gatePassed;
    };
    const double gate = config.landingGate.altitude;
    CHECK(passes(navAt(gate - 0.1, {1.0, 1.0, -25.0}, Quat{}, config.seat[0] - 10.0)));
    CHECK(!passes(navAt(gate - 0.1, {1.0, 1.0, -35.0}, Quat{}, config.seat[0] - 10.0)));  // sink
    CHECK(!passes(navAt(gate - 0.1, {7.0, 0.0, -25.0}, Quat{}, config.seat[0] - 10.0)));  // speed
    CHECK(!passes(navAt(gate - 0.1, {0.0, 0.0, -25.0}, Quat{}, config.seat[0] - 40.0)));  // error
    CHECK(!passes(navAt(gate - 0.1, {0.0, 0.0, -25.0}, Quat{}, config.seat[0] + 10.0)));  // past the keep-out
    CHECK(!passes(navAt(gate - 0.1, {0.0, 0.0, -25.0},
                        ship::attitudeFromHeadingBetaRoll(0.0, 12.0 * kDeg, 0.0), config.seat[0])));  // tilt
}

// Same inputs, bit-identical outputs from two instances.
TEST_CASE(ship_guidance_is_deterministic) {
    const ship::ShipConfig config;
    ship::FlipGuidance flipA(config);
    ship::FlipGuidance flipB(config);
    ship::LandingBurnGuidance burnA(config);
    ship::LandingBurnGuidance burnB(config);
    ship::AscentGuidance ascentA(config);
    ship::AscentGuidance ascentB(config);
    const ship::PoweredAttitudeController controller(config);
    const auto mass = ship::massFromPropellant(config.mass, 125000.0);
    for (int i = 0; i < 300; ++i) {
        const double s = i * 0.01;
        const auto nav = navAt(800.0 - 60.0 * s, {20.0 - 5.0 * s, 1.0, -70.0},
                               ship::attitudeFromHeadingBetaRoll(0.1, 1.0 - 0.3 * s, 0.0), -50.0 + 10.0 * s);
        const auto engines = feedback(ship::kAllSeaLevelEngines, 0.7);
        const auto a = flipA.update({nav, mass, engines});
        const auto b = flipB.update({nav, mass, engines});
        CHECK(a.command.beta == b.command.beta && a.command.totalThrust == b.command.totalThrust);
        const auto c = burnA.update({nav, mass, engines});
        const auto d = burnB.update({nav, mass, engines});
        CHECK(c.command.attitude.y == d.command.attitude.y && c.command.totalThrust == d.command.totalThrust);
        const auto e = ascentA.update({nav, mass, engines});
        const auto f = ascentB.update({nav, mass, engines});
        CHECK(e.command.attitude.y == f.command.attitude.y && e.command.totalThrust == f.command.totalThrust);
        const auto g = controller.update({nav, c.command, mass, engines});
        const auto h = controller.update({nav, d.command, mass, engines});
        CHECK(g.gimbals[1].yaw == h.gimbals[1].yaw && g.engines[2].throttle == h.engines[2].throttle);
    }
}
