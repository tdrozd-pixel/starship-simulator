// Component aerodynamics inside the dynamics: flap actuators, model selection and the drop test
// (docs/aero_component_model_plan.md, section 7.2). Physics, interfaces and determinism only.
#include "TestFramework.hpp"
#include "sim/core/Random.hpp"
#include "sim/vehicle/DropScenario.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace {

using sim::vehicle::ActuatorCommandMsg;
using sim::vehicle::AeroModelType;
using sim::vehicle::buildDropScenario;
using sim::vehicle::DropScenario;
using sim::vehicle::DropScenarioOptions;
using sim::vehicle::FlapVector;
using sim::vehicle::HopperDynamics;
using sim::vehicle::HopperParams;
using sim::vehicle::HopperState;
using sim::vehicle::kDegToRad;
namespace aero = sim::vehicle::aero;

// The vehicle alone with commands published straight on the bus.
struct Rig {
    sim::Simulation sim{sim::SimConfig{1000.0, 1}};
    HopperDynamics* vehicle = nullptr;
    sim::Channel<ActuatorCommandMsg>* commands = nullptr;

    Rig(const HopperParams& params, const HopperState& initial) {
        vehicle = &sim.emplaceSystem<HopperDynamics>(params, initial);
        sim.initialize();
        commands = &sim.bus().channel<ActuatorCommandMsg>(sim::vehicle::channels::kActuatorCmd);
    }
    void command(const ActuatorCommandMsg& c) { commands->publish(c, sim.time()); }
};

HopperState onPad(const HopperParams& params) {
    return HopperDynamics::stateOnPad(params, Eigen::Vector3d::Zero(), Eigen::Quaterniond::Identity());
}

ActuatorCommandMsg flapCommand(double fwdL, double fwdR, double aftL, double aftR) {  // [rad]
    ActuatorCommandMsg c;
    c.flapsCommanded = true;
    c.flapAngle[aero::kFlapFwdL] = fwdL;
    c.flapAngle[aero::kFlapFwdR] = fwdR;
    c.flapAngle[aero::kFlapAftL] = aftL;
    c.flapAngle[aero::kFlapAftR] = aftR;
    return c;
}

bool sameState(const HopperState& a, const HopperState& b) {
    return a.position == b.position && a.velocity == b.velocity && a.attitude.coeffs() == b.attitude.coeffs() &&
           a.angularRate == b.angularRate && a.propellantMass == b.propellantMass && a.throttle == b.throttle &&
           a.gimbal == b.gimbal;
}

aero::AeroInput bellyFlopInput(const HopperParams& params, double speed, double cgHeight, double density) {
    aero::AeroInput in;
    in.airVelocity = Eigen::Vector3d(speed, 0.0, 0.0);
    in.cgHeight = cgHeight;
    in.density = density;
    in.flapAngle.fill(params.flapDefaultAngle);
    return in;
}

}  // namespace

TEST_CASE(flap_actuator_rate_and_limits) {
    const HopperParams params;
    Rig rig(params, onPad(params));
    // Two commands beyond the limits, two exactly on them.
    rig.command(flapCommand(200.0 * kDegToRad, -50.0 * kDegToRad, params.flapMaxAngle, params.flapMinAngle));
    const double maxStep = params.flapRateLimit * rig.sim.dt() + 1e-12;
    FlapVector previous = rig.vehicle->state().flapAngle;
    bool withinRate = true;
    bool withinLimits = true;
    for (int step = 0; step < 6000; ++step) {
        rig.sim.step();
        const FlapVector angle = rig.vehicle->state().flapAngle;
        withinRate = withinRate && (angle - previous).cwiseAbs().maxCoeff() <= maxStep;
        withinLimits = withinLimits && angle.minCoeff() >= params.flapMinAngle &&
                       angle.maxCoeff() <= params.flapMaxAngle;
        previous = angle;
        if (step == 999) {
            // One second in, every flap is still moving at the rate limit.
            CHECK_NEAR(angle[0], params.flapDefaultAngle + params.flapRateLimit, 1e-9);
            CHECK_NEAR(angle[1], params.flapDefaultAngle - params.flapRateLimit, 1e-9);
            CHECK_NEAR(rig.vehicle->flapRate()[0], params.flapRateLimit, 1e-12);
            CHECK_NEAR(rig.vehicle->flapRate()[1], -params.flapRateLimit, 1e-12);
        }
    }
    CHECK(withinRate);
    CHECK(withinLimits);
    CHECK_NEAR(rig.vehicle->state().flapAngle[0], params.flapMaxAngle, 1e-6);
    CHECK_NEAR(rig.vehicle->state().flapAngle[1], params.flapMinAngle, 1e-6);
    CHECK_NEAR(rig.vehicle->state().flapAngle[2], params.flapMaxAngle, 1e-6);
    CHECK_NEAR(rig.vehicle->state().flapAngle[3], params.flapMinAngle, 1e-6);
}

TEST_CASE(flaps_hold_default_when_uncommanded) {
    const HopperParams params;
    // No command at all, then a command with flapsCommanded false: angles in it are ignored.
    Rig rig(params, onPad(params));
    for (int step = 0; step < 500; ++step) {
        rig.sim.step();
    }
    ActuatorCommandMsg ignored = flapCommand(0.1, 0.2, 0.3, 0.4);
    ignored.flapsCommanded = false;
    rig.command(ignored);
    for (int step = 0; step < 500; ++step) {
        rig.sim.step();
    }
    CHECK(rig.vehicle->state().flapAngle == FlapVector::Constant(params.flapDefaultAngle));

    // Flaps that start elsewhere return to the default.
    HopperState folded = onPad(params);
    folded.flapAngle.setConstant(10.0 * kDegToRad);
    Rig other(params, folded);
    for (int step = 0; step < 4000; ++step) {
        other.sim.step();
    }
    CHECK_NEAR((other.vehicle->state().flapAngle - FlapVector::Constant(params.flapDefaultAngle)).norm(), 0.0, 1e-6);
}

TEST_CASE(component_moment_drives_angular_acceleration) {
    // Untrimmed, rotating, engines off, in free air: dw/dt = I^-1 (M - w x I w).
    DropScenarioOptions options;
    HopperParams params = options.vehicle;
    sim::vehicle::applyDropMassCase(sim::vehicle::headerDropMassCase(), params);

    // Mass properties worked out here: dry mass as a thin cylindrical shell over the length,
    // propellant as a solid cylinder, both moved to the common CG.
    const double md = params.dryMass;          // [kg]
    const double mp = params.initialPropellant;  // [kg]
    const double r2 = params.radius * params.radius;
    const double cg = (md * params.dryCgHeight + mp * params.propellantCgHeight) / (md + mp);  // [m]
    const double dd = params.dryCgHeight - cg;
    const double dp = params.propellantCgHeight - cg;
    const double hp = params.propellantColumnLength;
    const double transverse = md * (r2 / 2.0 + params.length * params.length / 12.0 + dd * dd) +
                              mp * ((3.0 * r2 + hp * hp) / 12.0 + dp * dp);  // [kg m^2]
    const double axial = md * r2 + mp * r2 / 2.0;                            // [kg m^2]
    const Eigen::Vector3d inertia(transverse, transverse, axial);

    HopperState initial = onPad(params);
    initial.position = Eigen::Vector3d(0.0, 0.0, 3000.0);
    initial.velocity = Eigen::Vector3d(15.0, -10.0, -75.0);
    initial.attitude = Eigen::Quaterniond(Eigen::AngleAxisd(1.1, Eigen::Vector3d(0.3, 1.0, -0.2).normalized()));
    initial.angularRate = Eigen::Vector3d(0.20, -0.15, 0.40);
    // Unequal flaps, commanded where they are, so they do not move.
    const ActuatorCommandMsg held = flapCommand(0.2, 0.9, 1.2, 0.4);
    for (int i = 0; i < aero::kFlapCount; ++i) {
        initial.flapAngle[i] = held.flapAngle[i];
    }
    Rig rig(params, initial);
    rig.command(held);

    const aero::ComponentAero model(params.aero, params.aeroDispersions);
    Eigen::Vector3d moment;
    Eigen::Vector3d gyro;
    const auto expectedRateDot = [&](const HopperState& x) {
        const Eigen::Matrix3d toWorld = x.attitude.toRotationMatrix();
        const double baseHeight = x.position.z() - toWorld(2, 2) * cg;  // [m]
        const sim::env::AtmosphereSample air = sim::env::StandardAtmosphere1976().at(baseHeight);
        aero::AeroInput in;
        in.airVelocity = toWorld.transpose() * x.velocity;  // still air
        in.angularRate = x.angularRate;
        in.cgHeight = cg;
        in.density = air.density;
        in.speedOfSound = air.speedOfSound;
        for (int i = 0; i < aero::kFlapCount; ++i) {
            in.flapAngle[i] = x.flapAngle[i];
        }
        aero::AeroOutput out;
        model.evaluate(in, out);
        moment = out.moment;
        gyro = x.angularRate.cross(inertia.cwiseProduct(x.angularRate));
        return Eigen::Vector3d((moment - gyro).cwiseQuotient(inertia));
    };

    const HopperState before = rig.vehicle->state();
    rig.sim.step();
    const HopperState after = rig.vehicle->state();
    CHECK(after.flapAngle == before.flapAngle);

    const Eigen::Vector3d atStart = expectedRateDot(before);
    // Every part of the equation is large compared with the tolerance, so a sign or a missing
    // term shows: the aerodynamic moment on all three axes and the gyroscopic term.
    constexpr double kTolerance = 1e-5;  // [rad/s^2]
    for (int axis = 0; axis < 3; ++axis) {
        CHECK(std::abs(moment[axis] / inertia[axis]) > 100.0 * kTolerance);
    }
    CHECK(std::abs(gyro.x() / inertia.x()) > 100.0 * kTolerance);
    CHECK(std::abs(gyro.y() / inertia.y()) > 100.0 * kTolerance);

    // The mean over the step against the mean of the end values (second order in dt).
    const Eigen::Vector3d expected = 0.5 * (atStart + expectedRateDot(after));
    const Eigen::Vector3d measured = (after.angularRate - before.angularRate) / rig.sim.dt();
    CHECK_NEAR(measured.x(), expected.x(), kTolerance);
    CHECK_NEAR(measured.y(), expected.y(), kTolerance);
    CHECK_NEAR(measured.z(), expected.z(), kTolerance);
}

TEST_CASE(flaps_keep_moving_while_held_or_crashed) {
    using sim::vehicle::Constraint;
    const HopperParams params;
    for (const Constraint constraint : {Constraint::HeldByArms, Constraint::Crashed}) {
        HopperState initial = onPad(params);
        initial.position.z() += 40.0;  // clear of the ground: only the constraint holds it
        Rig rig(params, initial);
        rig.vehicle->hold(constraint, Eigen::Vector3d::Zero());
        rig.command(flapCommand(80.0 * kDegToRad, 5.0 * kDegToRad, 75.0 * kDegToRad, 10.0 * kDegToRad));
        const HopperState held = rig.vehicle->state();
        for (int step = 0; step < 1000; ++step) {
            rig.sim.step();
        }
        // One second at the rate limit (every command stays more than rate * tau away).
        const double travel = params.flapRateLimit * 1.0;  // [rad]
        const double direction[aero::kFlapCount] = {1.0, -1.0, 1.0, -1.0};
        for (int i = 0; i < aero::kFlapCount; ++i) {
            CHECK_NEAR(rig.vehicle->state().flapAngle[i], params.flapDefaultAngle + direction[i] * travel, 1e-9);
            CHECK_NEAR(rig.vehicle->flapRate()[i], direction[i] * params.flapRateLimit, 1e-12);
        }
        CHECK(rig.vehicle->constraint() == constraint);
        CHECK(rig.vehicle->state().position == held.position);
        CHECK(rig.vehicle->state().attitude.coeffs() == held.attitude.coeffs());
    }
}

TEST_CASE(flap_command_is_clamped_before_the_actuator) {
    // The angle is also clamped after each step, so only the rate shows whether the command was.
    // The aerodynamics uses that rate: a flap on a stop must not report motion.
    const HopperParams params;
    HopperState initial = onPad(params);
    initial.flapAngle = FlapVector(params.flapMaxAngle, params.flapMinAngle, params.flapMaxAngle,
                                   params.flapMinAngle);
    Rig rig(params, initial);
    rig.command(flapCommand(params.flapMaxAngle + 1.0, params.flapMinAngle - 1.0, params.flapMaxAngle + 2.0,
                            params.flapMinAngle - 2.0));
    for (int step = 0; step < 10; ++step) {
        rig.sim.step();
        for (int i = 0; i < aero::kFlapCount; ++i) {
            CHECK(rig.vehicle->flapRate()[i] == 0.0);
        }
    }
    CHECK(rig.vehicle->state().flapAngle == initial.flapAngle);

    // Close to a stop the rate comes from the distance to the stop, not to the command.
    const double gap = 0.5 * params.flapRateLimit * params.flapTimeConstant;  // [rad]
    HopperState nearStop = initial;
    nearStop.flapAngle += FlapVector(-gap, gap, -gap, gap);
    rig.vehicle->setState(nearStop);
    rig.vehicle->prepare(rig.sim.time());
    for (int i = 0; i < aero::kFlapCount; ++i) {
        const double toStop = (i % 2 == 0 ? gap : -gap);
        CHECK_NEAR(rig.vehicle->flapRate()[i], toStop / params.flapTimeConstant, 1e-12);
    }
}

TEST_CASE(simple_drag_ignores_flaps) {
    const HopperParams params;
    CHECK(params.aeroModel == AeroModelType::SimpleDrag);
    // Airborne, tilted, rotating and with the engines lit, so every force and torque is in play.
    HopperState initial = onPad(params);
    initial.position.z() = 2000.0;
    initial.velocity = Eigen::Vector3d(20.0, 5.0, -40.0);
    initial.attitude = Eigen::Quaterniond(Eigen::AngleAxisd(0.4, Eigen::Vector3d(1.0, 1.0, 0.0).normalized()));
    initial.angularRate = Eigen::Vector3d(0.05, -0.03, 0.02);
    Rig still(params, initial);
    Rig moving(params, initial);

    bool identical = true;
    double largestFlapDifference = 0.0;  // [rad]
    for (int step = 0; step < 4000; ++step) {
        ActuatorCommandMsg base;
        for (int i = 0; i < sim::vehicle::kSeaLevelEngineCount; ++i) {
            base.engines[i] = {true, 0.7};
        }
        ActuatorCommandMsg flapping = base;
        flapping.flapsCommanded = true;
        for (int i = 0; i < aero::kFlapCount; ++i) {
            flapping.flapAngle[i] = ((step / 500 + i) % 2 == 0) ? params.flapMinAngle : params.flapMaxAngle;
        }
        still.command(base);
        moving.command(flapping);
        still.sim.step();
        moving.sim.step();
        identical = identical && sameState(still.vehicle->state(), moving.vehicle->state());
        largestFlapDifference = std::max(
            largestFlapDifference, (still.vehicle->state().flapAngle - moving.vehicle->state().flapAngle).norm());
    }
    CHECK(identical);
    CHECK(largestFlapDifference > 0.1);
    CHECK(moving.vehicle->aeroOutput().force.norm() > 0.0);
    for (double hinge : moving.vehicle->aeroOutput().hingeMoment) {
        CHECK(hinge == 0.0);
    }
}

TEST_CASE(aero_output_comes_from_prepare) {
    // After a step the kept output belongs to the state at the start of it, not to an RK4 substage.
    DropScenarioOptions options;
    options.descentSpeed = 40.0;
    options.angleOfAttack = 70.0 * kDegToRad;
    options.aeroRoll = 10.0 * kDegToRad;
    options.angularRate = Eigen::Vector3d(0.1, 0.2, -0.1);
    options.flapScript.push_back({0.1, {60.0 * kDegToRad, 30.0 * kDegToRad, 50.0 * kDegToRad, 40.0 * kDegToRad}});
    DropScenario drop = buildDropScenario(options);
    for (int step = 0; step < 200; ++step) {
        drop.sim->step();
    }
    const HopperState before = drop.vehicle->state();
    drop.sim->step();

    const HopperParams& params = drop.vehicle->params();
    const sim::env::AtmosphereSample air =
        sim::env::StandardAtmosphere1976().at(before.position.z() - (before.attitude * Eigen::Vector3d(
                                                  0.0, 0.0, drop.vehicle->massProperties().cgHeight)).z());
    aero::AeroInput in;
    in.airVelocity = before.attitude.toRotationMatrix().transpose() * before.velocity;
    in.angularRate = before.angularRate;
    in.cgHeight = drop.vehicle->massProperties().cgHeight;
    in.density = air.density;
    in.speedOfSound = air.speedOfSound;
    for (int i = 0; i < aero::kFlapCount; ++i) {
        in.flapAngle[i] = before.flapAngle[i];
        in.flapRate[i] = drop.vehicle->flapRate()[i];
    }
    aero::AeroOutput expected;
    aero::ComponentAero(params.aero, params.aeroDispersions).evaluate(in, expected);
    const aero::AeroOutput& kept = drop.vehicle->aeroOutput();
    CHECK(expected.force.norm() > 1000.0);
    CHECK_NEAR((kept.force - expected.force).norm(), 0.0, 1e-6);
    CHECK_NEAR((kept.moment - expected.moment).norm(), 0.0, 1e-6);
    for (int i = 0; i < aero::kFlapCount; ++i) {
        CHECK(std::abs(drop.vehicle->flapRate()[i]) > 0.0);
        CHECK_NEAR(kept.hingeMoment[i], expected.hingeMoment[i], 1e-6);
    }
}

TEST_CASE(component_drop_reaches_force_balance) {
    DropScenarioOptions options;
    options.altitude = 4000.0;

    // Constructed trimmed case: symmetric flaps and the CG at the belly-flop center of pressure,
    // which does not depend on the CG height used to find it (the loads along x make M_y).
    const aero::ComponentAero model(options.vehicle.aero);
    const double probeHeight = 20.0;  // [m]
    aero::AeroOutput loads;
    model.evaluate(bellyFlopInput(options.vehicle, 50.0, probeHeight, 1.0), loads);
    CHECK(loads.force.x() < 0.0);
    const double centerOfPressure = probeHeight + loads.moment.y() / loads.force.x();
    options.massCase.dryCgHeight = centerOfPressure;
    options.massCase.propellantCgHeight = centerOfPressure;

    DropScenario drop = buildDropScenario(options);
    CHECK_NEAR(drop.vehicle->massProperties().cgHeight, centerOfPressure, 1e-9);
    for (int step = 0; step < 30000; ++step) {
        drop.sim->step();
    }
    const HopperState& s = drop.vehicle->state();
    CHECK(!drop.finished());
    CHECK(s.angularRate.norm() < 1e-6);
    CHECK_NEAR(drop.vehicle->aeroOutput().angleOfAttack, 0.5 * std::numbers::pi, 1e-6);

    // Speed with abs(force) = m g at the local density (the force goes with V^2 here).
    const double density = sim::env::StandardAtmosphere1976().at(s.position.z()).density;
    const double probeSpeed = 50.0;  // [m/s]
    model.evaluate(bellyFlopInput(options.vehicle, probeSpeed, centerOfPressure, density), loads);
    const double weight = drop.vehicle->mass() * sim::env::kStandardGravity;
    const double balanceSpeed = probeSpeed * std::sqrt(weight / loads.force.norm());
    // The vehicle lags a balance speed that falls as the air gets denser, hence the tolerance.
    CHECK_NEAR(s.velocity.norm(), balanceSpeed, 0.03 * balanceSpeed);
    CHECK_NEAR(drop.vehicle->aeroOutput().force.norm(), weight, 0.05 * weight);
}

TEST_CASE(component_aero_deterministic) {
    DropScenarioOptions options;
    options.seed = 5;
    options.disperseAero = true;
    options.weather.profile = sim::env::WindProfile({{0.0, Eigen::Vector3d(4.0, 6.0, 0.0)}});
    options.weather.turbulence.sigma = Eigen::Vector3d(1.0, 1.0, 0.5);
    options.angularRate = Eigen::Vector3d(0.02, 0.01, -0.01);
    options.flapScript.push_back({1.0, {60.0 * kDegToRad, 30.0 * kDegToRad, 50.0 * kDegToRad, 40.0 * kDegToRad}});
    options.flapScript.push_back({4.0, {20.0 * kDegToRad, 70.0 * kDegToRad, 35.0 * kDegToRad, 55.0 * kDegToRad}});

    DropScenario a = buildDropScenario(options);
    DropScenario b = buildDropScenario(options);
    for (int step = 0; step < 8000; ++step) {
        a.sim->step();
        b.sim->step();
    }
    CHECK(sameState(a.vehicle->state(), b.vehicle->state()));
    CHECK(a.vehicle->state().flapAngle == b.vehicle->state().flapAngle);
    CHECK(a.vehicle->aeroOutput().force == b.vehicle->aeroOutput().force);
    CHECK(a.vehicle->aeroOutput().hingeMoment == b.vehicle->aeroOutput().hingeMoment);
    CHECK(a.vehicle->state().velocity.norm() > 20.0);
}

TEST_CASE(drop_dispersions_only_when_asked) {
    DropScenarioOptions options;
    options.seed = 9;
    const DropScenario nominal = buildDropScenario(options);
    const aero::AeroDispersions& none = nominal.vehicle->params().aeroDispersions;
    CHECK(none.bodyCrossflow == 1.0);
    CHECK(none.interference[0] == 1.0);
    CHECK(none.bodyLoadHeightShift == 0.0);

    options.disperseAero = true;
    const DropScenario dispersed = buildDropScenario(options);
    const aero::AeroDispersions& drawn = dispersed.vehicle->params().aeroDispersions;
    const aero::AeroDispersions expected = aero::drawDispersions(sim::deriveSeed(options.seed, "aero"));
    CHECK(drawn.bodyCrossflow == expected.bodyCrossflow);
    CHECK(drawn.interference == expected.interference);
    CHECK(drawn.bodyLoadHeightShift == expected.bodyLoadHeightShift);
    // The base-first multiplier has its own stream.
    CHECK(none.baseFirstPotential == 1.0);
    CHECK(drawn.baseFirstPotential == aero::drawBaseFirstDispersion(sim::deriveSeed(options.seed, "aero_base_first")));
}

// With the term off (the default) a dispersed drop ignores the base-first multiplier; with it on,
// a base-first fall changes and stays deterministic.
TEST_CASE(drop_base_first_term_acts_only_when_scaled) {
    DropScenarioOptions options;
    options.massCase = sim::vehicle::glideDropMassCase();
    options.angleOfAttack = 125.0 * kDegToRad;
    options.descentSpeed = 70.0;
    DropScenario off = buildDropScenario(options);
    options.vehicle.aeroDispersions.baseFirstPotential = 1.5;
    DropScenario offDispersed = buildDropScenario(options);
    options.vehicle.aero.baseFirstPotentialScale = 1.0;
    DropScenario on = buildDropScenario(options);
    DropScenario again = buildDropScenario(options);
    for (int step = 0; step < 2000; ++step) {
        off.sim->step();
        offDispersed.sim->step();
        on.sim->step();
        again.sim->step();
    }
    CHECK(sameState(off.vehicle->state(), offDispersed.vehicle->state()));
    CHECK(!sameState(off.vehicle->state(), on.vehicle->state()));
    CHECK(sameState(on.vehicle->state(), again.vehicle->state()));
}

TEST_CASE(drop_scenario_follows_the_flap_script) {
    DropScenarioOptions options;
    options.flapAngle.fill(30.0 * kDegToRad);
    options.flapScript.push_back({0.5, {40.0 * kDegToRad, 40.0 * kDegToRad, 30.0 * kDegToRad, 30.0 * kDegToRad}});
    DropScenario drop = buildDropScenario(options);
    for (int step = 0; step < 500; ++step) {
        drop.sim->step();
    }
    // The flaps start on the first command and do not move before the script point.
    CHECK(drop.vehicle->state().flapAngle == FlapVector::Constant(30.0 * kDegToRad));
    for (int step = 0; step < 2000; ++step) {
        drop.sim->step();
    }
    CHECK_NEAR(drop.vehicle->state().flapAngle[aero::kFlapFwdL], 40.0 * kDegToRad, 1e-6);
    CHECK_NEAR(drop.vehicle->state().flapAngle[aero::kFlapAftR], 30.0 * kDegToRad, 1e-6);
    CHECK(!drop.vehicle->engineRunning());
}

TEST_CASE(drop_scenario_initial_flow_angles) {
    DropScenarioOptions options;
    options.angleOfAttack = 65.0 * kDegToRad;
    options.aeroRoll = 20.0 * kDegToRad;
    options.descentSpeed = 50.0;
    DropScenario drop = buildDropScenario(options);
    drop.sim->step();
    CHECK_NEAR(drop.vehicle->aeroOutput().angleOfAttack, options.angleOfAttack, 1e-9);
    CHECK_NEAR(drop.vehicle->aeroOutput().aeroRoll, options.aeroRoll, 1e-9);
}

TEST_CASE(drop_scenario_rejects_bad_input) {
    DropScenarioOptions tooLow;
    tooLow.altitude = tooLow.endAltitude;
    CHECK_THROWS(buildDropScenario(tooLow));
    DropScenarioOptions beyondLimit;
    beyondLimit.flapAngle[0] = beyondLimit.vehicle.flapMaxAngle + 0.01;
    CHECK_THROWS(buildDropScenario(beyondLimit));
    DropScenarioOptions unordered;
    unordered.flapScript.push_back({2.0, unordered.flapAngle});
    unordered.flapScript.push_back({1.0, unordered.flapAngle});
    CHECK_THROWS(buildDropScenario(unordered));
}

TEST_CASE(component_wind_relative) {
    DropScenarioOptions options;
    const Eigen::Vector3d wind(12.0, -7.0, 0.0);  // [m/s]
    options.weather.profile = sim::env::WindProfile({{0.0, wind}});
    options.angleOfAttack = 60.0 * kDegToRad;
    DropScenario drop = buildDropScenario(options);
    drop.sim->step();  // the dynamics picks up the wind in the integrate phase

    HopperState s = drop.vehicle->state();
    s.velocity = wind;
    s.angularRate.setZero();
    s.flapAngle.setConstant(drop.vehicle->params().flapDefaultAngle);  // on the command: no flap rate
    drop.vehicle->setState(s);
    drop.vehicle->prepare(drop.sim->time());
    CHECK_NEAR(drop.vehicle->aeroOutput().force.norm(), 0.0, 1e-9);
    CHECK_NEAR(drop.vehicle->aeroOutput().moment.norm(), 0.0, 1e-9);

    // Control: the same vehicle at rest over the ground feels the wind.
    s.velocity.setZero();
    drop.vehicle->setState(s);
    drop.vehicle->prepare(drop.sim->time());
    CHECK(drop.vehicle->aeroOutput().force.norm() > 100.0);
}
