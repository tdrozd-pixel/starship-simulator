// TwoTank mass model, live CG, mounted IMU and hull contact. Physics, interfaces and determinism
// only. (The base-first aero term is in test_aero and test_aero_dynamics.)
#include <algorithm>
#include <cmath>
#include <numbers>

#include "TestFramework.hpp"
#include "fsw/ship/ShipConfig.hpp"
#include "sim/env/Gravity.hpp"
#include "sim/vehicle/DropScenario.hpp"
#include "sim/vehicle/MassModel.hpp"
#include "sim/vehicle/Sensors.hpp"

namespace {

using namespace sim::vehicle;
using Eigen::Vector3d;

constexpr double kDeg = std::numbers::pi / 180.0;

HopperParams twoTankParams(double propellant) {
    HopperParams p;
    p.massModel = MassModelType::TwoTank;
    p.initialPropellant = propellant;
    return p;
}

TwoTankMassModel modelOf(const HopperParams& p) {
    return TwoTankMassModel(p.twoTank, p.dryMass, p.dryCgHeight, p.radius, p.length);
}

struct Rig {
    sim::Simulation sim{sim::SimConfig{1000.0, 1}};
    HopperDynamics* vehicle = nullptr;
    sim::Channel<ActuatorCommandMsg>* commands = nullptr;

    Rig(const HopperParams& params, const HopperState& initial) {
        vehicle = &sim.emplaceSystem<HopperDynamics>(params, initial);
        sim.initialize();
        commands = &sim.bus().channel<ActuatorCommandMsg>(channels::kActuatorCmd);
    }
    void engines(double throttle) {
        ActuatorCommandMsg c;
        for (int i = 0; i < kSeaLevelEngineCount; ++i) {
            c.engines[i] = {true, throttle};
        }
        commands->publish(c, sim.time());
    }
};

// Lowest world height of the hull rings, from the aero strip profile.
double lowestHullPoint(const HopperDynamics& v) {
    const auto& hull = v.params().aero;
    double lowest = 1e9;
    for (int k = 0; k <= hull.stripCount; ++k) {
        const double radius = k < hull.stripCount ? 0.5 * hull.stripDiameter[static_cast<std::size_t>(k)] : 0.0;
        for (int a = 0; a < 3600; ++a) {
            const double angle = a * 0.1 * kDeg;
            lowest = std::min(
                lowest, v.pointWorld({radius * std::cos(angle), radius * std::sin(angle), k * hull.stripLength}).z());
        }
    }
    return lowest;
}

}  // namespace

TEST_CASE(two_tank_split_and_plan_values) {
    const HopperParams p;
    const TwoTankMassModel model = modelOf(p);
    const MassState liftoff = model.evaluate(270000.0, 0.0);
    CHECK_NEAR(liftoff.headerPropellant, 61000.0, 1e-9);
    CHECK_NEAR(liftoff.mainPropellant, 209000.0, 1e-9);
    CHECK_NEAR(liftoff.mass, 420000.0, 1e-9);
    CHECK_NEAR(liftoff.cgHeight, (150.0 * 22.0 + 61.0 * 45.0 + 209.0 * 10.0) / 420.0, 1e-9);
    const MassState glide = model.evaluate(135000.0, 0.0);
    CHECK_NEAR(glide.cgHeight, 23.81, 0.005);
    CHECK_NEAR(glide.transverseInertia, 7.80e7, 0.01e7);
    CHECK_NEAR(glide.axialInertia, 3.96e6, 0.01e6);
    const MassState contact = model.evaluate(81000.0, 0.0);
    CHECK_NEAR(contact.headerPropellant, 36600.0, 1e-9);
    CHECK_NEAR(contact.mass, 231000.0, 1e-9);
    CHECK_NEAR(contact.cgHeight, 23.34, 0.005);
    const MassState empty = model.evaluate(-1.0, 0.0);
    CHECK_NEAR(empty.mass, p.dryMass, 1e-9);
    CHECK_NEAR(empty.cgHeight, p.dryCgHeight, 1e-9);
    // Continuous where the header starts to drain.
    CHECK_NEAR(model.evaluate(135000.001, 0.0).cgHeight, model.evaluate(134999.999, 0.0).cgHeight, 1e-6);
    // Vented gas changes the mass only.
    const MassState vented = model.evaluate(135000.0, 3000.0);
    CHECK_NEAR(vented.mass, 282000.0, 1e-9);
    CHECK(vented.cgHeight == glide.cgHeight);
    CHECK(vented.transverseInertia == glide.transverseInertia);
}

// The flight software has its own copy of the law; the two must give the same numbers.
TEST_CASE(two_tank_law_matches_the_flight_software_copy) {
    const TwoTankMassModel model = modelOf(HopperParams{});
    const fsw::ship::ShipMassConfig config;
    for (const double load : {0.0, 5000.0, 81000.0, 135000.0, 150000.0, 270000.0}) {
        const MassState truth = model.evaluate(load, 1200.0);
        const fsw::ship::MassEstimate known = fsw::ship::massFromPropellant(config, load, 1200.0);
        CHECK_NEAR(truth.mass, known.mass, 1e-6);
        CHECK_NEAR(truth.cgHeight, known.cgHeight, 1e-9);
        CHECK_NEAR(truth.transverseInertia, known.transverseInertia, 1e-3);
        CHECK_NEAR(truth.axialInertia, known.axialInertia, 1e-3);
    }
}

TEST_CASE(two_tank_rejects_bad_parameters) {
    HopperParams p = twoTankParams(135000.0);
    p.twoTank.landingLoad = 0.0;
    CHECK_THROWS(modelOf(p));
    p = twoTankParams(135000.0);
    p.twoTank.headerColumnLength = 0.0;
    CHECK_THROWS(HopperDynamics(p, HopperState{}));
}

TEST_CASE(fixed_column_mass_state_matches_the_mass_properties) {
    const HopperParams p;
    const HopperDynamics v(p, HopperDynamics::stateOnPad(p, Vector3d::Zero(), Eigen::Quaterniond::Identity()));
    const HopperMassProperties mp = hopperMassProperties(p);
    const MassState state = v.massState();
    CHECK(v.cgHeight() == mp.cgHeight);
    CHECK_NEAR(state.mass, p.dryMass + p.initialPropellant, 1e-9);
    CHECK_NEAR(state.transverseInertia, mp.transverseInertiaDry + mp.transverseInertiaPropellant, 1e-3);
    CHECK_NEAR(state.axialInertia, mp.axialInertiaDry + mp.axialInertiaPropellant, 1e-3);
}

TEST_CASE(two_tank_state_on_pad_puts_the_base_on_the_ground) {
    const HopperParams p = twoTankParams(270000.0);
    const HopperDynamics v(p, HopperDynamics::stateOnPad(p, Vector3d(3.0, -4.0, 0.0), Eigen::Quaterniond::Identity()));
    CHECK_NEAR(v.cgHeight(), modelOf(p).evaluate(270000.0, 0.0).cgHeight, 1e-12);
    CHECK_NEAR(v.state().position.z(), v.cgHeight(), 1e-12);
    CHECK_NEAR((v.basePosition() - Vector3d(3.0, -4.0, 0.0)).norm(), 0.0, 1e-12);
    CHECK_NEAR(hopperMassProperties(p).cgHeight, v.cgHeight(), 1e-12);
}

// Burning moves the CG along the axis. The vehicle must still leave the pad, and the base (the
// structure) must move consistently with the reported base velocity.
TEST_CASE(live_cg_keeps_the_structure_continuous) {
    HopperParams p = twoTankParams(270000.0);
    Rig rig(p, HopperDynamics::stateOnPad(p, Vector3d::Zero(), Eigen::Quaterniond::Identity()));
    rig.engines(1.0);
    // 2.5 MN per engine against 4.1 MN of weight: two of the three would not be enough.
    for (int k = 0; k < 8000; ++k) {
        rig.sim.step();
    }
    const double startCg = modelOf(p).evaluate(270000.0, 0.0).cgHeight;
    CHECK(rig.vehicle->basePosition().z() > 100.0);
    CHECK(rig.vehicle->cgHeight() > startCg + 0.1);
    CHECK_NEAR(rig.vehicle->cgHeight(), modelOf(p).evaluate(rig.vehicle->state().propellantMass, 0.0).cgHeight, 1e-12);
    double travelled = rig.vehicle->basePosition().z();
    const double before = travelled;
    double integrated = 0.0;  // [m] of the base velocity (trapezoid)
    for (int k = 0; k < 2000; ++k) {
        const double v0 = rig.vehicle->pointVelocityWorld(Vector3d::Zero()).z();
        rig.sim.step();
        integrated += 0.5 * (v0 + rig.vehicle->pointVelocityWorld(Vector3d::Zero()).z()) * 0.001;
    }
    travelled = rig.vehicle->basePosition().z() - before;
    CHECK_NEAR(travelled, integrated, 1e-3);  // the CG itself moves about 0.1 m or more in this time (estimate)
}

TEST_CASE(glide_drop_case_has_the_two_tank_mass_properties) {
    DropScenarioOptions options;
    options.massCase = glideDropMassCase();
    const DropScenario drop = buildDropScenario(options);
    CHECK(drop.vehicle->params().massModel == MassModelType::TwoTank);
    CHECK_NEAR(drop.vehicle->mass(), 285000.0, 1e-9);
    CHECK_NEAR(drop.vehicle->cgHeight(), 23.81, 0.005);
    const MassState m = drop.vehicle->massState();
    CHECK_NEAR(m.headerPropellant, 61000.0, 1e-9);
    CHECK_NEAR(m.mainPropellant, 74000.0, 1e-9);
    CHECK_NEAR(m.transverseInertia, 7.80e7, 0.01e7);
    // Applying another case afterwards goes back to the fixed column.
    HopperParams params = drop.vehicle->params();
    applyDropMassCase(headerDropMassCase(), params);
    CHECK(params.massModel == MassModelType::FixedColumn);
}

// The specific force at a body point against the finite difference of that point's velocity, in a
// tumbling fall with large angular rates (so both rigid-body terms are large).
TEST_CASE(specific_force_at_a_body_point_has_the_rigid_body_terms) {
    DropScenarioOptions options;
    options.massCase = glideDropMassCase();
    options.descentSpeed = 70.0;
    options.angleOfAttack = 60.0 * kDeg;
    options.angularRate = Vector3d(0.4, -0.3, 0.5);
    DropScenario drop = buildDropScenario(options);
    for (int k = 0; k < 200; ++k) {
        drop.sim->step();
    }
    const Vector3d point(1.0, -2.0, 45.0);
    const sim::env::UniformGravity gravity;
    const Vector3d g = gravity.acceleration(drop.vehicle->state().position);
    const Vector3d before = drop.vehicle->pointVelocityWorld(point);
    drop.sim->step();
    // The middle state, with the derivatives of its own prepare().
    drop.vehicle->prepare(drop.sim->time());
    const Vector3d sensed = drop.vehicle->state().attitude * drop.vehicle->specificForceBodyAt(point) + g;
    const Vector3d atCg = drop.vehicle->state().attitude * drop.vehicle->specificForceBody() + g;
    const Vector3d cg(0.0, 0.0, drop.vehicle->cgHeight());
    CHECK(drop.vehicle->specificForceBodyAt(cg) == drop.vehicle->specificForceBody());  // at the CG
    drop.sim->step();
    const Vector3d expected = (drop.vehicle->pointVelocityWorld(point) - before) / 0.002;  // central difference
    CHECK_NEAR((sensed - expected).norm(), 0.0, 1e-3);
    CHECK((atCg - expected).norm() > 1.0);  // the lever arm terms matter here
}

TEST_CASE(mounted_imu_reads_at_its_mount) {
    DropScenarioOptions options;
    options.massCase = glideDropMassCase();
    options.angularRate = Vector3d(0.2, 0.3, -0.4);
    DropScenario drop = buildDropScenario(options);
    drop.sim->step();
    ImuSpec spec;
    spec.ideal = true;
    spec.mounted = true;
    spec.mountPosition[0] = 0.5;
    spec.mountPosition[2] = 40.0;
    ImuSpec atCg;
    atCg.ideal = true;
    sim::Bus busMounted;
    sim::Bus busCg;
    ImuModel mounted("imu", 500.0, *drop.vehicle, spec, 1);
    ImuModel plain("imu", 500.0, *drop.vehicle, atCg, 1);
    mounted.initialize(busMounted);
    plain.initialize(busCg);
    mounted.update({0.001, 0.001, 1});
    plain.update({0.001, 0.001, 1});
    const ImuMsg& a = busMounted.channel<ImuMsg>(channels::kImu).latest().data;
    const ImuMsg& b = busCg.channel<ImuMsg>(channels::kImu).latest().data;
    CHECK(a.specificForce == drop.vehicle->specificForceBodyAt({0.5, 0.0, 40.0}));
    CHECK(b.specificForce == drop.vehicle->specificForceBody());
    CHECK((a.specificForce - b.specificForce).norm() > 0.5);
    CHECK(a.angularRate == b.angularRate);
}

TEST_CASE(hull_contact_stops_a_belly_fall_only_when_enabled) {
    DropScenarioOptions options;
    options.massCase = glideDropMassCase();
    options.altitude = 60.0;
    options.endAltitude = 0.0;
    options.descentSpeed = 40.0;

    DropScenario passes = buildDropScenario(options);
    options.vehicle.hullContact = true;
    DropScenario crashes = buildDropScenario(options);
    bool aboveGround = true;
    for (int k = 0; k < 5000; ++k) {
        passes.sim->step();
        crashes.sim->step();
        if (k % 50 == 0) {
            aboveGround = aboveGround && lowestHullPoint(*crashes.vehicle) > -0.01;
        }
    }
    CHECK(!passes.vehicle->hullImpact().occurred);
    CHECK(lowestHullPoint(*passes.vehicle) < -1.0);  // the old model: the belly goes through the ground

    const HullImpactReport& hit = crashes.vehicle->hullImpact();
    CHECK(hit.occurred);
    CHECK(crashes.vehicle->constraint() == Constraint::Crashed);
    CHECK(hit.speed > 30.0);
    CHECK(hit.time > 0.5 && hit.time < 2.0);
    CHECK(hit.heightOnHull >= 0.0 && hit.heightOnHull <= 52.0);
    CHECK(crashes.vehicle->state().velocity == Vector3d::Zero());
    CHECK(aboveGround);
    CHECK_NEAR(lowestHullPoint(*crashes.vehicle), 0.0, 1e-3);
    CHECK(crashes.sim->halted());
}

TEST_CASE(hull_contact_detects_a_nose_first_hit) {
    DropScenarioOptions options;
    options.vehicle.hullContact = true;
    options.altitude = 80.0;
    options.endAltitude = 0.0;
    options.angleOfAttack = 0.0;  // nose down
    options.descentSpeed = 30.0;
    DropScenario drop = buildDropScenario(options);
    for (int k = 0; k < 3000 && !drop.vehicle->hullImpact().occurred; ++k) {
        drop.sim->step();
    }
    CHECK(drop.vehicle->hullImpact().occurred);
    CHECK_NEAR(drop.vehicle->hullImpact().heightOnHull, 52.0, 1e-9);
    CHECK_NEAR(drop.vehicle->pointWorld({0.0, 0.0, 52.0}).z(), 0.0, 1e-9);
}

// Standing, lifting off and an ordinary base-first touchdown with a small tilt are not hull hits.
TEST_CASE(hull_contact_leaves_base_contact_alone) {
    HopperParams p = twoTankParams(270000.0);
    p.hullContact = true;
    const Eigen::Quaterniond tilted(Eigen::AngleAxisd(3.0 * kDeg, Vector3d::UnitY()));
    HopperState state = HopperDynamics::stateOnPad(p, Vector3d::Zero(), tilted);
    state.position.z() += 3.0;  // a 3 m fall onto the base, tilted 3 degrees
    Rig rig(p, state);
    for (int k = 0; k < 3000; ++k) {
        rig.sim.step();
    }
    CHECK(!rig.vehicle->hullImpact().occurred);
    CHECK(rig.vehicle->touchdown().occurred);
    CHECK(rig.vehicle->constraint() == Constraint::Free);
}
