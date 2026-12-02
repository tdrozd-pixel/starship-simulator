// Contracts shared by the 10 km flight and RCS work (docs/rcs_design.md): conventions of the
// shared flight software headers, agreement between the flight software's vehicle knowledge and
// the sim's parameters, the pure-couple property of the RCS layout, and the HAL seam. These guard
// frozen interfaces; the modules behind them have their own test files.
#include <cmath>

#include "TestFramework.hpp"
#include "fsw/ship/ShipConfig.hpp"
#include "sim/vehicle/FlightSoftwareModel.hpp"
#include "sim/vehicle/HopperParams.hpp"
#include "sim/vehicle/Rcs.hpp"

namespace {

namespace ship = fsw::ship;
using sim::vehicle::HopperParams;
using ship::Vec3;

// Sum of the torques and forces of the thrusters in `set` fully on, about the CG at `cg` [m].
void sumThrusters(const ship::ShipRcsConfig& rcs, std::initializer_list<int> set, double cg, Vec3& torque,
                  Vec3& force) {
    torque = {};
    force = {};
    for (int i : set) {
        torque = torque + rcs.torque(i, cg);
        force = force + rcs.force(i);
    }
}

}  // namespace

TEST_CASE(ship_attitude_reference_convention) {
    // Belly flop with the nose east: body +z east, body +x down, body +y north.
    const ship::Quat belly = ship::attitudeFromHeadingBetaRoll(0.0, 0.5 * ship::kPi, 0.0);
    CHECK_NEAR(ship::rotate(belly, {0.0, 0.0, 1.0}).x, 1.0, 1e-12);
    CHECK_NEAR(ship::rotate(belly, {1.0, 0.0, 0.0}).z, -1.0, 1e-12);
    CHECK_NEAR(ship::rotate(belly, {0.0, 1.0, 0.0}).y, 1.0, 1e-12);
    // Heading is measured from east toward north.
    const ship::Quat north = ship::attitudeFromHeadingBetaRoll(0.5 * ship::kPi, 0.5 * ship::kPi, 0.0);
    CHECK_NEAR(ship::rotate(north, {0.0, 0.0, 1.0}).y, 1.0, 1e-12);
    CHECK_NEAR(ship::tiltAngle(belly), 0.5 * ship::kPi, 1e-12);
    // The error is the body rotation from the current attitude to the target; +y raises beta.
    const ship::Quat more = ship::attitudeFromHeadingBetaRoll(0.3, 1.1, 0.0);
    const ship::Quat less = ship::attitudeFromHeadingBetaRoll(0.3, 1.0, 0.0);
    const Vec3 error = ship::attitudeError(less, more);
    CHECK_NEAR(error.x, 0.0, 1e-12);
    CHECK_NEAR(error.y, 0.1, 1e-12);
    CHECK_NEAR(error.z, 0.0, 1e-12);
    const Vec3 integrated = ship::attitudeError(less, ship::integrateBodyRate(less, {0.0, 0.2, 0.0}, 0.5));
    CHECK_NEAR(integrated.y, 0.1, 1e-12);
    const Vec3 v{1.0, -2.0, 3.0};
    const Vec3 back = ship::rotateInverse(more, ship::rotate(more, v));
    CHECK_NEAR(ship::norm(back - v), 0.0, 1e-12);
}

// The shared mass law against the values of docs/flight10k_plan.md and docs/aero_trim_study.md.
TEST_CASE(ship_mass_law_matches_plan_values) {
    const ship::ShipMassConfig c;
    const ship::MassEstimate liftoff = ship::massFromPropellant(c, 270000.0);
    CHECK_NEAR(liftoff.mass, 420000.0, 1e-6);
    CHECK_NEAR(liftoff.headerPropellant, 61000.0, 1e-9);
    CHECK_NEAR(liftoff.cgHeight, 19.37, 0.01);
    const ship::MassEstimate glide = ship::massFromPropellant(c, 135000.0);
    CHECK_NEAR(glide.cgHeight, 23.81, 0.005);
    CHECK_NEAR(glide.transverseInertia, 7.80e7, 0.01e7);
    CHECK_NEAR(glide.axialInertia, 3.96e6, 0.01e6);
    const ship::MassEstimate contact = ship::massFromPropellant(c, 81000.0);
    CHECK_NEAR(contact.headerPropellant, 36600.0, 1e-9);
    CHECK_NEAR(contact.cgHeight, 23.34, 0.005);
    CHECK_NEAR(contact.transverseInertia, 6.10e7, 0.01e7);
    CHECK_NEAR(contact.axialInertia, 3.55e6, 0.01e6);
    // Vented RCS gas lowers the mass only.
    const ship::MassEstimate vented = ship::massFromPropellant(c, 135000.0, 2000.0);
    CHECK_NEAR(vented.mass, glide.mass - 2000.0, 1e-6);
    CHECK(vented.cgHeight == glide.cgHeight);
    CHECK(vented.transverseInertia == glide.transverseInertia);
}

TEST_CASE(ship_wind_forecast_interpolates_and_holds_the_ends) {
    ship::WindForecast wind;
    CHECK(wind.at(100.0).x == 0.0);
    wind.count = 2;
    wind.altitude[0] = 0.0;
    wind.altitude[1] = 1000.0;
    wind.east[0] = 2.0;
    wind.east[1] = 12.0;
    wind.north[1] = -4.0;
    CHECK_NEAR(wind.at(500.0).x, 7.0, 1e-12);
    CHECK_NEAR(wind.at(500.0).y, -2.0, 1e-12);
    CHECK(wind.at(-10.0).x == 2.0);
    CHECK(wind.at(5000.0).x == 12.0);
}

// The flight software has its own copy of what it is told about the vehicle.
TEST_CASE(ship_rcs_knowledge_matches_sim_parameters) {
    const ship::ShipRcsConfig f;
    const sim::vehicle::RcsParams s;
    CHECK(!s.enabled);
    CHECK(f.count == s.count);
    CHECK(f.count == fsw::kRcsThrusterCount);
    for (int i = 0; i < fsw::kRcsThrusterCapacity; ++i) {
        const auto k = static_cast<std::size_t>(i);
        CHECK_NEAR(f.height[i], s.height[k], 1e-12);
        CHECK_NEAR(f.azimuth[i], s.azimuth[k], 1e-12);
        CHECK_NEAR(f.radius[i], s.radius[k], 1e-12);
        CHECK(f.exhaustX[i] == s.exhaustX[k]);
        CHECK(f.exhaustY[i] == s.exhaustY[k]);
        CHECK(f.exhaustZ[i] == s.exhaustZ[k]);
        CHECK(f.thrust[i] == s.ratedThrust[k]);
        CHECK(f.supply[i] == s.supply[k]);
        if (i >= f.count) {
            CHECK(f.thrust[i] == 0.0);
            continue;
        }
        const Vec3 e{f.exhaustX[i], f.exhaustY[i], f.exhaustZ[i]};
        CHECK_NEAR(ship::norm(e), 1.0, 1e-12);
        // No jet points into the hull (outward or tangential).
        CHECK(e.x * std::cos(f.azimuth[i]) + e.y * std::sin(f.azimuth[i]) >= -1e-12);
        const Eigen::Vector3d position = sim::vehicle::rcsThrusterPosition(s, i);
        CHECK_NEAR(position.x(), f.position(i).x, 1e-12);
        CHECK_NEAR(position.y(), f.position(i).y, 1e-12);
        CHECK_NEAR(position.z(), f.position(i).z, 1e-12);
        CHECK_NEAR((sim::vehicle::rcsThrusterForce(s, i) -
                    Eigen::Vector3d(f.force(i).x, f.force(i).y, f.force(i).z)).norm(), 0.0, 1e-9);
    }
    for (int j = 0; j < fsw::kRcsSupplyCount; ++j) {
        const auto k = static_cast<std::size_t>(j);
        CHECK(f.referencePressure[j] == s.referencePressure[k]);
        CHECK(f.cutoffPressure[j] == s.cutoffPressure[k]);
        CHECK(f.gasMassAtReference[j] == s.gasMassAtReference[k]);
    }
    CHECK(f.isp == s.isp);
    CHECK(f.minPulseTime == s.minOnTime);
    CHECK(f.valveOpenDelay == s.valveOpenDelay);
    CHECK(f.valveCloseDelay == s.valveCloseDelay);
}

TEST_CASE(ship_engine_and_mass_knowledge_matches_sim_parameters) {
    const ship::ShipConfig f;
    const HopperParams s;
    CHECK_NEAR(f.engines.ringRadius, s.engineClusterRadius, 1e-12);
    CHECK_NEAR(f.engines.azimuth0, s.engineAzimuth0, 1e-12);
    CHECK_NEAR(f.engines.gimbalHeight, s.gimbalHeight, 1e-12);
    CHECK_NEAR(f.engines.gimbalLimit, s.gimbalLimit, 1e-12);
    CHECK_NEAR(f.engines.gimbalRateLimit, s.gimbalRateLimit, 1e-12);
    CHECK_NEAR(f.engines.nozzleExitArea, s.nozzleExitArea(), 1e-9);
    CHECK_NEAR(f.engines.vacuumThrust, s.vacuumThrust(), 1e-3);
    CHECK(f.engines.vacuumIsp == s.vacuumIsp);
    CHECK(f.engines.minThrottle == s.minThrottle);
    CHECK(f.engines.ignitionDelay == s.ignitionDelay);
    CHECK(f.mass.dryMass == s.dryMass);
    CHECK(f.mass.dryCgHeight == s.dryCgHeight);
    CHECK(f.mass.bodyRadius == s.radius);
    CHECK(f.mass.bodyLength == s.length);
    CHECK(f.mass.headerLoad == s.twoTank.headerLoad);
    CHECK(f.mass.landingLoad == s.twoTank.landingLoad);
    CHECK(f.mass.headerCgHeight == s.twoTank.headerCgHeight);
    CHECK(f.mass.mainCgHeight == s.twoTank.mainCgHeight);
    CHECK(f.mass.headerColumnLength == s.twoTank.headerColumnLength);
    CHECK(f.mass.mainColumnLength == s.twoTank.mainColumnLength);
    CHECK(f.mass.mainRadius == s.twoTank.mainRadius);
    CHECK(f.mass.propellantDensity == s.twoTank.propellantDensity);
    CHECK_NEAR(f.flaps.rateLimit, s.flapRateLimit, 1e-12);
    CHECK(f.flaps.timeConstant == s.flapTimeConstant);
    CHECK(s.massModel == sim::vehicle::MassModelType::FixedColumn);
    CHECK(!s.hullContact);
    CHECK(s.aero.baseFirstPotentialScale == 0.0);
}

// docs/rcs_design.md, section 3: pure couples (one torque axis, no net force) of both signs about
// all three body axes at the 285 t CG.
TEST_CASE(ship_rcs_layout_gives_pure_couples_on_every_axis) {
    const ship::ShipRcsConfig rcs;
    const double cg = 23.81;
    Vec3 torque;
    Vec3 force;
    // Pitch: equal use of two forward and two aft thrusters. The net force is the difference of the
    // two pairs' forces, which cancel because every one of these has the same thrust.
    sumThrusters(rcs, {1, 2, 8, 11}, cg, torque, force);  // F2 F3 A1 A4
    CHECK_NEAR(torque.y, 1166.7e3, 1e3);
    CHECK_NEAR(ship::norm(Vec3{torque.x, 0.0, torque.z}), 0.0, 1e-6);
    CHECK_NEAR(ship::norm(force), 0.0, 1e-6);
    sumThrusters(rcs, {0, 3, 9, 10}, cg, torque, force);  // F1 F4 A2 A3
    CHECK_NEAR(torque.y, -1166.7e3, 1e3);
    CHECK_NEAR(ship::norm(Vec3{torque.x, 0.0, torque.z}), 0.0, 1e-6);
    CHECK_NEAR(ship::norm(force), 0.0, 1e-6);
    // Heading, from the quads alone.
    sumThrusters(rcs, {2, 3, 8, 9}, cg, torque, force);  // F3 F4 A1 A2
    CHECK_NEAR(torque.x, 1166.7e3, 1e3);
    CHECK_NEAR(ship::norm(Vec3{0.0, torque.y, torque.z}), 0.0, 1e-6);
    CHECK_NEAR(ship::norm(force), 0.0, 1e-6);
    sumThrusters(rcs, {0, 1, 10, 11}, cg, torque, force);  // F1 F2 A3 A4
    CHECK_NEAR(torque.x, -1166.7e3, 1e3);
    CHECK_NEAR(ship::norm(Vec3{0.0, torque.y, torque.z}), 0.0, 1e-6);
    CHECK_NEAR(ship::norm(force), 0.0, 1e-6);
    // Roll about the long axis.
    sumThrusters(rcs, {0, 2, 8, 10}, cg, torque, force);  // F1 F3 A1 A3
    CHECK_NEAR(torque.z, 450.0e3, 1e-3);
    CHECK_NEAR(ship::norm(Vec3{torque.x, torque.y, 0.0}), 0.0, 1e-6);
    CHECK_NEAR(ship::norm(force), 0.0, 1e-6);
    sumThrusters(rcs, {1, 3, 9, 11}, cg, torque, force);  // F2 F4 A2 A4
    CHECK_NEAR(torque.z, -450.0e3, 1e-3);
    CHECK_NEAR(ship::norm(Vec3{torque.x, torque.y, 0.0}), 0.0, 1e-6);
    CHECK_NEAR(ship::norm(force), 0.0, 1e-6);
    // The nose vents give heading torque only (no pitch or roll).
    sumThrusters(rcs, {4}, cg, torque, force);
    CHECK_NEAR(torque.x, 251.9e3, 1e2);
    CHECK_NEAR(ship::norm(Vec3{0.0, torque.y, torque.z}), 0.0, 1e-6);
    // No thruster pushes along the vehicle axis.
    for (int i = 0; i < rcs.count; ++i) {
        CHECK(rcs.force(i).z == 0.0);
    }
}

TEST_CASE(ship_rcs_hal_passes_command_and_feedback) {
    sim::Bus bus;
    sim::vehicle::SimHal hal;
    hal.bind(bus);
    const auto& commands = bus.channel<sim::vehicle::ActuatorCommandMsg>(sim::vehicle::channels::kActuatorCmd);

    // Default: everything off, nothing sensed.
    hal.commandActuators(fsw::ActuatorCommand{});
    CHECK(!commands.latest().data.rcsCommanded);
    for (int i = 0; i < fsw::kRcsThrusterCapacity; ++i) {
        CHECK(!commands.latest().data.rcsOpen[i]);
    }
    const fsw::RcsFeedbackSample none = hal.readRcsFeedback();
    CHECK(!none.supplyValid[0] && !none.supplyValid[1]);
    CHECK(!none.thrusterValid[0]);

    fsw::ActuatorCommand command;
    command.rcsCommanded = true;
    command.rcsOpen[3] = true;
    command.rcsOpen[11] = true;
    hal.commandActuators(command);
    CHECK(commands.latest().data.rcsCommanded);
    for (int i = 0; i < fsw::kRcsThrusterCapacity; ++i) {
        CHECK(commands.latest().data.rcsOpen[i] == (i == 3 || i == 11));
    }

    sim::vehicle::RcsFeedbackMsg msg;
    msg.thrusterValid[3] = true;
    msg.open[3] = true;
    msg.supplyValid[1] = true;
    msg.supplyPressure[1] = 4.5e5;
    bus.channel<sim::vehicle::RcsFeedbackMsg>(sim::vehicle::channels::kRcsFeedback).publish(msg, 1.25);
    const fsw::RcsFeedbackSample sample = hal.readRcsFeedback();
    CHECK(sample.stamp == 1.25);
    CHECK(sample.thrusterValid[3] && sample.open[3]);
    CHECK(!sample.thrusterValid[4] && !sample.open[4]);
    CHECK(!sample.supplyValid[0] && sample.supplyValid[1]);
    CHECK(sample.supplyPressure[1] == 4.5e5);
}
