// RCS plant: valves, gas supply, thruster forces, sensor, faults (docs/rcs_design.md). Physics,
// interfaces and determinism only. Expected values come from the design's table and closed forms.
#include <array>
#include <cmath>
#include <initializer_list>

#include "TestFramework.hpp"
#include "sim/vehicle/DropScenario.hpp"
#include "sim/vehicle/HopScenario.hpp"
#include "sim/vehicle/Rcs.hpp"
#include "sim/vehicle/Sensors.hpp"

namespace {

using namespace sim::vehicle;
using Eigen::Vector3d;

constexpr double kG0 = 9.80665;  // [m/s^2]
// Thruster indices (fsw/Hal.hpp).
constexpr int kF1 = 0, kF2 = 1, kF3 = 2, kN1 = 4, kL1 = 6, kA1 = 8, kA4 = 11;
constexpr int kHeader = 0, kMain = 1;

using Open = std::array<bool, kRcsThrusterCapacity>;

Open only(std::initializer_list<int> set) {
    Open open{};
    for (int i : set) {
        open[static_cast<std::size_t>(i)] = true;
    }
    return open;
}

// Drives the valve logic alone at 1 kHz with one command for thruster 0.
struct ValveRig {
    RcsParams params;
    RcsValveDriver driver;
    std::array<RcsFault, kRcsThrusterCapacity> fault{};
    int step = 0;
    int firstDriven = -1;  // [steps]
    int lastDriven = -1;
    int drivenSteps = 0;

    void run(int steps, bool command, bool commanded = true) {
        for (int k = 0; k < steps; ++k, ++step) {
            driver.update(params, step * 0.001, commanded, only(command ? std::initializer_list<int>{0}
                                                                        : std::initializer_list<int>{}),
                          fault);
            if (driver.driven(0)) {
                firstDriven = firstDriven < 0 ? step : firstDriven;
                lastDriven = step;
                ++drivenSteps;
            }
        }
    }
};

// The 285 t glide vehicle with an RCS, high and at rest, where the air does almost nothing.
DropScenarioOptions quietOptions() {
    DropScenarioOptions options;
    options.massCase = glideDropMassCase();
    options.vehicle.rcs.enabled = true;
    options.altitude = 80000.0;
    return options;
}

// Commands go straight on the bus.
struct Rig {
    HopperParams params;
    sim::Simulation sim{sim::SimConfig{1000.0, 1}};
    HopperDynamics* vehicle = nullptr;
    sim::Channel<ActuatorCommandMsg>* commands = nullptr;

    explicit Rig(const DropScenarioOptions& options, const HopperState* initial = nullptr) : params(options.vehicle) {
        applyDropMassCase(options.massCase, params);
        vehicle = &sim.emplaceSystem<HopperDynamics>(params,
                                                     initial ? *initial : dropInitialState(options, params));
        sim.initialize();
        commands = &sim.bus().channel<ActuatorCommandMsg>(channels::kActuatorCmd);
    }
    void fire(const Open& open) {
        ActuatorCommandMsg c;
        c.rcsCommanded = true;
        for (int i = 0; i < kRcsThrusterCapacity; ++i) {
            c.rcsOpen[i] = open[static_cast<std::size_t>(i)];
        }
        commands->publish(c, sim.time());
    }
    void run(int steps) {
        for (int k = 0; k < steps; ++k) {
            sim.step();
        }
    }
    double thrustScale(int supply) const { return rcsThrustScale(params.rcs, supply, vehicle->state().rcsGas[supply]); }
};

}  // namespace

TEST_CASE(rcs_valve_has_an_opening_delay_and_ignores_shorter_pulses) {
    ValveRig held;
    held.run(100, true);
    CHECK(held.firstDriven == 20);  // 20 ms after the command at step 0

    ValveRig shortPulse;
    shortPulse.run(19, true);
    shortPulse.run(100, false);
    CHECK(shortPulse.drivenSteps == 0);

    // Not commanded at all: the command bits are ignored.
    ValveRig ignored;
    ignored.run(100, true, false);
    CHECK(ignored.drivenSteps == 0);
}

TEST_CASE(rcs_valve_minimum_on_time_and_closing_delay) {
    ValveRig minimum;  // a pulse just long enough to open
    minimum.run(25, true);
    minimum.run(200, false);
    CHECK(minimum.firstDriven == 20);
    CHECK(minimum.drivenSteps == 50);  // the 50 ms hardware minimum

    ValveRig longer;
    longer.run(200, true);
    longer.run(200, false);  // the command ends at step 200
    CHECK(longer.lastDriven == 214);  // 15 ms closing delay
    CHECK(longer.drivenSteps == 195);

    ValveRig gap;  // a gap shorter than the closing delay does not close the valve
    gap.run(100, true);
    gap.run(10, false);
    gap.run(100, true);
    CHECK(gap.drivenSteps == 190);
}

TEST_CASE(rcs_valve_faults_override_the_command) {
    ValveRig off;
    off.fault[0] = RcsFault::StuckOff;
    off.run(200, true);
    CHECK(off.drivenSteps == 0);

    ValveRig on;
    on.fault[0] = RcsFault::StuckOn;
    on.run(200, false, false);
    CHECK(on.firstDriven == 0);
    CHECK(on.drivenSteps == 200);
    on.fault[0] = RcsFault::None;  // clearing it closes the valve after the closing delay
    on.run(100, false);
    CHECK(on.lastDriven == 214);
}

TEST_CASE(rcs_supply_pressure_and_thrust_scale) {
    const RcsParams p;
    CHECK_NEAR(rcsSupplyPressure(p, kMain, 10000.0), 6.0e5, 1e-9);
    CHECK_NEAR(rcsSupplyPressure(p, kHeader, 250.0), 3.0e5, 1e-9);
    CHECK_NEAR(rcsThrustScale(p, kMain, 7000.0), 0.7, 1e-12);
    CHECK_NEAR(rcsThrustScale(p, kMain, 12000.0), 1.0, 0.0);  // clamped
    CHECK(rcsThrustScale(p, kMain, 4000.0) == 0.0);           // at the cutoff
    CHECK(rcsThrustScale(p, kMain, 100.0) == 0.0);
    CHECK_NEAR(rcsThrustScale(p, kMain, 4001.0), 0.4001, 1e-12);
}

// The effectiveness table of docs/rcs_design.md, section 3, at the 285 t CG (kN m and kN).
TEST_CASE(rcs_thruster_forces_and_moments_about_the_live_cg_match_the_design_table) {
    struct Row {
        int index;
        double mx, my, mz, fx, fy;
    };
    const Row rows[] = {{kF1, -197.8, -197.8, 112.5, -17.7, 17.7},
                        {kN1, 251.9, 0.0, 0.0, 0.0, -10.0},
                        {kL1, 0.0, -58.1, -45.0, 10.0, 0.0},
                        {kA1, 385.5, 385.5, 112.5, -17.7, 17.7},
                        {kA4, -385.5, 385.5, -112.5, -17.7, -17.7}};
    for (const Row& row : rows) {
        Rig rig(quietOptions());
        CHECK_NEAR(rig.vehicle->cgHeight(), 23.81, 0.005);
        rig.fire(only({row.index}));
        rig.run(121);  // 100 ms after the opening delay: the opening is 1 to within e^-10
        const int supply = static_cast<int>(rig.params.rcs.supply[static_cast<std::size_t>(row.index)]);
        // Values of the latest prepare(), one step behind the state.
        const double scale = rig.thrustScale(supply);
        CHECK(scale > 0.99 && scale < 1.0);
        const Vector3d torque = rig.vehicle->rcsTorqueBody() / (scale * 1000.0);
        const Vector3d force = rig.vehicle->rcsForceBody() / (scale * 1000.0);
        CHECK_NEAR(torque.x(), row.mx, 0.2);
        CHECK_NEAR(torque.y(), row.my, 0.2);
        CHECK_NEAR(torque.z(), row.mz, 0.2);
        CHECK_NEAR(force.x(), row.fx, 0.1);
        CHECK_NEAR(force.y(), row.fy, 0.1);
        CHECK(force.z() == 0.0);
    }
}

// The moments follow the CG: the same thruster at the 231 t contact CG (23.34 m).
TEST_CASE(rcs_moment_arm_follows_the_two_tank_cg) {
    DropScenarioOptions options = quietOptions();
    options.massCase.propellant = 81000.0;
    Rig rig(options);
    rig.fire(only({kA1}));
    rig.run(121);
    const Vector3d torque = rig.vehicle->rcsTorqueBody() / (rig.thrustScale(kMain) * 1000.0);
    CHECK_NEAR(torque.x(), 377.2, 0.2);
    CHECK_NEAR(torque.y(), 377.2, 0.2);
}

// A pure couple in free space: the rigid body gets wdot = M / I with the live inertia and no net force.
TEST_CASE(rcs_couple_drives_the_rigid_body) {
    Rig rig(quietOptions());
    rig.fire(only({kF2, kF3, kA1, kA4}));  // +M_y, no net force
    rig.run(100);
    const double rateBefore = rig.vehicle->state().angularRate.y();
    const double inertia = rig.vehicle->massState().transverseInertia;
    CHECK_NEAR(inertia, 7.80e7, 0.01e7);
    double expected = 0.0;  // [rad/s]
    for (int k = 0; k < 500; ++k) {
        rig.sim.step();
        expected += rig.vehicle->rcsTorqueBody().y() / inertia * 0.001;
    }
    CHECK(expected > 0.007);
    CHECK_NEAR(rig.vehicle->state().angularRate.y() - rateBefore, expected, 1e-5);
    CHECK_NEAR(rig.vehicle->rcsForceBody().norm(), 0.0, 1e-6);
}

TEST_CASE(rcs_valve_opening_rises_and_falls_with_its_time_constant) {
    Rig rig(quietOptions());
    rig.fire(only({kF1}));
    rig.run(20);
    CHECK(rig.vehicle->state().rcsValve[kF1] == 0.0);  // still inside the delay
    rig.run(11);                                       // steps 20..30 integrate with the drive open
    CHECK_NEAR(rig.vehicle->state().rcsValve[kF1], 1.0 - std::exp(-1.1), 1e-4);
    rig.run(200);
    rig.fire(Open{});
    rig.run(15);
    CHECK(rig.vehicle->state().rcsValve[kF1] > 0.999);
    rig.run(10);
    CHECK_NEAR(rig.vehicle->state().rcsValve[kF1], std::exp(-1.0), 1e-4);
    rig.run(100);
    CHECK(rig.vehicle->state().rcsValve[kF1] == 0.0);  // the tail ends exactly
}

TEST_CASE(rcs_gas_flow_and_vehicle_mass_bookkeeping) {
    Rig rig(quietOptions());
    const double massBefore = rig.vehicle->mass();
    const double liquidBefore = rig.vehicle->state().propellantMass;
    CHECK_NEAR(massBefore, 285000.0, 1e-6);  // the gas is inside the mass case
    CHECK(rig.vehicle->state().rcsGas[kHeader] == 500.0);
    CHECK(rig.vehicle->state().rcsGas[kMain] == 10000.0);
    rig.fire(only({kF1}));
    rig.run(500);
    const double gasBefore = rig.vehicle->state().rcsGas[kMain];
    double impulse = 0.0;  // [N s]
    for (int k = 0; k < 2000; ++k) {
        rig.sim.step();
        impulse += rig.vehicle->rcsForceBody().norm() * 0.001;
    }
    const double used = gasBefore - rig.vehicle->state().rcsGas[kMain];
    CHECK(used > 60.0);
    CHECK_NEAR(used, impulse / (rig.params.rcs.isp * kG0), 0.01);
    CHECK(rig.vehicle->state().rcsGas[kHeader] == 500.0);
    CHECK_NEAR(rig.vehicle->rcsGasVented(), 10000.0 - rig.vehicle->state().rcsGas[kMain], 1e-9);
    CHECK_NEAR(rig.vehicle->mass(), massBefore - rig.vehicle->rcsGasVented(), 1e-6);
    CHECK_NEAR(rig.vehicle->massState().mass, rig.vehicle->mass(), 1e-6);
    CHECK(rig.vehicle->state().propellantMass == liquidBefore);
    // Vented gas does not move the CG (neglected).
    CHECK_NEAR(rig.vehicle->cgHeight(), 23.81, 0.005);
    CHECK_NEAR(rig.vehicle->rcsSupplyPressure(kMain), 6.0e5 * rig.vehicle->state().rcsGas[kMain] / 10000.0, 1e-6);
}

TEST_CASE(rcs_supply_cuts_off_and_stops_flowing) {
    DropScenarioOptions options = quietOptions();
    options.vehicle.rcs.initialGasMass[kMain] = 4020.0;
    Rig rig(options);
    rig.fire(only({kF1}));
    rig.run(3000);
    const double gas = rig.vehicle->state().rcsGas[kMain];
    CHECK(gas <= 4000.0);
    CHECK(gas > 3999.9);  // at most one step of flow below the cutoff
    CHECK(rig.vehicle->state().rcsValve[kF1] > 0.999);  // the valve is open, nothing comes out
    CHECK(rig.vehicle->rcsForceBody().norm() == 0.0);
}

TEST_CASE(rcs_repressurizes_from_liquid_propellant_only_while_engines_run) {
    DropScenarioOptions options = quietOptions();
    HopperState initial;
    HopperParams params = options.vehicle;
    applyDropMassCase(options.massCase, params);
    initial = dropInitialState(options, params);
    initial.rcsGas = RcsGasVector(498.0, 9000.0);

    Rig off(options, &initial);
    off.run(1000);
    CHECK(off.vehicle->state().rcsGas == initial.rcsGas);

    Rig on(options, &initial);
    ActuatorCommandMsg engines;
    engines.engines[0] = {true, 1.0};
    on.commands->publish(engines, 0.0);
    on.run(1500);  // 1 s ignition delay
    const double massBefore = on.vehicle->mass();
    const double liquidBefore = on.vehicle->state().propellantMass;
    const double gasBefore = on.vehicle->state().rcsGas[kMain];
    CHECK_NEAR(on.vehicle->state().rcsGas[kHeader], 500.0, 1e-12);  // stops at the reference mass
    double engineFlow = 0.0;                                        // [kg]
    const double thrustToFlow = params.vacuumThrust() / (params.vacuumIsp * kG0);
    for (int k = 0; k < 1000; ++k) {
        const double throttle = on.vehicle->state().throttle[0];  // still ramping: trapezoid
        on.sim.step();
        engineFlow += 0.5 * (throttle + on.vehicle->state().throttle[0]) * thrustToFlow * 0.001;
    }
    CHECK_NEAR(on.vehicle->state().rcsGas[kMain] - gasBefore, 40.0, 1e-9);
    // Repressurization moves mass inside the vehicle: only the engines make it lighter.
    CHECK_NEAR(massBefore - on.vehicle->mass(), engineFlow, 0.05);
    CHECK_NEAR(liquidBefore - on.vehicle->state().propellantMass, engineFlow + 40.0, 0.05);
    CHECK(on.vehicle->state().rcsGas[kHeader] == 500.0);
}

TEST_CASE(rcs_stuck_valves_in_the_dynamics) {
    DropScenarioOptions options = quietOptions();
    options.vehicle.rcs.fault[kN1] = RcsFault::StuckOn;
    options.vehicle.rcs.fault[kF1] = RcsFault::StuckOff;
    Rig rig(options);
    rig.fire(only({kF1}));
    rig.run(2000);
    CHECK(rig.vehicle->state().rcsValve[kF1] == 0.0);
    CHECK(rig.vehicle->state().rcsGas[kMain] == 10000.0);
    CHECK(rig.vehicle->state().rcsValve[kN1] > 0.999);
    CHECK(rig.vehicle->state().rcsGas[kHeader] < 475.0);  // it drains its supply
    // Cleared in flight, the valve closes; a new stuck-off one stops answering.
    rig.vehicle->setRcsFault(kN1, RcsFault::None);
    rig.run(200);
    CHECK(rig.vehicle->state().rcsValve[kN1] == 0.0);
}

TEST_CASE(rcs_disabled_ignores_commands) {
    DropScenarioOptions options = quietOptions();
    options.vehicle.rcs.enabled = false;
    Rig rig(options);
    Rig silent(options);
    rig.fire(only({kF1, kN1}));
    rig.run(500);
    silent.run(500);
    CHECK(rig.vehicle->state().rcsValve == RcsValveVector::Zero());
    CHECK(rig.vehicle->state().rcsGas == RcsGasVector::Zero());
    CHECK(rig.vehicle->state().angularRate == silent.vehicle->state().angularRate);
    CHECK(rig.vehicle->state().velocity == silent.vehicle->state().velocity);
    CHECK(rig.vehicle->rcsSupplyPressure(kMain) == 0.0);
    CHECK(rig.vehicle->rcsGasVented() == 0.0);
    CHECK_NEAR(rig.vehicle->mass(), 285000.0, 1e-9);
}

TEST_CASE(rcs_rejects_bad_input) {
    DropScenarioOptions pulsesWithoutRcs;
    pulsesWithoutRcs.rcsPulses.push_back({1.0, 2.0, only({kF1})});
    CHECK_THROWS(buildDropScenario(pulsesWithoutRcs));
    DropScenarioOptions backwards = quietOptions();
    backwards.rcsPulses.push_back({2.0, 1.0, only({kF1})});
    CHECK_THROWS(buildDropScenario(backwards));
    DropScenarioOptions tooMany = quietOptions();
    tooMany.vehicle.rcs.count = kRcsThrusterCapacity + 1;
    CHECK_THROWS(buildDropScenario(tooMany));
    DropScenarioOptions noLag = quietOptions();
    noLag.vehicle.rcs.valveTimeConstant = 0.0;
    CHECK_THROWS(buildDropScenario(noLag));
}

TEST_CASE(rcs_drop_script_is_deterministic) {
    DropScenarioOptions options = quietOptions();
    options.altitude = 3000.0;
    options.rcsPulses.push_back({0.5, 0.52, only({kN1})});
    options.rcsPulses.push_back({1.0, 2.0, only({kF2, kF3, kA1, kA4})});
    DropScenario a = buildDropScenario(options);
    DropScenario b = buildDropScenario(options);
    for (int k = 0; k < 3000; ++k) {
        a.sim->step();
        b.sim->step();
    }
    CHECK(a.vehicle->state().position == b.vehicle->state().position);
    CHECK(a.vehicle->state().angularRate == b.vehicle->state().angularRate);
    CHECK(a.vehicle->state().rcsGas == b.vehicle->state().rcsGas);
    CHECK(a.vehicle->state().rcsGas[kHeader] < 500.0);  // the 20 ms pulse still gives a minimum pulse
    CHECK(a.vehicle->state().rcsGas[kMain] < 10000.0);
}

namespace {

struct SensorRig {
    Rig rig{quietOptions()};
    sim::Bus bus;
    RcsFeedbackModel model;
    const sim::Channel<RcsFeedbackMsg>* channel = nullptr;
    uint64_t step = 0;

    SensorRig(const RcsFeedbackSpec& spec, uint64_t seed) : model("rcs_feedback", 100.0, *rig.vehicle, spec, seed) {
        model.initialize(bus);
        channel = &bus.channel<RcsFeedbackMsg>(channels::kRcsFeedback);
    }
    void set(double valve0, double mainGas) {
        HopperState s = rig.vehicle->state();
        s.rcsValve[0] = valve0;
        s.rcsGas[kMain] = mainGas;
        rig.vehicle->setState(s);
    }
    RcsFeedbackMsg sample() {
        const double t = 0.01 * static_cast<double>(step);
        model.update(sim::StepContext{t, 0.01, step});
        ++step;
        return channel->latest().data;
    }
};

}  // namespace

TEST_CASE(rcs_feedback_ideal_reads_the_actual_valves_and_pressures) {
    RcsFeedbackSpec spec;
    spec.ideal = true;
    spec.switchFailed[0] = true;  // ignored when ideal
    SensorRig s(spec, 3);
    s.set(0.49, 9000.0);
    RcsFeedbackMsg m = s.sample();
    CHECK(m.thrusterValid[0] && !m.open[0]);
    CHECK(m.thrusterValid[11] && !m.thrusterValid[12]);
    CHECK_NEAR(m.supplyPressure[kMain], 5.4e5, 1e-6);
    CHECK_NEAR(m.supplyPressure[kHeader], 6.0e5, 1e-6);
    s.set(0.51, 8000.0);
    m = s.sample();
    CHECK(m.open[0]);
    CHECK_NEAR(m.supplyPressure[kMain], 4.8e5, 1e-6);
}

TEST_CASE(rcs_feedback_has_latency_noise_bias_quantization_and_failures) {
    const RcsFeedbackSpec spec;
    SensorRig s(spec, 3);
    s.set(0.0, 9000.0);
    s.sample();
    s.set(1.0, 6000.0);
    RcsFeedbackMsg m = s.sample();  // one sample old
    CHECK(!m.open[0]);
    CHECK_NEAR(m.supplyPressure[kMain], 5.4e5, 3.0e4);
    m = s.sample();
    CHECK(m.open[0]);
    double sum = 0.0;
    double sumSquares = 0.0;
    bool quantized = true;
    constexpr int kSamples = 4000;
    for (int k = 0; k < kSamples; ++k) {
        const double p = s.sample().supplyPressure[kMain];
        const double counts = p / spec.pressureQuantum;
        quantized = quantized && std::abs(counts - std::round(counts)) < 1e-6;
        if (k > 0) {
            sum += p - 3.6e5;
            sumSquares += (p - 3.6e5) * (p - 3.6e5);
        }
    }
    CHECK(quantized);
    const double bias = sum / (kSamples - 1);
    CHECK(std::abs(bias) < 4.0 * spec.pressureBiasSigma);
    CHECK_NEAR(std::sqrt(sumSquares / (kSamples - 1) - bias * bias), spec.pressureNoiseSigma, 150.0);

    // Same seed, same samples; failed channels report invalid and leave the others unchanged.
    RcsFeedbackSpec broken;
    broken.switchFailed[0] = true;
    broken.transducerFailed[kHeader] = true;
    SensorRig good(spec, 9);
    SensorRig bad(broken, 9);
    good.set(1.0, 9000.0);
    bad.set(1.0, 9000.0);
    bool mainSame = true;
    for (int k = 0; k < 50; ++k) {
        const RcsFeedbackMsg a = good.sample();
        const RcsFeedbackMsg b = bad.sample();
        mainSame = mainSame && a.supplyPressure[kMain] == b.supplyPressure[kMain];
        CHECK(a.open[0] && !b.open[0] && !b.thrusterValid[0]);
        CHECK(b.thrusterValid[1]);
        CHECK(!b.supplyValid[kHeader] && b.supplyPressure[kHeader] == 0.0 && a.supplyValid[kHeader]);
    }
    CHECK(mainSame);
}

// The hop never commands the RCS: fitting one, with a modeled or an ideal RCS sensor, changes
// neither the flight nor any other sensor sample (its own RNG stream).
TEST_CASE(rcs_idle_on_the_hop_changes_nothing_else) {
    HopScenarioOptions bare;
    bare.seed = 5;
    HopScenarioOptions fitted = bare;
    fitted.vehicle.rcs.enabled = true;
    HopScenario a = buildHopScenario(bare);
    HopScenario b = buildHopScenario(fitted);
    bool same = true;
    while (a.sim->time() < 20.0) {
        a.sim->step();
        b.sim->step();
        const auto& ia = a.sim->bus().channel<ImuMsg>(channels::kImu).latest().data;
        const auto& ib = b.sim->bus().channel<ImuMsg>(channels::kImu).latest().data;
        const auto& ga = a.sim->bus().channel<GnssMsg>(channels::kGnss).latest().data;
        const auto& gb = b.sim->bus().channel<GnssMsg>(channels::kGnss).latest().data;
        const auto& fa = a.sim->bus().channel<FlapFeedbackMsg>(channels::kFlapFeedback).latest().data;
        const auto& fb = b.sim->bus().channel<FlapFeedbackMsg>(channels::kFlapFeedback).latest().data;
        same = same && ia.specificForce == ib.specificForce && ia.angularRate == ib.angularRate &&
               ga.latitude == gb.latitude && ga.velocityEnu == gb.velocityEnu && fa.angle[0] == fb.angle[0] &&
               a.vehicle->state().position == b.vehicle->state().position &&
               a.vehicle->state().attitude.coeffs() == b.vehicle->state().attitude.coeffs();
    }
    CHECK(same);
    CHECK(a.vehicle->maxAltitude() > 10.0);
    CHECK(!a.sim->bus().channel<RcsFeedbackMsg>(channels::kRcsFeedback).latest().valid());
    const auto& feedback = b.sim->bus().channel<RcsFeedbackMsg>(channels::kRcsFeedback).latest();
    CHECK(feedback.valid() && feedback.data.thrusterValid[0] && feedback.data.supplyValid[kMain]);
    CHECK(b.vehicle->state().rcsGas == RcsGasVector(500.0, 10000.0));
}
