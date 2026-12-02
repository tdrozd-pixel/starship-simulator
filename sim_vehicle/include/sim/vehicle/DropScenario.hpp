#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <numbers>
#include <string>
#include <vector>

#include <Eigen/Core>

#include "sim/core/Bus.hpp"
#include "sim/core/Model.hpp"
#include "sim/core/Simulation.hpp"
#include "sim/env/Weather.hpp"
#include "sim/vehicle/HopperDynamics.hpp"
#include "sim/vehicle/HopperParams.hpp"
#include "sim/vehicle/Messages.hpp"

// Drop test of the aerodynamic model: the vehicle is released at altitude, by default in the
// belly flop, with the engines off and fixed or scripted flap commands. No sensors and no flight
// software: the flaps are open loop, and so is the RCS (scripted thruster pulses) when
// vehicle.rcs.enabled is set.
namespace sim::vehicle {

// Mass properties of a drop test. With the engines off the CG stays where it starts, whichever
// mass model is used (only RCS gas leaves, and its CG effect is neglected).
// These cases exist because the hop load (450 t) cannot trim in the belly flop with the component
// aerodynamic model (docs/aero_component_model_plan.md, section 1). All values are estimates.
struct DropMassCase {
    std::string name = "header";
    double dryMass = 150000.0;            // [kg] estimate, as HopperParams::dryMass
    double dryCgHeight = 22.0;            // [m] above base, estimate, as HopperParams::dryCgHeight
    double propellant = 20000.0;          // [kg] estimate: landing propellant
    double propellantCgHeight = 45.0;     // [m] above base, estimate: stands in for a nose header
                                          // tank (invented split)
    double propellantColumnLength = 2.0;  // [m] estimate, for the propellant inertia only
    // TwoTank: `propellant` is split by `twoTank` and the two propellant fields above are not used.
    MassModelType massModel = MassModelType::FixedColumn;
    TwoTankParams twoTank = {};
};

DropMassCase headerDropMassCase();   // "header": the defaults above, CG about 24.7 m
DropMassCase landingDropMassCase();  // "landing": 20 t in the aft tanks at 10 m (estimate), CG about 20.6 m
DropMassCase hopDropMassCase();      // "hop": the hop load of HopperParams, CG 13 m (cannot trim)
// "glide": the 285 t glide of the 10 km flight, 135 t of (surrogate) landing propellant in the
// two-tank model, CG about 23.81 m. Estimates (docs/flight10k_plan.md, section 2).
DropMassCase glideDropMassCase();

// Replaces the mass properties of `params` with those of `massCase`.
void applyDropMassCase(const DropMassCase& massCase, HopperParams& params);

using FlapCommand = std::array<double, aero::kFlapCount>;  // fold angles [rad]: fwd L, fwd R, aft L, aft R

struct FlapCommandPoint {
    double time = 0.0;     // [s] sim time from which `angle` is commanded
    FlapCommand angle{};   // [rad]
};

// Open-loop RCS command: the marked valves are commanded open for start <= t < end. Pulses may
// overlap. The command updates at the script model's rate; the valves add their own delays.
struct RcsPulse {
    double start = 0.0;  // [s]
    double end = 0.0;    // [s]
    std::array<bool, kRcsThrusterCapacity> open{};  // index order as in fsw/Hal.hpp
};

// Publishes the actuator command of a drop test: engines off, flaps commanded to `initial` and then
// to each script point from its time on (a step; the flap actuators limit the rate), and the RCS
// pulses. Publishes in initialize() too, so the command is valid from the first step.
class FlapScriptModel final : public Model {
public:
    // `script` times must be positive and strictly increasing (std::invalid_argument).
    // Every pulse needs 0 <= start < end (std::invalid_argument).
    FlapScriptModel(std::string name, double rateHz, const FlapCommand& initial, std::vector<FlapCommandPoint> script,
                    std::vector<RcsPulse> rcsPulses = {});

    void initialize(Bus& bus) override;
    void update(const StepContext& ctx) override;

private:
    void commandRcs(double t, double slack);

    std::vector<RcsPulse> rcsPulses_;
    std::vector<FlapCommandPoint> script_;
    std::size_t next_ = 0;
    ActuatorCommandMsg command_;
    Channel<ActuatorCommandMsg>* commands_ = nullptr;
};

struct DropScenarioOptions {
    DropScenarioOptions();  // component aerodynamics, still air, flaps at the default angle

    uint64_t seed = 1;
    double altitude = 3000.0;    // [m] initial CG height above the ENU origin
    double endAltitude = 100.0;  // [m] CG height at which the run is over (above the vehicle length,
                                 // so any attitude is still clear of the ground)
    // Initial attitude relative to a vertical fall in still air (AeroOutput definitions).
    double angleOfAttack = 0.5 * std::numbers::pi;  // [rad] 0 nose down, pi/2 belly flop, pi tail down
    double aeroRoll = 0.0;                          // [rad] 0: belly into the flow
    double descentSpeed = 0.0;                      // [m/s] initial CG speed, positive down
    Eigen::Vector3d angularRate = Eigen::Vector3d::Zero();  // initial, body [rad/s]

    HopperParams vehicle;  // aeroModel is Component; the mass case replaces its mass properties
    DropMassCase massCase;

    // Flap commands [rad], within the actuator limits. The flaps start at `flapAngle`.
    FlapCommand flapAngle{};
    std::vector<FlapCommandPoint> flapScript;

    // Open-loop RCS pulses; they need vehicle.rcs.enabled (std::invalid_argument). Faults are
    // vehicle.rcs.fault.
    std::vector<RcsPulse> rcsPulses;

    // True: replace vehicle.aeroDispersions with drawDispersions(deriveSeed(seed, "aero")), with
    // the base-first multiplier from drawBaseFirstDispersion(deriveSeed(seed, "aero_base_first"))
    // (it only acts when vehicle.aero.baseFirstPotentialScale is not zero).
    bool disperseAero = false;

    env::WeatherParameters weather;  // still air by default
    double flapCommandRateHz = 100.0;
    double logRateHz = 100.0;
    std::string logPath;  // empty: no CSV log (TelemetryLogger; flight software columns are zero)
};

struct DropScenario {
    std::unique_ptr<Simulation> sim;
    HopperDynamics* vehicle = nullptr;
    env::WeatherModel* weather = nullptr;
    double endAltitude = 0.0;  // [m] CG

    // True once the CG is down to endAltitude (or the vehicle simulation halted).
    bool finished() const { return sim->halted() || vehicle->state().position.z() <= endAltitude; }
};

// Initial vehicle state of a drop test. `params` must already hold the mass case.
HopperState dropInitialState(const DropScenarioOptions& options, const HopperParams& params);

// Builds and initializes a drop test. Model order: weather, flap commands, logger.
// Throws std::invalid_argument for bad altitudes, mass properties or flap commands.
DropScenario buildDropScenario(const DropScenarioOptions& options);

}  // namespace sim::vehicle
