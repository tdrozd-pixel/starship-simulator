#include "sim/vehicle/DropScenario.hpp"

#include <cmath>
#include <stdexcept>
#include <utility>

#include <Eigen/Geometry>

#include "sim/core/Random.hpp"
#include "sim/vehicle/TelemetryLogger.hpp"

namespace sim::vehicle {
namespace {

void checkFlapCommand(const FlapCommand& command, const HopperParams& params) {
    for (double angle : command) {
        // Written so that NaN is rejected too.
        if (!(angle >= params.flapMinAngle && angle <= params.flapMaxAngle)) {
            throw std::invalid_argument("drop scenario: flap command outside the actuator limits");
        }
    }
}

}  // namespace

DropMassCase headerDropMassCase() { return {}; }

DropMassCase landingDropMassCase() {
    DropMassCase c;
    c.name = "landing";
    c.propellantCgHeight = 10.0;  // [m] estimate: aft tanks
    return c;
}

DropMassCase hopDropMassCase() {
    const HopperParams hop;
    return {"hop",
            hop.dryMass,
            hop.dryCgHeight,
            hop.initialPropellant,
            hop.propellantCgHeight,
            hop.propellantColumnLength,
            MassModelType::FixedColumn,
            TwoTankParams{}};
}

DropMassCase glideDropMassCase() {
    DropMassCase c;
    c.name = "glide";
    c.massModel = MassModelType::TwoTank;
    c.propellant = c.twoTank.landingLoad;
    return c;
}

void applyDropMassCase(const DropMassCase& massCase, HopperParams& params) {
    params.massModel = massCase.massModel;
    params.twoTank = massCase.twoTank;
    params.dryMass = massCase.dryMass;
    params.dryCgHeight = massCase.dryCgHeight;
    params.initialPropellant = massCase.propellant;
    params.propellantCgHeight = massCase.propellantCgHeight;
    params.propellantColumnLength = massCase.propellantColumnLength;
}

FlapScriptModel::FlapScriptModel(std::string name, double rateHz, const FlapCommand& initial,
                                 std::vector<FlapCommandPoint> script, std::vector<RcsPulse> rcsPulses)
    : Model(std::move(name), rateHz), rcsPulses_(std::move(rcsPulses)), script_(std::move(script)) {
    for (const RcsPulse& pulse : rcsPulses_) {
        // Written so that NaN is rejected too.
        if (!(pulse.start >= 0.0 && pulse.end > pulse.start)) {
            throw std::invalid_argument("RCS pulses need 0 <= start < end");
        }
    }
    double previous = 0.0;
    for (const FlapCommandPoint& point : script_) {
        if (!(point.time > previous)) {
            throw std::invalid_argument("flap script times must be positive and strictly increasing");
        }
        previous = point.time;
    }
    command_.flapsCommanded = true;
    for (int i = 0; i < aero::kFlapCount; ++i) {
        command_.flapAngle[i] = initial[i];
    }
}

void FlapScriptModel::initialize(Bus& bus) {
    commands_ = &bus.channel<ActuatorCommandMsg>(channels::kActuatorCmd);
    commandRcs(0.0, 0.0005);
    commands_->publish(command_, 0.0);
}

void FlapScriptModel::update(const StepContext& ctx) {
    // Half a base step of slack, so a point lands on its step despite rounding of step * dt.
    while (next_ < script_.size() && ctx.t + 0.5 * ctx.dt >= script_[next_].time) {
        for (int i = 0; i < aero::kFlapCount; ++i) {
            command_.flapAngle[i] = script_[next_].angle[i];
        }
        ++next_;
    }
    commandRcs(ctx.t, 0.5 * ctx.dt);
    commands_->publish(command_, ctx.t);
}

void FlapScriptModel::commandRcs(double t, double slack) {
    if (rcsPulses_.empty()) {
        return;
    }
    command_.rcsCommanded = true;
    for (int i = 0; i < kRcsThrusterCapacity; ++i) {
        command_.rcsOpen[i] = false;
    }
    for (const RcsPulse& pulse : rcsPulses_) {
        if (t + slack >= pulse.start && t + slack < pulse.end) {
            for (int i = 0; i < kRcsThrusterCapacity; ++i) {
                command_.rcsOpen[i] = command_.rcsOpen[i] || pulse.open[static_cast<std::size_t>(i)];
            }
        }
    }
}

DropScenarioOptions::DropScenarioOptions() {
    vehicle.name = "Starship V3 Ship, drop test";
    vehicle.aeroModel = AeroModelType::Component;
    flapAngle.fill(vehicle.flapDefaultAngle);
    weather.profile = env::WindProfile();
    weather.turbulence.sigma.setZero();
}

HopperState dropInitialState(const DropScenarioOptions& options, const HopperParams& params) {
    HopperState s;
    // In a vertical fall this gives u_body = V (sin a cos r, sin a sin r, cos a): angle of attack a
    // and aerodynamic roll r. At a = pi/2, r = 0 the nose points east and body +x points down.
    s.attitude = Eigen::Quaterniond(
        Eigen::AngleAxisd(std::numbers::pi - options.angleOfAttack, Eigen::Vector3d::UnitY()) *
        Eigen::AngleAxisd(-options.aeroRoll, Eigen::Vector3d::UnitZ()));
    s.position = Eigen::Vector3d(0.0, 0.0, options.altitude);
    s.velocity = Eigen::Vector3d(0.0, 0.0, -options.descentSpeed);
    s.angularRate = options.angularRate;
    s.propellantMass = params.initialPropellant;
    if (params.rcs.enabled) {
        for (int j = 0; j < kRcsSupplyCount; ++j) {
            s.rcsGas[j] = params.rcs.initialGasMass[static_cast<std::size_t>(j)];
        }
    }
    for (int i = 0; i < aero::kFlapCount; ++i) {
        s.flapAngle[i] = options.flapAngle[i];
    }
    return s;
}

DropScenario buildDropScenario(const DropScenarioOptions& options) {
    HopperParams params = options.vehicle;
    applyDropMassCase(options.massCase, params);

    if (!(options.endAltitude >= 0.0 && options.altitude > options.endAltitude)) {
        throw std::invalid_argument("drop scenario: need altitude > end altitude >= 0");
    }
    if (!(params.dryMass > 0.0 && params.initialPropellant >= 0.0)) {
        throw std::invalid_argument("drop scenario: bad mass case");
    }
    checkFlapCommand(options.flapAngle, params);
    for (const FlapCommandPoint& point : options.flapScript) {
        checkFlapCommand(point.angle, params);
    }
    if (!options.rcsPulses.empty() && !params.rcs.enabled) {
        throw std::invalid_argument("drop scenario: RCS pulses need vehicle.rcs.enabled");
    }
    if (options.disperseAero) {
        params.aeroDispersions = aero::drawDispersions(deriveSeed(options.seed, "aero"));
        params.aeroDispersions.baseFirstPotential =
            aero::drawBaseFirstDispersion(deriveSeed(options.seed, "aero_base_first"));
    }

    DropScenario scenario;
    scenario.endAltitude = options.endAltitude;
    scenario.sim = std::make_unique<Simulation>(SimConfig{1000.0, options.seed});
    Simulation& sim = *scenario.sim;
    HopperDynamics& vehicle = sim.emplaceSystem<HopperDynamics>(params, dropInitialState(options, params));
    scenario.vehicle = &vehicle;

    scenario.weather = &sim.scheduler().emplace<env::WeatherModel>("weather", options.seed, options.weather);
    sim.scheduler().emplace<FlapScriptModel>("flap_script", options.flapCommandRateHz, options.flapAngle,
                                             options.flapScript, options.rcsPulses);
    if (!options.logPath.empty()) {
        sim.scheduler().emplace<TelemetryLogger>("telemetry_logger", options.logRateHz, vehicle, options.logPath);
    }

    sim.initialize();
    return scenario;
}

}  // namespace sim::vehicle
