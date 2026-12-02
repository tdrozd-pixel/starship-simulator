#include "fsw/ship/MassEstimate.hpp"

#include <algorithm>

namespace fsw::ship {

MassEstimator::MassEstimator(const ShipConfig& ship) : MassEstimator(ship, Config{}) {}

MassEstimator::MassEstimator(const ShipConfig& ship, const Config& config) : ship_(ship), config_(config) {
    reset(ship_.mass.initialPropellant);
}

void MassEstimator::reset(double propellant) {
    for (int s = 0; s < kRcsSupplyCount; ++s) {
        gasMass_[s] = config_.initialGasMass[s];
    }
    estimate_ = massFromPropellant(ship_.mass, propellant);
}

void MassEstimator::update(double dt, const EngineFeedbackSample& engines, const ActuatorCommand& lastCommand,
                           const RcsFeedbackSample& rcs) {
    if (dt <= 0.0) {
        return;
    }
    double propellant = estimate_.propellant;  // [kg]
    double vented = estimate_.rcsGasVented;    // [kg]

    // Main engines: mass flow from the measured throttle.
    bool anyRunning = false;
    const double flowAtFullThrottle =
        ship_.engines.vacuumIsp > 0.0 ? ship_.engines.vacuumThrust / (ship_.engines.vacuumIsp * ship_.gravity)
                                      : 0.0;  // [kg/s]
    for (int i = 0; i < kEngineCount; ++i) {
        if (engines.state[i] != EngineState::Running) {
            continue;
        }
        anyRunning = true;
        if (i >= kSeaLevelEngineCount) {
            continue;  // RVacs: never lit in this flight, no figures for them
        }
        double throttle = 0.0;  // fraction of rated flow
        if (engines.valid[i]) {
            throttle = engines.throttle[i];
        } else if (config_.useCommandWhenFeedbackInvalid && lastCommand.engines[i].on) {
            throttle = lastCommand.engines[i].throttle;
        }
        propellant -= std::max(0.0, throttle) * flowAtFullThrottle * dt;
    }
    propellant = std::max(0.0, propellant);

    // RCS gas: every valve that is open (switch), at the pressure of its supply. The switches are
    // sampled once per cycle, so a pulse is counted to the nearest cycle.
    const ShipRcsConfig& r = ship_.rcs;
    double used[kRcsSupplyCount] = {};  // [kg]
    const int count = std::clamp(r.count, 0, kRcsThrusterCapacity);
    for (int i = 0; i < count; ++i) {
        bool open = false;
        if (rcs.thrusterValid[i]) {
            open = rcs.open[i];
        } else if (config_.useCommandWhenFeedbackInvalid) {
            open = lastCommand.rcsCommanded && lastCommand.rcsOpen[i];
        }
        if (!open || r.isp <= 0.0) {
            continue;
        }
        const int s = static_cast<int>(r.supply[i]);
        const double reference = r.referencePressure[s];  // [Pa]
        const double pressure = rcs.supplyValid[s]
                                    ? rcs.supplyPressure[s]
                                    : reference * gasMass_[s] / std::max(1.0, r.gasMassAtReference[s]);  // [Pa]
        if (pressure <= r.cutoffPressure[s] || reference <= 0.0) {
            continue;
        }
        const double scale = std::min(1.0, pressure / reference);  // [] thrust and flow multiplier
        used[s] += r.thrust[i] * scale / (r.isp * ship_.gravity) * dt;
    }
    for (int s = 0; s < kRcsSupplyCount; ++s) {
        const double out = std::min(used[s], std::max(0.0, gasMass_[s]));
        gasMass_[s] -= out;
        vented += out;
    }

    // Repressurization moves mass from the liquid propellant into the gas: the vehicle mass
    // (dry + propellant - vented) does not change, the usable propellant does.
    if (anyRunning) {
        for (int s = 0; s < kRcsSupplyCount; ++s) {
            const double room = std::max(0.0, r.gasMassAtReference[s] - gasMass_[s]);
            const double refill = std::min({config_.repressRate[s] * dt, room, propellant});
            gasMass_[s] += refill;
            propellant -= refill;
            vented -= refill;
        }
    }

    estimate_ = massFromPropellant(ship_.mass, propellant, vented);
}

}  // namespace fsw::ship
