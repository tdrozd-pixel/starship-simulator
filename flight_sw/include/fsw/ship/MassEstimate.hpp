#pragma once

// Flight software mass bookkeeping for the 10 km flight: propellant from engine feedback, the
// tank law and inertia from ShipConfig.hpp, RCS gas from the valve feedback. Owner: navigation.

#include "fsw/Hal.hpp"
#include "fsw/ship/ShipConfig.hpp"
#include "fsw/ship/ShipTypes.hpp"

namespace fsw::ship {

class MassEstimator {
public:
    struct Config {
        // While an engine reports Running but its throttle feedback is invalid, use the last command.
        // The same applies to an invalid RCS valve switch (the commanded valve state is counted).
        bool useCommandWhenFeedbackInvalid = true;
        // RCS gas loaded at reset(), indexed by RcsSupply {Header, Main} [kg], and the rate at which
        // each supply is refilled from the liquid propellant while any engine runs, up to
        // ShipRcsConfig::gasMassAtReference [kg/s]. Estimates (docs/rcs_design.md, section 5).
        double initialGasMass[kRcsSupplyCount] = {500.0, 10000.0};
        double repressRate[kRcsSupplyCount] = {5.0, 40.0};
    };

    explicit MassEstimator(const ShipConfig& ship);  // default tuning
    MassEstimator(const ShipConfig& ship, const Config& config);

    // Loaded propellant [kg] (the constructor loads ship.mass.initialPropellant). Clears the RCS gas use.
    void reset(double propellant);
    // One flight cycle of length dt [s]. Propellant: for every engine that reports Running, flow =
    // throttle * vacuumThrust / (vacuumIsp * gravity). RCS gas: from the valves reported open, at the
    // measured supply pressure; repressurization while an engine runs returns gas from the propellant
    // (the total mass is unchanged by it). `lastCommand` is the command of the previous cycle.
    // Only the three sea-level engines burn here: ShipConfig has no RVac figures and the flight never
    // lights them (any engine reporting Running does enable repressurization). The supply pressure of
    // an invalid transducer is taken from the bookkept gas mass.
    void update(double dt, const EngineFeedbackSample& engines, const ActuatorCommand& lastCommand,
                const RcsFeedbackSample& rcs);
    const MassEstimate& estimate() const { return estimate_; }

private:
    ShipConfig ship_;
    Config config_;
    MassEstimate estimate_;
    double gasMass_[kRcsSupplyCount] = {};  // [kg] bookkept RCS gas per supply
};

}  // namespace fsw::ship
