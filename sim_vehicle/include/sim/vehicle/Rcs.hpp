#pragma once

#include <array>

#include <Eigen/Core>

#include "sim/vehicle/RcsParams.hpp"

// RCS plant physics (docs/rcs_design.md, sections 5 and 6). Pure helpers used by HopperDynamics,
// plus the discrete part of the valve (delay and minimum on time). No allocation.
namespace sim::vehicle {

// Application point of thruster i, from the base, body [m].
Eigen::Vector3d rcsThrusterPosition(const RcsParams& params, int i);
// Force on the vehicle of thruster i at rated thrust, body [N] (opposite to the exhaust).
Eigen::Vector3d rcsThrusterForce(const RcsParams& params, int i);
// Supply pressure [Pa] with `gasMass` [kg] of gas in supply `supply`.
double rcsSupplyPressure(const RcsParams& params, int supply, double gasMass);
// Thrust and flow multiplier of a supply: pressure / referencePressure in [0, 1], 0 at or below cutoff.
double rcsThrustScale(const RcsParams& params, int supply, double gasMass);

// The discrete part of the thruster valves, advanced at the base rate from prepare(): command to
// drive with the opening and closing delays and the hardware minimum on time, and the faults. The
// continuous valve opening (HopperState::rcsValve) follows the drive with a first-order lag.
// A command pulse that ends before the opening delay has passed does not open the valve.
// No allocation.
class RcsValveDriver {
public:
    void reset();
    // Sim time t [s]. command[i] is read only while `commanded`; otherwise every command is closed.
    void update(const RcsParams& params, double t, bool commanded,
                const std::array<bool, kRcsThrusterCapacity>& command,
                const std::array<RcsFault, kRcsThrusterCapacity>& fault);
    bool driven(int i) const { return drive_[static_cast<std::size_t>(i)]; }

private:
    std::array<bool, kRcsThrusterCapacity> drive_ = {};
    std::array<bool, kRcsThrusterCapacity> pending_ = {};
    std::array<double, kRcsThrusterCapacity> pendingAt_ = {};  // [s] when the pending change happens
    std::array<double, kRcsThrusterCapacity> openedAt_ = {};   // [s]
};

}  // namespace sim::vehicle
