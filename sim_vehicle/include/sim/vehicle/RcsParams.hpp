#pragma once

#include <array>
#include <cstdint>
#include <numbers>

#include "fsw/Hal.hpp"

// Reaction control system parameters (build order item 15, docs/rcs_design.md). Structure of
// arrays with a fixed capacity; thruster order as in fsw/Hal.hpp.
//
// PROVENANCE: the thruster LOCATIONS by group (four below the payload bay, two nose vents on the
// header tanks, two on the LOX tank section, thrusters around the aft base) are a layout given by
// the project owner. Every height, azimuth, radius, direction, the aft count and every thrust,
// valve and gas supply figure is this project's ESTIMATE. None of it is SpaceX data.
namespace sim::vehicle {

constexpr int kRcsThrusterCapacity = fsw::kRcsThrusterCapacity;
constexpr int kRcsSupplyCount = fsw::kRcsSupplyCount;

using RcsThrusterArray = std::array<double, kRcsThrusterCapacity>;

// Injected failure of one thruster valve.
enum class RcsFault : std::uint8_t {
    None = 0,
    StuckOff = 1,  // the valve never opens
    StuckOn = 2,   // the valve is open whatever is commanded (it drains its supply)
};

struct RcsParams {
    static constexpr double kDeg = std::numbers::pi / 180.0;  // [rad/deg]
    static constexpr double kS = 0.70710678118654752440;      // sin(45 deg)

    bool enabled = false;  // false: no RCS (the hop). Commands are ignored and no gas is carried
    int count = fsw::kRcsThrusterCount;  // thrusters used, indices 0..count-1

    // Layout (estimates; table in docs/rcs_design.md, section 2).
    // F1..F4 forward quad, N1 N2 nose vents, L1 L2 LOX tank pair, A1..A4 aft quad.
    RcsThrusterArray height = {35.0, 35.0, 35.0, 35.0, 49.0, 49.0, 18.0, 18.0, 2.0, 2.0, 2.0, 2.0};  // [m] above base
    RcsThrusterArray azimuth = {45.0 * kDeg,  135.0 * kDeg, 225.0 * kDeg, 315.0 * kDeg,  // [rad] from body +x
                                90.0 * kDeg,  270.0 * kDeg, 90.0 * kDeg,  270.0 * kDeg,  // toward +y
                                45.0 * kDeg,  135.0 * kDeg, 225.0 * kDeg, 315.0 * kDeg};
    RcsThrusterArray radius = {4.5, 4.5, 4.5, 4.5, 2.45, 2.45, 4.5, 4.5, 4.5, 4.5, 4.5, 4.5};  // [m] from the axis
    // Exhaust direction, body unit vector. The force on the vehicle is the thrust times MINUS this.
    RcsThrusterArray exhaustX = {kS, -kS, -kS, kS, 0.0, 0.0, -1.0, -1.0, kS, -kS, -kS, kS};
    RcsThrusterArray exhaustY = {-kS, -kS, kS, kS, 1.0, -1.0, 0.0, 0.0, -kS, -kS, kS, kS};
    RcsThrusterArray exhaustZ = {};
    // [N] with the valve fully open and the supply at its reference pressure. Ambient back pressure
    // is neglected (placeholder: overstates thrust near sea level).
    RcsThrusterArray ratedThrust = {25.0e3, 25.0e3, 25.0e3, 25.0e3, 10.0e3, 10.0e3,
                                    10.0e3, 10.0e3, 25.0e3, 25.0e3, 25.0e3, 25.0e3};
    std::array<fsw::RcsSupply, kRcsThrusterCapacity> supply = {
        fsw::RcsSupply::Main,   fsw::RcsSupply::Main,   fsw::RcsSupply::Main, fsw::RcsSupply::Main,
        fsw::RcsSupply::Header, fsw::RcsSupply::Header, fsw::RcsSupply::Main, fsw::RcsSupply::Main,
        fsw::RcsSupply::Main,   fsw::RcsSupply::Main,   fsw::RcsSupply::Main, fsw::RcsSupply::Main};
    std::array<RcsFault, kRcsThrusterCapacity> fault = {};  // initial; HopperDynamics::setRcsFault later

    // Valve, the same for every thruster (estimates).
    double valveOpenDelay = 0.02;     // [s] command to the start of opening
    double valveCloseDelay = 0.015;   // [s] command to the start of closing
    double valveTimeConstant = 0.01;  // [s] first-order rise and fall of the opening (0 to 1)
    double minOnTime = 0.05;          // [s] hardware minimum: once the valve is driven open it stays driven
    double isp = 70.0;                // [s] cold ullage gas, estimate

    // Gas supplies, indexed by fsw::RcsSupply {Header, Main}. PLACEHOLDER lumped ullage model:
    // pressure = referencePressure * gasMass / gasMassAtReference (isothermal, fixed volume).
    // Thrust and mass flow scale with pressure / referencePressure; zero at or below the cutoff.
    std::array<double, kRcsSupplyCount> referencePressure = {6.0e5, 6.0e5};  // [Pa] absolute
    std::array<double, kRcsSupplyCount> cutoffPressure = {2.4e5, 2.4e5};     // [Pa]
    std::array<double, kRcsSupplyCount> gasMassAtReference = {500.0, 10000.0};  // [kg] ullage gas
    std::array<double, kRcsSupplyCount> initialGasMass = {500.0, 10000.0};      // [kg]
    // While any engine runs the supply is repressurized at this rate up to gasMassAtReference, the
    // gas coming from the liquid propellant (the vehicle mass does not change by it).
    std::array<double, kRcsSupplyCount> repressRate = {5.0, 40.0};  // [kg/s]
};

}  // namespace sim::vehicle
