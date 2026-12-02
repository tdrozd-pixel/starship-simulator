#pragma once

// Everything the 10 km flight software is told about the vehicle, the site and the forecast
// before flight (like a mass properties table). SHARED CONTRACT: frozen while the modules are
// built in parallel; per-module tuning lives in each module's own Config struct.
//
// Every vehicle number here is an ESTIMATE (docs/flight10k_plan.md, docs/aero_trim_study.md,
// docs/rcs_design.md). SpaceX vehicle data is not public. The simulator has its own copies;
// flight software never reads the sim's parameters. tests/test_ship_contracts.cpp checks that
// the defaults agree where they must.

#include <algorithm>
#include <cmath>

#include "fsw/Geodesy.hpp"
#include "fsw/Hal.hpp"
#include "fsw/ship/ShipMath.hpp"
#include "fsw/ship/ShipTypes.hpp"

namespace fsw::ship {

// Two tanks, one propellant state (flight10k_plan section 2). With L = landingLoad and P the
// remaining propellant: if P > L the header holds H = headerLoad and the main tank P - H,
// otherwise the header holds H P / L and the main tank the rest. The 135 t of landing
// propellant is a labeled surrogate that no real header tank holds.
struct ShipMassConfig {
    double dryMass = 150000.0;          // [kg] estimate
    double dryCgHeight = 22.0;          // [m] above base, estimate
    double bodyRadius = 4.5;            // [m] 9 m public diameter
    double bodyLength = 52.0;           // [m] approximate
    double initialPropellant = 270000.0;  // [kg] liftoff load of the 10 km flight, estimate
    double headerLoad = 61000.0;        // H [kg] estimate (surrogate)
    double landingLoad = 135000.0;      // L [kg] estimate (surrogate)
    double headerCgHeight = 45.0;       // [m] above base, estimate
    double mainCgHeight = 10.0;         // [m] above base, estimate
    double headerColumnLength = 4.0;    // [m] estimate
    double mainColumnLength = 4.0;      // [m] estimate
    double mainRadius = 4.5;            // [m] main tank lump radius
    double propellantDensity = 833.0;   // [kg/m^3] LOX/methane bulk density, estimate; sets the header radius
};

// Mass, CG and two-lump inertia for a propellant load (the dry mass as a thin cylindrical shell,
// each tank as its own solid cylinder; the same law as aero_sweep). `rcsGasVented` reduces the
// total mass only: its effect on CG and inertia is neglected (docs/rcs_design.md, section 5).
inline MassEstimate massFromPropellant(const ShipMassConfig& c, double propellant, double rcsGasVented = 0.0) {
    MassEstimate m;
    m.propellant = std::max(0.0, propellant);
    if (m.propellant > c.landingLoad) {
        m.headerPropellant = c.headerLoad;
    } else {
        m.headerPropellant = c.landingLoad > 0.0 ? c.headerLoad * m.propellant / c.landingLoad : 0.0;
    }
    m.mainPropellant = m.propellant - m.headerPropellant;
    m.rcsGasVented = rcsGasVented;
    const double structured = c.dryMass + m.propellant;
    m.mass = structured - rcsGasVented;
    m.cgHeight = (c.dryMass * c.dryCgHeight + m.headerPropellant * c.headerCgHeight +
                  m.mainPropellant * c.mainCgHeight) /
                 structured;
    const double r2 = c.bodyRadius * c.bodyRadius;
    const double dryOffset = c.dryCgHeight - m.cgHeight;
    m.transverseInertia =
        c.dryMass * (0.5 * r2 + c.bodyLength * c.bodyLength / 12.0) + c.dryMass * dryOffset * dryOffset;
    m.axialInertia = c.dryMass * r2;
    const auto addLump = [&m](double mass, double radius, double length, double offset) {
        m.transverseInertia += mass * (3.0 * radius * radius + length * length) / 12.0 + mass * offset * offset;
        m.axialInertia += 0.5 * mass * radius * radius;
    };
    addLump(m.mainPropellant, c.mainRadius, c.mainColumnLength, c.mainCgHeight - m.cgHeight);
    const double headerRadius = std::sqrt(m.headerPropellant / (c.propellantDensity * kPi * c.headerColumnLength));
    addLump(m.headerPropellant, headerRadius, c.headerColumnLength, c.headerCgHeight - m.cgHeight);
    return m;
}

// The three sea-level engines (the only ones this flight lights). Estimates, as HopperParams.
struct ShipEngineConfig {
    double ringRadius = 1.55;            // [m]
    double azimuth0 = 90.0 * kDeg;       // [rad] engine 0, from body +x toward +y
    double gimbalHeight = 3.5;           // [m] above base
    double gimbalLimit = 15.0 * kDeg;    // [rad]
    double gimbalRateLimit = 20.0 * kDeg;  // [rad/s]
    double gimbalTimeConstant = 0.05;    // [s]
    double nozzleExitArea = kPi * 0.25 * 1.3 * 1.3;  // [m^2]
    double vacuumThrust = 280.0 * 9806.65 + 101325.0 * kPi * 0.25 * 1.3 * 1.3;  // [N] per engine, full flow
    double vacuumIsp = 350.0;            // [s]
    double minThrottle = 0.40;           // fraction of rated flow
    double ignitionDelay = 1.0;          // [s]
    double throttleTimeConstant = 0.15;  // [s]
    double throttleRateLimit = 1.0;      // [1/s]
};

// What the flight software knows about the flaps (flight10k_plan section 3, from aero_sweep for
// the G285 case: 285 t, CG 23.81 m). Never the sim's AeroParams. Flap order: fwd L, fwd R, aft L,
// aft R. A command is the trim folds plus pitch, yaw and roll times these patterns.
struct ShipFlapConfig {
    static constexpr double kPitchPattern[kFlapCount] = {1.0, 1.0, -1.0, -1.0};  // + gives +M_y (nose down)
    static constexpr double kYawPattern[kFlapCount] = {-1.0, 1.0, 1.0, -1.0};    // + gives +M_x (heading)
    static constexpr double kRollPattern[kFlapCount] = {-1.0, 1.0, -1.0, 1.0};   // + gives +M_z (long axis)
    double minFold = 25.0 * kDeg;      // [rad] flight software limit
    double maxFold = 80.0 * kDeg;      // [rad] flight software limit
    double minMeanFold = 55.0 * kDeg;  // [rad] heading authority reverses near 43 deg
    double trimForward = 57.4 * kDeg;  // [rad] belly trim at alpha 90
    double trimAft = 58.6 * kDeg;      // [rad]
    // Moment per radian of pattern per pascal of dynamic pressure [m^3/rad].
    double pitchGain = 2640.0;         // M_y per pitch pattern
    double yawGain = 1590.0;           // M_x per yaw pattern (at mean fold 58 deg)
    double rollGain = 860.0;           // M_z per roll pattern
    double yawPatternRoll = -292.0;    // M_z per yaw pattern (cross term)
    double rollPatternYaw = -478.0;    // M_x per roll pattern (cross term)
    double pitchBudget = 10.0 * kDeg;  // [rad] largest pattern amplitude
    double yawBudget = 7.0 * kDeg;     // [rad]
    double rollBudget = 5.0 * kDeg;    // [rad]
    double rateLimit = 20.0 * kDeg;    // [rad/s]
    double timeConstant = 0.1;         // [s]
    // Force normal to body z divided by dynamic pressure, belly flop at trim [m^2] (aero_sweep:
    // 728 kN at 2111 Pa). Used for q = mass * |specific force normal to body z| / normalForceArea.
    double normalForceArea = 345.0;
};

// What the flight software knows about the RCS: the layout of docs/rcs_design.md, section 2.
// Thruster locations are the owner's; the counts of the aft group, every direction, thrust and
// supply figure are estimates. Not SpaceX data. Structure of arrays, indexed as in Hal.hpp.
struct ShipRcsConfig {
    static constexpr int kCapacity = kRcsThrusterCapacity;
    static constexpr double kS = 0.70710678118654752440;  // sin(45 deg)
    int count = kRcsThrusterCount;
    // Position: height above base [m], azimuth from body +x toward +y [rad], radius from the axis [m].
    double height[kCapacity] = {35.0, 35.0, 35.0, 35.0, 49.0, 49.0, 18.0, 18.0, 2.0, 2.0, 2.0, 2.0};
    double azimuth[kCapacity] = {45.0 * kDeg,  135.0 * kDeg, 225.0 * kDeg, 315.0 * kDeg,
                                 90.0 * kDeg,  270.0 * kDeg, 90.0 * kDeg,  270.0 * kDeg,
                                 45.0 * kDeg,  135.0 * kDeg, 225.0 * kDeg, 315.0 * kDeg};
    double radius[kCapacity] = {4.5, 4.5, 4.5, 4.5, 2.45, 2.45, 4.5, 4.5, 4.5, 4.5, 4.5, 4.5};
    // Exhaust direction, body unit vector. The force on the vehicle is thrust times MINUS this.
    double exhaustX[kCapacity] = {kS, -kS, -kS, kS, 0.0, 0.0, -1.0, -1.0, kS, -kS, -kS, kS};
    double exhaustY[kCapacity] = {-kS, -kS, kS, kS, 1.0, -1.0, 0.0, 0.0, -kS, -kS, kS, kS};
    double exhaustZ[kCapacity] = {};
    // Thrust at the supply reference pressure [N].
    double thrust[kCapacity] = {25.0e3, 25.0e3, 25.0e3, 25.0e3, 10.0e3, 10.0e3,
                                10.0e3, 10.0e3, 25.0e3, 25.0e3, 25.0e3, 25.0e3};
    RcsSupply supply[kCapacity] = {RcsSupply::Main,   RcsSupply::Main,   RcsSupply::Main, RcsSupply::Main,
                                   RcsSupply::Header, RcsSupply::Header, RcsSupply::Main, RcsSupply::Main,
                                   RcsSupply::Main,   RcsSupply::Main,   RcsSupply::Main, RcsSupply::Main};
    // Per supply, indexed by RcsSupply: thrust is proportional to pressure / referencePressure,
    // and the supply delivers nothing at or below cutoffPressure.
    double referencePressure[kRcsSupplyCount] = {6.0e5, 6.0e5};  // [Pa]
    double cutoffPressure[kRcsSupplyCount] = {2.4e5, 2.4e5};     // [Pa]
    double gasMassAtReference[kRcsSupplyCount] = {500.0, 10000.0};  // [kg]
    double isp = 70.0;               // [s]
    double minPulseTime = 0.05;      // [s] shortest pulse to command
    double valveOpenDelay = 0.02;    // [s]
    double valveCloseDelay = 0.015;  // [s]

    Vec3 position(int i) const {  // from the base, body frame [m]
        return {radius[i] * std::cos(azimuth[i]), radius[i] * std::sin(azimuth[i]), height[i]};
    }
    Vec3 force(int i) const {  // on the vehicle at reference pressure, body [N]
        return {-thrust[i] * exhaustX[i], -thrust[i] * exhaustY[i], -thrust[i] * exhaustZ[i]};
    }
    // Torque about the CG at reference pressure, body [N m].
    Vec3 torque(int i, double cgHeight) const {
        return cross(position(i) - Vec3{0.0, 0.0, cgHeight}, force(i));
    }
};

// Navigation sensor mounting and receiver figures (estimates).
struct ShipSensorConfig {
    Vec3 imuPosition{0.0, 0.0, 23.8};    // from the base, body [m]: a fixed point, the CG moves
    Vec3 gnssAntenna{0.0, 4.5, 46.0};    // from the base, body [m]
    double gnssVelocitySigma = 0.05;     // [m/s]
    double gnssLatency = 0.05;           // [s]
    double radarMaxRange = 500.0;        // [m]
};

// Forecast wind, target frame, linear in height and held constant outside the table.
struct WindForecast {
    static constexpr int kCapacity = 8;
    int count = 0;                  // 0: no wind
    double altitude[kCapacity] = {};  // [m] above the target ground plane, ascending
    double east[kCapacity] = {};      // wind velocity toward east [m/s]
    double north[kCapacity] = {};     // [m/s]

    Vec3 at(double height) const {
        if (count <= 0) {
            return {};
        }
        if (height <= altitude[0]) {
            return {east[0], north[0], 0.0};
        }
        for (int i = 1; i < count; ++i) {
            if (height <= altitude[i]) {
                const double f = (height - altitude[i - 1]) / (altitude[i] - altitude[i - 1]);
                return {east[i - 1] + f * (east[i] - east[i - 1]), north[i - 1] + f * (north[i] - north[i - 1]), 0.0};
            }
        }
        return {east[count - 1], north[count - 1], 0.0};
    }
};

// Conditions to hand the landing burn over to the existing catch descent.
struct LandingGate {
    double altitude = 300.0;          // base altitude of the gate [m] above the target ground plane
    double sinkRate = 30.0;           // largest sink rate at the gate [m/s]
    double maxHorizontalSpeed = 5.0;  // [m/s]
    double maxHorizontalError = 25.0;  // to the seat [m]
    double maxTilt = 8.0 * kDeg;      // [rad]
    double planDecel = 8.0;           // vertical deceleration planned above the gate [m/s^2], estimate
};

struct ShipConfig {
    double rateHz = 100.0;
    double gravity = 9.80665;             // [m/s^2]
    double ambientPressure = 101325.0;    // [Pa] assumed where no better value is estimated
    GeodeticPosition target;              // WGS-84 of the target frame origin
    double seat[3] = {42.0, 0.0, 36.65};  // [m] east, north, seated base altitude (overwritten from the tower)
    double mastEastOfSeat = 12.0;         // [m] mast face east of the seat: the keep-out
    double padAbortWestOfSeat = 42.0;     // [m] placeholder abort point on the ground west of the seat
    double apogeeAltitude = 10000.0;      // [m]
    ShipMassConfig mass;
    ShipEngineConfig engines;
    ShipFlapConfig flaps;
    ShipRcsConfig rcs;
    ShipSensorConfig sensors;
    WindForecast windForecast;
    LandingGate landingGate;
};

}  // namespace fsw::ship
