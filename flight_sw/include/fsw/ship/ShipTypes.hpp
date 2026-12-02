#pragma once

// Data passed between the 10 km flight software modules: navigation produces NavState,
// MassEstimate (and AirData), guidance produces GuidanceCommand, control turns it into actuator
// commands. docs/rcs_design.md and docs/flight10k_plan.md. SHARED CONTRACT: frozen while the
// modules are built in parallel. Frames and sign conventions: ShipMath.hpp.
//
// "Target frame" below: local ENU with the origin at the landing target on the ground, z up.
// Everything here is flight software knowledge (estimates and commands), never simulator truth.

#include <cstdint>

#include "fsw/Hal.hpp"
#include "fsw/ship/ShipMath.hpp"

namespace fsw::ship {

// Which sea-level engines are commanded: bit i is engine i (0..2). The RVacs are never lit.
using EngineMask = std::uint8_t;
constexpr EngineMask kNoEngines = 0x0;
constexpr EngineMask kAllSeaLevelEngines = 0x7;
constexpr EngineMask kLandingEnginePair = 0x6;  // engines 1 and 2: late ascent and landing
inline bool engineInMask(EngineMask mask, int i) { return (mask >> i) & 1u; }
inline int engineCountInMask(EngineMask mask) {
    return (engineInMask(mask, 0) ? 1 : 0) + (engineInMask(mask, 1) ? 1 : 0) + (engineInMask(mask, 2) ? 1 : 0);
}

// Navigation solution. Produced once per cycle (100 Hz) from sensors only.
// The navigation reference point is the IMU.
struct NavState {
    double time = 0.0;  // [s] flight computer time of this state
    bool valid = false;  // attitude, horizontal and vertical solutions are all initialized
    Vec3 position;       // IMU point, target frame [m]
    Vec3 velocity;       // IMU point, target frame [m/s]
    Quat attitude;       // estimated body to world
    Vec3 bodyRate;       // body rate, gyro bias removed [rad/s]
    Vec3 specificForceBody;  // latest IMU specific force at the IMU point, body [m/s^2]
    double baseAltitude = 0.0;  // height of the base (aft skirt center) above the target ground plane [m]
    Vec3 positionSigma;  // 1 sigma, east, north, up [m]
    Vec3 velocitySigma;  // 1 sigma [m/s]
    GnssFixType gnssFix = GnssFixType::None;  // of the latest accepted solution
    double gnssAge = -1.0;  // [s] since the latest accepted solution, negative: none yet
    bool radarUsed = false;  // the radar altimeter is currently blended into the height
};

// Velocity of the CG from the IMU point velocity: v_cg = v_imu - R (w x (r_imu - r_cg)).
inline Vec3 cgVelocity(const NavState& nav, const Vec3& imuFromBase, double cgHeight) {
    return nav.velocity - rotate(nav.attitude, cross(nav.bodyRate, imuFromBase - Vec3{0.0, 0.0, cgHeight}));
}

// Flight software's mass bookkeeping (it knows the tank law, not the sim's state).
struct MassEstimate {
    double propellant = 0.0;        // usable liquid propellant remaining [kg]
    double headerPropellant = 0.0;  // of which in the nose header (surrogate) tank [kg]
    double mainPropellant = 0.0;    // of which in the main (aft) tank [kg]
    double rcsGasVented = 0.0;      // RCS gas used and not repressurized [kg]
    double mass = 0.0;              // total [kg]
    double cgHeight = 0.0;          // above the base [m]
    double transverseInertia = 0.0;  // about the CG, pitch and heading (body x and y) [kg m^2]
    double axialInertia = 0.0;       // about the vehicle axis (body z) [kg m^2]
};

// Air-relative estimate without air data sensors (fsw/ship/AirData.hpp).
struct AirData {
    bool valid = false;
    double dynamicPressure = 0.0;  // [Pa]
    double angleOfAttack = 0.0;    // [rad] angle between body +z and the vehicle velocity relative to the
                                   // air: 0 nose first, pi/2 belly first, pi tail first
    Vec3 airVelocity;              // IMU point velocity minus forecast wind, target frame [m/s]
};

// What a guidance module asks for in one cycle. Controllers turn it into actuator commands.
// The defaults command nothing: engines off, no flap preset, RCS off.
struct GuidanceCommand {
    bool valid = false;  // the attitude target below is meaningful
    Quat attitude;       // attitude target, body to world
    Vec3 rateFeedforward;   // target body rate, in body axes [rad/s]
    Vec3 accelFeedforward;  // target body angular acceleration [rad/s^2]
    double heading = 0.0;   // of the target, ShipMath convention [rad] (telemetry and logic)
    double beta = 0.0;      // target tilt of the nose from vertical [rad]
    EngineMask engineMask = kNoEngines;  // engines to run
    double totalThrust = 0.0;  // total thrust wanted from the masked engines, along their axes, at the
                               // assumed ambient pressure [N]; ignored with an empty mask
    bool flapPresetActive = false;  // true: command flapPreset and do not allocate flap torque
    double flapPreset[kFlapCount] = {};  // fold angles [rad], order fwd L, fwd R, aft L, aft R
    bool rcsEnabled = false;  // the attitude controller may request RCS torque
    // Guidance targets for the IMU point, for logs and telemetry (controllers do not use them).
    Vec3 targetPosition;  // target frame [m]
    Vec3 targetVelocity;  // [m/s]
};

// Predicted flip, from FlipGuidance::predict(). GlideGuidance aims with it, so the two modules
// do not depend on each other's classes.
struct FlipPrediction {
    bool valid = false;
    double ignitionAltitude = 0.0;  // base altitude at which the flip will be triggered [m]
    double duration = 0.0;          // ignition command to upright [s]
    double heightLoss = 0.0;        // from the ignition command to upright [m]
    double displacementEast = 0.0;  // horizontal travel from the ignition command to the landing gate [m]
    double displacementNorth = 0.0;  // [m]
    double exitSinkRate = 0.0;      // sink rate when upright [m/s], positive down
};

}  // namespace fsw::ship
