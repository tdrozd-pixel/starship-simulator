#pragma once

// Attitude control while engines run (Ascent, AscentPitchover, Flip, LandingBurn): quaternion PD
// with rate and acceleration feedforward, realized on the gimbals through MaskedEngineAllocator.
// It is the torque arbiter while powered: gimbals (and differential throttle) first; the RCS request
// is only the gimbal allocator's residual (which includes all roll with one engine), and only when
// command.rcsEnabled. While no commanded engine is running yet (start delay) the whole demand goes
// to the RCS. Flaps are not allocated here: the integrator commands command.flapPreset when
// flapPresetActive, else the belly trim. Owner: guidance.

#include "fsw/Hal.hpp"
#include "fsw/ship/MaskedEngineAllocator.hpp"
#include "fsw/ship/ShipConfig.hpp"
#include "fsw/ship/ShipTypes.hpp"

namespace fsw::ship {

class PoweredAttitudeController {
public:
    struct Config {
        MaskedEngineAllocator::Config allocator;
        double attitudeKp = 2.25;  // [1/s^2] pitch and yaw, placeholder tuning (hop values)
        double attitudeKd = 2.0;   // [1/s]
        double rollKp = 0.2;       // [1/s^2]
        double rollKd = 0.8;                 // [1/s]
        // Large angles: the rate the attitude error asks for, (kp / kd) times the error, is limited
        // so that it can be stopped again with `brakingShare` of the present gimbal authority
        // (gain scheduling by live inertia, CG, lever arm and thrust), and by a rate cap.
        double maxCorrectionRate = 25.0 * kDeg;      // [rad/s] pitch and yaw, placeholder tuning
        double maxRollCorrectionRate = 10.0 * kDeg;  // [rad/s] placeholder tuning
        double brakingShare = 0.6;                   // [] of the authority, placeholder tuning
        // The gimbal torque demand is multiplied by commanded over measured thrust (throttle
        // transients after the start), within 1 / maxThrustScale and maxThrustScale.
        double maxThrustScale = 3.0;                 // []
        double essentialError = 20.0 * kDeg;         // [rad] RCS requests above this are essential
    };

    struct Input {
        NavState nav;
        GuidanceCommand command;
        MassEstimate mass;
        EngineFeedbackSample engines;
        double ambientPressure = 101325.0;  // [Pa]
        double dt = 0.01;                   // [s]
    };

    struct Output {
        EngineCommand engines[kSeaLevelEngineCount];  // on from command.engineMask
        GimbalCommand gimbals[kSeaLevelEngineCount];
        bool rcsEnabled = false;
        Vec3 rcsTorqueRequest;  // [N m], feed to RcsAllocator
        bool rcsEssential = false;
        Vec3 attitudeError;     // body [rad]
        Vec3 torqueDemand;      // [N m]
        MaskedEngineAllocator::Result allocation;
    };

    explicit PoweredAttitudeController(const ShipConfig& ship);  // default tuning
    PoweredAttitudeController(const ShipConfig& ship, const Config& config);

    Output update(const Input& input) const;

private:
    ShipConfig ship_;
    Config config_;
    MaskedEngineAllocator allocator_;
};

}  // namespace fsw::ship
