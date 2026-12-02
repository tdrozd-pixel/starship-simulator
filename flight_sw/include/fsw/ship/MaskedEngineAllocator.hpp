#pragma once

// Torque allocation for any subset of the three gimbaled sea-level engines (1, 2 or 3 running):
// per-engine throttle and gimbal from a total thrust and a body torque about the live CG. Pure.
// The hop's EngineAllocator.hpp is not edited and not used here. Owner: guidance.
//
// Required: with the pair {1, 2} (off center in y) the common gimbal trims the pair's own moment
// (about 2.2 deg in pitch); roll then comes from differential y gimbal. With three engines roll
// comes from tangential gimbal with rollGimbalBudget reserved. One engine has no roll authority.
// Pitch and yaw use common gimbal first, then differential throttle. Gimbals stay within
// gimbalLimit, throttles within [minThrottle, 1]. Same gimbal sign convention as the hop:
// thrust direction = (cos(pitch) sin(yaw), -sin(pitch), cos(pitch) cos(yaw)).

#include "fsw/ship/ShipConfig.hpp"
#include "fsw/ship/ShipTypes.hpp"

namespace fsw::ship {

class MaskedEngineAllocator {
public:
    struct Config {
        double rollGimbalBudget = 2.0 * kDeg;  // [rad]
    };

    struct Request {
        EngineMask mask = kNoEngines;  // engines running
        double totalThrust = 0.0;      // wanted, sum of the engine thrust magnitudes [N]
        Vec3 torque;                   // about the CG, body [N m]
        double cgHeight = 0.0;         // [m] above base
        double ambientPressure = 101325.0;  // [Pa]
    };

    struct Result {
        double throttle[kSeaLevelEngineCount] = {};  // 0 for engines outside the mask
        double pitch[kSeaLevelEngineCount] = {};     // gimbal [rad], about body x
        double yaw[kSeaLevelEngineCount] = {};       // gimbal [rad], about body y
        double totalThrust = 0.0;   // expected at the commands [N]
        Vec3 residualTorque;        // requested minus expected [N m]
        bool gimbalSaturated = false;
        bool rollSaturated = false;
        bool thrustLimited = false;  // the wanted thrust is outside the throttle range
        bool differentialThrottleUsed = false;
    };

    explicit MaskedEngineAllocator(const ShipConfig& ship);  // default tuning
    MaskedEngineAllocator(const ShipConfig& ship, const Config& config);

    Result allocate(const Request& request) const;
    // Smallest and largest total thrust of the masked engines [N].
    double minThrust(EngineMask mask, double ambientPressure) const;
    double maxThrust(EngineMask mask, double ambientPressure) const;

private:
    ShipConfig ship_;
    Config config_;
};

}  // namespace fsw::ship
