#pragma once

// The landing burn from the end of the flip to the landing gate (flight10k_plan section 3):
// a vertical braking profile to ShipConfig::landingGate and a horizontal braking profile in speed
// toward the seat, tilt limited from tiltLimitStart down to tiltLimitGate, with an east keep-out
// (the mast face is mastEastOfSeat east of the seat). At the gate the conditions of LandingGate
// must hold (and the Ship must be west of the keep-out line), then the existing catch Descent
// takes over; otherwise the pad abort. Owner: guidance.

#include "fsw/Hal.hpp"
#include "fsw/ship/ShipConfig.hpp"
#include "fsw/ship/ShipTypes.hpp"

namespace fsw::ship {

class LandingBurnGuidance {
public:
    struct Config {
        double tiltLimitStart = 20.0 * kDeg;  // [rad]
        double tiltLimitGate = 8.0 * kDeg;    // [rad] at the gate
        double keepOutMargin = 6.0;           // [m] stay this far west of the mast face, estimate
        double maxHorizontalAccel = 7.0;      // [m/s^2], placeholder tuning
        double gateSinkTarget = 20.0;         // [m/s] aimed for at the gate (LandingGate::sinkRate is the limit)
        double sinkGain = 1.2;                // [1/s] sink rate loop, placeholder tuning
        double minBrakingDecel = 3.75;         // [m/s^2] gentlest vertical braking; above that profile, fall at low thrust
        double profileFloorHeight = 20.0;     // [m] floor on the height used to size the deceleration
        double tiltTaperHeight = 300.0;       // [m] above the gate over which the tilt limit narrows
        // Horizontal law: close on the seat no faster than min(positionGain d, sqrt(2 brakingAccel d))
        // at distance d, tracked with velocityGain plus the profile's deceleration as feedforward.
        double positionGain = 0.22;           // [1/s] placeholder tuning
        double brakingAccel = 1.75;            // [m/s^2] horizontal deceleration planned
        double velocityGain = 0.6;            // [1/s] placeholder tuning
        // The commanded thrust axis follows the wanted one through a critically damped second-order
        // filter, so that the gimbals can fly it even at the throttle floor.
        double commandBandwidth = 1.6;         // [rad/s] placeholder tuning
        double commandRateLimit = 22.0 * kDeg;  // [rad/s]
        double commandAuthorityShare = 0.8;    // [] of the gimbal pitch authority the command may ask for
        double headingRateLimit = 4.0 * kDeg;  // [rad/s] body x back to east, the catch heading
        double keepOutBrakingShare = 0.6;     // [] of the tilt-limited acceleration planned to stop short
        double attitudeLag = 1.5;             // [s] assumed from command to thrust direction (keep-out)
        double flapHold = 58.0 * kDeg;        // [rad] all four flaps
    };

    struct Input {
        NavState nav;
        MassEstimate mass;
        EngineFeedbackSample engines;
        double ambientPressure = 101325.0;  // [Pa]
        double dt = 0.01;                   // [s]
    };

    struct Output {
        GuidanceCommand command;
        bool atGate = false;      // base altitude has reached the gate
        bool gatePassed = false;  // meaningful when atGate: every LandingGate condition holds
        bool keepOutActive = false;
        double horizontalError = 0.0;  // to the seat [m]
        double timeToGate = -1.0;      // [s] negative: unknown
    };

    explicit LandingBurnGuidance(const ShipConfig& ship);  // default tuning
    LandingBurnGuidance(const ShipConfig& ship, const Config& config);

    Output update(const Input& input);
    void reset();

private:
    ShipConfig ship_;
    Config config_;
    bool started_ = false;
    double lean_[2] = {};       // commanded thrust axis, tangent of the lean toward east and north
    double leanRate_[2] = {};   // [1/s]
    double heading_ = 0.0;      // [rad] commanded azimuth of body x
};

}  // namespace fsw::ship
