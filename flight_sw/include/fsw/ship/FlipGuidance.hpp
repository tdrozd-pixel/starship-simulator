#pragma once

// The flip: trigger, go/no-go and the attitude profile from the belly flop to upright
// (flight10k_plan section 3). Owner: guidance.
//  Trigger: base altitude <= h_ign = sink * ignitionDelay' + dh_flip + (v_after^2 - vGate^2) /
//    (2 aPlan) + hGate + Config::ignitionMargin, with ignitionDelay' = triggerDelay and aPlan and
//    hGate from ShipConfig::landingGate.
//  Go: RTK fix, propellant >= minPropellant, horizontal position within positionBox of the aim,
//    all three engines healthy. No-go goes to the pad abort (the integrator's job).
//  Profile: all three engines on at the trigger (start delay about 1 s), rate and acceleration
//    limited rotation of beta from the belly through vertical, leaning back past vertical to brake
//    the eastward motion, flaps forward 25 / aft 80 deg then 58; drop engine 0 once upright.
//    Complete when tilt < exitTilt and body rate < exitRate.
//  RCS stays enabled; its torque is small against the flip (docs/rcs_design.md, section 8).

#include "fsw/Hal.hpp"
#include "fsw/ship/ShipConfig.hpp"
#include "fsw/ship/ShipTypes.hpp"

namespace fsw::ship {

class FlipGuidance {
public:
    struct Config {
        double triggerDelay = 1.5;          // [s] in the trigger formula
        double nominalDuration = 6.0;       // [s] ignition command to upright, estimate
        double nominalHeightLoss = 670.0;   // [m] dh_flip, from guidance runs, estimate
        double nominalDisplacementEast = 275.0;  // [m] to the landing gate, the middle of the range guidance can close, estimate
        double nominalExitSinkRate = 79.0;  // [m/s] v_after, estimate
        double maxRate = 35.0 * kDeg;       // [rad/s]
        double maxAccel = 30.0 * kDeg;      // [rad/s^2], estimate
        double leanBackTilt = 19.0 * kDeg;  // [rad] largest lean past vertical (nose west)
        double thrustFraction = 0.75;       // of the three-engine maximum, placeholder tuning
        double flapForward = 25.0 * kDeg;   // [rad] preset at the start
        double flapAft = 80.0 * kDeg;       // [rad]
        double flapSettled = 58.0 * kDeg;   // [rad] all four after flapPresetTime
        double flapPresetTime = 2.0;        // [s]
        double exitTilt = 20.0 * kDeg;      // [rad]
        double exitRate = 10.0 * kDeg;      // [rad/s]
        double minPropellant = 40000.0;     // [kg] go/no-go, estimate
        double positionBox = 60.0;          // [m] go/no-go, horizontal distance to the aim, from guidance runs, estimate
        // Thrust: entryThrustFraction while the axis is near horizontal (it only pushes sideways
        // there), blending with cos(beta) to thrustFraction upright. Placeholder tuning.
        double entryThrustFraction = 0.48;  // [] of the three-engine maximum
        double authorityShare = 0.75;       // [] of the gimbal authority the profile uses
        double maxJerk = 120.0 * kDeg;      // [rad/s^3] about what the gimbal rate limit allows
        double rateGain = 3.0;              // [1/s] profile rate near the goal, per radian
        double leanSpeedScale = 35.0;       // [m/s] eastward speed (along the heading) that asks for the full lean
        double maxProfileLead = 15.0 * kDeg;  // [rad] the profile stays this close to the measured beta
        double engageThrottle = 0.2;        // [] measured mean throttle at which the rotation starts
        double ignitionMargin = 230.0;      // [m] added to the trigger altitude: time for the landing burn
                                            // to null the horizontal motion, from guidance runs, estimate
        // Prediction (predict()): the nominal figures above hold at nominalEntrySinkRate and
        // nominalEntrySpeed; these are their sensitivities. All from guidance runs against a
        // test plant, estimates.
        double nominalEntrySinkRate = 100.0;  // [m/s]
        double nominalEntrySpeed = 0.0;     // [m/s] along the heading
        double heightLossPerSink = 1.0;     // [m per m/s]
        double exitSinkPerSink = 0.15;       // [m/s per m/s]
        double displacementPerSpeed = 9.0;  // [m per m/s]
    };

    struct GoNoGo {
        bool triggered = false;  // the trigger altitude has been reached
        bool rtkOk = false;
        bool propellantOk = false;
        bool positionOk = false;
        bool enginesOk = false;
        bool go() const { return rtkOk && propellantOk && positionOk && enginesOk; }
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
        bool complete = false;  // upright: go to the landing burn
        double elapsed = 0.0;   // [s] since start()
    };

    explicit FlipGuidance(const ShipConfig& ship);  // default tuning
    FlipGuidance(const ShipConfig& ship, const Config& config);

    // Valid from any state in the glide (pure).
    FlipPrediction predict(const NavState& nav, const MassEstimate& mass) const;
    // Pure: the trigger and the go/no-go flags now.
    GoNoGo checkTrigger(const NavState& nav, const MassEstimate& mass, const EngineFeedbackSample& engines) const;
    // Latches the entry attitude and heading; call once at the trigger.
    void start(const NavState& nav);
    Output update(const Input& input);
    void reset();

private:
    ShipConfig ship_;
    Config config_;
    bool started_ = false;
    double elapsed_ = 0.0;     // [s]
    double heading_ = 0.0;     // [rad] held through the flip
    double beta_ = 0.0;        // [rad] profile
    double betaRate_ = 0.0;    // [rad/s]
    double betaAccel_ = 0.0;   // [rad/s^2] profile
    bool engaged_ = false;     // engines running, the profile is under way
    bool complete_ = false;
    EngineMask mask_ = kAllSeaLevelEngines;
};

}  // namespace fsw::ship
