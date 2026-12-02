#pragma once

// Attitude control with the engines off (Coast and Glide): turns the attitude target into flap
// angles and an RCS torque request. Owner: control.
//
// ARBITRATION (docs/rcs_design.md, section 7). In every cycle exactly one attitude controller is
// active and it alone splits the torque between effectors:
//  - engines off: this class. Flaps first, within their budgets, through its FlapAllocator. The RCS
//    request is what the flaps cannot make (the FlapAllocator residual: all of it below the flap
//    minimum dynamic pressure), only when command.rcsEnabled, plus nothing else. Gimbals: none.
//    During attitude capture (rcsEssential) the residual is taken from the MEASURED flap angles
//    when all are valid, so the RCS also covers the flaps while they travel.
//  - engines on: PoweredAttitudeController (gimbals first, RCS gets the residual, flaps hold the
//    guidance preset).
// The RcsAllocator only realizes the request; the integrator calls it once per cycle.
//
// The flap commands are relative to the belly trim, so the aerodynamic trim itself is not part of
// the torque demand. Away from the belly flop at alpha 90 the trim folds do make a pitch moment
// (about +2.8 MN m at alpha 45 and 2.1 kPa with the flow on the leeward side, as at engine
// cutoff). The controller knows an ESTIMATE of it and of how flap effectiveness varies with the
// angle of attack and reverses on the leeward side, moves the pitch center of the flaps to cancel
// it, and counts the rest as demand.
//
// Roll: while there is air, the roll target is the belly square to the estimated relative wind
// (aerodynamic roll zero, or 180 deg with the flow on the leeward side) instead of the target
// attitude's roll: the flaps cannot hold the belly off the wind (flight10k_plan, finding 1).
// Dynamic pressure for the flap effectiveness: kinematicDynamicPressure (AirData.hpp).

#include "fsw/Hal.hpp"
#include "fsw/ship/AirData.hpp"
#include "fsw/ship/FlapAllocator.hpp"
#include "fsw/ship/ShipConfig.hpp"
#include "fsw/ship/ShipTypes.hpp"

namespace fsw::ship {

class BellyAttitudeController {
public:
    struct Config {
        FlapAllocator::Config flaps;
        double bandwidth = 0.3;   // [rad/s] pitch loop (flaps), 0.3 or less (flight10k_plan), placeholder tuning
        double damping = 0.9;     // [] damping ratio of the attitude loops, placeholder tuning
        double maxRate = 0.15;    // [rad/s] attitude capture rate limit, placeholder tuning
        double dampingPressureFloor = 500.0;  // [Pa] floor on q for the flap rate damping gains
        double integratorGain = 0.25;  // [1/s] pitch trim integrator, placeholder tuning
        double headingBandwidth = 0.3;  // [rad/s] placeholder tuning
        double rollBandwidth = 0.7;     // [rad/s] the roll mode is fast and lightly damped, placeholder tuning
        // Deceleration the approach to the target is planned with, about body x, y, z [rad/s^2].
        Vec3 brakeAccel{0.008, 0.008, 0.05};  // placeholder tuning, below the RCS pure couples
        double learnedTrimLimit = 900.0;  // [m^3] of pitch moment per q the integrator may learn
        double learningError = 30.0 * kDeg;  // [rad] the integrator runs below this pitch error ...
        double learningRate = 0.1;           // [rad/s] ... and below this pitch rate error
        double learningCommandRate = 0.6 * kDeg;  // [rad/s] ... and while the target pitches slower than this
        double feedbackPitchBudget = 10.0 * kDeg;  // [rad] pitch feedback around the pitch center
        double essentialError = 15.0 * kDeg;  // [rad] pitch or roll error that marks the RCS request essential
        double essentialRate = 0.08;          // [rad/s] pitch or roll rate error that does
        // Without full flap authority (thin air: Coast) the RCS is all there is, and smaller pitch
        // or roll errors already make the request essential.
        double essentialNoAirError = 5.0 * kDeg;  // [rad]
        double essentialNoAirRate = 0.02;         // [rad/s]
    };

    struct Input {
        NavState nav;
        GuidanceCommand command;  // attitude and rate feedforward are the target
        MassEstimate mass;
        AirData air;
        FlapFeedbackSample flaps;
        double dt = 0.01;  // [s]
    };

    struct Output {
        bool flapsCommanded = false;
        double flapAngle[kFlapCount] = {};  // [rad]
        bool rcsEnabled = false;
        Vec3 rcsTorqueRequest;  // [N m], feed to RcsAllocator
        bool rcsEssential = false;  // true during attitude capture (large error or rate)
        Vec3 attitudeError;     // body, ShipMath::attitudeError(estimate, target) [rad], z as controlled
        Vec3 torqueDemand;      // wanted of flaps and RCS together, relative to the belly trim [N m]
        Vec3 flapTorque;        // achieved by the flaps (model) [N m]
        bool flapsSaturated = false;
    };

    explicit BellyAttitudeController(const ShipConfig& ship);  // default tuning
    BellyAttitudeController(const ShipConfig& ship, const Config& config);

    Output update(const Input& input);
    void reset();
    // Learned pitch moment per unit q beyond the model, windward sense [m^3] (telemetry, tests).
    double learnedPitchTrim() const { return learnedTrim_; }

private:
    ShipConfig ship_;
    Config config_;
    FlapAllocator flapAllocator_;
    double learnedTrim_ = 0.0;  // [m^3]
};

}  // namespace fsw::ship
