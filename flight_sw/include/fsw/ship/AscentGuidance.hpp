#pragma once

// Ascent to the 10 km apogee and the pitchover to MECO (flight10k_plan section 3). Owner: guidance.
//  Climb: three engines, climb rate min(climbCap, sqrt(1.6 g (apogee - h)), ramp), steer toward the
//    MECO point with tiltLimit; drop to the pair {1, 2} after engineDownDelay at the throttle floor
//    and never relight.
//  Pitchover: pitch the nose east (heading 0) at pitchoverRate on the gimbals toward mecoBeta.
//  Meco: engine mask empty from the cycle MECO is declared (predicted ballistic apogee reaches the
//    target). RCS stays enabled: attitude capture belongs to Coast (GlideGuidance and
//    BellyAttitudeController).

#include "fsw/Hal.hpp"
#include "fsw/ship/ShipConfig.hpp"
#include "fsw/ship/ShipTypes.hpp"

namespace fsw::ship {

class AscentGuidance {
public:
    enum class Phase : int { Climb = 0, Pitchover = 1, Meco = 2 };

    struct Config {
        double climbCap = 100.0;           // [m/s]
        double climbRampAccel = 9.80665;   // [m/s^2] of the climb rate setpoint
        double thrustToWeight = 2.0;       // [] at liftoff
        double tiltLimit = 8.0 * kDeg;     // [rad] during Climb
        double mecoEast = -1100.0;         // [m] horizontal MECO and apogee aim, target frame
        double mecoNorth = 0.0;            // [m]
        double pitchoverRate = 0.07;       // [rad/s]
        double mecoBeta = 45.0 * kDeg;     // [rad] nose from vertical toward east at MECO
        double engineDownDelay = 0.5;      // [s] at the throttle floor before 3 to 2 engines
        double climbRateGain = 1.0;        // [1/s] climb rate loop, placeholder tuning
        double steerPositionGain = 0.01;   // [1/s^2] toward the aim point, placeholder tuning
        double steerVelocityGain = 0.18;   // [1/s] placeholder tuning
        double steerTiltRate = 2.0 * kDeg;  // [rad/s] slew of the commanded tilt, placeholder tuning
        double liftoffHeight = 2.0;        // [m] upright (no steering) until the base is this high above its start
        double pitchoverThrustFactor = 1.05;  // [] of the throttle floor thrust during the pitchover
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
        Phase phase = Phase::Climb;
        double predictedApogee = 0.0;  // [m] base altitude, ballistic with no drag
        double climbRateSetpoint = 0.0;  // [m/s]
    };

    explicit AscentGuidance(const ShipConfig& ship);  // default tuning
    AscentGuidance(const ShipConfig& ship, const Config& config);

    // Call every cycle from liftoff (Ignition included: the engines light from this command).
    Output update(const Input& input);
    void reset();

private:
    // Ballistic prediction of the pitchover from the present state, held at mecoBeta until it ends.
    struct PitchoverPrediction {
        double apogeeAtBeta = 0.0;  // [m] ballistic apogee at the moment the pitchover reaches mecoBeta
        double apogeeDrift = 0.0;   // [m] eastward travel from now to the apogee, from zero east speed
    };
    PitchoverPrediction predictPitchover(double height, double climbRate, double mass, double thrust,
                                         double beta) const;

    ShipConfig ship_;
    Config config_;
    Phase phase_ = Phase::Climb;
    EngineMask mask_ = kAllSeaLevelEngines;
    double floorTimer_ = 0.0;     // [s]
    double rateSetpoint_ = 0.0;   // [m/s]
    double betaTarget_ = 0.0;     // [rad]
    double tiltEast_ = 0.0;       // [] commanded lean of the thrust axis, tangent toward east
    double tiltNorth_ = 0.0;      // [] toward north
    double startHeight_ = 0.0;    // [m] base altitude of the first cycle
    bool started_ = false;
    bool lifted_ = false;
};

}  // namespace fsw::ship
