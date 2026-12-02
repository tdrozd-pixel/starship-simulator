#pragma once

// Coast and belly-flop glide guidance (flight10k_plan section 3): hold the belly attitude after
// MECO, then steer heading and nose angle toward the predicted flip point, inside the angle of
// attack limit. Owner: control.
//
// Targets: heading in the ShipMath convention (0 = nose east), theta = nose below the horizon
// [rad], so the attitude target is attitudeFromHeadingBetaRoll(heading, pi/2 + theta, 0). A
// positive theta accelerates the Ship toward its heading (a_h about g tan(theta) at terminal
// speed). The aim: the IMU point should reach flip.ignitionAltitude at the horizontal point
// seat - (flip.displacementEast, flip.displacementNorth).
//
// Steering: the fall to the ignition altitude is predicted with a small point mass model (belly
// drag at the standard density, forecast wind, theta zero: the speed along the axis is kept and
// the speed across it dies out). The horizontal acceleration that removes the predicted miss,
// 3 miss / tgo^2, gives heading and theta: a = (normal specific force) sin(theta) along the
// heading. Forward or backward along baseHeading is chosen with hysteresis.
//
// Angle of attack limit: alpha (about pi/2 - theta - atan(v_along / sink)) is kept within
// [alphaMin, alphaMax], estimated from AirData and the forecast wind. When a theta would take
// alpha out, the limit wins and theta is reduced or reversed. Never turn around: the heading stays
// within headingLimit of baseHeading. Both must settle before the flip trigger. Before capture
// (Coast) the target is the belly attitude along baseHeading and the limit is not applied.
//
// Units: distances along the ground in the target frame, heights are NavState::baseAltitude.

#include "fsw/ship/ShipConfig.hpp"
#include "fsw/ship/ShipTypes.hpp"

namespace fsw::ship {

class GlideGuidance {
public:
    struct Config {
        double baseHeading = 0.0;            // [rad] nose east
        double headingLimit = 35.0 * kDeg;   // [rad] either side of baseHeading
        double headingRateLimit = 3.0 * kDeg;  // [rad/s] target slew, placeholder tuning
        double alphaMin = 70.0 * kDeg;       // [rad]
        double alphaMax = 105.0 * kDeg;      // [rad]
        double thetaMax = 10.0 * kDeg;       // [rad] largest pulse either way, placeholder tuning
        double thetaRateLimit = 2.0 * kDeg;  // [rad/s] target slew, placeholder tuning
        double captureDynamicPressure = 2000.0;  // [Pa] Coast ends above this ...
        double captureError = 20.0 * kDeg;       // [rad] ... with the attitude error below this
        double settleHeightAboveIgnition = 300.0;  // [m] steering is frozen toward neutral below this
        double alphaMargin = 2.0 * kDeg;      // [rad] kept inside the limits for attitude error
        double thetaHardLimit = 25.0 * kDeg;  // [rad] the alpha limit never asks for more than this
        double steeringGain = 3.0;            // [] times miss / tgo^2, placeholder tuning
        double minTimeToGo = 8.0;             // [s] floor in the steering law
        double accelScale = 0.4;              // [m/s^2] smooths heading near zero demand
        double accelDeadband = 0.03;          // [m/s^2] smaller demands are dropped
        double minNormalAccel = 3.0;          // [m/s^2] floor on the normal specific force in theta
        // [s] first-order smoothing of the steering targets before the slew limit: the prediction
        // depends on the commanded heading, and near zero miss an unsmoothed target chatters.
        double targetFilterTime = 4.0;
        // The tilt is given up (toward theta zero, where every vehicle has the most pitch trim) while
        // the attitude does not follow: flight software does not know how much trim this vehicle has.
        double backoffError = 9.0 * kDeg;  // [rad] pitch attitude error that gives the tilt up
        double backoffTime = 2.0;          // [s] to give all of it up
        double recoveryTime = 30.0;        // [s] to get all of it back
        double backoffSlew = 4.0 * kDeg;   // [rad/s] theta slew while giving up
        double predictionStep = 0.5;          // [s]
        double alphaMinSink = 20.0;           // [m/s] below this sink rate the alpha limit is not applied
    };

    struct Input {
        NavState nav;
        MassEstimate mass;
        AirData air;
        FlipPrediction flip;
        Vec3 attitudeError;  // from the previous cycle's controller [rad]
        double dt = 0.01;    // [s]
    };

    struct Status {
        bool captured = false;  // the Coast exit condition has been met (latched), while descending
        bool alphaLimited = false;
        double tiltAuthority = 1.0;  // [] 1: full steering tilt, 0: given up for attitude control
        double heading = 0.0;   // [rad] commanded
        double theta = 0.0;     // [rad] commanded, nose below the horizon
        double alphaPredicted = 0.0;  // [rad] of the commanded attitude in the present relative wind
        double aimEast = 0.0;   // [m] wanted horizontal position at the ignition altitude
        double aimNorth = 0.0;  // [m]
        double missEast = 0.0;  // [m] predicted position minus aim at the ignition altitude
        double missNorth = 0.0;  // [m]
    };

    struct Output {
        GuidanceCommand command;  // rcsEnabled true; engine mask empty
        Status status;
    };

    explicit GlideGuidance(const ShipConfig& ship);  // default tuning
    GlideGuidance(const ShipConfig& ship, const Config& config);

    Output update(const Input& input);
    void reset();

private:
    // Predicted horizontal position at `altitude` and the time to get there, flying theta zero
    // with the given heading.
    void predict(const NavState& nav, double mass, double altitude, double heading, Vec3& position,
                 double& timeToGo) const;

    ShipConfig ship_;
    Config config_;
    double heading_ = 0.0;  // [rad]
    double theta_ = 0.0;    // [rad]
    double headingSmooth_ = 0.0;  // [rad] smoothed steering targets
    double thetaSmooth_ = 0.0;    // [rad]
    double tiltAuthority_ = 1.0;  // []
    double direction_ = 1.0;  // +1 accelerating along baseHeading, -1 against it
    bool captured_ = false;
};

}  // namespace fsw::ship
