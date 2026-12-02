#pragma once

// Attitude estimate of the 10 km flight (flight10k_plan section 3): gyro integration, a gyro bias
// calibration on the pad, and GNSS levelling from the horizontal filter's apparent acceleration
// bias. Heading stays gyro-only (watch the 3 sigma 1.5 deg limit). Owner: navigation.

#include "fsw/Hal.hpp"
#include "fsw/ship/ShipConfig.hpp"
#include "fsw/ship/ShipTypes.hpp"

namespace fsw::ship {

class AttitudeAiding {
public:
    struct Config {
        double calibrationTime = 20.0;     // [s] of stationary samples before calibrated()
        double initialHeading = 0.0;       // [rad] heading on the pad (ShipMath convention), mission data
        double minSpecificForceUp = 0.5 * 9.80665;  // [m/s^2] no levelling below this world-up specific force
        double maxRate = 0.1;              // [rad/s] no levelling above this body rate
        double maxCorrection = 0.01;       // [rad] per levelling update
        // Calls that must pass every gate, in a row, before a correction is applied. After a coast or
        // a flip the horizontal filter's bias state is stale and needs time to settle (2 s at the
        // 10 Hz fix rate).
        int settleUpdates = 20;
        // A calibration sample counts as stationary below these. Before calibrated(), a moving sample
        // restarts the average; afterwards it is ignored.
        double maxStationaryRate = 0.03;        // [rad/s]
        double maxStationaryForceError = 0.5;   // [m/s^2] of |specific force| from gravity
    };

    // Result of one levelling update.
    struct Levelling {
        bool applied = false;
        Quat correction;  // world-frame rotation applied: attitude = correction * attitude. The caller
                          // applies it to any stored attitude history too.
        // Apparent acceleration explained by the correction [m/s^2]: pass to HorizontalEstimator::removeBias.
        double removedBiasEast = 0.0;
        double removedBiasNorth = 0.0;
    };

    explicit AttitudeAiding(const ShipConfig& ship);  // default tuning
    AttitudeAiding(const ShipConfig& ship, const Config& config);

    // A stationary sample on the pad (one call per new IMU sample): levels the attitude from the
    // specific force at the configured heading and averages the gyro bias. Earth rotation is not
    // modeled: on real hardware it would be absorbed into the bias.
    void calibrate(const ImuSample& imu, double dt);
    bool calibrated() const { return calibrated_; }
    // Integrates the bias-corrected gyro rate over dt [s] (trapezoidal: the mean of the previous and
    // this sample, which are point samples).
    void propagate(const double angularRate[3], double dt);
    // GNSS levelling. A small world-frame attitude error phi makes the rotated IMU report the extra
    // horizontal acceleration f_up * (phi_y, -phi_x), where f_up is the world-up specific force (not g:
    // it varies in flight). Disabled (applied false) when !allowed (the caller passes false in the
    // flip), f_up < minSpecificForceUp or |bodyRate()| > maxRate, and for the first settleUpdates - 1
    // calls after any of those.
    Levelling level(double biasEast, double biasNorth, double specificForceUp, bool allowed);
    void reset(const Quat& attitude, const Vec3& gyroBias);  // test and scenario setup

    const Quat& attitude() const { return attitude_; }
    const Vec3& bodyRate() const { return bodyRate_; }  // latest, bias removed [rad/s]
    const Vec3& gyroBias() const { return gyroBias_; }  // [rad/s]

private:
    ShipConfig ship_;
    Config config_;
    Quat attitude_;
    Vec3 bodyRate_;
    Vec3 gyroBias_;
    bool calibrated_ = false;
    double calibrationElapsed_ = 0.0;  // [s]
    Vec3 rateSum_;
    Vec3 forceSum_;  // [m/s^2] body specific force, summed over the calibration samples
    int rateCount_ = 0;
    bool havePreviousRate_ = false;
    int goodUpdates_ = 0;  // levelling calls in a row that passed the gates
};

}  // namespace fsw::ship
