#pragma once

// Vertical navigation of the IMU point for the 10 km flight (flight10k_plan section 3): GNSS height
// and vertical velocity with delayed-measurement fusion (a HorizontalEstimator instance whose east
// axis is "up"; its north axis is fed zeros and unused), IMU prediction, and the radar altimeter
// blended only low and near upright, with innovation gating. Owner: navigation.
//
// Heights are in the target frame (up, origin at the target ground plane) and are of the IMU point.

#include "fsw/HorizontalEstimator.hpp"
#include "fsw/ship/ShipConfig.hpp"
#include "fsw/ship/ShipTypes.hpp"

namespace fsw::ship {

class VerticalNavFilter {
public:
    struct Config {
        // accelNoiseSigma, biasRandomWalk, initial velocity and bias sigmas. The initial velocity
        // sigma is wide so that a filter started in flight takes the first measured velocity.
        HorizontalEstimator::Config filter{0.05, 0.003, 100.0, 0.1};
        double radarMaxBaseAltitude = 300.0;  // [m] blend the radar only below this base altitude
        double radarMaxTilt = 20.0 * kDeg;    // [rad]
        double radarSigma = 0.2;              // [m] assumed radar height noise
        double radarGateSigma = 5.0;          // innovations beyond this many sigmas are rejected
        double minGnssSigma = 0.02;           // [m] floor on the receiver's vertical sigma
        double radarTiltSigma = 0.01;         // [rad] attitude error assumed in range * cos(tilt)
        double radarMaxAge = 0.1;             // [s] older samples are ignored
    };

    explicit VerticalNavFilter(const ShipConfig& ship);  // default tuning
    VerticalNavFilter(const ShipConfig& ship, const Config& config);

    // Starts at rest at `height` [m] (IMU point), 1 sigma `sigma` [m], valid at `time` [s].
    void initialize(double height, double sigma, double time);
    bool initialized() const { return filter_.initialized(); }

    // accelUp: world-up acceleration of the IMU point, (R * specificForce).z - gravity [m/s^2].
    void predict(double accelUp, double dt, double time);
    // GNSS height and vertical velocity ALREADY reduced from the antenna to the IMU point (lever arm
    // at the time of validity, applied by the caller), valid at measurementTime and received at now.
    HorizontalEstimator::DelayedResult correctGnss(double now, double measurementTime, double imuHeight,
                                                   double heightSigma, double velocityUp, double velocitySigma);
    // Radar slant range along body -z from the base [m]. The filter converts it to the IMU height with
    // `attitude` and sensors.imuPosition and applies it only inside the altitude, tilt and innovation
    // gates. Returns whether it was applied. Each sample (by stamp) is used once; a sample older than
    // the newest state is moved to it with the estimated velocity. Radar updates that a later delayed
    // GNSS replay would discard are applied again, so they are never lost.
    bool correctRadar(const AltimeterSample& sample, const Quat& attitude);

    double height() const { return filter_.east(); }  // IMU point [m]
    double velocity() const { return filter_.velocityEast(); }  // [m/s], positive up
    double accelBias() const { return filter_.accelBiasEast(); }  // apparent (measured minus true) [m/s^2]
    double heightSigma() const { return initialized() ? filter_.positionSigma(0) : 0.0; }  // [m]
    double velocitySigma() const { return initialized() ? filter_.velocitySigma(0) : 0.0; }  // [m/s]
    bool radarUsed() const { return radarUsed_; }  // the latest radar sample was applied
    int radarRejects() const { return radarRejects_; }  // rejected by the innovation gate

private:
    ShipConfig ship_;
    Config config_;
    HorizontalEstimator filter_;
    bool radarUsed_ = false;
    int radarRejects_ = 0;

    // Recent applied radar measurements: HorizontalEstimator::correctDelayed() recomputes its history
    // from the fix time and so drops immediate corrections made after it.
    struct RadarRecord {
        double time = -1.0;    // [s] filter time of the state it was applied to, negative: unused
        double height = 0.0;   // [m] IMU height measured at that time
        double sigma = 0.0;    // [m]
    };
    static constexpr int kRadarRecords = 16;
    RadarRecord radar_[kRadarRecords];
    int radarNext_ = 0;
    double lastRadarStamp_ = -1.0;  // [s]
};

}  // namespace fsw::ship
