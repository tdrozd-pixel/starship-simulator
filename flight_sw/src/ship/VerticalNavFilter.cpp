#include "fsw/ship/VerticalNavFilter.hpp"

#include <algorithm>
#include <cmath>

namespace fsw::ship {

VerticalNavFilter::VerticalNavFilter(const ShipConfig& ship) : VerticalNavFilter(ship, Config{}) {}

VerticalNavFilter::VerticalNavFilter(const ShipConfig& ship, const Config& config)
    : ship_(ship), config_(config), filter_(config.filter) {}

void VerticalNavFilter::initialize(double height, double sigma, double time) {
    // The filter's east axis is "up"; the north axis is fed zeros throughout.
    filter_.initialize(height, 0.0, sigma, time);
    filter_.zeroVelocityUpdate();
    for (RadarRecord& record : radar_) {
        record = RadarRecord{};
    }
    radarNext_ = 0;
    lastRadarStamp_ = -1.0;
    radarUsed_ = false;
    radarRejects_ = 0;
}

void VerticalNavFilter::predict(double accelUp, double dt, double time) { filter_.predict(accelUp, 0.0, dt, time); }

HorizontalEstimator::DelayedResult VerticalNavFilter::correctGnss(double now, double measurementTime,
                                                                  double imuHeight, double heightSigma,
                                                                  double velocityUp, double velocitySigma) {
    const HorizontalEstimator::DelayedResult result =
        filter_.correctDelayed(now, measurementTime, imuHeight, 0.0, std::max(config_.minGnssSigma, heightSigma),
                               velocityUp, 0.0, velocitySigma);
    if (result != HorizontalEstimator::DelayedResult::Applied) {
        return result;
    }
    // The replay rebuilt every state after the one nearest the fix time without the radar updates
    // made there. Apply those again, oldest first, each moved to the newest state.
    const double newest = filter_.time();
    // The state nearest the fix (the earlier one in a tie) and all before it kept their updates.
    const double keptBefore = measurementTime + 0.5 / ship_.rateHz - 1.0e-6;  // [s]
    for (int k = 0; k < kRadarRecords; ++k) {
        RadarRecord& record = radar_[(radarNext_ + k) % kRadarRecords];
        if (record.time < 0.0 || record.time < keptBefore) {
            continue;
        }
        record.height += filter_.velocityEast() * (newest - record.time);
        record.time = newest;
        filter_.correctPosition(record.height, 0.0, record.sigma);
    }
    return result;
}

bool VerticalNavFilter::correctRadar(const AltimeterSample& sample, const Quat& attitude) {
    if (!initialized()) {
        radarUsed_ = false;
        return false;
    }
    const double age = filter_.time() - sample.stamp;  // [s]
    if (sample.stamp <= lastRadarStamp_) {
        if (age > config_.radarMaxAge) {
            radarUsed_ = false;  // the altimeter stopped publishing
        }
        return false;  // already seen
    }
    lastRadarStamp_ = sample.stamp;
    radarUsed_ = false;
    // Noise can take the range slightly below zero on the ground; rejecting only those samples would
    // bias the height upward.
    if (!sample.valid || sample.range < -config_.radarSigma * config_.radarGateSigma || age > config_.radarMaxAge) {
        return false;
    }
    const double tilt = tiltAngle(attitude);  // [rad]
    if (tilt > config_.radarMaxTilt) {
        return false;
    }
    const double baseHeight = sample.range * std::cos(tilt);  // [m] flat ground at the target height
    if (baseHeight > config_.radarMaxBaseAltitude) {
        return false;
    }
    const double imuHeight = baseHeight + rotate(attitude, ship_.sensors.imuPosition).z +
                             velocity() * std::max(0.0, age);  // [m] at the newest state
    const double tiltError = std::abs(sample.range) * std::sin(tilt) * config_.radarTiltSigma;  // [m]
    const double sigma = std::hypot(config_.radarSigma, tiltError);
    const double innovation = imuHeight - height();
    const double variance = heightSigma() * heightSigma() + sigma * sigma;  // [m^2] of the innovation
    if (innovation * innovation > config_.radarGateSigma * config_.radarGateSigma * variance) {
        ++radarRejects_;
        return false;
    }
    filter_.correctPosition(imuHeight, 0.0, sigma);
    radar_[radarNext_] = {filter_.time(), imuHeight, sigma};
    radarNext_ = (radarNext_ + 1) % kRadarRecords;
    radarUsed_ = true;
    return true;
}

}  // namespace fsw::ship
