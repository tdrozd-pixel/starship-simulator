#include "fsw/ship/NavComposer.hpp"

#include <algorithm>
#include <cmath>

namespace fsw::ship {

NavComposer::NavComposer(const ShipConfig& ship) : NavComposer(ship, Config{}) {}

NavComposer::NavComposer(const ShipConfig& ship, const Config& config)
    : ship_(ship),
      config_(config),
      targetFrame_(ship.target),
      attitude_(ship, config.attitude),
      horizontal_(config.horizontal),
      vertical_(ship, config.vertical) {
    state_.attitude = attitude_.attitude();
}

void NavComposer::reset(const Quat& attitude, const Vec3& gyroBias) {
    attitude_.reset(attitude, gyroBias);
    horizontal_ = HorizontalEstimator(config_.horizontal);
    vertical_ = VerticalNavFilter(ship_, config_.vertical);
    state_ = NavState{};
    state_.attitude = attitude_.attitude();
    newest_ = 0;
    count_ = 0;
    lastImuStamp_ = -1.0;
    lastGnssStamp_ = -1.0;
    lastAcceptTime_ = -1.0;
    fixType_ = GnssFixType::None;
    specificForceBody_ = {};
    accelWorld_ = {};
    haveAccel_ = false;
    forceUp_ = 0.0;
    forceUpFiltered_ = 0.0;
    calibrationTime_ = config_.attitude.calibrationTime;
    alignedAt_ = -1.0;  // taken from the first IMU sample
    levellingCount_ = 0;
}

const NavState& NavComposer::update(const Input& input) {
    updateImu(input);
    updateGnss(input);
    if (vertical_.initialized()) {
        vertical_.correctRadar(input.altimeter, attitude_.attitude());
    }
    if (input.stationary) {
        horizontal_.zeroVelocityUpdate();
    }
    fillState(input.time);
    return state_;
}

void NavComposer::updateImu(const Input& input) {
    const ImuSample& imu = input.imu;
    if (!imu.valid || imu.stamp <= lastImuStamp_) {
        return;
    }
    const bool first = lastImuStamp_ < 0.0;
    const double dt = first ? 1.0 / ship_.rateHz : imu.stamp - lastImuStamp_;  // [s]
    lastImuStamp_ = imu.stamp;
    if (input.padAlignment) {
        attitude_.calibrate(imu, dt);
        calibrationTime_ += dt;
        alignedAt_ = imu.stamp;
    } else {
        attitude_.propagate(imu.angularRate, dt);
        if (alignedAt_ < 0.0) {
            alignedAt_ = imu.stamp;
        }
    }

    specificForceBody_ = vec3(imu.specificForce);
    const Vec3 forceWorld = rotate(attitude_.attitude(), specificForceBody_);
    forceUp_ = forceWorld.z;
    forceUpFiltered_ =
        first ? forceUp_ : forceUpFiltered_ + dt / (config_.forceUpFilterTime + dt) * (forceUp_ - forceUpFiltered_);

    // The samples are instantaneous values: predict with the mean over the step (trapezoid).
    const Vec3 accel = forceWorld - Vec3{0.0, 0.0, ship_.gravity};
    const Vec3 mean = haveAccel_ ? 0.5 * (accelWorld_ + accel) : accel;
    accelWorld_ = accel;
    haveAccel_ = true;
    if (horizontal_.initialized()) {
        horizontal_.predict(mean.x, mean.y, dt, imu.stamp);
    }
    if (vertical_.initialized()) {
        vertical_.predict(mean.z, dt, imu.stamp);
    }

    newest_ = (newest_ + 1) % kHistory;
    count_ = std::min(count_ + 1, kHistory);
    history_[newest_] = {imu.stamp, attitude_.attitude(), attitude_.bodyRate()};
}

NavComposer::AttitudeRecord NavComposer::recordAt(double time) const {
    for (int k = 0; k < count_; ++k) {
        const AttitudeRecord& before = history_[recordIndex(k)];
        if (before.time > time) {
            continue;
        }
        if (k == 0) {
            return before;
        }
        const AttitudeRecord& after = history_[recordIndex(k - 1)];
        const double span = after.time - before.time;  // [s]
        const double f = span > 0.0 ? (time - before.time) / span : 0.0;
        AttitudeRecord out;
        out.time = time;
        out.attitude = integrateBodyRate(before.attitude, attitudeError(before.attitude, after.attitude), f);
        out.bodyRate = before.bodyRate + f * (after.bodyRate - before.bodyRate);
        return out;
    }
    return history_[recordIndex(count_ - 1)];
}

void NavComposer::updateGnss(const Input& input) {
    const GnssSample& gnss = input.gnss;
    if (count_ == 0 || !gnss.valid || gnss.stamp <= lastGnssStamp_ || gnss.fixType == GnssFixType::None) {
        return;
    }
    lastGnssStamp_ = gnss.stamp;

    // Receivers report the time of validity; use it unless it is missing or in the future.
    const bool haveFixTime =
        gnss.fixTime >= 0.0 && gnss.fixTime <= gnss.stamp + 1.0e-9 && gnss.fixTime <= input.time + 1.0e-9;
    const double fixTime = haveFixTime ? gnss.fixTime : gnss.stamp - ship_.sensors.gnssLatency;  // [s]

    double antennaEnu[3];
    targetFrame_.toEnu({gnss.latitude, gnss.longitude, gnss.height}, antennaEnu);

    // Lever arm from the IMU to the antenna, with the attitude and rate of the time of validity.
    const AttitudeRecord at = recordAt(fixTime);
    const Vec3 lever = ship_.sensors.gnssAntenna - ship_.sensors.imuPosition;  // body [m]
    Vec3 position = vec3(antennaEnu) - rotate(at.attitude, lever);
    const Vec3 velocity = vec3(gnss.velocityEnu) - rotate(at.attitude, cross(at.bodyRate, lever));

    const double leverLength = norm(lever);
    const double gyroTerm = config_.gyroSampleNoiseSigma * leverLength;                  // [m/s]
    const double attitudeTerm = config_.leverAttitudeSigma * norm(at.bodyRate) * leverLength;  // [m/s]
    const double velocitySigma = std::sqrt(ship_.sensors.gnssVelocitySigma * ship_.sensors.gnssVelocitySigma +
                                           gyroTerm * gyroTerm + attitudeTerm * attitudeTerm);
    const double horizontalSigma = std::max(config_.minHorizontalGnssSigma, gnss.horizontalSigma);

    const double now = lastImuStamp_;  // [s] time of the newest filter state
    if (!horizontal_.initialized()) {
        // A starting filter labels this fix as the state now: move it there first.
        position = position + std::max(0.0, now - fixTime) * velocity;
    }
    const HorizontalEstimator::DelayedResult result = horizontal_.correctDelayed(
        now, fixTime, position.x, position.y, horizontalSigma, velocity.x, velocity.y, velocitySigma);
    vertical_.correctGnss(now, fixTime, position.z, gnss.verticalSigma, velocity.z, velocitySigma);

    if (result == HorizontalEstimator::DelayedResult::Applied ||
        result == HorizontalEstimator::DelayedResult::Initialized) {
        lastAcceptTime_ = input.time;
        fixType_ = gnss.fixType;
    }
    if (result == HorizontalEstimator::DelayedResult::Applied) {
        level(input);
    }
}

void NavComposer::level(const Input& input) {
    const bool allowed = input.levellingAllowed && !input.padAlignment && !input.stationary &&
                         forceUp_ >= config_.attitude.minSpecificForceUp;
    const AttitudeAiding::Levelling levelling = attitude_.level(
        horizontal_.accelBiasEast(), horizontal_.accelBiasNorth(), forceUpFiltered_, allowed);
    if (!levelling.applied) {
        return;
    }
    // Everything already rotated with the old attitude gets the same correction.
    for (AttitudeRecord& record : history_) {
        record.attitude = normalized(levelling.correction * record.attitude);
    }
    const Vec3 gravity{0.0, 0.0, ship_.gravity};
    accelWorld_ = rotate(levelling.correction, accelWorld_ + gravity) - gravity;
    horizontal_.removeBias(levelling.removedBiasEast, levelling.removedBiasNorth);
    ++levellingCount_;
}

double NavComposer::headingSigma() const {
    if (!attitude_.calibrated()) {
        return kPi;
    }
    const double elapsed = alignedAt_ < 0.0 ? 0.0 : std::max(0.0, lastImuStamp_ - alignedAt_);  // [s]
    const double calibration = std::max(calibrationTime_, 1.0 / ship_.rateHz);                  // [s]
    // Angle random walk of the sampled gyro [rad/sqrt(s)] and its bias random walk.
    const double n2 = config_.gyroSampleNoiseSigma * config_.gyroSampleNoiseSigma / ship_.rateHz;
    const double k2 = config_.gyroBiasRandomWalk * config_.gyroBiasRandomWalk;
    const double biasVariance = n2 / calibration + k2 * calibration / 3.0;  // [(rad/s)^2] left by calibration
    const double variance = config_.initialHeadingSigma * config_.initialHeadingSigma +
                            biasVariance * elapsed * elapsed + n2 * elapsed +
                            k2 * elapsed * elapsed * elapsed / 3.0;
    return std::sqrt(variance);
}

void NavComposer::fillState(double time) {
    state_.time = time;
    state_.attitude = attitude_.attitude();
    state_.bodyRate = attitude_.bodyRate();
    state_.specificForceBody = specificForceBody_;
    const bool haveFilters = horizontal_.initialized() && vertical_.initialized();
    if (haveFilters) {
        state_.position = {horizontal_.east(), horizontal_.north(), vertical_.height()};
        state_.velocity = {horizontal_.velocityEast(), horizontal_.velocityNorth(), vertical_.velocity()};
        state_.positionSigma = {horizontal_.positionSigma(0), horizontal_.positionSigma(1), vertical_.heightSigma()};
        state_.velocitySigma = {horizontal_.velocitySigma(0), horizontal_.velocitySigma(1),
                                vertical_.velocitySigma()};
        state_.baseAltitude = state_.position.z - rotate(state_.attitude, ship_.sensors.imuPosition).z;
    }
    state_.valid = haveFilters && attitude_.calibrated() && time - lastImuStamp_ <= config_.maxImuAge;
    state_.gnssFix = fixType_;
    state_.gnssAge = lastAcceptTime_ < 0.0 ? -1.0 : time - lastAcceptTime_;
    state_.radarUsed = vertical_.radarUsed();
}

}  // namespace fsw::ship
