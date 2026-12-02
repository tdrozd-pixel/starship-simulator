#include "fsw/ship/AttitudeAiding.hpp"

#include <algorithm>
#include <cmath>

namespace fsw::ship {

AttitudeAiding::AttitudeAiding(const ShipConfig& ship) : AttitudeAiding(ship, Config{}) {}

AttitudeAiding::AttitudeAiding(const ShipConfig& ship, const Config& config) : ship_(ship), config_(config) {
    attitude_ = fromAxisAngle({0.0, 0.0, 1.0}, config_.initialHeading);
}

void AttitudeAiding::calibrate(const ImuSample& imu, double dt) {
    if (!imu.valid || dt <= 0.0) {
        return;
    }
    const Vec3 rate = vec3(imu.angularRate);
    const Vec3 force = vec3(imu.specificForce);
    const bool stationary = norm(rate - gyroBias_) <= config_.maxStationaryRate &&
                            std::abs(norm(force) - ship_.gravity) <= config_.maxStationaryForceError;
    if (!stationary) {
        if (!calibrated_) {
            calibrationElapsed_ = 0.0;
            rateSum_ = {};
            forceSum_ = {};
            rateCount_ = 0;
        }
        return;
    }
    rateSum_ = rateSum_ + rate;
    forceSum_ = forceSum_ + force;
    ++rateCount_;
    calibrationElapsed_ += dt;
    gyroBias_ = (1.0 / rateCount_) * rateSum_;
    bodyRate_ = rate - gyroBias_;
    havePreviousRate_ = true;
    if (calibrationElapsed_ >= config_.calibrationTime - 1e-6) {
        calibrated_ = true;
    }

    // Level: start from upright at the mission heading, then take the smallest world rotation that
    // brings the averaged specific force to world up.
    const Quat heading = fromAxisAngle({0.0, 0.0, 1.0}, config_.initialHeading);
    const Vec3 up = rotate(heading, (1.0 / norm(forceSum_)) * forceSum_);
    const Vec3 axis = cross(up, {0.0, 0.0, 1.0});
    const double sine = norm(axis);
    if (sine > 1e-12) {
        attitude_ = normalized(fromAxisAngle((1.0 / sine) * axis, std::atan2(sine, up.z)) * heading);
    } else {
        attitude_ = up.z >= 0.0 ? heading : fromAxisAngle({1.0, 0.0, 0.0}, kPi) * heading;
    }
}

void AttitudeAiding::propagate(const double angularRate[3], double dt) {
    const Vec3 rate = Vec3{angularRate[0], angularRate[1], angularRate[2]} - gyroBias_;
    const Vec3 mean = havePreviousRate_ ? 0.5 * (bodyRate_ + rate) : rate;
    attitude_ = integrateBodyRate(attitude_, mean, dt);
    bodyRate_ = rate;
    havePreviousRate_ = true;
}

AttitudeAiding::Levelling AttitudeAiding::level(double biasEast, double biasNorth, double specificForceUp,
                                                bool allowed) {
    Levelling result;
    if (!allowed || specificForceUp < config_.minSpecificForceUp || specificForceUp <= 0.0 ||
        norm(bodyRate_) > config_.maxRate) {
        goodUpdates_ = 0;
        return result;
    }
    if (goodUpdates_ < config_.settleUpdates) {
        ++goodUpdates_;
        if (goodUpdates_ < config_.settleUpdates) {
            return result;
        }
    }
    // An estimate rotated from the truth by the small world-frame angle phi sees the extra apparent
    // acceleration phi x f, which is f_up (phi_y, -phi_x) horizontally. Rotate back by phi.
    const double phiX = std::clamp(-biasNorth / specificForceUp, -config_.maxCorrection, config_.maxCorrection);
    const double phiY = std::clamp(biasEast / specificForceUp, -config_.maxCorrection, config_.maxCorrection);
    result.correction = normalized({1.0, -0.5 * phiX, -0.5 * phiY, 0.0});
    attitude_ = normalized(result.correction * attitude_);
    result.removedBiasEast = phiY * specificForceUp;
    result.removedBiasNorth = -phiX * specificForceUp;
    result.applied = true;
    return result;
}

void AttitudeAiding::reset(const Quat& attitude, const Vec3& gyroBias) {
    attitude_ = normalized(attitude);
    gyroBias_ = gyroBias;
    bodyRate_ = {};
    calibrated_ = true;
    calibrationElapsed_ = 0.0;
    rateSum_ = {};
    forceSum_ = {};
    rateCount_ = 0;
    havePreviousRate_ = false;
    goodUpdates_ = 0;
}

}  // namespace fsw::ship
