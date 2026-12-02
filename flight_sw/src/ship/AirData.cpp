#include "fsw/ship/AirData.hpp"

namespace fsw::ship {

namespace {

constexpr int kShapePoints = 13;            // 0 to 180 deg in steps of 15 deg
constexpr double kShapeStep = 15.0 * kDeg;  // [rad]
// ESTIMATE: |F_x| / q [m^2] from aero_sweep (see normalForceShape in the header), over 344.4.
constexpr double kShape[kShapePoints] = {0.0,   0.173, 0.425, 0.688, 0.898, 1.009, 1.000,
                                         0.936, 0.760, 0.517, 0.270, 0.082, 0.0};

constexpr double kMinAirspeed = 1.0;  // [m/s] below this the angle of attack is meaningless

}  // namespace

double normalForceShape(double angleOfAttack) {
    const double x = std::clamp(angleOfAttack / kShapeStep, 0.0, static_cast<double>(kShapePoints - 1));
    const int i = std::min(static_cast<int>(x), kShapePoints - 2);
    const double f = x - i;
    return kShape[i] + f * (kShape[i + 1] - kShape[i]);
}

AirDataEstimator::AirDataEstimator(const ShipConfig& ship) : AirDataEstimator(ship, Config{}) {}

AirDataEstimator::AirDataEstimator(const ShipConfig& ship, const Config& config) : ship_(ship), config_(config) {}

AirData AirDataEstimator::update(const NavState& nav, const MassEstimate& mass, bool enginesRunning, double dt) {
    AirData out;
    if (!nav.valid) {
        return out;
    }
    out.airVelocity = nav.velocity - ship_.windForecast.at(nav.position.z);
    const Vec3 body = rotateInverse(nav.attitude, out.airVelocity);
    if (norm(body) >= kMinAirspeed) {
        out.angleOfAttack = std::atan2(std::hypot(body.x, body.y), body.z);
    } else {
        out.angleOfAttack = 0.5 * kPi;
    }

    if (!enginesRunning && mass.mass > 0.0) {
        const double normal = std::hypot(nav.specificForceBody.x, nav.specificForceBody.y);  // [m/s^2]
        const double area =
            ship_.flaps.normalForceArea * std::max(config_.minShape, normalForceShape(out.angleOfAttack));
        const double measured = mass.mass * normal / area;  // [Pa]
        if (!initialized_) {
            dynamicPressure_ = measured;
            initialized_ = true;
        } else {
            const double gain = dt / (config_.filterTime + dt);
            dynamicPressure_ += gain * (measured - dynamicPressure_);
        }
    }
    out.dynamicPressure = std::max(config_.minDynamicPressure, dynamicPressure_);
    out.valid = true;
    return out;
}

void AirDataEstimator::reset() {
    dynamicPressure_ = 0.0;
    initialized_ = false;
}

}  // namespace fsw::ship
