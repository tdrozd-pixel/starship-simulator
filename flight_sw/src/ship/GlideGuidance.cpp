#include "fsw/ship/GlideGuidance.hpp"

#include "fsw/ship/AirData.hpp"

namespace fsw::ship {

namespace {

constexpr int kMaxPredictionSteps = 300;
// Drag along the axis relative to the belly: axial coefficient 0.8 on the 63.6 m^2 base over the
// 345 m^2 belly normal force area (estimate).
constexpr double kAxialDragRatio = 0.15;

}  // namespace

GlideGuidance::GlideGuidance(const ShipConfig& ship) : GlideGuidance(ship, Config{}) {}

GlideGuidance::GlideGuidance(const ShipConfig& ship, const Config& config)
    : ship_(ship), config_(config), heading_(config.baseHeading), headingSmooth_(config.baseHeading) {}

void GlideGuidance::predict(const NavState& nav, double mass, double altitude, double heading, Vec3& position,
                            double& timeToGo) const {
    const double ex = std::cos(heading);
    const double ey = std::sin(heading);
    double east = nav.position.x;
    double north = nav.position.y;
    double height = nav.baseAltitude;
    Vec3 v = nav.velocity;
    double time = 0.0;
    const double dt = config_.predictionStep;
    for (int i = 0; i < kMaxPredictionSteps && height > altitude; ++i) {
        const Vec3 wind = ship_.windForecast.at(height);
        const double relEast = v.x - wind.x;
        const double relNorth = v.y - wind.y;
        const double along = relEast * ex + relNorth * ey;
        const double acrossEast = relEast - along * ex;
        const double acrossNorth = relNorth - along * ey;
        const double speed = std::sqrt(relEast * relEast + relNorth * relNorth + v.z * v.z);
        // Belly drag per mass and speed^2 [1/m]: g / terminal speed^2.
        const double drag = 0.5 * standardDensity(height) * ship_.flaps.normalForceArea / mass;
        // Implicit in the drag, so a long step cannot overshoot.
        const double keep = 1.0 / (1.0 + drag * speed * dt);
        const double newAlong = along / (1.0 + kAxialDragRatio * drag * std::abs(along) * dt);
        const Vec3 next{wind.x + newAlong * ex + acrossEast * keep, wind.y + newAlong * ey + acrossNorth * keep,
                        (v.z - ship_.gravity * dt) * keep};
        const double nextHeight = height + 0.5 * (v.z + next.z) * dt;
        double fraction = 1.0;
        if (nextHeight <= altitude && height > nextHeight) {
            fraction = (height - altitude) / (height - nextHeight);
        }
        east += 0.5 * (v.x + next.x) * dt * fraction;
        north += 0.5 * (v.y + next.y) * dt * fraction;
        height = nextHeight;
        time += dt * fraction;
        v = next;
    }
    position = {east, north, altitude};
    timeToGo = time;
}

GlideGuidance::Output GlideGuidance::update(const Input& input) {
    Output out;
    const NavState& nav = input.nav;
    if (!nav.valid) {
        return out;
    }
    const Vec3 airVelocity = input.air.valid ? input.air.airVelocity
                                             : nav.velocity - ship_.windForecast.at(nav.position.z);
    const double sink = -airVelocity.z;
    if (!captured_ && input.air.valid && nav.velocity.z < 0.0 &&
        input.air.dynamicPressure > config_.captureDynamicPressure &&
        norm(input.attitudeError) < config_.captureError) {
        captured_ = true;
    }

    double headingTarget = config_.baseHeading;
    double thetaTarget = 0.0;
    if (captured_ && input.flip.valid) {
        out.status.aimEast = ship_.seat[0] - input.flip.displacementEast;
        out.status.aimNorth = ship_.seat[1] - input.flip.displacementNorth;
        Vec3 predicted;
        double timeToGo = 0.0;
        predict(nav, input.mass.mass, input.flip.ignitionAltitude, heading_, predicted, timeToGo);
        out.status.missEast = predicted.x - out.status.aimEast;
        out.status.missNorth = predicted.y - out.status.aimNorth;

        if (nav.baseAltitude > input.flip.ignitionAltitude + config_.settleHeightAboveIgnition) {
            const double time = std::max(timeToGo, config_.minTimeToGo);
            const double gain = -config_.steeringGain / (time * time);
            const double east = gain * out.status.missEast;  // wanted acceleration [m/s^2]
            const double north = gain * out.status.missNorth;
            const double cosBase = std::cos(config_.baseHeading);
            const double sinBase = std::sin(config_.baseHeading);
            const double forward = east * cosBase + north * sinBase;
            const double left = -east * sinBase + north * cosBase;
            if (forward > config_.accelScale) {
                direction_ = 1.0;
            } else if (forward < -config_.accelScale) {
                direction_ = -1.0;
            }
            double offset = 0.0;
            if (std::hypot(forward, left) > config_.accelDeadband) {
                offset = std::clamp(std::atan2(direction_ * left, std::max(std::abs(forward), config_.accelScale)),
                                    -config_.headingLimit, config_.headingLimit);
                headingTarget = config_.baseHeading + offset;
                const double along = forward * std::cos(offset) + left * std::sin(offset);
                const double normal = std::max(config_.minNormalAccel, std::hypot(nav.specificForceBody.x,
                                                                                  nav.specificForceBody.y));
                thetaTarget = std::clamp(std::asin(std::clamp(along / normal, -1.0, 1.0)), -config_.thetaMax,
                                         config_.thetaMax);
            }
        } else {
            headingTarget = heading_;  // hold it, level the nose
        }
    }

    // Give the tilt up while the attitude does not follow.
    const bool behind = captured_ && std::abs(input.attitudeError.y) > config_.backoffError;
    tiltAuthority_ = std::clamp(
        tiltAuthority_ + (behind ? -input.dt / config_.backoffTime : input.dt / config_.recoveryTime), 0.0, 1.0);
    thetaTarget *= tiltAuthority_;
    if (behind) {
        thetaSmooth_ = thetaTarget;
    }
    out.status.tiltAuthority = tiltAuthority_;

    // Smooth, then slew the targets.
    const double smoothing = input.dt / (config_.targetFilterTime + input.dt);
    headingSmooth_ += smoothing * (headingTarget - headingSmooth_);
    thetaSmooth_ += smoothing * (thetaTarget - thetaSmooth_);
    const double headingStep = config_.headingRateLimit * input.dt;
    const double headingChange = std::clamp(headingSmooth_ - heading_, -headingStep, headingStep);
    heading_ = std::clamp(heading_ + headingChange, config_.baseHeading - config_.headingLimit,
                          config_.baseHeading + config_.headingLimit);
    const double thetaStep = (behind ? config_.backoffSlew : config_.thetaRateLimit) * input.dt;
    const double previousTheta = theta_;
    theta_ += std::clamp(thetaSmooth_ - theta_, -thetaStep, thetaStep);

    // Angle of attack limit, which wins over the steering. With the nose theta below the horizon,
    // cos(alpha) = (v_along cos(theta) + sink sin(theta)) / speed = R / speed * sin(theta + gamma).
    const double along = airVelocity.x * std::cos(heading_) + airVelocity.y * std::sin(heading_);
    const double speed = norm(airVelocity);
    // Not before capture: at the low speeds of Coast alpha swings through every value.
    if (captured_ && sink > config_.alphaMinSink) {
        const double radius = std::hypot(along, sink);
        const double gamma = std::atan2(along, sink);
        const auto thetaAt = [&](double alpha) {
            return std::asin(std::clamp(std::cos(alpha) * speed / radius, -1.0, 1.0)) - gamma;
        };
        const double lowest = std::clamp(thetaAt(config_.alphaMax - config_.alphaMargin), -config_.thetaHardLimit,
                                         config_.thetaHardLimit);
        const double highest = std::clamp(thetaAt(config_.alphaMin + config_.alphaMargin), -config_.thetaHardLimit,
                                          config_.thetaHardLimit);
        const double limited = std::clamp(theta_, lowest, highest);
        out.status.alphaLimited = limited != theta_ || thetaTarget < lowest || thetaTarget > highest;
        theta_ = limited;
    }
    if (speed > 1.0) {
        const Vec3 axis{std::cos(theta_) * std::cos(heading_), std::cos(theta_) * std::sin(heading_),
                        -std::sin(theta_)};
        out.status.alphaPredicted = std::acos(std::clamp(dot(axis, airVelocity) / speed, -1.0, 1.0));
    } else {
        out.status.alphaPredicted = 0.5 * kPi;
    }

    const double beta = 0.5 * kPi + theta_;
    out.command.valid = true;
    out.command.heading = heading_;
    out.command.beta = beta;
    out.command.attitude = attitudeFromHeadingBetaRoll(heading_, beta, 0.0);
    if (input.dt > 0.0) {
        // Body rate of the moving target: heading about world up, theta about body y.
        const double headingRate = std::clamp(headingChange / input.dt, -config_.headingRateLimit,
                                              config_.headingRateLimit);
        const double thetaRate = std::clamp((theta_ - previousTheta) / input.dt, -config_.thetaRateLimit,
                                            config_.thetaRateLimit);
        out.command.rateFeedforward = {-std::sin(beta) * headingRate, thetaRate, std::cos(beta) * headingRate};
    }
    out.command.rcsEnabled = true;
    out.command.targetPosition = {out.status.aimEast, out.status.aimNorth,
                                  input.flip.valid ? input.flip.ignitionAltitude : 0.0};
    out.status.captured = captured_;
    out.status.heading = heading_;
    out.status.theta = theta_;
    return out;
}

void GlideGuidance::reset() {
    heading_ = config_.baseHeading;
    theta_ = 0.0;
    headingSmooth_ = config_.baseHeading;
    thetaSmooth_ = 0.0;
    tiltAuthority_ = 1.0;
    direction_ = 1.0;
    captured_ = false;
}

}  // namespace fsw::ship
