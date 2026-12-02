// The landing burn to the gate. Interface and behavior: fsw/ship/LandingBurnGuidance.hpp.
//
// Vertical: track sink = sqrt(gateSinkTarget^2 + 2 a (height above the gate)), a up to planDecel. Horizontal:
// a braking profile in speed toward the seat, inside the tilt limit. (A zero-effort-miss law with a
// fixed arrival time, the first plan, re-accelerated toward the seat and then braked too late for a
// Ship that needs over a second to tilt: in guidance runs it never met the gate speed.) The keep-out overrides it when the predicted stopping point passes the
// line keepOutMargin west of the mast face. The keep-out is a limit on the IMU point and treats the
// mast as a wall: it ignores that the hull leans past that point and that the mast is narrow.
#include "fsw/ship/LandingBurnGuidance.hpp"

#include "fsw/ship/MaskedEngineAllocator.hpp"

namespace fsw::ship {
namespace {

// Shortest rotation taking world up to the unit vector `axis` (axis above the horizon).
Quat tiltTo(const Vec3& axis) { return normalized({1.0 + axis.z, -axis.y, axis.x, 0.0}); }

}  // namespace

LandingBurnGuidance::LandingBurnGuidance(const ShipConfig& ship) : LandingBurnGuidance(ship, Config{}) {}

LandingBurnGuidance::LandingBurnGuidance(const ShipConfig& ship, const Config& config)
    : ship_(ship), config_(config) {}

LandingBurnGuidance::Output LandingBurnGuidance::update(const Input& input) {
    const NavState& nav = input.nav;
    const LandingGate& gate = ship_.landingGate;
    const double g = ship_.gravity;
    const double dt = input.dt;
    const double mass = std::max(1.0, input.mass.mass);
    const double height = nav.baseAltitude - gate.altitude;  // [m] above the gate
    const double sink = -nav.velocity.z;
    const MaskedEngineAllocator engines(ship_);
    const double thrustMin = engines.minThrust(kLandingEnginePair, input.ambientPressure);
    const double thrustMax = engines.maxThrust(kLandingEnginePair, input.ambientPressure);

    if (!started_) {
        // Carry on from the attitude the flip left.
        started_ = true;
        const Vec3 nose = rotate(nav.attitude, {0.0, 0.0, 1.0});
        const double up = std::max(0.5, nose.z);
        lean_[0] = nose.x / up;
        lean_[1] = nose.y / up;
        const Vec3 worldRate = rotate(nav.attitude, nav.bodyRate);
        leanRate_[0] = worldRate.y / (up * up);
        leanRate_[1] = -worldRate.x / (up * up);
        const Vec3 bodyX = rotate(nav.attitude, {1.0, 0.0, 0.0});
        heading_ = std::hypot(bodyX.x, bodyX.y) > 0.2 ? std::atan2(bodyX.y, bodyX.x) : 0.0;
    }

    // Vertical: a braking profile to the gate whose deceleration is the one the height left asks for,
    // between minBrakingDecel and planDecel. A high flip exit is braked gently over all of it, which
    // gives the horizontal law more time.
    const double target = config_.gateSinkTarget;
    const double needed = (std::max(0.0, sink) * std::max(0.0, sink) - target * target) /
                          (2.0 * std::max(height, config_.profileFloorHeight));  // [m/s^2]
    const double decel = std::clamp(needed, std::min(config_.minBrakingDecel, gate.planDecel), gate.planDecel);
    const double profile = std::sqrt(target * target + 2.0 * decel * std::max(0.0, height));
    const double feedforward = height > 0.0 ? decel * std::clamp(sink / profile, 0.0, 1.5) : 0.0;
    const double accelUp = feedforward + config_.sinkGain * (sink - profile);

    // Tilt limit, narrowing toward the gate.
    const double wide = std::clamp(height / std::max(1.0, config_.tiltTaperHeight), 0.0, 1.0);
    const double tiltLimit = config_.tiltLimitGate + wide * (config_.tiltLimitStart - config_.tiltLimitGate);

    // Vertical thrust acceleration, then the horizontal one that goes with it.
    const double floor = thrustMin / mass;
    const double ceiling = thrustMax / mass;
    const double vertical = std::clamp(g + accelUp, floor * std::cos(tiltLimit), ceiling);
    const double horizontalLimit =
        std::min(config_.maxHorizontalAccel, std::max(vertical, floor) * std::tan(tiltLimit));

    const double timeToGate = height > 0.0 ? 2.0 * height / std::max(1.0, std::max(0.0, sink) + target) : 0.0;
    const double errorEast = ship_.seat[0] - nav.position.x;
    const double errorNorth = ship_.seat[1] - nav.position.y;
    const double distance = std::hypot(errorEast, errorNorth);
    const double linear = config_.positionGain * distance;
    const double stopping = std::sqrt(2.0 * config_.brakingAccel * distance);
    const double approach = std::min(linear, stopping);  // [m/s] toward the seat
    double accelEast = -config_.velocityGain * nav.velocity.x;
    double accelNorth = -config_.velocityGain * nav.velocity.y;
    if (distance > 1e-6) {
        const double unitEast = errorEast / distance;
        const double unitNorth = errorNorth / distance;
        const double closing = nav.velocity.x * unitEast + nav.velocity.y * unitNorth;  // [m/s]
        // Feedforward of the braking profile while closing on it.
        const double brake =
            stopping < linear && closing > 0.0 ? config_.brakingAccel * std::clamp(closing / approach, 0.0, 1.0) : 0.0;
        accelEast += (config_.velocityGain * approach - brake) * unitEast;
        accelNorth += (config_.velocityGain * approach - brake) * unitNorth;
    }
    const double wanted = std::hypot(accelEast, accelNorth);
    if (wanted > horizontalLimit) {
        accelEast *= horizontalLimit / wanted;
        accelNorth *= horizontalLimit / wanted;
    }

    // Keep-out: never plan to pass the line short of the mast face east of the seat.
    Output out;
    const double line = ship_.seat[0] + ship_.mastEastOfSeat - config_.keepOutMargin;
    const double speedEast = std::max(0.0, nav.velocity.x);
    const double room = line - nav.position.x - speedEast * config_.attitudeLag;  // [m] after the lag
    const double braking = std::max(0.1, config_.keepOutBrakingShare * horizontalLimit);
    if (room <= 0.0 || speedEast * speedEast > 2.0 * braking * room) {
        out.keepOutActive = true;
        const double required = room > 1.0 ? speedEast * speedEast / (2.0 * room) : horizontalLimit;
        const double west = -std::min(horizontalLimit, required + 0.5);
        if (west < accelEast) {
            accelEast = west;
            const double rest = std::sqrt(std::max(0.0, horizontalLimit * horizontalLimit - west * west));
            accelNorth = std::clamp(accelNorth, -rest, rest);
        }
    }

    // Thrust vector. At the throttle floor the horizontal part comes from tilting the floor thrust,
    // within the tilt limit.
    const double horizontal = std::hypot(accelEast, accelNorth);
    const double magnitude = std::clamp(std::hypot(vertical, horizontal), floor, ceiling);  // [m/s^2]
    const double sinTilt = std::min(std::sin(tiltLimit), horizontal / std::max(magnitude, 1e-6));
    double wantedLean[2] = {};
    if (horizontal > 1e-9) {
        const double tangent = sinTilt / std::sqrt(1.0 - sinTilt * sinTilt);
        wantedLean[0] = tangent * accelEast / horizontal;
        wantedLean[1] = tangent * accelNorth / horizontal;
    }

    // Second-order command filter, limited to what the pair's gimbals can follow at this thrust.
    const double thrust = std::clamp(mass * magnitude, thrustMin, thrustMax);  // [N]
    const double lever = std::max(0.0, input.mass.cgHeight - ship_.engines.gimbalHeight);
    const double cone = std::max(0.0, ship_.engines.gimbalLimit - MaskedEngineAllocator::Config{}.rollGimbalBudget);
    const double authority = input.mass.transverseInertia > 0.0
                                 ? lever * thrust * std::sin(cone) / input.mass.transverseInertia
                                 : 0.0;
    const double accelLimit = config_.commandAuthorityShare * authority;  // [rad/s^2]
    const double wn = config_.commandBandwidth;
    double leanAccel[2] = {};
    for (int i = 0; i < 2; ++i) {
        leanAccel[i] = wn * wn * (wantedLean[i] - lean_[i]) - 2.0 * wn * leanRate_[i];
    }
    const double accelSize = std::hypot(leanAccel[0], leanAccel[1]);
    if (accelSize > accelLimit && accelSize > 0.0) {
        leanAccel[0] *= accelLimit / accelSize;
        leanAccel[1] *= accelLimit / accelSize;
    }
    for (int i = 0; i < 2; ++i) {
        leanRate_[i] += leanAccel[i] * dt;
    }
    const double rateSize = std::hypot(leanRate_[0], leanRate_[1]);
    if (rateSize > config_.commandRateLimit) {
        leanRate_[0] *= config_.commandRateLimit / rateSize;
        leanRate_[1] *= config_.commandRateLimit / rateSize;
    }
    for (int i = 0; i < 2; ++i) {
        lean_[i] += leanRate_[i] * dt;
    }
    const double cosine = 1.0 / std::sqrt(1.0 + lean_[0] * lean_[0] + lean_[1] * lean_[1]);
    const Vec3 axis = cosine * Vec3{lean_[0], lean_[1], 1.0};

    const double headingBefore = heading_;
    heading_ -= std::clamp(heading_, -config_.headingRateLimit * dt, config_.headingRateLimit * dt);
    const Quat attitude = tiltTo(axis) * fromAxisAngle({0.0, 0.0, 1.0}, heading_);

    GuidanceCommand& command = out.command;
    command.valid = true;
    command.attitude = attitude;
    // World rate and acceleration of the commanded axis (small lean), into body axes.
    const double squared = cosine * cosine;  // d(angle) / d(tangent) of the lean
    const double headingRate = dt > 0.0 ? (heading_ - headingBefore) / dt : 0.0;
    const Vec3 worldRate{-squared * leanRate_[1], squared * leanRate_[0], headingRate};
    command.rateFeedforward = rotateInverse(attitude, worldRate);
    const Vec3 worldAccel{-squared * leanAccel[1], squared * leanAccel[0], 0.0};
    command.accelFeedforward = rotateInverse(attitude, worldAccel);
    command.heading = heading_;
    command.beta = std::acos(std::clamp(axis.z, -1.0, 1.0));
    command.engineMask = kLandingEnginePair;
    command.totalThrust = thrust;
    command.flapPresetActive = true;
    for (double& flap : command.flapPreset) {
        flap = config_.flapHold;
    }
    command.rcsEnabled = true;
    command.targetPosition = {ship_.seat[0], ship_.seat[1], gate.altitude};
    command.targetVelocity = {0.0, 0.0, -profile};

    out.horizontalError = std::hypot(errorEast, errorNorth);
    out.timeToGate = height > 0.0 ? timeToGate : 0.0;
    out.atGate = height <= 0.0;
    out.gatePassed = out.atGate && sink <= gate.sinkRate &&
                     std::hypot(nav.velocity.x, nav.velocity.y) <= gate.maxHorizontalSpeed &&
                     out.horizontalError <= gate.maxHorizontalError && tiltAngle(nav.attitude) <= gate.maxTilt &&
                     nav.position.x <= line;
    return out;
}

void LandingBurnGuidance::reset() {
    started_ = false;
    lean_[0] = lean_[1] = 0.0;
    leanRate_[0] = leanRate_[1] = 0.0;
    heading_ = 0.0;
}

}  // namespace fsw::ship
