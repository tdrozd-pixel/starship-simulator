// The flip. Interface and behavior: fsw/ship/FlipGuidance.hpp.
//
// The profile is a rotation of beta (nose from vertical toward the latched heading) from the belly
// through vertical to a lean past it. The lean is proportional to the speed along the heading that
// remains (the thrust of the rotating Ship pushes it that way), and the landing burn takes over
// from there. Not modeled by the plant yet, so results are optimistic: start failures, ullage and
// slosh.
#include "fsw/ship/FlipGuidance.hpp"

#include "fsw/ship/MaskedEngineAllocator.hpp"

namespace fsw::ship {
namespace {

constexpr double kMaxGnssAge = 1.0;  // [s] older solutions do not count as an RTK fix
constexpr double kBrakingShare = 0.6;  // [] of the profile acceleration planned for stopping the rotation

// Horizontal unit vector of a heading (ShipMath convention).
Vec3 headingDirection(double heading) { return {std::cos(heading), std::sin(heading), 0.0}; }

// Heading of the nose; 0 while the axis is too close to vertical to define one.
double noseHeading(const Quat& attitude) {
    const Vec3 nose = rotate(attitude, {0.0, 0.0, 1.0});
    return std::hypot(nose.x, nose.y) > 0.2 ? std::atan2(nose.y, nose.x) : 0.0;
}

// Signed tilt of the nose from vertical toward `heading`, in that vertical plane.
double betaOf(const Quat& attitude, double heading) {
    const Vec3 nose = rotate(attitude, {0.0, 0.0, 1.0});
    return std::atan2(dot(nose, headingDirection(heading)), nose.z);
}

// Rate of beta: the world angular rate about the horizontal axis 90 deg left of the heading.
double betaRateOf(const NavState& nav, double heading) {
    return dot(rotate(nav.attitude, nav.bodyRate), {-std::sin(heading), std::cos(heading), 0.0});
}

}  // namespace

FlipGuidance::FlipGuidance(const ShipConfig& ship) : FlipGuidance(ship, Config{}) {}

FlipGuidance::FlipGuidance(const ShipConfig& ship, const Config& config) : ship_(ship), config_(config) {}

FlipPrediction FlipGuidance::predict(const NavState& nav, const MassEstimate& mass) const {
    FlipPrediction p;
    if (!nav.valid || mass.mass <= 0.0) {
        return p;
    }
    const LandingGate& gate = ship_.landingGate;
    const double sink = std::max(0.0, -nav.velocity.z);
    const double heading = noseHeading(nav.attitude);
    const Vec3 along = headingDirection(heading);
    const Vec3 left{-along.y, along.x, 0.0};
    const double sinkError = sink - config_.nominalEntrySinkRate;
    const double heightLoss = std::max(0.0, config_.nominalHeightLoss + config_.heightLossPerSink * sinkError);
    const double exitSink =
        std::max(gate.sinkRate, config_.nominalExitSinkRate + config_.exitSinkPerSink * sinkError);
    const double braking = (exitSink * exitSink - gate.sinkRate * gate.sinkRate) / (2.0 * gate.planDecel);  // [m]

    p.valid = true;
    p.ignitionAltitude =
        sink * config_.triggerDelay + heightLoss + braking + gate.altitude + config_.ignitionMargin;
    p.duration = config_.nominalDuration;
    p.heightLoss = heightLoss;
    p.exitSinkRate = exitSink;
    const double forward =
        config_.nominalDisplacementEast +
        config_.displacementPerSpeed * (dot(nav.velocity, along) - config_.nominalEntrySpeed);
    const double sideways = config_.displacementPerSpeed * dot(nav.velocity, left);
    const Vec3 displacement = forward * along + sideways * left;
    p.displacementEast = displacement.x;
    p.displacementNorth = displacement.y;
    return p;
}

FlipGuidance::GoNoGo FlipGuidance::checkTrigger(const NavState& nav, const MassEstimate& mass,
                                                const EngineFeedbackSample& engines) const {
    GoNoGo result;
    const FlipPrediction p = predict(nav, mass);
    result.triggered = p.valid && nav.velocity.z < 0.0 && nav.baseAltitude <= p.ignitionAltitude;
    result.rtkOk = nav.gnssFix == GnssFixType::RtkFixed && nav.gnssAge >= 0.0 && nav.gnssAge < kMaxGnssAge;
    result.propellantOk = mass.propellant >= config_.minPropellant;
    const double aimEast = ship_.seat[0] - p.displacementEast;
    const double aimNorth = ship_.seat[1] - p.displacementNorth;
    result.positionOk =
        p.valid && std::hypot(nav.position.x - aimEast, nav.position.y - aimNorth) <= config_.positionBox;
    result.enginesOk = true;
    for (int i = 0; i < kSeaLevelEngineCount; ++i) {
        result.enginesOk = result.enginesOk && engines.valid[i] && engines.state[i] != EngineState::Inhibited;
    }
    return result;
}

void FlipGuidance::start(const NavState& nav) {
    reset();
    started_ = true;
    heading_ = noseHeading(nav.attitude);
    beta_ = betaOf(nav.attitude, heading_);
    betaRate_ = betaRateOf(nav, heading_);
}

FlipGuidance::Output FlipGuidance::update(const Input& input) {
    if (!started_) {
        start(input.nav);
    }
    const NavState& nav = input.nav;
    const double dt = input.dt;
    elapsed_ += dt;

    const double measuredBeta = betaOf(nav.attitude, heading_);
    const double measuredRate = betaRateOf(nav, heading_);
    double throttle = 0.0;  // mean measured throttle of the three engines
    for (int i = 0; i < kSeaLevelEngineCount; ++i) {
        if (input.engines.valid[i] && input.engines.state[i] == EngineState::Running) {
            throttle += input.engines.throttle[i] / kSeaLevelEngineCount;
        }
    }

    const MaskedEngineAllocator engines(ship_);
    const double blend = std::clamp(std::cos(beta_), 0.0, 1.0);
    const double fraction =
        config_.entryThrustFraction + blend * (config_.thrustFraction - config_.entryThrustFraction);
    const double thrust = std::clamp(fraction * engines.maxThrust(kAllSeaLevelEngines, input.ambientPressure),
                                     engines.minThrust(kAllSeaLevelEngines, input.ambientPressure),
                                     engines.maxThrust(kAllSeaLevelEngines, input.ambientPressure));

    // Profile acceleration the gimbals can make at this thrust.
    const double lever = std::max(0.0, input.mass.cgHeight - ship_.engines.gimbalHeight);
    const double cone = std::max(0.0, ship_.engines.gimbalLimit - MaskedEngineAllocator::Config{}.rollGimbalBudget);
    const double authority = input.mass.transverseInertia > 0.0
                                 ? lever * thrust * std::sin(cone) / input.mass.transverseInertia
                                 : 0.0;
    const double accelLimit = std::min(config_.maxAccel, config_.authorityShare * authority);

    // The lean past vertical that the remaining speed along the heading asks for.
    const double speedAlong = dot(nav.velocity, headingDirection(heading_));
    const double goal =
        -config_.leanBackTilt * std::clamp(speedAlong / std::max(1e-3, config_.leanSpeedScale), 0.0, 1.0);

    Vec3 accelFeedforward;
    if (!engaged_) {
        // Engines starting: the reference rides on the measured motion (the flaps already turn the
        // Ship), while the feedforward pre-positions the gimbals and gives the RCS the same demand.
        beta_ = measuredBeta;
        betaRate_ = measuredRate;
        betaAccel_ = 0.0;
        accelFeedforward = {0.0, -accelLimit, 0.0};
        engaged_ = throttle >= config_.engageThrottle;
    } else {
        const double error = goal - beta_;
        // The braking part keeps a share of the limit in hand for the jerk limit and a moving goal.
        const double size = std::min({config_.rateGain * std::abs(error),
                                      std::sqrt(2.0 * kBrakingShare * accelLimit * std::abs(error)),
                                      config_.maxRate});
        const double wantedRate = error < 0.0 ? -size : size;
        const double wantedAccel =
            std::clamp(2.0 * config_.rateGain * (wantedRate - betaRate_), -accelLimit, accelLimit);
        betaAccel_ += std::clamp(wantedAccel - betaAccel_, -config_.maxJerk * dt, config_.maxJerk * dt);
        betaRate_ = std::clamp(betaRate_ + betaAccel_ * dt, -config_.maxRate, config_.maxRate);
        beta_ += betaRate_ * dt;
        beta_ = std::clamp(beta_, measuredBeta - config_.maxProfileLead, measuredBeta + config_.maxProfileLead);
        accelFeedforward = {0.0, betaAccel_, 0.0};
    }

    const double transverseRate = std::hypot(nav.bodyRate.x, nav.bodyRate.y);
    if (engaged_ && !complete_ && std::abs(beta_) < config_.exitTilt && tiltAngle(nav.attitude) < config_.exitTilt &&
        transverseRate < config_.exitRate) {
        complete_ = true;
        mask_ = kLandingEnginePair;  // upright: engine 0 off
    }

    Output out;
    out.complete = complete_;
    out.elapsed = elapsed_;
    GuidanceCommand& command = out.command;
    command.valid = true;
    command.attitude = attitudeFromHeadingBetaRoll(heading_, beta_, 0.0);
    command.rateFeedforward = {0.0, betaRate_, 0.0};
    command.accelFeedforward = accelFeedforward;
    command.heading = heading_;
    command.beta = beta_;
    command.engineMask = mask_;
    command.totalThrust =
        std::clamp(thrust * engineCountInMask(mask_) / kSeaLevelEngineCount,
                   engines.minThrust(mask_, input.ambientPressure), engines.maxThrust(mask_, input.ambientPressure));
    command.flapPresetActive = true;
    const bool early = elapsed_ < config_.flapPresetTime;
    command.flapPreset[0] = early ? config_.flapForward : config_.flapSettled;
    command.flapPreset[1] = command.flapPreset[0];
    command.flapPreset[2] = early ? config_.flapAft : config_.flapSettled;
    command.flapPreset[3] = command.flapPreset[2];
    command.rcsEnabled = true;
    command.targetPosition = {ship_.seat[0], ship_.seat[1], ship_.landingGate.altitude};
    command.targetVelocity = {0.0, 0.0, -ship_.landingGate.sinkRate};
    return out;
}

void FlipGuidance::reset() {
    started_ = false;
    elapsed_ = 0.0;
    heading_ = 0.0;
    beta_ = 0.0;
    betaRate_ = 0.0;
    betaAccel_ = 0.0;
    engaged_ = false;
    complete_ = false;
    mask_ = kAllSeaLevelEngines;
}

}  // namespace fsw::ship
