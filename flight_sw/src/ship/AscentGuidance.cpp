// Ascent and pitchover to MECO. Interface and behavior: fsw/ship/AscentGuidance.hpp.
#include "fsw/ship/AscentGuidance.hpp"

#include "fsw/ship/MaskedEngineAllocator.hpp"

namespace fsw::ship {
namespace {

constexpr double kPredictStep = 0.1;   // [s]
constexpr int kPredictSteps = 400;     // 40 s

double slew(double value, double target, double step) { return value + std::clamp(target - value, -step, step); }

}  // namespace

AscentGuidance::AscentGuidance(const ShipConfig& ship) : AscentGuidance(ship, Config{}) {}

AscentGuidance::AscentGuidance(const ShipConfig& ship, const Config& config) : ship_(ship), config_(config) {}

AscentGuidance::PitchoverPrediction AscentGuidance::predictPitchover(double height, double climbRate, double mass,
                                                                    double thrust, double beta) const {
    // No drag; the propellant used is neglected. Both are small against the thrust here.
    const double g = ship_.gravity;
    const double accel = mass > 0.0 ? thrust / mass : 0.0;  // [m/s^2]
    double h = height;
    double vz = climbRate;
    double east = 0.0;
    double ve = 0.0;
    for (int i = 0; i < kPredictSteps && beta < config_.mecoBeta && vz > 0.0; ++i) {
        beta = std::min(config_.mecoBeta, beta + config_.pitchoverRate * kPredictStep);
        const double az = accel * std::cos(beta) - g;
        const double ae = accel * std::sin(beta);
        h += (vz + 0.5 * az * kPredictStep) * kPredictStep;
        east += (ve + 0.5 * ae * kPredictStep) * kPredictStep;
        vz += az * kPredictStep;
        ve += ae * kPredictStep;
    }
    PitchoverPrediction result;
    const double up = std::max(0.0, vz);
    result.apogeeAtBeta = h + up * up / (2.0 * g);
    result.apogeeDrift = east + ve * up / g;
    return result;
}

AscentGuidance::Output AscentGuidance::update(const Input& input) {
    const NavState& nav = input.nav;
    const double g = ship_.gravity;
    const double dt = input.dt;
    const double height = nav.baseAltitude;
    const double climbRate = nav.velocity.z;
    const double mass = input.mass.mass;
    const MaskedEngineAllocator engines(ship_);
    if (!started_) {
        started_ = true;
        startHeight_ = height;
    }
    if (height > startHeight_ + config_.liftoffHeight) {
        lifted_ = true;
    }

    Output out;
    out.predictedApogee = height + (climbRate > 0.0 ? climbRate * climbRate / (2.0 * g) : 0.0);

    // Climb rate setpoint: ramp, cap and the arrival profile at the apogee.
    const double profile = std::sqrt(1.6 * g * std::max(0.0, ship_.apogeeAltitude - height));
    const double limit = std::min(config_.climbCap, profile);
    const double ramped = rateSetpoint_ + config_.climbRampAccel * dt;
    const bool ramping = ramped < limit;
    rateSetpoint_ = ramping ? ramped : limit;

    const double pitchoverThrust =
        config_.pitchoverThrustFactor * engines.minThrust(mask_, input.ambientPressure);
    PitchoverPrediction prediction;
    if (phase_ != Phase::Meco) {
        prediction = predictPitchover(height, std::max(0.0, climbRate), mass, pitchoverThrust,
                                      phase_ == Phase::Climb ? 0.0 : betaTarget_);
        if (lifted_ && out.predictedApogee >= ship_.apogeeAltitude) {
            phase_ = Phase::Meco;
        } else if (phase_ == Phase::Climb && lifted_ && prediction.apogeeAtBeta >= ship_.apogeeAltitude) {
            phase_ = Phase::Pitchover;
            betaTarget_ = std::atan(tiltEast_);
        }
    }

    GuidanceCommand& command = out.command;
    command.valid = true;
    command.heading = 0.0;
    command.rcsEnabled = lifted_;
    command.targetPosition = {config_.mecoEast, config_.mecoNorth, ship_.apogeeAltitude};
    command.targetVelocity = {0.0, 0.0, rateSetpoint_};

    if (phase_ == Phase::Climb) {
        // Steer so that the apogee, after the pitchover's own eastward travel, lands on the aim.
        double wantEast = 0.0;
        double wantNorth = 0.0;
        if (lifted_) {
            const double aimEast = config_.mecoEast - prediction.apogeeDrift;
            wantEast = config_.steerPositionGain * (aimEast - nav.position.x) -
                       config_.steerVelocityGain * nav.velocity.x;
            wantNorth = config_.steerPositionGain * (config_.mecoNorth - nav.position.y) -
                        config_.steerVelocityGain * nav.velocity.y;
        }
        const double feedforward = ramping ? config_.climbRampAccel : 0.0;
        const double accelUp = feedforward + config_.climbRateGain * (rateSetpoint_ - climbRate);
        const double vertical = g + std::max(accelUp, -0.5 * g);  // [m/s^2] for the lean only
        const double leanMax = std::tan(config_.tiltLimit);
        double leanEast = wantEast / std::max(vertical, g);
        double leanNorth = wantNorth / std::max(vertical, g);
        const double lean = std::hypot(leanEast, leanNorth);
        if (lean > leanMax) {
            leanEast *= leanMax / lean;
            leanNorth *= leanMax / lean;
        }
        const double previousEast = tiltEast_;
        tiltEast_ = slew(tiltEast_, leanEast, config_.steerTiltRate * dt);
        tiltNorth_ = slew(tiltNorth_, leanNorth, config_.steerTiltRate * dt);

        const double cosTilt = 1.0 / std::sqrt(1.0 + tiltEast_ * tiltEast_ + tiltNorth_ * tiltNorth_);
        const double wanted = mass * (g + accelUp) / cosTilt;  // [N]
        const double floor = engines.minThrust(mask_, input.ambientPressure);
        const double ceiling = std::max(
            floor, std::min(engines.maxThrust(mask_, input.ambientPressure), config_.thrustToWeight * mass * g));
        // Three to two engines after a time at the throttle floor; the third is never relit.
        if (mask_ == kAllSeaLevelEngines && lifted_ && wanted <= floor) {
            floorTimer_ += dt;
            if (floorTimer_ >= config_.engineDownDelay) {
                mask_ = kLandingEnginePair;
            }
        } else {
            floorTimer_ = 0.0;
        }
        command.totalThrust = std::clamp(wanted, engines.minThrust(mask_, input.ambientPressure),
                                         std::max(engines.minThrust(mask_, input.ambientPressure), ceiling));
        // Shortest rotation from world up to the wanted axis (body x stays toward east).
        const Vec3 axis = cosTilt * Vec3{tiltEast_, tiltNorth_, 1.0};
        command.attitude = normalized({1.0 + axis.z, -axis.y, axis.x, 0.0});
        command.beta = std::acos(std::clamp(axis.z, -1.0, 1.0));
        if (dt > 0.0) {
            command.rateFeedforward = {0.0, (std::atan(tiltEast_) - std::atan(previousEast)) / dt, 0.0};
        }
        command.engineMask = mask_;
    } else if (phase_ == Phase::Pitchover) {
        const double before = betaTarget_;
        betaTarget_ = slew(betaTarget_, config_.mecoBeta, config_.pitchoverRate * dt);
        command.attitude = attitudeFromHeadingBetaRoll(0.0, betaTarget_, 0.0);
        command.beta = betaTarget_;
        if (dt > 0.0) {
            command.rateFeedforward = {0.0, (betaTarget_ - before) / dt, 0.0};
        }
        command.engineMask = mask_;
        command.totalThrust = pitchoverThrust;
    } else {
        if (betaTarget_ == 0.0) {
            betaTarget_ = config_.mecoBeta;
        }
        command.attitude = attitudeFromHeadingBetaRoll(0.0, betaTarget_, 0.0);
        command.beta = betaTarget_;
        command.engineMask = kNoEngines;
        command.rcsEnabled = true;
    }

    out.phase = phase_;
    out.climbRateSetpoint = rateSetpoint_;
    return out;
}

void AscentGuidance::reset() {
    phase_ = Phase::Climb;
    mask_ = kAllSeaLevelEngines;
    floorTimer_ = 0.0;
    rateSetpoint_ = 0.0;
    betaTarget_ = 0.0;
    tiltEast_ = 0.0;
    tiltNorth_ = 0.0;
    startHeight_ = 0.0;
    started_ = false;
    lifted_ = false;
}

}  // namespace fsw::ship
