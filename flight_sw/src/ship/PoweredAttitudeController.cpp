// Attitude control while engines run. Interface, arbitration rule and ownership:
// fsw/ship/PoweredAttitudeController.hpp. Sign convention: ShipMath attitudeError (a positive
// component needs a positive body torque), the opposite of the hop.
#include "fsw/ship/PoweredAttitudeController.hpp"

namespace fsw::ship {
namespace {

// Rate asked for by an attitude error of size `error` [rad]: linear near zero, then limited so it
// can be stopped within the remaining angle at `braking` [rad/s^2], and capped.
double correctionRate(double error, double gain, double braking, double cap) {
    return std::min({gain * error, std::sqrt(2.0 * std::max(0.0, braking) * error), cap});
}

}  // namespace

PoweredAttitudeController::PoweredAttitudeController(const ShipConfig& ship)
    : PoweredAttitudeController(ship, Config{}) {}

PoweredAttitudeController::PoweredAttitudeController(const ShipConfig& ship, const Config& config)
    : ship_(ship), config_(config), allocator_(ship, config.allocator) {}

PoweredAttitudeController::Output PoweredAttitudeController::update(const Input& input) const {
    const GuidanceCommand& command = input.command;
    const ShipEngineConfig& e = ship_.engines;
    Output out;

    // Which commanded engines make thrust. Invalid feedback counts as running as commanded.
    EngineMask running = kNoEngines;
    for (int i = 0; i < kSeaLevelEngineCount; ++i) {
        const bool commanded = engineInMask(command.engineMask, i);
        out.engines[i].on = commanded;
        if (commanded && (!input.engines.valid[i] || input.engines.state[i] == EngineState::Running)) {
            running = static_cast<EngineMask>(running | (1u << i));
        }
    }

    MaskedEngineAllocator::Request request;
    request.mask = command.engineMask;
    request.totalThrust = command.totalThrust;
    request.cgHeight = input.mass.cgHeight;
    request.ambientPressure = input.ambientPressure;
    // The commanded thrust inside the throttle range (zero torque).
    const MaskedEngineAllocator::Result idle = allocator_.allocate(request);

    // Torque demand: cascade of rate and attitude with feedforward, on the live inertia.
    if (command.valid) {
        const Vec3 inertia{input.mass.transverseInertia, input.mass.transverseInertia, input.mass.axialInertia};
        const Vec3 rate = input.nav.bodyRate;
        Vec3 error;
        Vec3 targetRate;
        Vec3 targetAccel;
        if (input.nav.valid) {
            error = attitudeError(input.nav.attitude, command.attitude);
            const Quat toBody = conjugate(input.nav.attitude) * command.attitude;  // target axes to body
            targetRate = rotate(toBody, command.rateFeedforward);
            targetAccel = rotate(toBody, command.accelFeedforward);
        }
        // Authority of the gimbals at the commanded thrust.
        const double lever = std::max(0.0, input.mass.cgHeight - e.gimbalHeight);  // [m]
        const double cone = std::max(0.0, e.gimbalLimit - config_.allocator.rollGimbalBudget);  // [rad]
        const double pitchAuthority =
            inertia.x > 0.0 ? lever * idle.totalThrust * std::sin(cone) / inertia.x : 0.0;  // [rad/s^2]
        const int engines = engineCountInMask(command.engineMask);
        const double rollAuthority =
            inertia.z > 0.0 && engines > 1
                ? e.ringRadius * idle.totalThrust * std::sin(config_.allocator.rollGimbalBudget) / inertia.z
                : 0.0;
        // With no thrust commanded (RCS only) keep a small braking figure so the rate stays bounded.
        const double pitchBraking = std::max(0.01, config_.brakingShare * pitchAuthority);
        const double rollBraking = std::max(0.01, config_.brakingShare * rollAuthority);

        const double transverse = std::hypot(error.x, error.y);  // [rad]
        Vec3 correction;
        if (transverse > 1e-9) {
            const double size = correctionRate(transverse, config_.attitudeKp / config_.attitudeKd, pitchBraking,
                                               config_.maxCorrectionRate);
            correction.x = size * error.x / transverse;
            correction.y = size * error.y / transverse;
        }
        const double roll = correctionRate(std::abs(error.z), config_.rollKp / config_.rollKd, rollBraking,
                                           config_.maxRollCorrectionRate);
        correction.z = error.z < 0.0 ? -roll : roll;

        const Vec3 rateError = targetRate + correction - rate;
        const Vec3 accel = targetAccel + Vec3{config_.attitudeKd * rateError.x, config_.attitudeKd * rateError.y,
                                              config_.rollKd * rateError.z};
        const Vec3 momentum{inertia.x * rate.x, inertia.y * rate.y, inertia.z * rate.z};
        out.torqueDemand =
            Vec3{inertia.x * accel.x, inertia.y * accel.y, inertia.z * accel.z} + cross(rate, momentum);
        out.attitudeError = error;
    }

    // Gimbals and throttles for the commanded set; this also pre-positions engines that are still starting.
    request.torque = out.torqueDemand;
    const MaskedEngineAllocator::Result planned = allocator_.allocate(request);
    out.allocation = planned;
    Vec3 residual = out.torqueDemand;
    if (running != kNoEngines) {
        const int commandedCount = engineCountInMask(command.engineMask);
        request.mask = running;
        request.totalThrust = command.totalThrust * engineCountInMask(running) / commandedCount;
        const MaskedEngineAllocator::Result nominal = allocator_.allocate(request);
        // Gimbal angles for the thrust the engines really make now.
        double measured = 0.0;  // [N]
        bool measuredValid = true;
        for (int i = 0; i < kSeaLevelEngineCount; ++i) {
            if (!engineInMask(running, i)) {
                continue;
            }
            if (!input.engines.valid[i]) {
                measuredValid = false;
                continue;
            }
            measured += std::max(0.0, input.engines.throttle[i] * e.vacuumThrust -
                                          input.ambientPressure * e.nozzleExitArea);
        }
        double scale = 1.0;
        if (measuredValid) {
            scale = measured > 0.0 ? std::clamp(nominal.totalThrust / measured, 1.0 / config_.maxThrustScale,
                                                config_.maxThrustScale)
                                   : config_.maxThrustScale;
        }
        request.torque = scale * out.torqueDemand;
        out.allocation = allocator_.allocate(request);
        residual = (1.0 / scale) * out.allocation.residualTorque;
    }

    for (int i = 0; i < kSeaLevelEngineCount; ++i) {
        if (!engineInMask(command.engineMask, i)) {
            continue;  // off, zero throttle and gimbal
        }
        const MaskedEngineAllocator::Result& source = engineInMask(running, i) ? out.allocation : planned;
        out.engines[i].throttle = source.throttle[i];
        out.gimbals[i].pitch = source.pitch[i];
        out.gimbals[i].yaw = source.yaw[i];
    }

    // RCS: what the gimbals cannot make, or everything while no commanded engine runs.
    out.rcsEnabled = command.valid && command.rcsEnabled;
    if (out.rcsEnabled) {
        out.rcsTorqueRequest = residual;
        // Essential when the RCS is the only source of an axis, or in a large attitude error.
        out.rcsEssential = engineCountInMask(running) < 2 || norm(out.attitudeError) > config_.essentialError;
    }
    return out;
}

}  // namespace fsw::ship
