#include "fsw/ship/BellyAttitudeController.hpp"

namespace fsw::ship {

namespace {

// ESTIMATES from aero_sweep (case G285; estimated geometry and coefficients, not SpaceX data),
// angle of attack 0 to 180 deg in steps of 15 deg, flow on the belly (aero roll 0). With the flow
// on the leeward side (aero roll 180) every moment is the mirror image.
constexpr int kAlphaPoints = 13;
constexpr double kAlphaStep = 15.0 * kDeg;  // [rad]
// Pitch moment per q [m^3] with the flaps at the belly trim:
// aero_sweep sweep --case G285 --alpha 0:180:15 --fwd 57.4 --aft 58.6
constexpr double kTrimMoment[kAlphaPoints] = {0.0,  -701.3, -1191.6, -1324.1, -1081.6, -576.3, -1.0,
                                              3.5,  14.6,   26.3,    31.2,    23.3,    0.0};
// Flap moment per radian of pattern, relative to alpha 90 (pitch, yaw and roll vary alike):
// the same with each pattern at +/-10 deg.
constexpr double kEffectiveness[kAlphaPoints] = {0.0,   0.194, 0.431, 0.662, 0.847, 0.962, 1.0,
                                                 0.962, 0.847, 0.662, 0.431, 0.194, 0.0};

constexpr double kMinAirspeed = 5.0;        // [m/s] below this the flow direction is not used
constexpr double kReferencePressure = 1000.0;  // [Pa] scale for the per-q allocation, arbitrary
constexpr double kMinFlowFactor = 0.2;      // below this flap effectiveness the flaps hold the trim

double interpolate(const double (&table)[kAlphaPoints], double alpha) {
    const double x = std::clamp(alpha / kAlphaStep, 0.0, static_cast<double>(kAlphaPoints - 1));
    const int i = std::min(static_cast<int>(x), kAlphaPoints - 2);
    const double f = x - i;
    return table[i] + f * (table[i + 1] - table[i]);
}

double smoothStep(double low, double high, double x) {
    const double s = std::clamp((x - low) / (high - low), 0.0, 1.0);
    return s * s * (3.0 - 2.0 * s);
}

double wrapAngle(double a) { return std::remainder(a, 2.0 * kPi); }

ShipConfig withPitchBudget(ShipConfig ship, double budget) {
    ship.flaps.pitchBudget = budget;
    return ship;
}

}  // namespace

BellyAttitudeController::BellyAttitudeController(const ShipConfig& ship) : BellyAttitudeController(ship, Config{}) {}

BellyAttitudeController::BellyAttitudeController(const ShipConfig& ship, const Config& config)
    : ship_(ship), config_(config), flapAllocator_(withPitchBudget(ship, config.feedbackPitchBudget), config.flaps) {}

BellyAttitudeController::Output BellyAttitudeController::update(const Input& input) {
    Output out;
    out.flapsCommanded = true;
    flapAllocator_.pitchFolds(0.0, out.flapAngle);
    if (!input.nav.valid || !input.command.valid) {
        return out;  // hold the trim folds, no torque
    }
    const NavState& nav = input.nav;
    const GuidanceCommand& command = input.command;

    // The relative wind in body axes.
    double q = 0.0;      // [Pa]
    double alpha = 0.5 * kPi;
    double side = 0.0;   // cos(aero roll): +1 flow on the belly, -1 on the leeward side
    double aeroRoll = 0.0;
    double airspeed = 0.0;
    if (input.air.valid) {
        const Vec3 u = rotateInverse(nav.attitude, input.air.airVelocity);
        airspeed = norm(u);
        const double lateral = std::hypot(u.x, u.y);
        if (airspeed >= kMinAirspeed && lateral > 0.1 * airspeed) {
            alpha = std::atan2(lateral, u.z);
            aeroRoll = std::atan2(u.y, u.x);
            side = u.x / lateral;
            q = kinematicDynamicPressure(nav.position.z, input.air.airVelocity);
        } else if (airspeed >= kMinAirspeed) {
            alpha = std::atan2(lateral, u.z);
        }
    }
    const double effectiveness = interpolate(kEffectiveness, alpha);
    const double trimPerPressure = interpolate(kTrimMoment, alpha);  // [m^3], windward sense

    // Attitude error, with the roll target squared to the wind while there is air.
    Vec3 error = attitudeError(nav.attitude, command.attitude);
    const double rollWeight = smoothStep(300.0, 1200.0, q) * smoothStep(0.5, 0.8, std::abs(side)) *
                              smoothStep(0.4, 0.7, effectiveness);
    if (rollWeight > 0.0) {
        const double windRoll = wrapAngle(side > 0.0 ? aeroRoll : aeroRoll - kPi);
        error.z += rollWeight * (windRoll - error.z);
    }
    out.attitudeError = error;

    // Rate loop with a rate command that can still stop at the target.
    const Vec3 inertia{input.mass.transverseInertia, input.mass.transverseInertia, input.mass.axialInertia};
    const double bandwidth[3] = {config_.headingBandwidth, config_.bandwidth, config_.rollBandwidth};
    const double brake[3] = {config_.brakeAccel.x, config_.brakeAccel.y, config_.brakeAccel.z};
    const double errorAxis[3] = {error.x, error.y, error.z};
    const double rate[3] = {nav.bodyRate.x, nav.bodyRate.y, nav.bodyRate.z};
    const double feedforwardRate[3] = {command.rateFeedforward.x, command.rateFeedforward.y,
                                       command.rateFeedforward.z};
    const double feedforwardAccel[3] = {command.accelFeedforward.x, command.accelFeedforward.y,
                                        command.accelFeedforward.z};
    const double inertiaAxis[3] = {inertia.x, inertia.y, inertia.z};
    double torque[3];  // wanted total torque on the vehicle [N m]
    double rateError[3];
    for (int i = 0; i < 3; ++i) {
        const double magnitude = std::abs(errorAxis[i]);
        const double linear = bandwidth[i] / (2.0 * config_.damping) * magnitude;
        const double stopping = std::sqrt(2.0 * brake[i] * magnitude);
        const double wanted = std::copysign(std::min({linear, stopping, config_.maxRate}), errorAxis[i]);
        rateError[i] = feedforwardRate[i] + wanted - rate[i];
        torque[i] = inertiaAxis[i] * (2.0 * config_.damping * bandwidth[i] * rateError[i] + feedforwardAccel[i]);
    }
    const Vec3 momentum{inertia.x * nav.bodyRate.x, inertia.y * nav.bodyRate.y, inertia.z * nav.bodyRate.z};
    const Vec3 loop = Vec3{torque[0], torque[1], torque[2]} + cross(nav.bodyRate, momentum);

    // What the effectors must add to the air's moment at the trim folds.
    const Vec3 aeroAtTrim{0.0, q * side * (trimPerPressure + learnedTrim_), 0.0};
    const Vec3 demand = loop - aeroAtTrim;
    out.torqueDemand = demand;

    // Flaps. Their moment is the belly flop model times flowFactor (negative on the leeward side).
    const double flowFactor = side * effectiveness;
    const double flapWeight = smoothStep(config_.flaps.minDynamicPressure, 2.0 * config_.flaps.minDynamicPressure, q) *
                              smoothStep(kMinFlowFactor, 2.0 * kMinFlowFactor, std::abs(flowFactor));
    // Direction in which the pitch is stuck at the FOLD limits (not just the feedback budget):
    // +1 wants more nose-down flap than there is, -1 more nose-up.
    double foldLimit = 0.0;
    bool budgetLimited = false;  // the pitch feedback is at its budget but the folds can go further
    if (command.flapPresetActive) {
        for (int i = 0; i < kFlapCount; ++i) {
            out.flapAngle[i] = std::clamp(command.flapPreset[i], ship_.flaps.minFold, ship_.flaps.maxFold);
        }
    } else if (flapWeight > 0.0) {
        const double scale = 1.0 / (flowFactor * std::max(q, config_.dampingPressureFloor));
        // In the belly flop model, per unit q [m^3]. The pitch center cancels the trim moment and the
        // learned one; the feedback goes within the pitch budget around it.
        const double cancel = -(trimPerPressure + learnedTrim_) / std::max(effectiveness, kMinFlowFactor);
        const double center = flapAllocator_.pitchDeflectionFor(flapWeight * cancel);
        const Vec3 wanted = flapWeight * (Vec3{0.0, cancel, 0.0} + scale * loop);
        const FlapAllocator::Result result =
            flapAllocator_.allocate(kReferencePressure * wanted, kReferencePressure, center);
        for (int i = 0; i < kFlapCount; ++i) {
            out.flapAngle[i] = result.angle[i];
        }
        if (result.pitchSaturated) {
            double furthest[kFlapCount];
            const double direction = result.residualTorque.y > 0.0 ? 1.0 : -1.0;
            flapAllocator_.pitchFolds(direction * kPi, furthest);
            const double reachable = flapAllocator_.modelTorque(furthest, 1.0).y;
            if (direction * (wanted.y - reachable) > 0.0) {
                foldLimit = direction;
            } else {
                budgetLimited = true;
            }
        }
        out.flapsSaturated = result.pitchSaturated || result.rollSaturated || result.yawSaturated;
    }
    const Vec3 commandedFlapTorque = flapAllocator_.modelTorque(out.flapAngle, q * flowFactor);
    out.flapTorque = commandedFlapTorque;

    const bool fullAir = flapWeight >= 1.0 && q >= config_.dampingPressureFloor * 4.0;
    const double errorLimit = fullAir ? config_.essentialError : config_.essentialNoAirError;
    const double rateLimit = fullAir ? config_.essentialRate : config_.essentialNoAirRate;
    const bool essential = std::abs(error.y) > errorLimit || std::abs(error.z) > errorLimit ||
                           std::abs(rateError[1]) > rateLimit || std::abs(rateError[2]) > rateLimit;
    if (command.rcsEnabled) {
        out.rcsEnabled = true;
        out.rcsEssential = essential;
        Vec3 flapTorque = commandedFlapTorque;
        bool measured = essential;
        for (int i = 0; i < kFlapCount; ++i) {
            measured = measured && input.flaps.valid[i];
        }
        if (measured) {
            flapTorque = flapAllocator_.modelTorque(input.flaps.angle, q * flowFactor);
        }
        out.rcsTorqueRequest = demand - flapTorque;
    }

    // Pitch trim integrator: a lasting pitch rate error is a moment the model does not know. It is
    // learned per unit q (it comes from the center of pressure) while there is air and the attitude
    // is near enough to the target. It pauses while the target is slewing (the loop's own lag would
    // be learned as trim), unless the feedback budget is used up and only the center can help. It moves the flaps' pitch center, so it also works beyond the
    // feedback budget; anti-windup: it does not push further into the fold limits.
    if (flapWeight >= 1.0 && !command.flapPresetActive && std::abs(error.y) < config_.learningError &&
        std::abs(rateError[1]) < config_.learningRate &&
        (budgetLimited || std::abs(command.rateFeedforward.y) < config_.learningCommandRate) &&
        std::abs(side) > 0.7 &&
        q > 2.0 * config_.dampingPressureFloor) {
        const double change = -config_.integratorGain * torque[1] / (q * side) * input.dt;
        // A falling learned moment asks for more nose-down flap.
        if (!(foldLimit * change < 0.0)) {
            learnedTrim_ = std::clamp(learnedTrim_ + change, -config_.learnedTrimLimit, config_.learnedTrimLimit);
        }
    }
    return out;
}

void BellyAttitudeController::reset() { learnedTrim_ = 0.0; }

}  // namespace fsw::ship
