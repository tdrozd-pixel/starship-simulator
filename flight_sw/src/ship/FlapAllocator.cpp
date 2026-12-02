#include "fsw/ship/FlapAllocator.hpp"

namespace fsw::ship {

namespace {

// ESTIMATES derived from aero_sweep (docs/aero_trim_study.md; estimated geometry and
// coefficients, not SpaceX data): moment per unit dynamic pressure [m^3] of ONE LEFT flap at a
// fold angle, relative to the belly trim, case G285, alpha 90, roll 0, 98 m/s at 9.5 km:
//   aero_sweep sweep --case G285 --alpha 90 --fwd-left F --fwd-right 57.4 --aft-left 58.6 ...
// minus the same at the trim folds, divided by q. A right flap mirrors M_x and M_z.
constexpr int kPoints = 12;
constexpr double kFirstFold = 25.0 * kDeg;
constexpr double kFoldStep = 5.0 * kDeg;
constexpr double kForwardLeft[kPoints][3] = {
    {-31.7, -265.6, 59.6},  {-2.7, -237.5, 55.4},  {18.7, -201.4, 48.8},  {31.1, -159.4, 40.1},
    {33.9, -113.7, 29.7},   {26.9, -66.8, 18.2},   {10.7, -21.0, 5.9},    {-13.6, 21.6, -6.4},
    {-44.4, 59.1, -18.3},   {-79.8, 90.1, -29.4},  {-117.6, 113.9, -39.2}, {-155.3, 130.0, -47.5}};
constexpr double kAftLeft[kPoints][3] = {
    {44.6, 479.9, 153.0},   {-5.8, 430.9, 138.5},  {-43.0, 368.1, 119.5},  {-64.6, 295.0, 96.8},
    {-69.4, 215.6, 71.6},   {-57.3, 133.9, 45.0},  {-29.2, 54.1, 18.5},    {13.1, -20.0, -7.0},
    {66.8, -85.2, -30.3},   {128.4, -139.2, -50.6}, {194.1, -180.5, -67.5}, {259.7, -208.6, -80.5}};

constexpr int kBisectionSteps = 40;
constexpr double kMaxPitchDeflection = 40.0 * kDeg;  // search bound, beyond what any fold range gives
constexpr double kGainStep = 2.0 * kDeg;             // finite difference step of the local gains
constexpr double kTiny = 1e-9;

Vec3 lookUp(const double (&table)[kPoints][3], double fold) {
    const double x = std::clamp((fold - kFirstFold) / kFoldStep, 0.0, static_cast<double>(kPoints - 1));
    const int i = std::min(static_cast<int>(x), kPoints - 2);
    const double f = x - i;
    return {table[i][0] + f * (table[i + 1][0] - table[i][0]), table[i][1] + f * (table[i + 1][1] - table[i][1]),
            table[i][2] + f * (table[i + 1][2] - table[i][2])};
}

// Moment per unit q [m^3] of four folds, relative to the table's own trim.
Vec3 tableMoment(const double (&angle)[kFlapCount]) {
    const Vec3 fl = lookUp(kForwardLeft, angle[0]);
    const Vec3 fr = lookUp(kForwardLeft, angle[1]);
    const Vec3 al = lookUp(kAftLeft, angle[2]);
    const Vec3 ar = lookUp(kAftLeft, angle[3]);
    return {fl.x - fr.x + al.x - ar.x, fl.y + fr.y + al.y + ar.y, fl.z - fr.z + al.z - ar.z};
}

}  // namespace

FlapAllocator::FlapAllocator(const ShipConfig& ship) : FlapAllocator(ship, Config{}) {}

FlapAllocator::FlapAllocator(const ShipConfig& ship, const Config& config) : ship_(ship), config_(config) {}

Vec3 FlapAllocator::modelTorque(const double (&angle)[kFlapCount], double q) const {
    const ShipFlapConfig& f = ship_.flaps;
    const double trim[kFlapCount] = {f.trimForward, f.trimForward, f.trimAft, f.trimAft};
    return q * (tableMoment(angle) - tableMoment(trim));
}

void FlapAllocator::pitchFolds(double deflection, double (&angle)[kFlapCount]) const {
    const ShipFlapConfig& f = ship_.flaps;
    const double low = f.minFold + config_.rollReserve;
    const double high = f.maxFold - config_.rollReserve;
    double forward = std::clamp(f.trimForward + deflection * ShipFlapConfig::kPitchPattern[0], low, high);
    double aft = std::clamp(f.trimAft + deflection * ShipFlapConfig::kPitchPattern[2], low, high);
    if (0.5 * (forward + aft) < f.minMeanFold) {
        double& lower = forward < aft ? forward : aft;
        const double other = forward < aft ? aft : forward;
        lower = 2.0 * f.minMeanFold - other;
    }
    angle[0] = angle[1] = forward;
    angle[2] = angle[3] = aft;
}

double FlapAllocator::pitchDeflectionFor(double pitchPerPressure) const {
    // M_y rises with the deflection (every fold in range is above the drag peak): bisect.
    double low = -kMaxPitchDeflection;
    double high = kMaxPitchDeflection;
    for (int i = 0; i < kBisectionSteps; ++i) {
        const double middle = 0.5 * (low + high);
        double angle[kFlapCount];
        pitchFolds(middle, angle);
        if (modelTorque(angle, 1.0).y < pitchPerPressure) {
            low = middle;
        } else {
            high = middle;
        }
    }
    return 0.5 * (low + high);
}

FlapAllocator::Result FlapAllocator::allocate(const Vec3& torque, double dynamicPressure) const {
    return allocate(torque, dynamicPressure, 0.0);
}

FlapAllocator::Result FlapAllocator::allocate(const Vec3& torque, double dynamicPressure,
                                              double pitchCenter) const {
    const ShipFlapConfig& f = ship_.flaps;
    Result result;
    if (!(dynamicPressure >= config_.minDynamicPressure) || dynamicPressure <= 0.0) {
        pitchFolds(0.0, result.angle);
        result.residualTorque = torque;
        return result;
    }
    const Vec3 wanted = (1.0 / dynamicPressure) * torque;  // [m^3]

    // Pitch first.
    const double unlimited = pitchDeflectionFor(wanted.y);
    const double deflection = std::clamp(unlimited, pitchCenter - f.pitchBudget, pitchCenter + f.pitchBudget);
    double center[kFlapCount];
    pitchFolds(deflection, center);
    const Vec3 base = modelTorque(center, 1.0);
    result.pitchSaturated = std::abs(deflection - unlimited) > 1e-6 ||
                            std::abs(base.y - wanted.y) > 1.0;  // 1 m^3: the folds are at their limit

    // Local yaw and roll gains at this pitch deflection (left and right equal, so the pitch
    // deflection itself makes no M_x or M_z).
    Vec3 yawGain;
    Vec3 rollGain;
    for (int axis = 0; axis < 2; ++axis) {
        const double* pattern = axis == 0 ? ShipFlapConfig::kYawPattern : ShipFlapConfig::kRollPattern;
        double plus[kFlapCount];
        double minus[kFlapCount];
        for (int i = 0; i < kFlapCount; ++i) {
            plus[i] = center[i] + kGainStep * pattern[i];
            minus[i] = center[i] - kGainStep * pattern[i];
        }
        const Vec3 gain = (0.5 / kGainStep) * (modelTorque(plus, 1.0) - modelTorque(minus, 1.0));
        (axis == 0 ? yawGain : rollGain) = gain;
    }

    // Roll before heading: for any yaw amplitude y the roll amplitude that keeps M_z exact is
    // r = r0 + k y. Every limit is then an interval of y.
    const double r0 = rollGain.z > kTiny ? (wanted.z - base.z) / rollGain.z : 0.0;
    const double k = rollGain.z > kTiny ? -yawGain.z / rollGain.z : 0.0;
    const double effectiveYaw = yawGain.x + rollGain.x * k;  // M_x per y with M_z held
    const double yDesired = std::abs(effectiveYaw) > 1.0 ? (wanted.x - base.x - rollGain.x * r0) / effectiveYaw : 0.0;

    double yLow = -f.yawBudget;
    double yHigh = f.yawBudget;
    bool feasible = true;
    // Requires lowest <= offset + slope * y <= highest.
    const auto limitYaw = [&](double offset, double slope, double lowest, double highest) {
        if (std::abs(slope) < kTiny) {
            feasible = feasible && offset >= lowest - kTiny && offset <= highest + kTiny;
            return;
        }
        const double a = (lowest - offset) / slope;
        const double b = (highest - offset) / slope;
        yLow = std::max(yLow, std::min(a, b));
        yHigh = std::min(yHigh, std::max(a, b));
    };
    limitYaw(r0, k, -f.rollBudget, f.rollBudget);
    for (int i = 0; i < kFlapCount; ++i) {
        const double ry = ShipFlapConfig::kRollPattern[i];
        limitYaw(center[i] + ry * r0, ShipFlapConfig::kYawPattern[i] + ry * k, f.minFold, f.maxFold);
    }

    double y = 0.0;
    double r = 0.0;
    if (feasible && yLow <= yHigh) {
        y = std::clamp(yDesired, yLow, yHigh);
        r = r0 + k * y;
    } else {
        // Roll alone does not fit: give it all the room there is and no heading.
        double limit = f.rollBudget;
        for (int i = 0; i < kFlapCount; ++i) {
            const double direction = ShipFlapConfig::kRollPattern[i] * (r0 >= 0.0 ? 1.0 : -1.0);
            limit = std::min(limit, direction > 0.0 ? f.maxFold - center[i] : center[i] - f.minFold);
        }
        limit = std::max(0.0, limit);
        r = std::clamp(r0, -limit, limit);
        result.rollSaturated = true;
    }
    result.yawSaturated = std::abs(y - yDesired) > 1e-9;

    // One correction of the roll for the table's curvature away from the pitch deflection.
    if (!result.rollSaturated && rollGain.z > kTiny) {
        double folds[kFlapCount];
        for (int i = 0; i < kFlapCount; ++i) {
            folds[i] = std::clamp(center[i] + ShipFlapConfig::kYawPattern[i] * y +
                                      ShipFlapConfig::kRollPattern[i] * r,
                                  f.minFold, f.maxFold);
        }
        const double corrected = r + (wanted.z - modelTorque(folds, 1.0).z) / rollGain.z;
        // With y held, every flap allows an interval of r; the present r is inside all of them.
        double lowest = -f.rollBudget;
        double highest = f.rollBudget;
        for (int i = 0; i < kFlapCount; ++i) {
            const double other = center[i] + ShipFlapConfig::kYawPattern[i] * y;
            const double sign = ShipFlapConfig::kRollPattern[i];
            const double toMin = sign * (f.minFold - other);
            const double toMax = sign * (f.maxFold - other);
            lowest = std::max(lowest, std::min(toMin, toMax));
            highest = std::min(highest, std::max(toMin, toMax));
        }
        if (lowest <= highest) {
            r = std::clamp(corrected, lowest, highest);
        }
    }

    for (int i = 0; i < kFlapCount; ++i) {
        result.angle[i] = std::clamp(center[i] + ShipFlapConfig::kYawPattern[i] * y +
                                         ShipFlapConfig::kRollPattern[i] * r,
                                     f.minFold, f.maxFold);
    }
    result.achievedTorque = modelTorque(result.angle, dynamicPressure);
    result.residualTorque = torque - result.achievedTorque;
    return result;
}

Vec3 FlapAllocator::authority(double dynamicPressure) const {
    if (!(dynamicPressure >= config_.minDynamicPressure) || dynamicPressure <= 0.0) {
        return {};
    }
    const double large = 1.0e4 * dynamicPressure;  // far beyond any budget [N m]
    Vec3 out;
    out.y = std::min(std::abs(allocate({0.0, large, 0.0}, dynamicPressure).achievedTorque.y),
                     std::abs(allocate({0.0, -large, 0.0}, dynamicPressure).achievedTorque.y));
    out.x = std::min(std::abs(allocate({large, 0.0, 0.0}, dynamicPressure).achievedTorque.x),
                     std::abs(allocate({-large, 0.0, 0.0}, dynamicPressure).achievedTorque.x));
    // Roll with the heading torque it brings cancelled, within the budgets (the clamp case of
    // allocate() would not cancel it).
    const ShipFlapConfig& flaps = ship_.flaps;
    const double ratio = -flaps.rollPatternYaw / flaps.yawGain;  // y per r with M_x zero
    const double r = std::min(flaps.rollBudget, flaps.yawBudget / std::max(std::abs(ratio), kTiny));
    out.z = dynamicPressure * r * (flaps.rollGain + flaps.yawPatternRoll * ratio);
    return out;
}

}  // namespace fsw::ship
