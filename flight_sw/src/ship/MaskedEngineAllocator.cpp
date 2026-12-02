// Torque allocation for any subset of the sea-level engines. Interface and required behavior:
// fsw/ship/MaskedEngineAllocator.hpp.
//
// Small-angle model used to solve for the gimbals (the reported residual uses the exact force
// directions). With engine i at (x_i, y_i, -L) from the CG, thrust T_i along about +z and lateral
// force (f_xi, f_yi):
//   M_x =  sum y_i T_i + L sum f_yi
//   M_y = -sum x_i T_i - L sum f_xi
//   M_z =  sum (x_i f_yi - y_i f_xi)
// The first two fix the lateral force sums (including the trim of an off-center engine set). The
// lateral forces are the sum split in proportion to T_i plus a tangential pattern k (-(y_i - yb),
// x_i - xb) about the engine centroid (xb, yb), which changes M_z only. For an off-center set a
// common lateral force makes roll torque, so k also cancels that coupling. For the pair {1, 2} the
// tangential pattern is the differential y gimbal; one engine has no pattern (no roll authority).
#include "fsw/ship/MaskedEngineAllocator.hpp"

namespace fsw::ship {
namespace {

constexpr double kMinLever = 1.0;          // [m] below this the geometry is meaningless
constexpr double kMinEngineThrust = 1.0;   // [N]
constexpr double kMinSpread = 1e-6;        // [m^2] an engine set with less spread has no pattern

// Largest s in [0, 1] with |base + s * delta| <= cap (2D). 0 when the base alone is outside.
double scaleToCircle(double baseX, double baseY, double deltaX, double deltaY, double cap) {
    const double a = deltaX * deltaX + deltaY * deltaY;
    const double fullX = baseX + deltaX;
    const double fullY = baseY + deltaY;
    if (fullX * fullX + fullY * fullY <= cap * cap || a <= 0.0) {
        return 1.0;
    }
    const double b = 2.0 * (baseX * deltaX + baseY * deltaY);
    const double c = baseX * baseX + baseY * baseY - cap * cap;
    const double disc = b * b - 4.0 * a * c;
    if (disc <= 0.0) {
        return 0.0;
    }
    return std::clamp((-b + std::sqrt(disc)) / (2.0 * a), 0.0, 1.0);
}

}  // namespace

MaskedEngineAllocator::MaskedEngineAllocator(const ShipConfig& ship) : MaskedEngineAllocator(ship, Config{}) {}

MaskedEngineAllocator::MaskedEngineAllocator(const ShipConfig& ship, const Config& config)
    : ship_(ship), config_(config) {}

double MaskedEngineAllocator::minThrust(EngineMask mask, double ambientPressure) const {
    const ShipEngineConfig& e = ship_.engines;
    return engineCountInMask(mask) *
           std::max(0.0, e.minThrottle * e.vacuumThrust - ambientPressure * e.nozzleExitArea);
}

double MaskedEngineAllocator::maxThrust(EngineMask mask, double ambientPressure) const {
    const ShipEngineConfig& e = ship_.engines;
    return engineCountInMask(mask) * std::max(0.0, e.vacuumThrust - ambientPressure * e.nozzleExitArea);
}

MaskedEngineAllocator::Result MaskedEngineAllocator::allocate(const Request& request) const {
    constexpr int kN = kSeaLevelEngineCount;
    const ShipEngineConfig& e = ship_.engines;
    Result out;
    out.residualTorque = request.torque;
    const int count = engineCountInMask(request.mask);
    const double lever = request.cgHeight - e.gimbalHeight;  // [m] L
    if (count == 0 || lever < kMinLever || e.vacuumThrust <= 0.0) {
        return out;
    }

    // Common throttle for the wanted thrust.
    const double loss = request.ambientPressure * e.nozzleExitArea;  // [N] per engine
    const double thrustLow = std::max(kMinEngineThrust, e.minThrottle * e.vacuumThrust - loss);  // [N]
    const double thrustHigh = std::max(thrustLow, e.vacuumThrust - loss);                        // [N]
    const double wanted = request.totalThrust / count;
    const double common = std::clamp(wanted, thrustLow, thrustHigh);
    out.thrustLimited = std::abs(common - wanted) > 1.0;

    bool active[kN] = {};
    double x[kN] = {};
    double y[kN] = {};
    double thrust[kN] = {};  // [N]
    double xBar = 0.0;
    double yBar = 0.0;
    for (int i = 0; i < kN; ++i) {
        const double azimuth = e.azimuth0 + 2.0 * kPi * i / kN;
        x[i] = e.ringRadius * std::cos(azimuth);
        y[i] = e.ringRadius * std::sin(azimuth);
        active[i] = engineInMask(request.mask, i);
        if (active[i]) {
            thrust[i] = common;
            xBar += x[i] / count;
            yBar += y[i] / count;
        }
    }
    double sxx = 0.0;  // [m^2] spread about the centroid
    double syy = 0.0;
    for (int i = 0; i < kN; ++i) {
        if (active[i]) {
            sxx += (x[i] - xBar) * (x[i] - xBar);
            syy += (y[i] - yBar) * (y[i] - yBar);
        }
    }
    const double spread = sxx + syy;  // [m^2]

    const double rollBudget = spread > kMinSpread ? std::clamp(config_.rollGimbalBudget, 0.0, e.gimbalLimit) : 0.0;
    // The sine of the gimbal cone left for pitch, yaw, trim and the roll coupling.
    const double cap = std::sin(std::max(0.0, e.gimbalLimit - rollBudget));
    const double rollCap = std::sin(rollBudget);

    // Lateral force of engine i for given wanted torques with the common thrust, as a fraction of T_i.
    // withTorque false: the trim alone (zero torque about all axes).
    const auto lateral = [&](double mx, double my, double (&lx)[kN], double (&ly)[kN]) {
        double axial[kN] = {1.0, 1.0, 1.0};  // [] axial share of each thrust, from the previous pass
        for (int pass = 0; pass < 2; ++pass) {
            double momentX = 0.0;  // sum y_i F_zi
            double momentY = 0.0;  // sum x_i F_zi
            double total = 0.0;
            for (int i = 0; i < kN; ++i) {
                momentX += y[i] * thrust[i] * axial[i];
                momentY += x[i] * thrust[i] * axial[i];
                total += thrust[i];
            }
            const double sumFx = -(my + momentY) / lever;
            const double sumFy = (mx - momentX) / lever;
            double fx[kN] = {};
            double fy[kN] = {};
            double coupled = 0.0;  // [N m] roll torque of the common part
            for (int i = 0; i < kN; ++i) {
                if (!active[i]) {
                    continue;
                }
                fx[i] = sumFx * thrust[i] / total;
                fy[i] = sumFy * thrust[i] / total;
                coupled += x[i] * fy[i] - y[i] * fx[i];
            }
            const double k = spread > kMinSpread ? -coupled / spread : 0.0;
            for (int i = 0; i < kN; ++i) {
                lx[i] = active[i] ? (fx[i] - k * (y[i] - yBar)) / thrust[i] : 0.0;
                ly[i] = active[i] ? (fy[i] + k * (x[i] - xBar)) / thrust[i] : 0.0;
                axial[i] = std::sqrt(std::max(0.0, 1.0 - lx[i] * lx[i] - ly[i] * ly[i]));
            }
        }
    };

    // Differential throttle for the pitch and heading torque the gimbal cone cannot make. Only an
    // engine set with spread about an axis can use it (the pair {1, 2}: pitch only).
    double trimX[kN] = {};
    double trimY[kN] = {};
    double fullX[kN] = {};
    double fullY[kN] = {};
    lateral(0.0, 0.0, trimX, trimY);
    lateral(request.torque.x, request.torque.y, fullX, fullY);
    double share = 1.0;  // fraction of the torque dependent gimbal that fits the cone
    for (int i = 0; i < kN; ++i) {
        if (active[i]) {
            share = std::min(share, scaleToCircle(trimX[i], trimY[i], fullX[i] - trimX[i], fullY[i] - trimY[i], cap));
        }
    }
    double gimbalX[kN] = {};  // lateral force over thrust
    double gimbalY[kN] = {};
    for (int i = 0; i < kN; ++i) {
        gimbalX[i] = trimX[i] + share * (fullX[i] - trimX[i]);
        gimbalY[i] = trimY[i] + share * (fullY[i] - trimY[i]);
    }
    out.gimbalSaturated = share < 1.0;
    if (out.gimbalSaturated && count > 1) {
        const double missingX = (1.0 - share) * request.torque.x;  // [N m]
        const double missingY = (1.0 - share) * request.torque.y;
        const double a = syy > kMinSpread ? missingX / syy : 0.0;  // dT_i = a (y_i - yb) - b (x_i - xb)
        const double b = sxx > kMinSpread ? missingY / sxx : 0.0;
        double delta[kN] = {};
        double scale = 1.0;
        for (int i = 0; i < kN; ++i) {
            if (!active[i]) {
                continue;
            }
            delta[i] = a * (y[i] - yBar) - b * (x[i] - xBar);
            const double room = delta[i] > 0.0 ? thrustHigh - common : common - thrustLow;
            if (std::abs(delta[i]) > std::max(0.0, room)) {
                scale = std::min(scale, std::max(0.0, room) / std::abs(delta[i]));
            }
        }
        for (int i = 0; i < kN; ++i) {
            if (active[i] && scale * std::abs(delta[i]) > 1.0) {
                thrust[i] = common + scale * delta[i];
                out.differentialThrottleUsed = true;
            }
        }
    }

    // Commanded roll: the tangential pattern, inside its reserved share of the gimbal.
    double rollX[kN] = {};
    double rollY[kN] = {};
    double rollShare = 1.0;
    if (spread > kMinSpread) {
        const double k = request.torque.z / spread;  // [N/m]
        for (int i = 0; i < kN; ++i) {
            if (!active[i]) {
                continue;
            }
            rollX[i] = -k * (y[i] - yBar) / thrust[i];
            rollY[i] = k * (x[i] - xBar) / thrust[i];
            const double size = std::hypot(rollX[i], rollY[i]);
            if (size > rollCap) {
                rollShare = std::min(rollShare, rollCap / size);
            }
        }
        out.rollSaturated = rollShare < 1.0;
    } else {
        out.rollSaturated = request.torque.z != 0.0;
    }

    Vec3 achieved;
    for (int i = 0; i < kN; ++i) {
        if (!active[i]) {
            continue;
        }
        const double lx = gimbalX[i] + rollShare * rollX[i];
        const double ly = gimbalY[i] + rollShare * rollY[i];
        double pitch = -std::asin(std::clamp(ly, -1.0, 1.0));
        double yaw = std::asin(std::clamp(lx / std::cos(pitch), -1.0, 1.0));
        pitch = std::clamp(pitch, -e.gimbalLimit, e.gimbalLimit);
        yaw = std::clamp(yaw, -e.gimbalLimit, e.gimbalLimit);
        out.pitch[i] = pitch;
        out.yaw[i] = yaw;
        out.throttle[i] = std::clamp((thrust[i] + loss) / e.vacuumThrust, e.minThrottle, 1.0);
        out.totalThrust += thrust[i];
        const Vec3 force = thrust[i] * Vec3{std::cos(pitch) * std::sin(yaw), -std::sin(pitch),
                                            std::cos(pitch) * std::cos(yaw)};
        achieved = achieved + cross({x[i], y[i], -lever}, force);
    }
    out.residualTorque = request.torque - achieved;
    return out;
}

}  // namespace fsw::ship
