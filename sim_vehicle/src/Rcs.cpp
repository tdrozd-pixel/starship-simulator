#include "sim/vehicle/Rcs.hpp"

#include <algorithm>
#include <cmath>

namespace sim::vehicle {

Eigen::Vector3d rcsThrusterPosition(const RcsParams& params, int i) {
    const auto k = static_cast<std::size_t>(i);
    return {params.radius[k] * std::cos(params.azimuth[k]), params.radius[k] * std::sin(params.azimuth[k]),
            params.height[k]};
}

Eigen::Vector3d rcsThrusterForce(const RcsParams& params, int i) {
    const auto k = static_cast<std::size_t>(i);
    return -params.ratedThrust[k] * Eigen::Vector3d(params.exhaustX[k], params.exhaustY[k], params.exhaustZ[k]);
}

double rcsSupplyPressure(const RcsParams& params, int supply, double gasMass) {
    const auto j = static_cast<std::size_t>(supply);
    // Isothermal ullage of fixed volume (placeholder).
    return params.referencePressure[j] * std::max(0.0, gasMass) / params.gasMassAtReference[j];
}

double rcsThrustScale(const RcsParams& params, int supply, double gasMass) {
    const auto j = static_cast<std::size_t>(supply);
    const double pressure = rcsSupplyPressure(params, supply, gasMass);  // [Pa]
    if (!(pressure > params.cutoffPressure[j])) {
        return 0.0;
    }
    return std::min(pressure / params.referencePressure[j], 1.0);
}

void RcsValveDriver::reset() {
    drive_ = {};
    pending_ = {};
    pendingAt_ = {};
    openedAt_ = {};
}

void RcsValveDriver::update(const RcsParams& params, double t, bool commanded,
                            const std::array<bool, kRcsThrusterCapacity>& command,
                            const std::array<RcsFault, kRcsThrusterCapacity>& fault) {
    constexpr double kTimeSlack = 1e-9;  // [s] rounding of step * dt
    const int count = std::clamp(params.count, 0, kRcsThrusterCapacity);
    for (int i = 0; i < count; ++i) {
        const auto k = static_cast<std::size_t>(i);
        if (fault[k] == RcsFault::StuckOff) {
            drive_[k] = false;
            pending_[k] = false;
            continue;
        }
        if (fault[k] == RcsFault::StuckOn) {
            if (!drive_[k]) {
                drive_[k] = true;
                openedAt_[k] = t;
            }
            pending_[k] = false;
            continue;
        }
        // A due change happens first, so a pulse that ends exactly as the delay runs out opens.
        if (pending_[k] && t >= pendingAt_[k] - kTimeSlack) {
            pending_[k] = false;
            drive_[k] = !drive_[k];
            if (drive_[k]) {
                openedAt_[k] = t;
            }
        }
        const bool wanted = commanded && command[k];
        if (wanted == drive_[k]) {
            pending_[k] = false;  // the command went back before the delay ran out
        } else if (!pending_[k]) {
            pending_[k] = true;
            pendingAt_[k] = drive_[k] ? std::max(t + params.valveCloseDelay, openedAt_[k] + params.minOnTime)
                                      : t + params.valveOpenDelay;
        }
    }
}

}  // namespace sim::vehicle
