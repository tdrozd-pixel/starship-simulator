#include "fsw/ship/RcsAllocator.hpp"

#include <utility>

namespace fsw::ship {

namespace {

// The linear program, solved by a bounded-variable simplex of fixed size:
//   maximize   sum_k w_k lambda_k - sum_j c_j d_j - penalty (net force)
//   subject to sum_j T_kj d_j - lambda_k t_k = 0        (torque axes k = x, y, z)
//              sum_j F_kj d_j - f+_k + f-_k = 0          (force axes k = x, y)
//              0 <= d_j <= 1, 0 <= lambda_k <= 1, f >= 0
// lambda_k is the met fraction of the request t_k on axis k. Everything at zero is feasible, so
// the simplex starts from five artificial variables fixed at zero. Bland's rule prevents cycling.
constexpr int kRows = 5;
constexpr int kThrusters = kRcsThrusterCapacity;
constexpr int kLambda = kThrusters;             // 3 columns
constexpr int kSlack = kLambda + 3;             // 4 columns
constexpr int kArtificial = kSlack + 4;         // kRows columns
constexpr int kColumns = kArtificial + kRows;
constexpr int kMaxIterations = 200;
constexpr double kEps = 1e-9;
constexpr double kMinOffTime = 0.02;  // [s] longer than the valve closing delay
constexpr double kUnbounded = 1e30;

constexpr double kTorqueUnit = 1.0e5;  // [N m] scaling of the torque rows
constexpr double kForceUnit = 25.0e3;  // [N] scaling of the force rows
constexpr double kFlowUnit = 36.4;     // [kg/s] one 25 kN thruster
// Priority of the axes (x heading, y pitch, z roll): pitch, then roll, then heading. All far
// above the cost of gas and net force.
constexpr double kAxisWeight[3] = {1.0e3, 1.0e4, 4.0e3};
// A larger request than this is the same as this [N m]: far beyond what the thrusters can do.
constexpr double kMaxRequest = 3.0e6;

// Solves m x = b (kRows square) by Gaussian elimination with partial pivoting.
bool solveLinear(double (&m)[kRows][kRows], double (&b)[kRows], double (&x)[kRows]) {
    for (int c = 0; c < kRows; ++c) {
        int pivot = c;
        for (int r = c + 1; r < kRows; ++r) {
            if (std::abs(m[r][c]) > std::abs(m[pivot][c])) {
                pivot = r;
            }
        }
        if (std::abs(m[pivot][c]) < 1e-12) {
            return false;
        }
        if (pivot != c) {
            for (int k = 0; k < kRows; ++k) {
                std::swap(m[c][k], m[pivot][k]);
            }
            std::swap(b[c], b[pivot]);
        }
        for (int r = c + 1; r < kRows; ++r) {
            const double factor = m[r][c] / m[c][c];
            for (int k = c; k < kRows; ++k) {
                m[r][k] -= factor * m[c][k];
            }
            b[r] -= factor * b[c];
        }
    }
    for (int r = kRows - 1; r >= 0; --r) {
        double sum = b[r];
        for (int k = r + 1; k < kRows; ++k) {
            sum -= m[r][k] * x[k];
        }
        x[r] = sum / m[r][r];
    }
    return true;
}

}  // namespace

RcsAllocator::RcsAllocator(const ShipConfig& ship) : RcsAllocator(ship, Config{}) {}

RcsAllocator::RcsAllocator(const ShipConfig& ship, const Config& config) : ship_(ship), config_(config) { reset(); }

void RcsAllocator::solve(const Vec3& wanted, double cgHeight, const double (&scale)[kRcsSupplyCount],
                         const bool (&usable)[kRcsThrusterCapacity], double forcePenalty,
                         double (&duty)[kRcsThrusterCapacity], double (&fraction)[3]) const {
    const ShipRcsConfig& rcs = ship_.rcs;
    double column[kColumns][kRows] = {};
    double cost[kColumns] = {};
    double upper[kColumns] = {};

    for (int j = 0; j < kThrusters; ++j) {
        if (j >= rcs.count || !usable[j]) {
            continue;
        }
        const int supply = static_cast<int>(rcs.supply[j]);
        const Vec3 torque = (scale[supply] / kTorqueUnit) * rcs.torque(j, cgHeight);
        const Vec3 force = (scale[supply] / kForceUnit) * rcs.force(j);
        column[j][0] = torque.x;
        column[j][1] = torque.y;
        column[j][2] = torque.z;
        column[j][3] = force.x;
        column[j][4] = force.y;
        const double flow = rcs.thrust[j] * scale[supply] / (rcs.isp * ship_.gravity);  // [kg/s]
        const double penalty = rcs.supply[j] == RcsSupply::Header ? config_.headerGasPenalty : 1.0;
        cost[j] = -penalty * flow / kFlowUnit;
        upper[j] = 1.0;
    }
    const double request[3] = {std::clamp(wanted.x, -kMaxRequest, kMaxRequest),
                               std::clamp(wanted.y, -kMaxRequest, kMaxRequest),
                               std::clamp(wanted.z, -kMaxRequest, kMaxRequest)};
    for (int k = 0; k < 3; ++k) {
        if (std::abs(request[k]) > 1.0) {  // [N m]
            column[kLambda + k][k] = -request[k] / kTorqueUnit;
            cost[kLambda + k] = kAxisWeight[k];
            upper[kLambda + k] = 1.0;
        }
    }
    for (int k = 0; k < 2; ++k) {
        column[kSlack + 2 * k][3 + k] = -1.0;
        column[kSlack + 2 * k + 1][3 + k] = 1.0;
        for (int s = 0; s < 2; ++s) {
            cost[kSlack + 2 * k + s] = -forcePenalty;
            upper[kSlack + 2 * k + s] = kUnbounded;
        }
    }

    int basis[kRows];
    double value[kColumns] = {};
    bool inBasis[kColumns] = {};
    for (int r = 0; r < kRows; ++r) {
        basis[r] = kArtificial + r;
        column[kArtificial + r][r] = 1.0;
        inBasis[kArtificial + r] = true;
    }

    for (int iteration = 0; iteration < kMaxIterations; ++iteration) {
        // Prices: B^T pi = c_B.
        double m[kRows][kRows];
        double b[kRows];
        double price[kRows] = {};
        for (int r = 0; r < kRows; ++r) {
            for (int k = 0; k < kRows; ++k) {
                m[r][k] = column[basis[r]][k];
            }
            b[r] = cost[basis[r]];
        }
        if (!solveLinear(m, b, price)) {
            break;
        }
        int entering = -1;
        double direction = 0.0;
        for (int j = 0; j < kArtificial && entering < 0; ++j) {
            if (inBasis[j] || upper[j] <= 0.0) {
                continue;
            }
            double reduced = cost[j];
            for (int k = 0; k < kRows; ++k) {
                reduced -= price[k] * column[j][k];
            }
            const bool atUpper = value[j] > 0.0;
            if (!atUpper && reduced > kEps) {
                entering = j;
                direction = 1.0;
            } else if (atUpper && reduced < -kEps) {
                entering = j;
                direction = -1.0;
            }
        }
        if (entering < 0) {
            break;  // optimal
        }
        // How the basic variables move: B alpha = a_entering.
        double alpha[kRows] = {};
        for (int r = 0; r < kRows; ++r) {
            for (int k = 0; k < kRows; ++k) {
                m[r][k] = column[basis[k]][r];
            }
            b[r] = column[entering][r];
        }
        if (!solveLinear(m, b, alpha)) {
            break;
        }
        double step = upper[entering];  // a bound flip
        int leaving = -1;
        double leavingValue = 0.0;
        for (int r = 0; r < kRows; ++r) {
            const double rate = -direction * alpha[r];
            const int v = basis[r];
            double limit = kUnbounded;
            double bound = 0.0;
            if (rate < -kEps) {
                limit = std::max(0.0, value[v]) / -rate;
            } else if (rate > kEps && upper[v] < kUnbounded) {
                limit = std::max(0.0, upper[v] - value[v]) / rate;
                bound = upper[v];
            }
            if (limit < step - kEps || (limit <= step + kEps && leaving >= 0 && v < basis[leaving])) {
                step = std::min(step, limit);
                leaving = r;
                leavingValue = bound;
            }
        }
        if (step >= kUnbounded) {
            break;
        }
        for (int r = 0; r < kRows; ++r) {
            value[basis[r]] -= direction * alpha[r] * step;
        }
        value[entering] += direction * step;
        if (leaving >= 0) {
            const int out = basis[leaving];
            value[out] = leavingValue;
            inBasis[out] = false;
            basis[leaving] = entering;
            inBasis[entering] = true;
        } else {
            value[entering] = direction > 0.0 ? upper[entering] : 0.0;
        }
    }

    for (int j = 0; j < kThrusters; ++j) {
        duty[j] = std::clamp(value[j], 0.0, upper[j]);
    }
    for (int k = 0; k < 3; ++k) {
        fraction[k] = upper[kLambda + k] > 0.0 ? std::clamp(value[kLambda + k], 0.0, 1.0) : 1.0;
    }
}

void RcsAllocator::refreshAvailable(double cgHeight, const double (&scale)[kRcsSupplyCount],
                                    const bool (&usable)[kRcsThrusterCapacity]) {
    bool changed = !availableKnown_ || std::abs(cgHeight - availableCg_) > 0.05;  // [m]
    for (int s = 0; s < kRcsSupplyCount; ++s) {
        changed = changed || std::abs(scale[s] - availableScale_[s]) > 0.005;
    }
    for (int j = 0; j < kRcsThrusterCapacity; ++j) {
        changed = changed || usable[j] != availableUsable_[j];
    }
    if (!changed) {
        return;
    }
    availableKnown_ = true;
    availableCg_ = cgHeight;
    for (int s = 0; s < kRcsSupplyCount; ++s) {
        availableScale_[s] = scale[s];
    }
    for (int j = 0; j < kRcsThrusterCapacity; ++j) {
        availableUsable_[j] = usable[j];
    }
    // Largest pure torque per axis and sign (net force free).
    for (int axis = 0; axis < 3; ++axis) {
        for (int sign = -1; sign <= 1; sign += 2) {
            Vec3 wanted;
            double& component = axis == 0 ? wanted.x : (axis == 1 ? wanted.y : wanted.z);
            component = sign * kMaxRequest;
            double duty[kRcsThrusterCapacity];
            double fraction[3];
            solve(wanted, cgHeight, scale, usable, 0.0, duty, fraction);
            Vec3& available = sign > 0 ? availablePositive_ : availableNegative_;
            double& out = axis == 0 ? available.x : (axis == 1 ? available.y : available.z);
            out = fraction[axis] * kMaxRequest;
        }
    }
}

RcsAllocation RcsAllocator::update(const RcsRequest& request, double dt) {
    const ShipRcsConfig& rcs = ship_.rcs;
    RcsAllocation result;

    // Supplies: thrust follows the measured pressure.
    double scale[kRcsSupplyCount];
    bool supplyUsable[kRcsSupplyCount];
    for (int s = 0; s < kRcsSupplyCount; ++s) {
        const double reference = rcs.referencePressure[s];
        const bool measured = request.feedback.supplyValid[s];
        const double pressure = measured ? request.feedback.supplyPressure[s] : reference;
        scale[s] = std::clamp(pressure / reference, 0.0, 1.0);
        result.supplyLow[s] = pressure < config_.reservePressureFraction * reference;
        supplyUsable[s] = pressure > rcs.cutoffPressure[s] && (request.essential || !result.supplyLow[s]);
    }
    bool usable[kRcsThrusterCapacity] = {};
    for (int j = 0; j < rcs.count; ++j) {
        usable[j] = !request.unhealthy[j] && supplyUsable[static_cast<int>(rcs.supply[j])];
    }

    if (!request.enabled) {
        reset();
        result.averageResidual = request.torque;
    }

    refreshAvailable(request.cgHeight, scale, usable);
    result.availablePositive = availablePositive_;
    result.availableNegative = availableNegative_;
    if (!request.enabled) {
        return result;
    }

    // Deadband with hysteresis.
    const auto above = [&](double factor) {
        return std::abs(request.torque.x) > factor * config_.deadband.x ||
               std::abs(request.torque.y) > factor * config_.deadband.y ||
               std::abs(request.torque.z) > factor * config_.deadband.z;
    };
    engaged_ = engaged_ ? above(1.0) : above(config_.engageFactor);

    double duty[kRcsThrusterCapacity] = {};
    if (engaged_) {
        double fraction[3];
        solve(request.torque, request.cgHeight, scale, usable, config_.forcePenalty, duty, fraction);
        result.saturated = fraction[0] < 0.999 || fraction[1] < 0.999 || fraction[2] < 0.999;
    }

    // Pulse modulation: an accumulator of wanted on time per thruster. A pulse starts at half the
    // minimum pulse and lasts at least the minimum pulse; what it delivers is charged against the
    // accumulator, so the average follows the duty.
    // The valve (docs/rcs_design.md, section 6) opens valveOpenDelay after the command, closes
    // valveCloseDelay after it ends and stays driven for at least minPulseTime. So a command of
    // length T >= minPulseTime delivers max(minPulseTime, T - (openDelay - closeDelay)), a command
    // shorter than the opening delay (one 10 ms cycle) delivers nothing, and a gap shorter than the
    // closing delay merges two pulses. Hence: commands of at least minPulseTime, gaps of at least
    // kMinOffTime, and the accumulator is charged with what the valve delivers.
    Vec3 average;
    const double startAt = 0.5 * rcs.minPulseTime;
    const double valveLoss = rcs.valveOpenDelay - rcs.valveCloseDelay;
    // Delivered minus commanded is minus this for a command of length `elapsed`.
    const auto notDelivered = [&](double elapsed) {
        return std::clamp(elapsed - rcs.minPulseTime, 0.0, valveLoss);
    };
    for (int j = 0; j < kRcsThrusterCapacity; ++j) {
        if (!usable[j]) {
            on_[j] = false;
            pendingOnTime_[j] = 0.0;
            onElapsed_[j] = 0.0;
            offElapsed_[j] = kMinOffTime;
            continue;
        }
        const int supply = static_cast<int>(rcs.supply[j]);
        average = average + (duty[j] * scale[supply]) * rcs.torque(j, request.cgHeight);
        if (!engaged_) {
            pendingOnTime_[j] = std::min(pendingOnTime_[j], 0.0);
        } else if (duty[j] > 1e-6) {
            pendingOnTime_[j] += duty[j] * dt;
        } else if (!on_[j]) {
            pendingOnTime_[j] *= std::max(0.0, 1.0 - dt / config_.idleLeakTime);
        }
        if (on_[j] && onElapsed_[j] >= rcs.minPulseTime - 1e-9 &&
            pendingOnTime_[j] + notDelivered(onElapsed_[j]) < 0.5 * dt) {
            on_[j] = false;
            offElapsed_[j] = 0.0;
            pendingOnTime_[j] += notDelivered(onElapsed_[j]);
        }
        if (!on_[j] && engaged_ && duty[j] > 1e-6 && offElapsed_[j] >= kMinOffTime - 1e-9 &&
            pendingOnTime_[j] >= startAt) {
            on_[j] = true;
            onElapsed_[j] = 0.0;
        }
        if (on_[j]) {
            pendingOnTime_[j] -= dt;
            onElapsed_[j] += dt;
        } else {
            offElapsed_[j] = std::min(offElapsed_[j] + dt, kMinOffTime);
        }
        pendingOnTime_[j] = std::clamp(pendingOnTime_[j], -rcs.minPulseTime, rcs.minPulseTime + dt);

        result.open[j] = on_[j];
        if (on_[j]) {
            result.achievedTorque = result.achievedTorque + scale[supply] * rcs.torque(j, request.cgHeight);
            result.netForceBody = result.netForceBody + scale[supply] * rcs.force(j);
            result.gasFlow += rcs.thrust[j] * scale[supply] / (rcs.isp * ship_.gravity);
        }
    }
    result.averageResidual = request.torque - average;
    return result;
}

void RcsAllocator::reset() {
    // The cached available torques are a pure function of their inputs and stay.
    engaged_ = false;
    for (int i = 0; i < kRcsThrusterCapacity; ++i) {
        pendingOnTime_[i] = 0.0;
        onElapsed_[i] = 0.0;
        offElapsed_[i] = 1.0;  // free to start
        on_[i] = false;
    }
}

}  // namespace fsw::ship
