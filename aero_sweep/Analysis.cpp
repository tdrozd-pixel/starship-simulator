#include "Analysis.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>

namespace aero_sweep {

namespace {

constexpr double kBodyRadius = 4.5;    // [m] 9 m public diameter
constexpr double kBodyLength = 52.0;   // [m] approximate
constexpr double kPropellantDensity = 833.0;  // [kg/m^3] LOX/methane bulk density at O/F 3.6, estimate

// Solid cylinder on the axis, at `offset` from the vehicle CG.
void addColumn(Inertia& inertia, double mass, double radius, double length, double offset) {
    inertia.transverse += mass * (3.0 * radius * radius + length * length) / 12.0 + mass * offset * offset;
    inertia.axial += 0.5 * mass * radius * radius;
}

Inertia dryInertia(const MassCase& c) {
    const double offset = c.dryCgHeight - c.cgHeight();
    Inertia i;
    i.transverse = c.dryMass * (0.5 * kBodyRadius * kBodyRadius + kBodyLength * kBodyLength / 12.0) +
                   c.dryMass * offset * offset;
    i.axial = c.dryMass * kBodyRadius * kBodyRadius;
    return i;
}

}  // namespace

MassCase makeCase(const std::string& name, double headerTonnes, double aftTonnes) {
    MassCase c;
    c.name = name;
    c.headerMass = 1000.0 * headerTonnes;
    c.aftMass = 1000.0 * aftTonnes;
    return c;
}

std::vector<MassCase> studyCases() {
    std::vector<MassCase> cases = {
        makeCase("A20", 0.0, 20.0),  makeCase("H20", 20.0, 0.0),  makeCase("H15A15", 15.0, 15.0),
        makeCase("H20A10", 20.0, 10.0), makeCase("H25A5", 25.0, 5.0), makeCase("H30", 30.0, 0.0),
        makeCase("H20A20", 20.0, 20.0), makeCase("H25A15", 25.0, 15.0), makeCase("H30A10", 30.0, 10.0),
        makeCase("H25A25", 25.0, 25.0), makeCase("H35A15", 35.0, 15.0)};
    // docs/flight10k_plan.md: glide (135 t left) and contact (about 231 t total) loadings.
    cases.push_back(makeCase("G285", 61.0, 74.0));
    cases.push_back(makeCase("C231", 36.6, 44.4));
    MassCase hop = makeCase("HOP", 0.0, 450.0);  // the hop load of HopperParams
    cases.push_back(hop);
    return cases;
}

MassCase findCase(const std::string& name) {
    for (const MassCase& c : studyCases()) {
        if (c.name == name) return c;
    }
    throw std::invalid_argument("unknown mass case: " + name);
}

Inertia inertiaOf(const MassCase& c) {
    const double cg = c.cgHeight();
    Inertia i = dryInertia(c);
    // Header: the radius that holds the mass in the column length (a compact nose tank).
    const double headerRadius =
        std::sqrt(c.headerMass / (kPropellantDensity * 3.14159265358979323846 * c.columnLength));  // [m]
    addColumn(i, c.aftMass, kBodyRadius, c.columnLength, c.aftCgHeight - cg);
    addColumn(i, c.headerMass, headerRadius, c.columnLength, c.headerCgHeight - cg);
    return i;
}

Inertia singleColumnInertia(const MassCase& c) {
    Inertia i = dryInertia(c);
    const double propellant = c.headerMass + c.aftMass;
    if (propellant > 0.0) {
        const double height = (c.headerMass * c.headerCgHeight + c.aftMass * c.aftCgHeight) / propellant;
        addColumn(i, propellant, kBodyRadius, c.columnLength, height - c.cgHeight());
    }
    return i;
}

Aero::Aero(const aero::AeroDispersions& dispersions, double baseFirstScale, const aero::AeroParams& params)
    : model_(params, dispersions), baseFirstScale_(baseFirstScale) {
    double squareSum = 0.0;  // [m^2]
    for (int k = 0; k < params.stripCount; ++k) {
        squareSum += params.stripDiameter[static_cast<std::size_t>(k)] * params.stripDiameter[static_cast<std::size_t>(k)];
    }
    const double d0 = params.stripDiameter[0];
    baseArea_ = 0.25 * 3.14159265358979323846 * d0 * d0;
    const double volumeOverArea = squareSum * params.stripLength / (d0 * d0);  // [m]
    baseFirstHeight_ = params.stripCount * params.stripLength - volumeOverArea;
}

void Aero::evaluate(const aero::AeroInput& in, aero::AeroOutput& out) const {
    model_.evaluate(in, out);
    if (baseFirstScale_ == 0.0) return;
    const Eigen::Vector3d r(0.0, 0.0, baseFirstHeight_ + model_.dispersions().bodyLoadHeightShift - in.cgHeight);
    const Eigen::Vector3d u = in.airVelocity + in.angularRate.cross(r);
    const double lateral = std::hypot(u.x(), u.y());
    if (!(u.z() < 0.0) || lateral < 1e-6) return;
    const double mirrored = std::atan2(lateral, -u.z());  // [rad] 0 tail first, pi/2 broadside
    // Same fade-in as the nose term, so force and slope stay continuous at 90 deg.
    const double ramp = std::clamp(-u.z() / u.norm() / model_.params().noseGate, 0.0, 1.0);
    const double gate = ramp * ramp * (3.0 - 2.0 * ramp);
    const double normal = 0.5 * in.density * u.squaredNorm() * baseArea_ * std::sin(2.0 * mirrored) *
                          std::cos(0.5 * mirrored) * gate * baseFirstScale_;  // [N]
    const Eigen::Vector3d force = (-normal / lateral) * Eigen::Vector3d(u.x(), u.y(), 0.0);
    out.force += force;
    out.moment += r.cross(force);
}

aero::AeroInput flowInput(double speed, double alpha, double roll, double cg, double density, const Flaps& flaps,
                          const Eigen::Vector3d& rates) {
    aero::AeroInput in;
    in.airVelocity = speed * Eigen::Vector3d(std::sin(alpha) * std::cos(roll), std::sin(alpha) * std::sin(roll),
                                             std::cos(alpha));
    in.angularRate = rates;
    in.cgHeight = cg;
    in.density = density;
    in.flapAngle = flaps;
    return in;
}

Load loadsPerQ(const Aero& model, double cg, double alpha, double roll, const Flaps& flaps) {
    // Density 2 and speed 1 give q = 1 Pa.
    aero::AeroOutput out;
    model.evaluate(flowInput(1.0, alpha, roll, cg, 2.0, flaps), out);
    return {out.force, out.moment, 0.0};
}

Load FlapTables::total(const std::array<int, aero::kFlapCount>& deg) const {
    Load sum = body;
    for (int i = 0; i < aero::kFlapCount; ++i) {
        const Load& l = at(i, deg[static_cast<std::size_t>(i)]);
        sum.force += l.force;
        sum.moment += l.moment;
    }
    return sum;
}

FlapTables makeTables(const aero::AeroDispersions& dispersions, double baseFirstScale, double cg, double alpha, double roll,
                      int minDeg, int maxDeg) {
    FlapTables tables;
    tables.minDeg = minDeg;
    tables.maxDeg = maxDeg;

    aero::AeroParams bodyOnly;
    for (auto& f : bodyOnly.flaps) f.area = 0.0;
    tables.body = loadsPerQ(Aero(dispersions, baseFirstScale, bodyOnly), cg, alpha, roll, {});

    for (int i = 0; i < aero::kFlapCount; ++i) {
        aero::AeroParams one;
        one.bodyCrossflowCd = 0.0;
        one.axialCdNose = 0.0;
        one.axialCdBase = 0.0;
        one.slenderScale = 0.0;
        for (int j = 0; j < aero::kFlapCount; ++j) {
            if (j != i) one.flaps[static_cast<std::size_t>(j)].area = 0.0;
        }
        const Aero model(dispersions, 0.0, one);
        auto& table = tables.flap[static_cast<std::size_t>(i)];
        table.reserve(static_cast<std::size_t>(maxDeg - minDeg + 1));
        for (int deg = minDeg; deg <= maxDeg; ++deg) {
            Flaps flaps = {};
            flaps[static_cast<std::size_t>(i)] = deg * kDeg;
            aero::AeroOutput out;
            model.evaluate(flowInput(1.0, alpha, roll, cg, 2.0, flaps), out);
            table.push_back({out.force, out.moment, out.hingeMoment[static_cast<std::size_t>(i)]});
        }
    }
    return tables;
}

PitchWindow pitchWindow(const aero::AeroDispersions& dispersions, double baseFirstScale, double cg, double alpha,
                        double minFold, double maxFold) {
    const int lo = static_cast<int>(std::lround(minFold / kDeg));
    const int hi = static_cast<int>(std::lround(maxFold / kDeg));
    const FlapTables t = makeTables(dispersions, baseFirstScale, cg, alpha, 0.0, lo, hi);

    // M_y adds over the flaps, so each pair is optimized on its own.
    int fwdMax = lo, fwdMin = lo, aftMax = lo, aftMin = lo;
    for (int d = lo; d <= hi; ++d) {
        if (t.at(0, d).moment.y() > t.at(0, fwdMax).moment.y()) fwdMax = d;
        if (t.at(0, d).moment.y() < t.at(0, fwdMin).moment.y()) fwdMin = d;
        if (t.at(2, d).moment.y() > t.at(2, aftMax).moment.y()) aftMax = d;
        if (t.at(2, d).moment.y() < t.at(2, aftMin).moment.y()) aftMin = d;
    }
    const Load down = t.total({fwdMax, fwdMax, aftMax, aftMax});
    const Load up = t.total({fwdMin, fwdMin, aftMin, aftMin});

    PitchWindow w;
    w.noseDown = down.moment.y();
    w.noseUp = -up.moment.y();
    // dM_y/dcg = -F_x (+ F_x is negative for flow along +x), so M_y / |F_x| is a CG distance.
    w.noseDownCg = down.moment.y() / std::abs(down.force.x());
    w.noseUpCg = -up.moment.y() / std::abs(up.force.x());
    w.cpLow = cg - w.noseDownCg;
    w.cpHigh = cg + w.noseUpCg;
    return w;
}

Trim solveTrim(const Aero& model, double cg, double alpha, double mean, double minFold, double maxFold) {
    const double limit = std::min(mean - minFold, maxFold - mean);
    Trim trim;
    if (limit < 0.0) return trim;
    const auto pitch = [&](double split) {
        return loadsPerQ(model, cg, alpha, 0.0, pairFlaps(mean + split, mean - split)).moment.y();
    };
    // Folding the forward pair and extending the aft pair adds nose-down (+M_y) moment.
    double a = -limit;
    double b = limit;
    const double fa = pitch(a);
    const double fb = pitch(b);
    if (fa * fb > 0.0) return trim;
    for (int i = 0; i < 50; ++i) {
        const double c = 0.5 * (a + b);
        if (pitch(c) * fa > 0.0) {
            a = c;
        } else {
            b = c;
        }
    }
    trim.ok = true;
    trim.fwd = mean + 0.5 * (a + b);
    trim.aft = mean - 0.5 * (a + b);
    return trim;
}

double terminalSpeed(const Load& load, double mass, double density) {
    return std::sqrt(2.0 * mass * kGravity / (density * load.force.norm()));
}

EnvelopePair axisEnvelope(const FlapTables& t, int axis, const Eigen::Vector3d& tolerancePerQ) {
    const int a = axis == 0 ? 1 : 0;  // the two axes held at zero
    const int b = axis == 2 ? 1 : 2;
    // Sort the aft pairs by the first held moment, then search only the window that can cancel it.
    struct AftPair {
        double key;
        Eigen::Vector3d moment;
        int left;
        int right;
    };
    std::vector<AftPair> aft;
    for (int l = t.minDeg; l <= t.maxDeg; ++l) {
        for (int r = t.minDeg; r <= t.maxDeg; ++r) {
            const Eigen::Vector3d m = t.at(2, l).moment + t.at(3, r).moment;
            aft.push_back({m[a], m, l, r});
        }
    }
    std::sort(aft.begin(), aft.end(), [](const AftPair& p, const AftPair& q) {
        if (p.key != q.key) return p.key < q.key;
        if (p.left != q.left) return p.left < q.left;
        return p.right < q.right;
    });

    EnvelopePair result;
    for (int l = t.minDeg; l <= t.maxDeg; ++l) {
        for (int r = t.minDeg; r <= t.maxDeg; ++r) {
            const Eigen::Vector3d fwd = t.body.moment + t.at(0, l).moment + t.at(1, r).moment;
            const double low = -fwd[a] - tolerancePerQ[a];
            const double high = -fwd[a] + tolerancePerQ[a];
            auto it = std::lower_bound(aft.begin(), aft.end(), low,
                                       [](const AftPair& p, double value) { return p.key < value; });
            for (; it != aft.end() && it->key <= high; ++it) {
                const double other = fwd[b] + it->moment[b];
                if (std::abs(other) > tolerancePerQ[b]) continue;
                const double value = fwd[axis] + it->moment[axis];
                for (int sign = 0; sign < 2; ++sign) {
                    Envelope& e = sign == 0 ? result.positive : result.negative;
                    const bool better = !e.feasible || (sign == 0 ? value > e.moment : value < e.moment);
                    if (!better) continue;
                    e.feasible = true;
                    e.moment = value;
                    e.deg = {l, r, it->left, it->right};
                }
            }
        }
    }
    for (Envelope* e : {&result.positive, &result.negative}) {
        if (e->feasible) e->load = t.total(e->deg);
    }
    return result;
}

Modes linearModes(const Aero& model, const MassCase& massCase, double alpha, const Flaps& flaps, double density) {
    const double cg = massCase.cgHeight();
    const double mass = massCase.mass();
    const Eigen::Vector3d inertia = inertiaOf(massCase).diagonal();
    const Load load = loadsPerQ(model, cg, alpha, 0.0, flaps);
    const double speed = terminalSpeed(load, mass, density);
    const Eigen::Vector3d up = load.force.normalized();  // the aero force balances gravity

    using State = Eigen::Matrix<double, 9, 1>;
    State trim;
    trim << speed * std::sin(alpha), 0.0, speed * std::cos(alpha), 0.0, 0.0, 0.0, -up.x(), -up.y(), -up.z();

    const auto derivative = [&](const State& x) {
        const Eigen::Vector3d u = x.segment<3>(0);
        const Eigen::Vector3d w = x.segment<3>(3);
        const Eigen::Vector3d g = x.segment<3>(6);
        aero::AeroInput in = flowInput(1.0, 0.5 * 3.14159265358979323846, 0.0, cg, density, flaps, w);
        in.airVelocity = u;
        aero::AeroOutput out;
        model.evaluate(in, out);
        State dx;
        dx.segment<3>(0) = out.force / mass + kGravity * g - w.cross(u);
        const Eigen::Vector3d torque = out.moment - w.cross(inertia.cwiseProduct(w));
        dx.segment<3>(3) = torque.cwiseQuotient(inertia);
        dx.segment<3>(6) = -w.cross(g);
        return dx;
    };

    Eigen::Matrix<double, 9, 9> jacobian;
    const double step[9] = {1e-4, 1e-4, 1e-4, 1e-6, 1e-6, 1e-6, 1e-6, 1e-6, 1e-6};
    for (int j = 0; j < 9; ++j) {
        State plus = trim;
        State minus = trim;
        plus[j] += step[j];
        minus[j] -= step[j];
        jacobian.col(j) = (derivative(plus) - derivative(minus)) / (2.0 * step[j]);
    }

    const std::array<int, 5> lon = {0, 2, 4, 6, 8};
    const std::array<int, 4> lat = {1, 3, 5, 7};
    Eigen::Matrix<double, 5, 5> jLon;
    Eigen::Matrix<double, 4, 4> jLat;
    for (int r = 0; r < 5; ++r) {
        for (int c = 0; c < 5; ++c) jLon(r, c) = jacobian(lon[static_cast<std::size_t>(r)], lon[static_cast<std::size_t>(c)]);
    }
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) jLat(r, c) = jacobian(lat[static_cast<std::size_t>(r)], lat[static_cast<std::size_t>(c)]);
    }

    Modes modes;
    modes.speed = speed;
    modes.pitchElevation = std::asin(std::clamp(up.z(), -1.0, 1.0));
    for (int r : lon) {
        for (int c : lat) {
            modes.symmetryError =
                std::max({modes.symmetryError, std::abs(jacobian(r, c)), std::abs(jacobian(c, r))});
        }
    }

    const auto sorted = [](const auto& values) {
        std::vector<std::complex<double>> list(values.data(), values.data() + values.size());
        std::sort(list.begin(), list.end(), [](const std::complex<double>& p, const std::complex<double>& q) {
            if (p.real() != q.real()) return p.real() > q.real();
            return p.imag() > q.imag();
        });
        return list;
    };
    modes.longitudinal = sorted(jLon.eigenvalues().eval());
    modes.lateral = sorted(jLat.eigenvalues().eval());
    // Drop the trivial zero of the |g| = 1 direction.
    const auto trivial = std::min_element(modes.longitudinal.begin(), modes.longitudinal.end(),
                                          [](const std::complex<double>& p, const std::complex<double>& q) {
                                              return std::abs(p) < std::abs(q);
                                          });
    modes.longitudinal.erase(trivial);
    return modes;
}

}  // namespace aero_sweep
