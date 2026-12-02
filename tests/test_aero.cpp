// Component aerodynamic model (docs/aero_component_model_plan.md, section 7.1). Expected
// values are worked out here from closed-form results, not read back from the model.

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <stdexcept>

#include <Eigen/Geometry>

#include "TestFramework.hpp"
#include "sim/core/Random.hpp"
#include "sim/vehicle/aero/ComponentAero.hpp"

using namespace sim::vehicle::aero;
using Eigen::Vector3d;

namespace {

constexpr double kPi = std::numbers::pi;
constexpr double kDeg = std::numbers::pi / 180.0;
constexpr double kRho = 1.225;                    // [kg/m^3]
constexpr double kBaseArea = kPi * 4.5 * 4.5;     // [m^2]

// Coefficient setters used to isolate one term.
void removeCrossflow(AeroParams& p) { p.bodyCrossflowCd = 0.0; }
void removeSlender(AeroParams& p) { p.slenderScale = 0.0; }
void removeAxial(AeroParams& p) {
    p.axialCdNose = 0.0;
    p.axialCdBase = 0.0;
}
void removeFlaps(AeroParams& p) {
    for (FlapGeometry& f : p.flaps) f.area = 0.0;
}
void removeBody(AeroParams& p) {
    removeCrossflow(p);
    removeSlender(p);
    removeAxial(p);
}
void keepOnlyFlap(AeroParams& p, int index) {
    for (int i = 0; i < kFlapCount; ++i) {
        if (i != index) p.flaps[i].area = 0.0;
    }
}

// Uniform 9 m x 52 m cylinder with only the viscous crossflow term.
AeroParams cylinderCrossflowParams() {
    AeroParams p;
    p.stripDiameter.fill(9.0);
    removeSlender(p);
    removeAxial(p);
    removeFlaps(p);
    return p;
}

AeroInput makeInput(const Vector3d& u, const Vector3d& w = Vector3d::Zero(), double cgHeight = 23.0) {
    AeroInput in;
    in.airVelocity = u;
    in.angularRate = w;
    in.cgHeight = cgHeight;
    in.density = kRho;
    in.speedOfSound = 340.0;
    return in;
}

AeroOutput run(const AeroModel& model, const AeroInput& in) {
    AeroOutput out;
    model.evaluate(in, out);
    return out;
}

// Flow at angle of attack alpha and aerodynamic roll phi.
Vector3d flow(double speed, double alpha, double phi = 0.0) {
    return speed * Vector3d(std::sin(alpha) * std::cos(phi), std::sin(alpha) * std::sin(phi), std::cos(alpha));
}

// A general state with every term active: slightly nose first, rotating, flaps moving.
AeroInput generalInput() {
    AeroInput in = makeInput(Vector3d(60.0, 25.0, 6.5), Vector3d(0.11, -0.23, 0.17), 22.0);
    in.flapAngle = {0.3, 0.9, 0.5, 0.4};  // no flap close to edge-on
    in.flapRate = {0.2, -0.1, -0.3, 0.25};
    return in;
}

bool allFinite(const AeroOutput& o) {
    bool ok = o.force.allFinite() && o.moment.allFinite() && std::isfinite(o.angleOfAttack) &&
              std::isfinite(o.aeroRoll) && std::isfinite(o.mach) && std::isfinite(o.dynamicPressure);
    for (double h : o.hingeMoment) ok = ok && std::isfinite(h);
    return ok;
}

void checkVector(const Vector3d& actual, const Vector3d& expected, double tol) {
    CHECK_NEAR(actual.x(), expected.x(), tol);
    CHECK_NEAR(actual.y(), expected.y(), tol);
    CHECK_NEAR(actual.z(), expected.z(), tol);
}

// Flap load point and plate normal, written out from the geometry in plan section 3.3.
Vector3d flapPoint(const FlapGeometry& f, double delta) {
    return Vector3d(f.hingeX - f.arm * std::sin(delta), f.hingeY + f.side * f.arm * std::cos(delta),
                    f.loadHeight);
}
Vector3d flapNormalAxis(const FlapGeometry& f, double delta) {
    return Vector3d(std::cos(delta), f.side * std::sin(delta), 0.0);
}

double uniformIn(sim::Rng& rng, double low, double high) { return low + (high - low) * rng.uniform(); }
Vector3d randomVector(sim::Rng& rng, double limit) {
    const double x = uniformIn(rng, -limit, limit);
    const double y = uniformIn(rng, -limit, limit);
    const double z = uniformIn(rng, -limit, limit);
    return Vector3d(x, y, z);
}

}  // namespace

TEST_CASE(aero_zero_flow_gives_zero) {
    const ComponentAero model;
    AeroInput in = makeInput(Vector3d::Zero());
    in.flapAngle = {0.0, 0.5, 1.0, 1.4};
    for (const double zero : {0.0, -0.0}) {
        in.airVelocity = Vector3d(zero, zero, zero);
        // Start from garbage to show that every field is overwritten.
        AeroOutput out;
        out.force = Vector3d(1.0, 2.0, 3.0);
        out.moment = Vector3d(4.0, 5.0, 6.0);
        out.hingeMoment = {7.0, 8.0, 9.0, 10.0};
        out.angleOfAttack = out.aeroRoll = out.mach = out.dynamicPressure = 11.0;
        out.outsideValidity = true;
        model.evaluate(in, out);
        CHECK(allFinite(out));
        CHECK(out.force.isZero(0.0));
        CHECK(out.moment.isZero(0.0));
        for (double h : out.hingeMoment) CHECK(h == 0.0);
        CHECK(out.angleOfAttack == 0.0);
        CHECK(out.aeroRoll == 0.0);
        CHECK(out.mach == 0.0);
        CHECK(out.dynamicPressure == 0.0);
        CHECK(!out.outsideValidity);
    }
}

TEST_CASE(aero_cylinder_crossflow) {
    const ComponentAero model(cylinderCrossflowParams());
    const AeroOutput out = run(model, makeInput(Vector3d(50.0, 0.0, 0.0), Vector3d::Zero(), 26.0));
    const double expected = -0.5 * kRho * 0.7 * 9.0 * 52.0 * 50.0 * 50.0;  // -501.6 kN
    CHECK_NEAR(expected, -501.6e3, 100.0);
    CHECK_NEAR(out.force.x(), expected, 1e-3 * std::abs(expected));
    CHECK_NEAR(out.force.y(), 0.0, 1e-6);
    CHECK_NEAR(out.force.z(), 0.0, 1e-6);
    checkVector(out.moment, Vector3d::Zero(), 1e-4);
    for (double h : out.hingeMoment) CHECK(h == 0.0);
}

TEST_CASE(aero_crossflow_moment_arm) {
    const ComponentAero model(cylinderCrossflowParams());
    const AeroOutput out = run(model, makeInput(Vector3d(50.0, 0.0, 0.0), Vector3d::Zero(), 20.0));
    const double fx = -0.5 * kRho * 0.7 * 9.0 * 52.0 * 50.0 * 50.0;
    CHECK_NEAR(out.force.x(), fx, 1e-6 * std::abs(fx));
    CHECK_NEAR(out.moment.y(), fx * 6.0, 1e-6 * std::abs(fx * 6.0));  // centroid 6 m above the CG
    CHECK_NEAR(out.moment.x(), 0.0, 1e-4);
    CHECK_NEAR(out.moment.z(), 0.0, 1e-4);
}

TEST_CASE(aero_rotation_damping) {
    const ComponentAero model(cylinderCrossflowParams());
    const double length = 52.0;
    for (const double q : {0.3, -0.3}) {
        const AeroOutput out = run(model, makeInput(Vector3d::Zero(), Vector3d(0.0, q, 0.0), 26.0));
        const double expected = -kRho * 0.7 * 9.0 * q * std::abs(q) * std::pow(length, 4) / 64.0;
        CHECK_NEAR(out.moment.y(), expected, 0.01 * std::abs(expected));
        CHECK(out.moment.y() * q < 0.0);
        CHECK_NEAR(out.moment.x(), 0.0, 1e-4);
        CHECK_NEAR(out.moment.z(), 0.0, 1e-4);
        checkVector(out.force, Vector3d::Zero(), 1e-6);
    }
}

TEST_CASE(aero_slender_term_total) {
    AeroParams p;  // default nose profile
    removeCrossflow(p);
    removeAxial(p);
    removeFlaps(p);
    const ComponentAero model(p);
    const double speed = 80.0;
    for (const double alpha : {20.0 * kDeg, 45.0 * kDeg}) {
        const AeroOutput out = run(model, makeInput(flow(speed, alpha)));
        const double expected = 0.5 * kRho * speed * speed * kBaseArea * std::sin(2.0 * alpha) *
                                std::cos(0.5 * alpha);
        CHECK_NEAR(out.force.x(), -expected, 1e-9 * expected);
        CHECK_NEAR(out.force.y(), 0.0, 1e-9);
        CHECK_NEAR(out.force.z(), 0.0, 1e-9);
    }

    // Edge diameter rule: on a uniform cylinder the only area change is at the tip, so the
    // whole term acts at the center of the top strip (51 m).
    p.stripDiameter.fill(9.0);
    const ComponentAero cylinder(p);
    const double alpha = 30.0 * kDeg;
    const AeroOutput out = run(cylinder, makeInput(flow(speed, alpha), Vector3d::Zero(), 20.0));
    const double normal = 0.5 * kRho * speed * speed * kBaseArea * std::sin(2.0 * alpha) * std::cos(0.5 * alpha);
    CHECK_NEAR(out.force.x(), -normal, 1e-9 * normal);
    CHECK_NEAR(out.moment.y(), -normal * (51.0 - 20.0), 1e-9 * normal * 31.0);
}

TEST_CASE(aero_slender_term_taper_distribution) {
    // A three strip tapered nose worked by hand. Centers at 1, 3 and 5 m, diameters 4, 2 and 1 m.
    // Edge diameters (plan 3.1: mean of the neighboring centers, base = first, tip = 0) are
    // 4, 3, 1.5 and 0 m, so the strips take dS = pi/4 * (7, 6.75, 2.25) m^2. The total telescopes
    // for any edge rule; the moment does not.
    AeroParams p;
    p.stripCount = 3;
    p.stripLength = 2.0;
    p.stripDiameter = {4.0, 2.0, 1.0};
    removeCrossflow(p);
    removeAxial(p);
    removeFlaps(p);
    const ComponentAero model(p);
    const double speed = 80.0;
    const double alpha = 30.0 * kDeg;
    const double cg = 0.5;  // [m]
    const double loading = 0.5 * kRho * speed * speed * std::sin(2.0 * alpha) * std::cos(0.5 * alpha);  // [Pa]
    const double area = loading * 0.25 * kPi * 16.0;                                    // [N]
    const double firstMoment = loading * 0.25 * kPi * (7.0 * 1.0 + 6.75 * 3.0 + 2.25 * 5.0);  // [N m] about base
    const AeroOutput out = run(model, makeInput(flow(speed, alpha), Vector3d::Zero(), cg));
    checkVector(out.force, Vector3d(-area, 0.0, 0.0), 1e-9 * area);
    checkVector(out.moment, Vector3d(0.0, -(firstMoment - cg * area), 0.0), 1e-9 * firstMoment);
}

TEST_CASE(aero_slender_term_off_base_first) {
    AeroParams p;
    removeCrossflow(p);
    removeAxial(p);
    removeFlaps(p);
    const ComponentAero model(p);
    const double speed = 80.0;
    // 90 deg is given exactly: cos(pi/2) in floating point is not zero.
    const std::array<Vector3d, 3> flows = {Vector3d(speed, 0.0, 0.0), flow(speed, 120.0 * kDeg),
                                           Vector3d(0.0, 0.0, -speed)};
    for (const Vector3d& u : flows) {
        const AeroOutput out = run(model, makeInput(u));
        checkVector(out.force, Vector3d::Zero(), 1e-9);
        checkVector(out.moment, Vector3d::Zero(), 1e-9);
    }
    // The gate gives zero slope on the nose-first side of 90 deg too.
    const double step = 1e-4;  // [rad]
    const AeroOutput near = run(model, makeInput(flow(speed, 0.5 * kPi - step)));
    CHECK(near.force.norm() / step < 100.0);  // [N/rad], against a term of order 1e5 N
}

TEST_CASE(aero_axial_ends) {
    AeroParams p;
    p.axialCdNose = 0.5;  // distinct values show which end is used
    p.axialCdBase = 1.1;
    removeFlaps(p);
    const ComponentAero model(p);
    const double speed = 90.0;
    const double qArea = 0.5 * kRho * speed * speed * kBaseArea;

    const AeroOutput nose = run(model, makeInput(Vector3d(0.0, 0.0, speed)));
    checkVector(nose.force, Vector3d(0.0, 0.0, -0.5 * qArea), 1e-6);
    checkVector(nose.moment, Vector3d::Zero(), 1e-6);

    const AeroOutput base = run(model, makeInput(Vector3d(0.0, 0.0, -speed)));
    checkVector(base.force, Vector3d(0.0, 0.0, 1.1 * qArea), 1e-6);
    checkVector(base.moment, Vector3d::Zero(), 1e-6);
}

TEST_CASE(aero_axial_blend_width) {
    // The nose/base blend spans cos(alpha) from -0.2 to +0.2 (plan section 4, fixed): outside it
    // the end coefficients apply unchanged, inside it a smoothstep joins them.
    AeroParams p;
    p.axialCdNose = 0.5;
    p.axialCdBase = 1.1;
    removeCrossflow(p);
    removeSlender(p);
    removeFlaps(p);
    const ComponentAero model(p);
    const double speed = 90.0;
    struct Point {
        double cosAlpha;
        double axialCd;
    };
    // At +/-0.1 the smoothstep argument is 0.75 or 0.25, with values 0.84375 and 0.15625.
    const std::array<Point, 9> points = {{{-0.6, 1.1},
                                          {-0.25, 1.1},
                                          {-0.2, 1.1},
                                          {-0.1, 1.1 - 0.6 * 0.15625},
                                          {0.0, 0.8},
                                          {0.1, 1.1 - 0.6 * 0.84375},
                                          {0.2, 0.5},
                                          {0.25, 0.5},
                                          {0.6, 0.5}}};
    for (const Point& point : points) {
        const double uz = speed * point.cosAlpha;
        const Vector3d u(speed * std::sqrt(1.0 - point.cosAlpha * point.cosAlpha), 0.0, uz);
        const double expected = -0.5 * kRho * point.axialCd * kBaseArea * std::abs(uz) * uz;
        const AeroOutput out = run(model, makeInput(u));
        checkVector(out.force, Vector3d(0.0, 0.0, expected), 1e-6);
    }
}

TEST_CASE(aero_flap_normal_flow) {
    for (int i = 0; i < kFlapCount; ++i) {
        AeroParams p;
        removeBody(p);
        keepOnlyFlap(p, i);
        p.interferenceFwd = 1.3;
        p.interferenceAft = 0.8;
        const ComponentAero model(p);
        const double speed = 70.0;
        const double cg = 23.0;
        const AeroOutput out = run(model, makeInput(Vector3d(speed, 0.0, 0.0), Vector3d::Zero(), cg));

        const FlapGeometry& f = p.flaps[i];
        const double kappa = i < 2 ? 1.3 : 0.8;
        const Vector3d force(-0.5 * kRho * f.area * kappa * 1.2 * speed * speed, 0.0, 0.0);
        checkVector(out.force, force, 1e-6);
        const Vector3d lever(f.hingeX, f.hingeY + f.side * f.arm, f.loadHeight - cg);
        checkVector(out.moment, lever.cross(force), 1e-5);
        for (int j = 0; j < kFlapCount; ++j) {
            CHECK_NEAR(out.hingeMoment[j], j == i ? -f.arm * force.x() : 0.0, 1e-6);
        }
    }
}

TEST_CASE(aero_flap_folded) {
    for (int i = 0; i < kFlapCount; ++i) {
        AeroParams p;
        removeBody(p);
        keepOnlyFlap(p, i);
        p.flapSlopeFwd = 0.0;
        p.flapSlopeAft = 0.0;
        const ComponentAero model(p);
        const double speed = 70.0;
        for (const double delta : {0.0, 30.0 * kDeg, 60.0 * kDeg}) {
            AeroInput in = makeInput(Vector3d(speed, 0.0, 0.0));
            in.flapAngle[i] = delta;
            const AeroOutput out = run(model, in);
            const FlapGeometry& f = p.flaps[i];
            const double magnitude =
                0.5 * kRho * f.area * 1.2 * speed * speed * std::cos(delta) * std::cos(delta);
            checkVector(out.force, -magnitude * flapNormalAxis(f, delta), 1e-6);
            const Vector3d lever = flapPoint(f, delta) - Vector3d(0.0, 0.0, 23.0);
            checkVector(out.moment, lever.cross(Vector3d(-magnitude * flapNormalAxis(f, delta))), 1e-5);
        }
    }
}

TEST_CASE(aero_flap_small_incidence) {
    AeroParams p;
    removeBody(p);
    keepOnlyFlap(p, kFlapAftL);
    p.flapNormalCd = 0.0;
    p.flapInPlaneSmoothing = 0.0;
    p.flapSlopeAft = 1.4;
    const ComponentAero model(p);
    const double speed = 100.0;
    const double sigma = 5.0 * kDeg;
    const double magnitude =
        0.5 * kRho * speed * speed * p.flaps[kFlapAftL].area * 1.4 * std::sin(sigma) * std::cos(sigma);
    // At delta 0 the normal is +x. The in-plane flow comes tail first, nose first or along the
    // span: only the total in-plane speed counts.
    const double un = speed * std::sin(sigma);
    const double ut = speed * std::cos(sigma);
    for (const Vector3d& u : {Vector3d(un, 0.0, -ut), Vector3d(un, 0.0, ut), Vector3d(un, ut, 0.0)}) {
        const AeroOutput out = run(model, makeInput(u));
        checkVector(out.force, Vector3d(-magnitude, 0.0, 0.0), 1e-6);
    }
}

TEST_CASE(aero_hinge_moment_virtual_work) {
    const Vector3d u(48.0, -17.0, -31.0);
    const Vector3d w(0.21, 0.13, -0.34);
    for (int i = 0; i < kFlapCount; ++i) {
        AeroParams p;
        removeBody(p);
        keepOnlyFlap(p, i);
        const ComponentAero model(p);
        AeroInput in = makeInput(u, w);
        in.flapAngle[i] = 0.7;
        in.flapRate[i] = 0.2;
        const AeroOutput out = run(model, in);
        // Generalized force on delta: F held fixed, work done through dp/d(delta).
        const double h = 1e-6;  // [rad]
        const Vector3d dpDDelta = (flapPoint(p.flaps[i], 0.7 + h) - flapPoint(p.flaps[i], 0.7 - h)) / (2.0 * h);
        const double expected = out.force.dot(dpDDelta);
        CHECK(std::abs(expected) > 1000.0);
        CHECK_NEAR(out.hingeMoment[i], expected, 1e-6 * std::abs(expected));

        // Windward flow (from the +x side) pushes every flap toward folding.
        AeroInput windward = makeInput(Vector3d(60.0, 0.0, 0.0));
        windward.flapAngle[i] = 0.7;
        CHECK(run(model, windward).hingeMoment[i] > 0.0);
    }
}

TEST_CASE(aero_flap_motion_adds_load) {
    for (int i = 0; i < kFlapCount; ++i) {
        AeroParams p;
        removeBody(p);
        keepOnlyFlap(p, i);
        const ComponentAero model(p);
        for (const double rate : {0.35, -0.35}) {
            AeroInput in = makeInput(Vector3d::Zero());
            in.flapAngle[i] = 0.6;
            in.flapRate[i] = rate;
            const AeroOutput out = run(model, in);
            const FlapGeometry& f = p.flaps[i];
            // The plate moves along its normal at arm * rate, toward -n for a folding flap.
            const double plateSpeed = f.arm * std::abs(rate);
            const double magnitude = 0.5 * kRho * f.area * 1.2 * plateSpeed * plateSpeed;
            const Vector3d motion = flapPoint(f, 0.6 + rate * 1e-6) - flapPoint(f, 0.6);
            checkVector(out.force, -magnitude * motion.normalized(), 1e-3);
            CHECK(out.force.dot(motion) < 0.0);
            CHECK(out.hingeMoment[i] * rate < 0.0);
        }
    }
}

TEST_CASE(aero_control_signs) {
    // Belly flop, flow along +x, all flaps at 45 deg. Extending means a smaller fold angle.
    // The signs are for this operating point: near full extension the flap normal force falls
    // again, because the in-plane term goes to zero.
    const ComponentAero model;
    AeroInput in = makeInput(Vector3d(80.0, 0.0, 0.0));
    in.flapAngle.fill(45.0 * kDeg);
    const AeroOutput trim = run(model, in);
    const double step = 5.0 * kDeg;

    AeroInput aft = in;
    aft.flapAngle[kFlapAftL] -= step;
    aft.flapAngle[kFlapAftR] -= step;
    CHECK(run(model, aft).moment.y() > trim.moment.y() + 1e4);

    AeroInput fwd = in;
    fwd.flapAngle[kFlapFwdL] -= step;
    fwd.flapAngle[kFlapFwdR] -= step;
    CHECK(run(model, fwd).moment.y() < trim.moment.y() - 1e4);

    AeroInput roll = in;
    roll.flapAngle[kFlapFwdL] -= step;
    roll.flapAngle[kFlapAftL] -= step;
    roll.flapAngle[kFlapFwdR] += step;
    roll.flapAngle[kFlapAftR] += step;
    CHECK(run(model, roll).moment.z() > trim.moment.z() + 1e4);
}

TEST_CASE(aero_mirror_symmetry) {
    const ComponentAero model;
    sim::Rng rng(11);
    for (int sample = 0; sample < 200; ++sample) {
        AeroInput in = makeInput(randomVector(rng, 100.0), randomVector(rng, 1.0), uniformIn(rng, 10.0, 40.0));
        for (int i = 0; i < kFlapCount; ++i) {
            in.flapAngle[i] = uniformIn(rng, 0.0, 85.0 * kDeg);
            in.flapRate[i] = uniformIn(rng, -0.35, 0.35);
        }
        const std::array<int, kFlapCount> swapped = {kFlapFwdR, kFlapFwdL, kFlapAftR, kFlapAftL};
        AeroInput mirrored = in;
        mirrored.airVelocity.y() = -in.airVelocity.y();
        mirrored.angularRate.x() = -in.angularRate.x();
        mirrored.angularRate.z() = -in.angularRate.z();
        for (int i = 0; i < kFlapCount; ++i) {
            mirrored.flapAngle[i] = in.flapAngle[swapped[i]];
            mirrored.flapRate[i] = in.flapRate[swapped[i]];
        }
        const AeroOutput a = run(model, in);
        const AeroOutput b = run(model, mirrored);
        checkVector(b.force, Vector3d(a.force.x(), -a.force.y(), a.force.z()), 1e-6);
        checkVector(b.moment, Vector3d(-a.moment.x(), a.moment.y(), -a.moment.z()), 1e-5);
        for (int i = 0; i < kFlapCount; ++i) CHECK_NEAR(b.hingeMoment[i], a.hingeMoment[swapped[i]], 1e-6);
        CHECK_NEAR(b.angleOfAttack, a.angleOfAttack, 1e-12);
        CHECK_NEAR(b.aeroRoll, -a.aeroRoll, 1e-12);
        CHECK_NEAR(b.mach, a.mach, 1e-12);
    }
}

TEST_CASE(aero_density_and_speed_scaling) {
    const ComponentAero model;
    AeroInput in = generalInput();
    in.flapRate = {};
    const AeroOutput ref = run(model, in);

    AeroInput dense = in;
    dense.density *= 2.0;
    AeroInput fast = in;
    fast.airVelocity *= 2.0;
    fast.angularRate *= 2.0;

    const auto checkScaled = [&ref](const AeroOutput& out, double factor) {
        checkVector(out.force, factor * ref.force, 1e-9 * factor * ref.force.norm());
        checkVector(out.moment, factor * ref.moment, 1e-9 * factor * ref.moment.norm());
        for (int i = 0; i < kFlapCount; ++i) {
            CHECK_NEAR(out.hingeMoment[i], factor * ref.hingeMoment[i], 1e-6);
        }
        CHECK_NEAR(out.dynamicPressure, factor * ref.dynamicPressure, 1e-9);
    };
    checkScaled(run(model, dense), 2.0);
    checkScaled(run(model, fast), 4.0);
}

TEST_CASE(aero_dissipative) {
    // Power taken from the vehicle and the flap drives must never be negative:
    // F . u + M . w <= 0 at zero flap rate. With moving flaps the hinge power joins the sum.
    sim::Rng rng(2024);
    const ComponentAero nominal;
    for (int set = 0; set < 200; ++set) {
        const ComponentAero dispersed({}, drawDispersions(static_cast<uint64_t>(set)));
        const ComponentAero& model = set == 0 ? nominal : dispersed;
        for (int sample = 0; sample < 500; ++sample) {
            // Every third sample is rotation dominated, so strips see opposing local flows.
            const double speedLimit = sample % 3 == 0 ? 2.0 : 120.0;  // [m/s]
            AeroInput in = makeInput(randomVector(rng, speedLimit), randomVector(rng, 2.0),
                                     uniformIn(rng, 0.0, 52.0));
            for (int i = 0; i < kFlapCount; ++i) in.flapAngle[i] = uniformIn(rng, 0.0, 85.0 * kDeg);
            const AeroOutput still = run(model, in);
            const double power = still.force.dot(in.airVelocity) + still.moment.dot(in.angularRate);
            const double scale = still.force.norm() * in.airVelocity.norm() +
                                 still.moment.norm() * in.angularRate.norm();
            CHECK(allFinite(still));
            CHECK(power <= 1e-12 * scale);

            for (int i = 0; i < kFlapCount; ++i) in.flapRate[i] = uniformIn(rng, -2.0, 2.0);
            const AeroOutput moving = run(model, in);
            double total = moving.force.dot(in.airVelocity) + moving.moment.dot(in.angularRate);
            for (int i = 0; i < kFlapCount; ++i) total += moving.hingeMoment[i] * in.flapRate[i];
            CHECK(total <= 1e-12 * scale + 1e-6);
        }
    }
}

TEST_CASE(aero_continuity) {
    const ComponentAero model;
    const double speed = 100.0;
    const double step = 0.1 * kDeg;
    // Limits on the change in one step, as fractions of the largest loads met in these sweeps
    // (a few MN and some tens of MN m). A smooth load moves by a few tenths of a percent per
    // step at most. A term as large as the slender-body or a flap load switching on abruptly
    // would exceed the limit. The slope at 90 deg is checked in aero_slender_term_off_base_first.
    const double forceLimit = 0.008 * 2.0e6;    // [N]
    const double momentLimit = 0.008 * 25.0e6;  // [N m]
    const double hingeLimit = 0.008 * 3.0e5;    // [N m]
    double largestForce = 0.0;

    AeroInput in = makeInput(Vector3d::Zero());
    in.flapAngle = {0.4, 0.9, 0.2, 1.1};

    const auto sweep = [&](bool overRoll, double fixedAngle, const Vector3d& rate) {
        in.angularRate = rate;
        const int steps = overRoll ? 3600 : 1800;
        AeroOutput previous;
        for (int k = 0; k <= steps; ++k) {
            const double alpha = overRoll ? fixedAngle : k * step;
            const double phi = overRoll ? k * step : fixedAngle;
            in.airVelocity = flow(speed, alpha, phi);
            const AeroOutput out = run(model, in);
            CHECK(allFinite(out));
            largestForce = std::max(largestForce, out.force.norm());
            if (k > 0) {
                CHECK((out.force - previous.force).norm() < forceLimit);
                CHECK((out.moment - previous.moment).norm() < momentLimit);
                for (int i = 0; i < kFlapCount; ++i) {
                    CHECK(std::abs(out.hingeMoment[i] - previous.hingeMoment[i]) < hingeLimit);
                }
            }
            previous = out;
        }
    };

    const std::array<Vector3d, 2> rates = {Vector3d::Zero(), Vector3d(0.1, 0.3, -0.2)};
    for (const Vector3d& rate : rates) {
        for (int deg = 0; deg <= 360; deg += 15) sweep(false, deg * kDeg, rate);  // alpha sweeps
        for (int deg = 0; deg <= 180; deg += 15) sweep(true, deg * kDeg, rate);   // roll sweeps
        sweep(true, 89.9 * kDeg, rate);
        sweep(true, 0.1 * kDeg, rate);
    }
    CHECK(largestForce > 1.5e6);  // keeps the limits above meaningful
    CHECK(largestForce < 6.0e6);

    // Fine look at alpha 90 deg and at zero crossflow, nose first and tail first.
    in.angularRate = Vector3d::Zero();
    for (const double center : {0.0, 0.5 * kPi, kPi}) {
        in.airVelocity = flow(speed, center - 1e-7);
        const AeroOutput below = run(model, in);
        in.airVelocity = flow(speed, center + 1e-7);
        const AeroOutput above = run(model, in);
        CHECK((above.force - below.force).norm() < 5.0);    // [N] over 2e-7 rad
        CHECK((above.moment - below.moment).norm() < 100.0);  // [N m]
    }
}

TEST_CASE(aero_validity_flag) {
    const ComponentAero model;
    AeroInput in = makeInput(Vector3d::Zero());
    in.speedOfSound = 320.0;
    for (const double mach : {0.49, 0.51}) {
        in.airVelocity = flow(mach * 320.0, 70.0 * kDeg, 0.4);
        const AeroOutput out = run(model, in);
        CHECK_NEAR(out.mach, mach, 1e-12);
        CHECK(out.outsideValidity == (mach > 0.5));
    }
}

TEST_CASE(aero_reports_flow_angles) {
    const ComponentAero model;
    for (const double alpha : {10.0 * kDeg, 90.0 * kDeg, 170.0 * kDeg}) {
        for (const double phi : {0.0, 1.0, -2.5}) {
            const AeroOutput out = run(model, makeInput(flow(60.0, alpha, phi)));
            CHECK_NEAR(out.angleOfAttack, alpha, 1e-12);
            CHECK_NEAR(out.aeroRoll, phi, 1e-12);
            CHECK_NEAR(out.dynamicPressure, 0.5 * kRho * 3600.0, 1e-9);
        }
    }
    CHECK_NEAR(run(model, makeInput(Vector3d(0.0, 0.0, 60.0))).angleOfAttack, 0.0, 1e-12);
    CHECK_NEAR(run(model, makeInput(Vector3d(-0.0, -0.0, -60.0))).angleOfAttack, kPi, 1e-12);
    CHECK_NEAR(run(model, makeInput(Vector3d(-0.0, -0.0, -60.0))).aeroRoll, 0.0, 0.0);
}

TEST_CASE(aero_dispersions_apply) {
    // Each multiplier alone must change the result by (factor - 1) times its own term, where
    // the term is found by removing everything else. The state is inside the axial blend, so
    // both axial coefficients act.
    const AeroInput in = generalInput();
    const AeroOutput nominal = run(ComponentAero(), in);
    const double factor = 1.5;

    const auto checkTerm = [&](const AeroDispersions& d, const AeroParams& termOnly) {
        const AeroOutput changed = run(ComponentAero({}, d), in);
        const AeroOutput term = run(ComponentAero(termOnly), in);
        CHECK(term.force.norm() > 100.0);  // the term is active in this state
        checkVector(changed.force - nominal.force, (factor - 1.0) * term.force, 1e-6);
        checkVector(changed.moment - nominal.moment, (factor - 1.0) * term.moment, 1e-5);
        for (int i = 0; i < kFlapCount; ++i) {
            CHECK_NEAR(changed.hingeMoment[i] - nominal.hingeMoment[i], (factor - 1.0) * term.hingeMoment[i],
                       1e-6);
        }
    };

    {
        AeroDispersions d;
        d.bodyCrossflow = factor;
        AeroParams p;
        removeSlender(p);
        removeAxial(p);
        removeFlaps(p);
        checkTerm(d, p);
    }
    {
        AeroDispersions d;
        d.axialNose = factor;
        AeroParams p;
        removeCrossflow(p);
        removeSlender(p);
        removeFlaps(p);
        p.axialCdBase = 0.0;
        checkTerm(d, p);
    }
    {
        AeroDispersions d;
        d.axialBase = factor;
        AeroParams p;
        removeCrossflow(p);
        removeSlender(p);
        removeFlaps(p);
        p.axialCdNose = 0.0;
        checkTerm(d, p);
    }
    for (int i = 0; i < kFlapCount; ++i) {
        AeroParams flapOnly;
        removeBody(flapOnly);
        keepOnlyFlap(flapOnly, i);
        {
            AeroDispersions d;
            d.flapNormal[i] = factor;
            AeroParams p = flapOnly;
            p.flapSlopeFwd = 0.0;
            p.flapSlopeAft = 0.0;
            checkTerm(d, p);
        }
        {
            AeroDispersions d;
            d.flapSlope[i] = factor;
            AeroParams p = flapOnly;
            p.flapNormalCd = 0.0;
            checkTerm(d, p);
        }
        {
            AeroDispersions d;
            d.interference[i] = factor;
            checkTerm(d, flapOnly);
        }
    }

    // Load height shift: with no rotation the strip forces keep their values and move up, so
    // only the moment changes, by shift z_hat x (strip force). Axial force and flaps stay put.
    AeroInput steady = in;
    steady.angularRate = Vector3d::Zero();
    AeroParams strips;
    removeAxial(strips);
    removeFlaps(strips);
    const AeroOutput stripLoad = run(ComponentAero(strips), steady);
    const AeroOutput base = run(ComponentAero(), steady);
    AeroDispersions d;
    d.bodyLoadHeightShift = 1.2;
    const AeroOutput shifted = run(ComponentAero({}, d), steady);
    checkVector(shifted.force, base.force, 1e-6);
    checkVector(shifted.moment - base.moment, Vector3d(0.0, 0.0, 1.2).cross(stripLoad.force), 1e-5);
    for (int i = 0; i < kFlapCount; ++i) CHECK_NEAR(shifted.hingeMoment[i], base.hingeMoment[i], 1e-9);
}

TEST_CASE(aero_dispersions_draw) {
    const auto inRange = [](double value, double low, double high) {
        return value >= low - 1e-12 && value <= high + 1e-12;
    };
    double minShift = 0.0;
    double maxShift = 0.0;
    for (uint64_t seed = 0; seed < 500; ++seed) {
        const AeroDispersions d = drawDispersions(seed);
        // Multiplier times nominal must stay in the coefficient ranges of plan section 4.
        CHECK(inRange(0.7 * d.bodyCrossflow, 0.4, 1.0));
        CHECK(inRange(0.8 * d.axialNose, 0.4, 1.0));
        CHECK(inRange(0.8 * d.axialBase, 0.6, 1.3));
        for (int i = 0; i < kFlapCount; ++i) {
            CHECK(inRange(1.2 * d.flapNormal[i], 0.9, 1.6));
            CHECK(inRange(1.0 * d.flapSlope[i], 0.5, 1.5));
            CHECK(inRange(1.0 * d.interference[i], 0.7, 1.5));
        }
        CHECK(inRange(d.bodyLoadHeightShift, -1.5, 1.5));
        CHECK(d.interference[kFlapFwdL] == d.interference[kFlapFwdR]);
        CHECK(d.interference[kFlapAftL] == d.interference[kFlapAftR]);
        CHECK(d.interference[kFlapFwdL] != d.interference[kFlapAftL]);
        minShift = std::min(minShift, d.bodyLoadHeightShift);
        maxShift = std::max(maxShift, d.bodyLoadHeightShift);

        const AeroDispersions again = drawDispersions(seed);
        CHECK(again.bodyCrossflow == d.bodyCrossflow);
        CHECK(again.axialNose == d.axialNose);
        CHECK(again.axialBase == d.axialBase);
        CHECK(again.flapNormal == d.flapNormal);
        CHECK(again.flapSlope == d.flapSlope);
        CHECK(again.interference == d.interference);
        CHECK(again.bodyLoadHeightShift == d.bodyLoadHeightShift);
    }
    CHECK(minShift < -1.3);  // the draws cover the range
    CHECK(maxShift > 1.3);
    CHECK(drawDispersions(1).bodyCrossflow != drawDispersions(2).bodyCrossflow);
}

TEST_CASE(aero_dispersions_draw_fills_ranges) {
    // Every coefficient must reach both ends of its range in plan section 4, so a draw over a
    // narrower range fails. With 2000 uniform draws the chance of missing the outer 2% is nil.
    struct Range {
        double low;
        double high;
        double min = 1e9;
        double max = -1e9;
    };
    std::array<Range, 9> ranges = {{{0.4, 1.0},    // Cdn_eff
                                    {0.4, 1.0},    // C_A_nose
                                    {0.6, 1.3},    // C_A_base
                                    {0.9, 1.6},    // C_Np
                                    {0.5, 1.5},    // K_p forward
                                    {0.5, 1.5},    // K_p aft
                                    {0.7, 1.5},    // kappa forward
                                    {0.7, 1.5},    // kappa aft
                                    {-1.5, 1.5}}};  // body load height shift [m]
    for (uint64_t seed = 0; seed < 2000; ++seed) {
        const AeroDispersions d = drawDispersions(seed);
        // Multiplier times the nominal coefficient.
        const std::array<double, 9> values = {0.7 * d.bodyCrossflow,
                                              0.8 * d.axialNose,
                                              0.8 * d.axialBase,
                                              1.2 * d.flapNormal[kFlapFwdL],
                                              1.0 * d.flapSlope[kFlapFwdL],
                                              1.0 * d.flapSlope[kFlapAftL],
                                              1.0 * d.interference[kFlapFwdL],
                                              1.0 * d.interference[kFlapAftL],
                                              d.bodyLoadHeightShift};
        for (std::size_t i = 0; i < ranges.size(); ++i) {
            ranges[i].min = std::min(ranges[i].min, values[i]);
            ranges[i].max = std::max(ranges[i].max, values[i]);
        }
    }
    for (const Range& range : ranges) {
        const double margin = 0.02 * (range.high - range.low);
        CHECK(range.min >= range.low - 1e-12);
        CHECK(range.max <= range.high + 1e-12);
        CHECK(range.min < range.low + margin);
        CHECK(range.max > range.high - margin);
    }
}

TEST_CASE(aero_rejects_bad_geometry) {
    AeroParams noStrips;
    noStrips.stripCount = 0;
    CHECK_THROWS(ComponentAero(noStrips));
    AeroParams tooMany;
    tooMany.stripCount = kMaxStrips + 1;
    CHECK_THROWS(ComponentAero(tooMany));
    AeroParams bulge;
    bulge.stripDiameter[10] = 9.5;
    CHECK_THROWS(ComponentAero(bulge));
}

// Base-first potential force, NASA TR R-474 (eq. 2.12 and 2.14). Off by default.
namespace {

AeroParams withBaseFirst(AeroParams p = {}, double scale = 1.0) {
    p.baseFirstPotentialScale = scale;
    return p;
}

// The term alone: the model with it minus the model without it.
AeroOutput baseFirstTerm(const AeroInput& in, const AeroParams& params = {}, const AeroDispersions& d = {},
                         double scale = 1.0) {
    AeroOutput with = run(ComponentAero(withBaseFirst(params, scale), d), in);
    const AeroOutput without = run(ComponentAero(params, d), in);
    with.force -= without.force;
    with.moment -= without.moment;
    return with;
}

}  // namespace

TEST_CASE(aero_base_first_total_and_application_point) {
    // C_N = sin(2 a') cos(a'/2) on the base area, a' = 180 deg - alpha, applied V_body / A_base
    // below the nose apex. The force points downstream, along minus the lateral velocity.
    const AeroParams p;
    double volume = 0.0;  // [m^3]
    for (int k = 0; k < p.stripCount; ++k) {
        volume += 0.25 * kPi * p.stripDiameter[k] * p.stripDiameter[k] * p.stripLength;
    }
    const double height = p.stripCount * p.stripLength - volume / kBaseArea;  // [m] above base
    CHECK_NEAR(height, 5.1, 0.1);
    CHECK_NEAR(ComponentAero().baseFirstHeight(), height, 1e-9);

    const double cg = 23.0;
    const double speed = 80.0;
    for (const double alpha : {110.0 * kDeg, 135.0 * kDeg, 165.0 * kDeg}) {
        for (const double phi : {0.0, 2.0}) {
            const AeroOutput term = baseFirstTerm(makeInput(flow(speed, alpha, phi), Vector3d::Zero(), cg));
            const double mirrored = kPi - alpha;
            const double normal = 0.5 * kRho * speed * speed * kBaseArea * std::sin(2.0 * mirrored) *
                                  std::cos(0.5 * mirrored);  // [N], above the fade-in
            const Vector3d expected = -normal * Vector3d(std::cos(phi), std::sin(phi), 0.0);
            CHECK_NEAR((term.force - expected).norm(), 0.0, 1e-6);
            CHECK_NEAR((term.moment - Vector3d(0.0, 0.0, height - cg).cross(expected)).norm(), 0.0, 1e-5);
        }
    }

    // A plain cylinder: V / A is its length, so the force acts on the flat base.
    const AeroParams cylinder = cylinderCrossflowParams();
    CHECK_NEAR(ComponentAero(cylinder).baseFirstHeight(), 0.0, 1e-9);
}

TEST_CASE(aero_base_first_only_acts_base_first_and_fades_in) {
    for (const double alpha : {0.0, 40.0 * kDeg, 89.0 * kDeg, 90.0 * kDeg}) {
        CHECK_NEAR(baseFirstTerm(makeInput(flow(80.0, alpha))).force.norm(), 0.0, 0.0);
    }
    CHECK_NEAR(baseFirstTerm(makeInput(flow(80.0, kPi))).force.norm(), 0.0, 1e-6);  // no lateral flow
    // Continuous with zero slope at 90 deg (the fade-in over noseGate).
    const double near = baseFirstTerm(makeInput(flow(80.0, 90.1 * kDeg))).force.norm();
    const double further = baseFirstTerm(makeInput(flow(80.0, 110.0 * kDeg))).force.norm();
    CHECK(near > 0.0);
    CHECK(near < 1e-3 * further);
}

TEST_CASE(aero_base_first_scale_and_dispersion_multiply_the_term) {
    const AeroInput in = makeInput(flow(80.0, 130.0 * kDeg, 0.4), Vector3d(0.05, -0.1, 0.2));
    const Vector3d nominal = baseFirstTerm(in).force;
    CHECK(nominal.norm() > 1e4);
    AeroDispersions d;
    d.baseFirstPotential = 1.4;
    CHECK_NEAR((baseFirstTerm(in, {}, d, 0.5).force - 0.7 * nominal).norm(), 0.0, 1e-6);
    // A zero scale ignores the multiplier: bit for bit the model without the term.
    const AeroOutput off = run(ComponentAero({}, d), in);
    const AeroOutput plain = run(ComponentAero(), in);
    CHECK(off.force == plain.force);
    CHECK(off.moment == plain.moment);
    CHECK_THROWS(ComponentAero(withBaseFirst({}, -0.1)));
    d.baseFirstPotential = -1.0;
    CHECK_THROWS(ComponentAero(AeroParams{}, d));
}

// Any added force must only remove energy: F . v over the whole motion is never positive.
TEST_CASE(aero_base_first_is_dissipative) {
    sim::Rng rng(77);
    const auto uniform = [&rng](double low, double high) { return low + (high - low) * rng.uniform(); };
    double worst = -1e300;
    for (int k = 0; k < 4000; ++k) {
        const Vector3d u(uniform(-120.0, 120.0), uniform(-120.0, 120.0), uniform(-120.0, 120.0));
        const Vector3d w(uniform(-1.0, 1.0), uniform(-1.0, 1.0), uniform(-1.0, 1.0));
        AeroDispersions d = drawDispersions(static_cast<uint64_t>(k));
        d.baseFirstPotential = uniform(0.0, 1.5);
        const AeroOutput term = baseFirstTerm(makeInput(u, w, uniform(15.0, 30.0)), {}, d);
        // Power on the rigid body: force times CG velocity plus moment times rate.
        worst = std::max(worst, term.force.dot(u) + term.moment.dot(w));
    }
    CHECK(worst <= 1e-6);
}

TEST_CASE(aero_base_first_draw_has_its_own_range_and_stream) {
    double lowest = 10.0;
    double highest = -10.0;
    for (uint64_t seed = 0; seed < 2000; ++seed) {
        const double value = drawBaseFirstDispersion(seed);
        lowest = std::min(lowest, value);
        highest = std::max(highest, value);
        CHECK(value == drawBaseFirstDispersion(seed));
    }
    CHECK(lowest >= 0.0 && lowest < 0.03);
    CHECK(highest <= 1.5 && highest > 1.47);
    CHECK(drawDispersions(4).baseFirstPotential == 1.0);  // drawDispersions() leaves it alone
}
