#include "sim/vehicle/aero/ComponentAero.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

#include <Eigen/Geometry>

#include "sim/core/Random.hpp"

// Equations: docs/aero_component_model_plan.md, section 3.
//
// Limits: subsonic only. Quasi-steady, so no wake history or dynamic stall during the flip.
// No plume interaction, no wake shielding and no forward-to-aft interference. Constant
// coefficients with no Reynolds number or roughness dependence. Rigid flaps on hinges parallel
// to the body axis. Flap weight, flap inertia and their reaction on the body are neglected.
// TODO(phase 3, item 17): compressibility and CFD corrections.
namespace sim::vehicle::aero {

namespace {

constexpr double kMinSpeed = 1e-6;  // [m/s] a term with a lower local speed is zero

// 0 below edge0, 1 above edge1, with zero slope at both ends. Equal edges give a step.
double smoothstep(double edge0, double edge1, double x) noexcept {
    if (!(edge1 > edge0)) return x > edge0 ? 1.0 : 0.0;
    const double s = std::clamp((x - edge0) / (edge1 - edge0), 0.0, 1.0);
    return s * s * (3.0 - 2.0 * s);
}

double circleArea(double diameter) noexcept { return 0.25 * std::numbers::pi * diameter * diameter; }

}  // namespace

ComponentAero::ComponentAero(const AeroParams& params, const AeroDispersions& dispersions)
    : params_(params), dispersions_(dispersions) {
    const int n = params_.stripCount;
    // Written so that NaN is rejected too.
    if (!(params_.baseFirstPotentialScale >= 0.0 && dispersions_.baseFirstPotential >= 0.0)) {
        throw std::invalid_argument("aero: the base-first scale must not be negative");
    }
    if (n < 1 || n > kMaxStrips) throw std::invalid_argument("aero: strip count out of range");
    for (int k = 1; k < n; ++k) {
        if (params_.stripDiameter[k] > params_.stripDiameter[k - 1]) {
            throw std::invalid_argument("aero: strip diameter increases toward the nose");
        }
    }

    // Edge diameter: mean of the two neighboring centers. The base edge takes the first
    // strip's value and the tip edge is zero, so the area changes add up to the base area.
    double lowerArea = circleArea(params_.stripDiameter[0]);  // [m^2]
    for (int k = 0; k < n; ++k) {
        const double upperDiameter =
            k + 1 < n ? 0.5 * (params_.stripDiameter[k] + params_.stripDiameter[k + 1]) : 0.0;
        const double upperArea = circleArea(upperDiameter);
        stripHeight_[k] = (k + 0.5) * params_.stripLength;
        stripAreaChange_[k] = lowerArea - upperArea;
        lowerArea = upperArea;
    }

    double volume = 0.0;  // [m^3]
    for (int k = 0; k < n; ++k) {
        volume += circleArea(params_.stripDiameter[k]) * params_.stripLength;
    }
    baseArea_ = circleArea(params_.stripDiameter[0]);
    // V_body / A_base is measured from the NOSE APEX (TR R-474, eq. 2.14). For a plain cylinder
    // this puts the force on the flat base.
    baseFirstHeight_ = n * params_.stripLength - volume / baseArea_;
}

void ComponentAero::evaluate(const AeroInput& in, AeroOutput& out) const noexcept {
    out = AeroOutput{};

    const double rho = in.density;
    const Eigen::Vector3d& u = in.airVelocity;
    const Eigen::Vector3d& w = in.angularRate;
    const Eigen::Vector3d rCg(0.0, 0.0, in.cgHeight);
    const double speed = u.norm();

    // Flow angles and numbers, all from the CG velocity.
    if (speed >= kMinSpeed) {
        const double lateral = std::hypot(u.x(), u.y());
        out.angleOfAttack = std::atan2(lateral, u.z());
        if (lateral >= kMinSpeed) out.aeroRoll = std::atan2(u.y(), u.x());
    }
    out.mach = in.speedOfSound > 0.0 ? speed / in.speedOfSound : 0.0;
    out.dynamicPressure = 0.5 * rho * speed * speed;
    out.outsideValidity = out.mach > params_.machLimit;

    // Body strips: viscous crossflow plus the slender-body (potential) term.
    const double crossflowCd = params_.bodyCrossflowCd * dispersions_.bodyCrossflow;
    for (int k = 0; k < params_.stripCount; ++k) {
        // The load height shift moves the whole strip load, velocity sample included, so
        // that the force still opposes the velocity at the point where it acts.
        const Eigen::Vector3d r(0.0, 0.0,
                                stripHeight_[k] + dispersions_.bodyLoadHeightShift - in.cgHeight);
        const Eigen::Vector3d uLocal = u + w.cross(r);
        const double localSpeed = uLocal.norm();
        if (localSpeed < kMinSpeed) continue;

        const Eigen::Vector3d cross(uLocal.x(), uLocal.y(), 0.0);
        const double axial = uLocal.z();  // [m/s]

        Eigen::Vector3d force = (-0.5 * rho * crossflowCd * params_.stripDiameter[k] *
                                 params_.stripLength * cross.norm()) *
                                cross;

        // Slender-body term, nose-first flow only. Checked against Jorgensen, NASA TR R-474,
        // eq. 2.9 and 2.12: dF_N/dz = q sin(2 alpha) cos(alpha/2) dS/dz for 0 to 90 deg.
        // Deviation: eq. 2.12 to 2.14 also keep a total potential term for 90 to 180 deg
        // (with alpha' = 180 deg - alpha). It is left out here because the report gives no
        // distribution along the body for it (plan section 3.1). The gate is our own
        // numerical addition and also reduces the term from about 80 to 90 deg.
        if (axial > 0.0) {
            const double cosAlpha = std::min(axial / localSpeed, 1.0);
            const double cosHalfAlpha = std::sqrt(0.5 * (1.0 + cosAlpha));
            const double gate = smoothstep(0.0, params_.noseGate, cosAlpha);
            force -= (rho * axial * cosHalfAlpha * gate * params_.slenderScale * stripAreaChange_[k]) * cross;
        }

        out.force += force;
        out.moment += r.cross(force);
    }

    // Base-first potential force, Jorgensen, NASA TR R-474, off unless the scale is set. Checked
    // against the report: eq. 2.12 gives C_N = (A_b/A_r) sin(2 a') cos(a'/2) with
    // a' = 180 deg - alpha, and eq. 2.14 puts that force V_body/A_b from the nose apex (the
    // moment is that of the force times x_m - V/A_b, x_m from the apex), about 5.1 m above the
    // base here. The report's sketch (b) points the normal force downstream,
    // against the lateral velocity, so the term only removes energy. With
    // sin(2 a') = 2 |u_z| |c| / V^2 the force is -rho A_b |u_z| cos(a'/2) c. The report gives
    // no distribution along the body, so it is one lumped force on the axis, using the local
    // velocity there. The fade-in over noseGate is our own numerical addition, as for the nose
    // term. Its comparisons with data above 90 deg are at Mach 2.9 only: a sensitivity term.
    // TODO(phase 3, item 17): replace with CFD corrections.
    if (params_.baseFirstPotentialScale != 0.0) {
        const Eigen::Vector3d r(0.0, 0.0, baseFirstHeight_ + dispersions_.bodyLoadHeightShift - in.cgHeight);
        const Eigen::Vector3d uLocal = u + w.cross(r);
        const double localSpeed = uLocal.norm();
        const Eigen::Vector3d cross(uLocal.x(), uLocal.y(), 0.0);
        if (uLocal.z() < 0.0 && cross.norm() >= kMinSpeed) {  // no force without a lateral speed
            const double cosMirrored = std::min(-uLocal.z() / localSpeed, 1.0);  // cos(a') = -cos(alpha)
            const double cosHalf = std::sqrt(0.5 * (1.0 + cosMirrored));
            const double gate = smoothstep(0.0, params_.noseGate, cosMirrored);
            const double scale = params_.baseFirstPotentialScale * dispersions_.baseFirstPotential;
            const Eigen::Vector3d force = (-rho * scale * baseArea_ * -uLocal.z() * cosHalf * gate) * cross;
            out.force += force;
            out.moment += r.cross(force);
        }
    }

    // Axial force on the centerline: no moment.
    if (speed >= kMinSpeed) {
        const double blend = smoothstep(-params_.axialBlend, params_.axialBlend, u.z() / speed);
        const double cdNose = params_.axialCdNose * dispersions_.axialNose;
        const double cdBase = params_.axialCdBase * dispersions_.axialBase;
        const double axialCd = cdBase + (cdNose - cdBase) * blend;
        const double baseArea = circleArea(params_.stripDiameter[0]);
        out.force.z() -= 0.5 * rho * axialCd * baseArea * std::abs(u.z()) * u.z();
    }

    // Flat-plate flaps.
    for (int i = 0; i < kFlapCount; ++i) {
        const FlapGeometry& flap = params_.flaps[i];
        const bool forward = i == kFlapFwdL || i == kFlapFwdR;
        const double sinDelta = std::sin(in.flapAngle[i]);
        const double cosDelta = std::cos(in.flapAngle[i]);
        const Eigen::Vector3d sHat(-sinDelta, flap.side * cosDelta, 0.0);  // hinge to outboard edge
        const Eigen::Vector3d nHat(cosDelta, flap.side * sinDelta, 0.0);   // plate normal

        const Eigen::Vector3d hinge(flap.hingeX, flap.hingeY, flap.loadHeight);
        const Eigen::Vector3d r = hinge + flap.arm * sHat - rCg;
        const Eigen::Vector3d uLocal = u + w.cross(r) - (flap.arm * in.flapRate[i]) * nHat;
        const double localSpeed = uLocal.norm();
        if (localSpeed < kMinSpeed) continue;

        const double normal = uLocal.dot(nHat);                          // q_n [m/s]
        const double inPlane = (uLocal - normal * nHat).norm();          // t [m/s]
        const double smoothing = params_.flapInPlaneSmoothing * localSpeed;
        const double inPlaneSmoothed =
            std::sqrt(inPlane * inPlane + smoothing * smoothing) - smoothing;  // t_s [m/s]

        const double normalCd = params_.flapNormalCd * dispersions_.flapNormal[i];
        const double slope =
            (forward ? params_.flapSlopeFwd : params_.flapSlopeAft) * dispersions_.flapSlope[i];
        const double kappa = (forward ? params_.interferenceFwd : params_.interferenceAft) *
                             dispersions_.interference[i];

        const double normalForce =  // along n_hat [N]
            -0.5 * rho * flap.area * kappa *
            (normalCd * std::abs(normal) * normal + slope * inPlaneSmoothed * normal);
        const Eigen::Vector3d force = normalForce * nHat;

        out.force += force;
        out.moment += r.cross(force);
        out.hingeMoment[i] = -flap.arm * normalForce;  // virtual work on the fold angle
    }
}

AeroDispersions drawDispersions(uint64_t seed) {
    // Ranges of plan section 4, as coefficient values. They are engineering guesses. Each is
    // turned into a multiplier on the AeroParams default, which is the nominal value.
    const AeroParams nominal;
    Rng rng(seed);
    const auto draw = [&rng](double low, double high) { return low + (high - low) * rng.uniform(); };

    // The draw order is part of the seeded result. One value per coefficient in the plan's
    // table: left and right flaps of a pair always get the same multiplier.
    AeroDispersions d;
    d.bodyCrossflow = draw(0.4, 1.0) / nominal.bodyCrossflowCd;
    d.axialNose = draw(0.4, 1.0) / nominal.axialCdNose;
    d.axialBase = draw(0.6, 1.3) / nominal.axialCdBase;
    const double flapNormal = draw(0.9, 1.6) / nominal.flapNormalCd;
    d.flapNormal = {flapNormal, flapNormal, flapNormal, flapNormal};
    const double slopeFwd = draw(0.5, 1.5) / nominal.flapSlopeFwd;
    const double slopeAft = draw(0.5, 1.5) / nominal.flapSlopeAft;
    d.flapSlope = {slopeFwd, slopeFwd, slopeAft, slopeAft};
    const double interferenceFwd = draw(0.7, 1.5) / nominal.interferenceFwd;
    const double interferenceAft = draw(0.7, 1.5) / nominal.interferenceAft;
    d.interference = {interferenceFwd, interferenceFwd, interferenceAft, interferenceAft};
    d.bodyLoadHeightShift = draw(-1.5, 1.5);  // [m]
    return d;
}

double drawBaseFirstDispersion(uint64_t seed) {
    constexpr double kHighest = 1.5;  // plan section 1, finding 4: uniform 0 to 1.5, an engineering guess
    Rng rng(seed);
    return kHighest * rng.uniform();
}

}  // namespace sim::vehicle::aero
