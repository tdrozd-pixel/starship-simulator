#pragma once

#include <array>

#include <Eigen/Core>

#include "sim/vehicle/aero/AeroParams.hpp"

// Component aerodynamic model: body strips plus flat-plate flaps. Subsonic, quasi-steady,
// any angle of attack. Equations: docs/aero_component_model_plan.md, section 3.
namespace sim::vehicle::aero {

struct AeroInput {
    Eigen::Vector3d airVelocity = Eigen::Vector3d::Zero();  // CG velocity minus wind, body [m/s]
    Eigen::Vector3d angularRate = Eigen::Vector3d::Zero();  // body [rad/s]
    double cgHeight = 0.0;                                  // [m] above base
    double density = 0.0;                                   // [kg/m^3]
    double speedOfSound = 340.0;                            // [m/s]
    std::array<double, kFlapCount> flapAngle = {};          // ACTUAL fold angle [rad], 0 fully extended
    std::array<double, kFlapCount> flapRate = {};           // ACTUAL [rad/s]
};

struct AeroOutput {
    Eigen::Vector3d force = Eigen::Vector3d::Zero();   // body [N]
    Eigen::Vector3d moment = Eigen::Vector3d::Zero();  // about the CG, body [N m]
    std::array<double, kFlapCount> hingeMoment = {};   // [N m], positive pushes toward folding
    double angleOfAttack = 0.0;    // [rad] 0 nose first, pi/2 belly first, pi tail first
    double aeroRoll = 0.0;         // [rad] atan2(u_y, u_x), 0 = belly into the flow
    double mach = 0.0;
    double dynamicPressure = 0.0;  // [Pa]
    bool outsideValidity = false;  // mach > machLimit
};

class AeroModel {
public:
    virtual ~AeroModel() = default;
    // Overwrites every field of `out`.
    virtual void evaluate(const AeroInput& in, AeroOutput& out) const noexcept = 0;
};

class ComponentAero final : public AeroModel {
public:
    // Throws std::invalid_argument for a bad strip count, a diameter that increases toward the nose,
    // or a negative base-first scale or multiplier (the term would add energy).
    explicit ComponentAero(const AeroParams& params = {}, const AeroDispersions& dispersions = {});
    void evaluate(const AeroInput& in, AeroOutput& out) const noexcept override;

    const AeroParams& params() const { return params_; }
    const AeroDispersions& dispersions() const { return dispersions_; }
    // Height above the base of the lumped base-first force: body length minus V_body / A_base [m]
    // (that is V_body / A_base below the nose apex), before the load height shift.
    double baseFirstHeight() const { return baseFirstHeight_; }

private:
    AeroParams params_;
    AeroDispersions dispersions_;
    std::array<double, kMaxStrips> stripHeight_ = {};      // center z from the base [m]
    std::array<double, kMaxStrips> stripAreaChange_ = {};  // S(lower edge) - S(upper edge) [m^2]
    double baseArea_ = 0.0;         // [m^2]
    double baseFirstHeight_ = 0.0;  // [m]
};

}  // namespace sim::vehicle::aero
