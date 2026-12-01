#pragma once

#include <array>
#include <cstdint>
#include <numbers>

// Parameters of the component aerodynamic model (docs/aero_component_model_plan.md, section 4).
// All values are estimates. "mesh" means measured by projecting the third-party model
// web/assets/models/ship.glb (CC-BY, Clarence365) onto the body y-z plane. It is not SpaceX data.
namespace sim::vehicle::aero {

constexpr int kFlapCount = 4;
constexpr int kFlapFwdL = 0;  // L is body +y
constexpr int kFlapFwdR = 1;
constexpr int kFlapAftL = 2;
constexpr int kFlapAftR = 3;
constexpr int kMaxStrips = 32;

// One flap. The hinge is parallel to body z (simplification). Positions are from the base.
struct FlapGeometry {
    double area = 0.0;        // [m^2]
    double hingeX = 0.0;      // [m]
    double hingeY = 0.0;      // [m], signed: positive for L, negative for R
    double loadHeight = 0.0;  // [m] z of the load point
    double arm = 0.0;         // [m] hinge to load point
    double side = 1.0;        // +1 for L (+y), -1 for R
};

struct AeroParams {
    // Body strips, from the base toward the nose. Diameters are at strip centers [m]:
    // 9 m public diameter up to 38 m, then the nose from the mesh, capped at 9 m.
    int stripCount = 26;
    double stripLength = 2.0;  // [m]
    std::array<double, kMaxStrips> stripDiameter = {9.0, 9.0,  9.0,  9.0,  9.0,  9.0,  9.0,  9.0,  9.0,
                                                    9.0, 9.0,  9.0,  9.0,  9.0,  9.0,  9.0,  9.0,  9.0,
                                                    9.0, 9.0,  8.82, 8.7,  7.55, 6.38, 4.91, 2.22};

    double bodyCrossflowCd = 0.7;    // finite-length factor times section Cd, estimate
    double axialCdNose = 0.8;        // on the base area, nose first, estimate
    double axialCdBase = 0.8;        // on the base area, base first, estimate
    double axialBlend = 0.2;         // half width in cos(alpha) of the nose/base blend, numerical choice
    double slenderScale = 1.0;       // 1 applies the slender-body term, 0 removes it
    double noseGate = 0.17;          // cos(alpha) over which the slender term fades in, numerical choice
    double flapNormalCd = 1.2;       // C_Np, plate at 90 deg, estimate
    double flapSlopeFwd = 1.0;       // K_p, estimate
    double flapSlopeAft = 1.0;       // K_p, estimate (slender wing, aspect ratio about 0.65)
    double interferenceFwd = 1.0;    // kappa, body-flap interference, estimate (least known)
    double interferenceAft = 1.0;    // kappa, estimate
    double flapInPlaneSmoothing = 0.05;  // eps in the smoothed in-plane speed, numerical choice
    double machLimit = 0.5;          // validity flag only

    // Order: fwd L, fwd R, aft L, aft R. Forward area [m^2] and arm [m]: estimate from the mesh.
    // The forward flaps rest in the mesh at a mid fold of about 35 deg (34.6 and 35.1 deg measured
    // two ways). Projected directly onto the flap plate plane they give about 16.5 m^2 (about
    // 16.7 m^2 allowing for the 9 deg nose lean) and a 1.71 m arm. Dividing the y-z silhouette by
    // cos(fold) is not used: plate thickness inflates the silhouette, so it overcorrects (about
    // 18 m^2). Aft: mesh. The plate plane method gives 32.1 m^2 and 1.49 m for the aft flap,
    // close to the 31.7 m^2 and 1.5 m kept here.
    std::array<FlapGeometry, kFlapCount> flaps = {{{16.5, -1.16, 3.55, 44.35, 1.71, 1.0},
                                                   {16.5, -1.16, -3.55, 44.35, 1.71, -1.0},
                                                   {31.7, 0.0, 4.86, 5.2, 1.5, 1.0},
                                                   {31.7, 0.0, -4.86, 5.2, 1.5, -1.0}}};
};

// Multipliers for Monte Carlo and sensitivity studies. The default is nominal.
struct AeroDispersions {
    double bodyCrossflow = 1.0;
    double axialNose = 1.0;
    double axialBase = 1.0;
    std::array<double, kFlapCount> flapNormal = {1.0, 1.0, 1.0, 1.0};
    std::array<double, kFlapCount> flapSlope = {1.0, 1.0, 1.0, 1.0};
    std::array<double, kFlapCount> interference = {1.0, 1.0, 1.0, 1.0};
    double bodyLoadHeightShift = 0.0;  // [m], moves where the strip forces act
};

// Draws uniform dispersions over the ranges of plan section 4 with sim::Rng. Interference is
// independent between the forward and aft pairs and equal left/right. Same seed, same result.
// Call at scenario build only; pass deriveSeed(masterSeed, "aero").
AeroDispersions drawDispersions(uint64_t seed);

}  // namespace sim::vehicle::aero
