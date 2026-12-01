#pragma once

#include <array>
#include <complex>
#include <string>
#include <vector>

#include <Eigen/Core>

#include "sim/vehicle/aero/ComponentAero.hpp"

// Analysis helpers of the offline trim and authority study (docs/aero_trim_study.md).
// Everything here rests on estimated geometry, coefficients and mass properties. It says nothing
// about the real vehicle. Angles are radians internally; degrees appear only at the CLI and in tables.
namespace aero_sweep {

namespace aero = sim::vehicle::aero;

inline constexpr double kDeg = 3.14159265358979323846 / 180.0;  // [rad/deg]
inline constexpr double kGravity = 9.80665;                     // [m/s^2]

// Flap fold angles [rad]: fwd L, fwd R, aft L, aft R.
using Flaps = std::array<double, aero::kFlapCount>;
inline Flaps pairFlaps(double fwd, double aft) { return {fwd, fwd, aft, aft}; }

// Mass case of the study: dry mass plus two separate propellant lumps (aft tanks and a nose header
// tank). All values are estimates.
struct MassCase {
    std::string name = "H20A10";
    double dryMass = 150000.0;     // [kg] estimate, as HopperParams::dryMass
    double dryCgHeight = 22.0;     // [m] above base, estimate
    double headerMass = 20000.0;   // [kg] estimate: nose header tank propellant
    double headerCgHeight = 45.0;  // [m] estimate (invented tank location)
    double aftMass = 10000.0;      // [kg] estimate: propellant and residual in the aft tanks
    double aftCgHeight = 10.0;     // [m] estimate
    double columnLength = 4.0;     // [m] estimate, both propellant columns (self inertia only)

    double mass() const { return dryMass + headerMass + aftMass; }  // [kg]
    double cgHeight() const {                                      // [m]
        return (dryMass * dryCgHeight + headerMass * headerCgHeight + aftMass * aftCgHeight) / mass();
    }
};

MassCase makeCase(const std::string& name, double headerTonnes, double aftTonnes);
// The study's cases. kRecommendedCase names the one the study recommends.
std::vector<MassCase> studyCases();
inline constexpr const char* kRecommendedCase = "H20A10";
MassCase findCase(const std::string& name);  // throws std::invalid_argument

// Principal inertias about the CG [kg m^2]; the vehicle is taken as axisymmetric.
struct Inertia {
    double transverse = 0.0;  // about body x and y
    double axial = 0.0;       // about body z
    Eigen::Vector3d diagonal() const { return {transverse, transverse, axial}; }
};
// Dry mass as a thin cylindrical shell (9 m x 52 m) at its CG, as hopperMassProperties does. Each
// propellant lump is its own solid cylinder, columnLength long, that rotates with the tank wall (no
// slosh): aft radius 4.5 m, header radius from 833 kg/m^3 (estimates). Flap mass is neglected.
Inertia inertiaOf(const MassCase& c);
// What hopperMassProperties would give if both lumps were merged into its single column (4.5 m
// radius, columnLength long) at their combined CG. For comparison only.
Inertia singleColumnInertia(const MassCase& c);

// ComponentAero plus an optional sensitivity term that the model leaves out (plan section 3.1):
// the base-first potential force of Jorgensen, NASA TR R-474, eq. 2.12 and 2.14, reconstructed as
// one lumped force at V_body / A_base below the nose apex, with the form docs/flight10k_plan.md
// proposes (faded in over the model's noseGate). It is NOT part of the sim model.
class Aero {
public:
    // baseFirstScale 0 is the sim model, 1 adds the whole term.
    explicit Aero(const aero::AeroDispersions& dispersions = {}, double baseFirstScale = 0.0,
                  const aero::AeroParams& params = {});
    void evaluate(const aero::AeroInput& in, aero::AeroOutput& out) const;
    double baseFirstHeight() const { return baseFirstHeight_; }  // [m] above base
    const aero::AeroDispersions& dispersions() const { return model_.dispersions(); }

private:
    aero::ComponentAero model_;
    double baseFirstScale_;
    double baseArea_ = 0.0;         // [m^2]
    double baseFirstHeight_ = 0.0;  // [m]
};

// Input for a steady flow: speed V at angle of attack alpha and aero roll, optional body rates.
aero::AeroInput flowInput(double speed, double alpha, double roll, double cg, double density, const Flaps& flaps,
                          const Eigen::Vector3d& rates = Eigen::Vector3d::Zero());

// Loads divided by dynamic pressure at a fixed flow direction with no rotation. With no rates the
// loads are exactly proportional to q, and the model has no flap-to-flap or flap-to-body
// interference, so body and the four flaps add. force is [m^2], moment [m^3].
struct Load {
    Eigen::Vector3d force = Eigen::Vector3d::Zero();
    Eigen::Vector3d moment = Eigen::Vector3d::Zero();
    double hinge = 0.0;  // [m^3], flap loads only
};

// Per-flap tables on a 1 deg grid over [minDeg, maxDeg].
struct FlapTables {
    int minDeg = 0;
    int maxDeg = 85;
    Load body;
    std::array<std::vector<Load>, aero::kFlapCount> flap;
    const Load& at(int i, int deg) const { return flap[static_cast<std::size_t>(i)][static_cast<std::size_t>(deg - minDeg)]; }
    Load total(const std::array<int, aero::kFlapCount>& deg) const;
};
FlapTables makeTables(const aero::AeroDispersions& dispersions, double baseFirstScale, double cg, double alpha, double roll,
                      int minDeg, int maxDeg);

// Steady loads per q for any (fractional) flap angles.
Load loadsPerQ(const Aero& model, double cg, double alpha, double roll, const Flaps& flaps);

// Pitch capability at one flow direction for a flap range (left/right equal).
struct PitchWindow {
    double cpLow = 0.0;     // lowest CG at which no more nose-down moment is left: fwd/aft setting of max M_y
    double cpHigh = 0.0;    // highest CG
    double noseDown = 0.0;  // max M_y / q [m^3], >= 0 if trim is possible
    double noseUp = 0.0;    // -min M_y / q [m^3], >= 0 if trim is possible
    double noseDownCg = 0.0;  // CG margin, max M_y / |F_x| [m]
    double noseUpCg = 0.0;    // CG margin [m]
    bool trims() const { return noseDown > 0.0 && noseUp > 0.0; }
};
// Uses the extremes of M_y over every fold angle in the range (1 deg grid), so it stays right if
// the range includes the flap load reversal.
PitchWindow pitchWindow(const aero::AeroDispersions& dispersions, double baseFirstScale, double cg, double alpha,
                        double minFold, double maxFold);

// Trim at one flow direction with fwd = mean + split, aft = mean - split, both inside the range.
struct Trim {
    bool ok = false;
    double fwd = 0.0;  // [rad]
    double aft = 0.0;  // [rad]
};
Trim solveTrim(const Aero& model, double cg, double alpha, double mean, double minFold, double maxFold);

// Speed at which |aerodynamic force| = weight [m/s].
double terminalSpeed(const Load& load, double mass, double density);

// Largest |moment| about `axis` (0 x heading, 1 y pitch, 2 z roll) with the other two moments held
// inside `tolerance` [N m], over all four flaps independently on the 1 deg grid of `tables`.
struct Envelope {
    bool feasible = false;
    double moment = 0.0;  // signed moment about the axis per q [m^3]
    std::array<int, aero::kFlapCount> deg = {};
    Load load;
};
struct EnvelopePair {
    Envelope positive;
    Envelope negative;
};
EnvelopePair axisEnvelope(const FlapTables& tables, int axis, const Eigen::Vector3d& tolerancePerQ);

// Linearized free motion about a symmetric trim with the flaps fixed: states are the CG air
// velocity (body), body rates and the gravity direction in body axes, still air, uniform density.
// Heading about the vertical is cyclic and does not appear. Longitudinal (u_x, u_z, w_y, g_x, g_z)
// and lateral (u_y, w_x, w_z, g_y) motions decouple at a symmetric trim.
struct Modes {
    std::vector<std::complex<double>> longitudinal;  // [1/s], the trivial |g| zero removed
    std::vector<std::complex<double>> lateral;       // [1/s]
    double speed = 0.0;                              // trim speed [m/s]
    double pitchElevation = 0.0;                     // nose above the horizon [rad]
    double symmetryError = 0.0;                      // largest coupling between the two blocks
};
Modes linearModes(const Aero& model, const MassCase& massCase, double alpha, const Flaps& flaps, double density);

}  // namespace aero_sweep
