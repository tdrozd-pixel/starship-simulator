#pragma once

// Vehicle mass models (build order item 8, minimal two-tank part).
//
// FixedColumn (default, the hop): hopperMassProperties() in HopperDynamics: a fixed CG and one
// propellant column. Its numbers must not change by a bit.
// TwoTank (the 10 km flight): two propellant lumps, one propellant state, live CG and inertia
// (docs/flight10k_plan.md, section 2). Neglected: Idot, jet damping, slosh, and the velocity of
// the structure relative to the moving CG. The dynamics keeps the STRUCTURE continuous: when the CG
// moves along the axis, the CG position state moves with it so the base does not jump (which would
// also pin the vehicle to the pad, since contact is at the base).
namespace sim::vehicle {

enum class MassModelType { FixedColumn, TwoTank };

// Estimates; dry mass, dry CG, radius and length come from HopperParams. With L = landingLoad and
// propellant P: if P > L the header holds headerLoad and the main tank the rest, otherwise the
// header holds headerLoad * P / L. The 135 t of landing propellant is a labeled surrogate that no
// real header tank holds.
struct TwoTankParams {
    double headerLoad = 61000.0;        // [kg] estimate (surrogate)
    double landingLoad = 135000.0;      // [kg] estimate (surrogate)
    double headerCgHeight = 45.0;       // [m] above base, estimate
    double mainCgHeight = 10.0;         // [m] above base, estimate
    double headerColumnLength = 4.0;    // [m] estimate
    double mainColumnLength = 4.0;      // [m] estimate
    double mainRadius = 4.5;            // [m]
    double propellantDensity = 833.0;   // [kg/m^3] LOX/methane bulk, estimate; sets the header radius
};

struct MassState {
    double mass = 0.0;               // [kg] total
    double cgHeight = 0.0;           // [m] above base
    double transverseInertia = 0.0;  // about the CG, body x and y [kg m^2]
    double axialInertia = 0.0;       // about body z [kg m^2]
    double headerPropellant = 0.0;   // [kg]
    double mainPropellant = 0.0;     // [kg]
};

// Pure and allocation free.
class TwoTankMassModel {
public:
    // Throws std::invalid_argument for non-physical parameters.
    // dryMass [kg], dryCgHeight, bodyRadius, bodyLength [m]: the dry mass is a thin cylindrical shell.
    TwoTankMassModel(const TwoTankParams& tanks, double dryMass, double dryCgHeight, double bodyRadius,
                     double bodyLength);

    // propellant: liquid propellant remaining [kg]. rcsGasVented [kg] reduces the total mass only;
    // its effect on the CG and inertia is neglected (docs/rcs_design.md, section 5).
    MassState evaluate(double propellant, double rcsGasVented) const noexcept;

private:
    TwoTankParams tanks_;
    double dryMass_;
    double dryCgHeight_;
    double bodyRadius_;
    double bodyLength_;
};

}  // namespace sim::vehicle
