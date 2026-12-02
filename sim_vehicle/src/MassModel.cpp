#include "sim/vehicle/MassModel.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

// The law of docs/flight10k_plan.md, section 2, as in aero_sweep: the dry mass is a thin
// cylindrical shell at its CG, each tank a solid cylinder on the axis that turns with the wall
// (no slosh, TODO(phase 1, item 13)). The flight software has its own copy of this law.
namespace sim::vehicle {

TwoTankMassModel::TwoTankMassModel(const TwoTankParams& tanks, double dryMass, double dryCgHeight,
                                   double bodyRadius, double bodyLength)
    : tanks_(tanks),
      dryMass_(dryMass),
      dryCgHeight_(dryCgHeight),
      bodyRadius_(bodyRadius),
      bodyLength_(bodyLength) {
    // Written so that NaN is rejected too.
    if (!(dryMass_ > 0.0 && bodyRadius_ > 0.0 && bodyLength_ > 0.0 && tanks_.headerLoad >= 0.0 &&
          tanks_.landingLoad > 0.0 && tanks_.headerLoad <= tanks_.landingLoad && tanks_.headerColumnLength > 0.0 &&
          tanks_.mainColumnLength > 0.0 && tanks_.mainRadius > 0.0 && tanks_.propellantDensity > 0.0)) {
        throw std::invalid_argument("TwoTankMassModel: bad tank or body parameters");
    }
}

MassState TwoTankMassModel::evaluate(double propellant, double rcsGasVented) const noexcept {
    MassState state;
    const double load = std::max(0.0, propellant);  // [kg]
    state.headerPropellant =
        load > tanks_.landingLoad ? tanks_.headerLoad : tanks_.headerLoad * load / tanks_.landingLoad;
    state.mainPropellant = load - state.headerPropellant;

    const double structured = dryMass_ + load;  // [kg] before venting
    state.mass = structured - rcsGasVented;
    state.cgHeight = (dryMass_ * dryCgHeight_ + state.headerPropellant * tanks_.headerCgHeight +
                      state.mainPropellant * tanks_.mainCgHeight) /
                     structured;

    // Dry: thin cylindrical shell of the full length.
    const double r2 = bodyRadius_ * bodyRadius_;
    const double dryOffset = dryCgHeight_ - state.cgHeight;
    state.transverseInertia =
        dryMass_ * (0.5 * r2 + bodyLength_ * bodyLength_ / 12.0) + dryMass_ * dryOffset * dryOffset;
    state.axialInertia = dryMass_ * r2;

    const auto addLump = [&state](double mass, double radius, double length, double height) {
        const double offset = height - state.cgHeight;
        state.transverseInertia += mass * (3.0 * radius * radius + length * length) / 12.0 + mass * offset * offset;
        state.axialInertia += 0.5 * mass * radius * radius;
    };
    addLump(state.mainPropellant, tanks_.mainRadius, tanks_.mainColumnLength, tanks_.mainCgHeight);
    // Header: the radius that holds its propellant in the column length (a compact nose tank).
    const double headerRadius = std::sqrt(state.headerPropellant /
                                          (tanks_.propellantDensity * std::numbers::pi * tanks_.headerColumnLength));
    addLump(state.headerPropellant, headerRadius, tanks_.headerColumnLength, tanks_.headerCgHeight);
    return state;
}

}  // namespace sim::vehicle
