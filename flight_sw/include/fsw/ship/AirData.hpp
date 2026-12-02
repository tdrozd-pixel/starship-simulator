#pragma once

// Dynamic pressure and angle of attack without air data sensors (flight10k_plan section 3):
// q = mass * |specific force normal to body z| / normalForceArea, filtered, with a floor; alpha from
// the navigation velocity minus the forecast wind. Valid only while the aerodynamic normal force
// dominates the specific force (engines off; RCS forces are small). Owner: control.

#include "fsw/ship/ShipConfig.hpp"
#include "fsw/ship/ShipTypes.hpp"

namespace fsw::ship {

// Density [kg/m^3] against height [m] above sea level: the ISA troposphere formula, held outside
// 0 to 11 km. Standard atmosphere knowledge, not the simulator's weather. The target frame height
// is used as the height above sea level (the site is at sea level, estimate).
inline double standardDensity(double height) {
    const double h = std::clamp(height, 0.0, 11000.0);
    return 1.225 * std::pow(1.0 - 2.25577e-5 * h, 4.2559);
}

// Dynamic pressure [Pa] from the air-relative velocity estimate and the standard density. Unlike
// AirData::dynamicPressure it has no floor and does not depend on the drag area estimate; it is
// only as good as the wind forecast. The attitude controller scales flap torque with it, so that
// it does not count on flaps where there is no air.
inline double kinematicDynamicPressure(double height, const Vec3& airVelocity) {
    return 0.5 * standardDensity(height) * dot(airVelocity, airVelocity);
}

// Force normal to body z per unit dynamic pressure at an angle of attack, divided by its value
// at 90 deg, belly trim flaps. ESTIMATE from `aero_sweep sweep --case G285 --fwd 57.4 --aft 58.6
// --alpha 0:180:15` (the same windward and leeward).
double normalForceShape(double angleOfAttack);

class AirDataEstimator {
public:
    struct Config {
        double filterTime = 0.5;  // [s] first-order filter on q
        double minDynamicPressure = 500.0;  // [Pa] floor on the estimate (control gains divide by it)
        double minShape = 0.3;  // floor on normalForceShape: the estimate is poor near nose or tail first
    };

    explicit AirDataEstimator(const ShipConfig& ship);  // default tuning
    AirDataEstimator(const ShipConfig& ship, const Config& config);

    // One cycle. enginesRunning true: the specific force includes thrust, so q is held (not updated).
    AirData update(const NavState& nav, const MassEstimate& mass, bool enginesRunning, double dt);
    void reset();

private:
    ShipConfig ship_;
    Config config_;
    double dynamicPressure_ = 0.0;  // [Pa] filtered, without the floor
    bool initialized_ = false;
};

}  // namespace fsw::ship
