#pragma once

// Turns a requested aerodynamic body torque into four flap fold angles (flight10k_plan section 3,
// the pattern table in ShipFlapConfig). Pure: no state. Owner: control.
//
// Torques are RELATIVE to the belly trim folds and refer to the belly flop (alpha 90, flow on the
// belly). Away from that the caller scales the torque (BellyAttitudeController: the flaps make
// less at other angles of attack and the opposite with the flow on the leeward side).
//
// Flap model, per unit dynamic pressure q: one table per flap pair of the moment against the fold
// angle (ESTIMATE from aero_sweep, FlapAllocator.cpp). Near the belly trim its slopes are the
// ShipFlapConfig gains: M_x = q (yawGain y + rollPatternYaw r), M_y = q pitchGain p,
// M_z = q (yawPatternRoll y + rollGain r) for pattern amplitudes (p, y, r) [rad]. A table is
// used instead of the five constants because away from the trim they change completely: at folds
// forward 77 / aft 33 deg the roll pattern makes mostly heading. Yaw and roll are coupled, so
// the 2 by 2 matrix at the current pitch deflection is inverted.
//
// The pitch deflection moves the forward and aft pairs in opposite directions. When one pair
// reaches its limit the other keeps moving until the mean fold reaches minMeanFold.
// Priority when limited: pitch, then roll, then yaw (heading). Folds stay within [minFold, maxFold]
// and their mean never goes below minMeanFold (the config limits assume the trim mean is above it).

#include "fsw/ship/ShipConfig.hpp"
#include "fsw/ship/ShipTypes.hpp"

namespace fsw::ship {

class FlapAllocator {
public:
    struct Config {
        // Below this dynamic pressure the flaps hold the trim folds (their torque is negligible and the
        // inverted gain would saturate them) [Pa].
        double minDynamicPressure = 200.0;
        // The pitch deflection stops this far inside the fold limits, to leave room for roll [rad].
        double rollReserve = 3.0 * kDeg;
    };

    struct Result {
        double angle[kFlapCount] = {};  // commanded fold angle [rad]
        Vec3 achievedTorque;  // of the commanded angles with the flap model [N m]; zero below minDynamicPressure
        Vec3 residualTorque;  // requested minus achieved [N m]
        bool pitchSaturated = false;
        bool rollSaturated = false;
        bool yawSaturated = false;
    };

    explicit FlapAllocator(const ShipConfig& ship);  // default tuning
    FlapAllocator(const ShipConfig& ship, const Config& config);

    // torque: requested body torque about the CG relative to the belly trim [N m]; q [Pa].
    // The pitch pattern stays within +/- pitchBudget of the trim.
    Result allocate(const Vec3& torque, double dynamicPressure) const;
    // The same with the pitch budget centered on `pitchCenter` [rad of pitch deflection]: the
    // attitude controller moves the center for the aerodynamic trim it expects or has learned.
    // `torque` is still relative to the nominal belly trim.
    Result allocate(const Vec3& torque, double dynamicPressure, double pitchCenter) const;
    // Largest torque magnitude the budgets give on each axis alone at q [N m], about the nominal trim.
    Vec3 authority(double dynamicPressure) const;

    // Model torque [N m] of any four fold angles relative to the belly trim.
    Vec3 modelTorque(const double (&angle)[kFlapCount], double dynamicPressure) const;
    // The pitch deflection [rad] whose M_y per unit q is `pitchPerPressure` [m^3], limited to what
    // the folds can do.
    double pitchDeflectionFor(double pitchPerPressure) const;
    // Fold angles of a pure pitch deflection [rad], within the limits.
    void pitchFolds(double deflection, double (&angle)[kFlapCount]) const;

private:
    ShipConfig ship_;
    Config config_;
};

}  // namespace fsw::ship
