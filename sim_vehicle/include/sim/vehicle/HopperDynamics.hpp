#pragma once

#include <memory>
#include <optional>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "sim/core/Bus.hpp"
#include "sim/core/ContinuousSystem.hpp"
#include "sim/env/Atmosphere.hpp"
#include "sim/env/Gravity.hpp"
#include "sim/env/Weather.hpp"
#include "sim/vehicle/HopperParams.hpp"
#include "sim/vehicle/Messages.hpp"
#include "sim/vehicle/Rcs.hpp"
#include "sim/vehicle/aero/ComponentAero.hpp"

namespace sim::vehicle {

using EngineVector = Eigen::Matrix<double, kEngineCount, 1>;  // all six engines
using EngineGimbals = Eigen::Matrix<double, 2, kSeaLevelEngineCount>;  // sea-level engines; row 0 pitch, row 1 yaw [rad]
using EngineState = fsw::EngineState;
using FlapVector = Eigen::Matrix<double, aero::kFlapCount, 1>;  // order: fwd L, fwd R, aft L, aft R

using RcsValveVector = Eigen::Matrix<double, kRcsThrusterCapacity, 1>;  // order as in fsw/Hal.hpp
using RcsGasVector = Eigen::Matrix<double, kRcsSupplyCount, 1>;         // order of fsw::RcsSupply

// Frames: local ENU world frame (z up), body frame with +z along the vehicle
// axis toward the nose. q rotates body vectors into the world frame.
// `position` and `velocity` are the center of mass. Use basePosition() for the
// vehicle base (the reference point of the truth stream, altimeter and contact).
struct HopperState {
    Eigen::Vector3d position = Eigen::Vector3d::Zero();         // CG, world [m]
    Eigen::Vector3d velocity = Eigen::Vector3d::Zero();         // CG, world [m/s]
    Eigen::Quaterniond attitude = Eigen::Quaterniond::Identity();  // body -> world
    Eigen::Vector3d angularRate = Eigen::Vector3d::Zero();      // body [rad/s]
    double propellantMass = 0.0;                               // [kg]
    EngineVector throttle = EngineVector::Zero();              // actual, per engine (0..2 SL, 3..5 RVac)
    EngineGimbals gimbal = EngineGimbals::Zero();              // actual, per sea-level engine [rad]
    FlapVector flapAngle = FlapVector::Zero();                 // actual fold angle [rad], 0 fully extended
    // RCS (all zero and constant while params.rcs.enabled is false).
    RcsValveVector rcsValve = RcsValveVector::Zero();          // actual valve opening, 0 to 1
    RcsGasVector rcsGas = RcsGasVector::Zero();                // gas in each supply [kg]
};

struct HopperDeriv {
    Eigen::Vector3d positionDot = Eigen::Vector3d::Zero();
    Eigen::Vector3d velocityDot = Eigen::Vector3d::Zero();
    Eigen::Vector4d attitudeDot = Eigen::Vector4d::Zero();  // quaternion coeffs (x, y, z, w)
    Eigen::Vector3d angularRateDot = Eigen::Vector3d::Zero();
    double propellantMassDot = 0.0;
    EngineVector throttleDot = EngineVector::Zero();
    EngineGimbals gimbalDot = EngineGimbals::Zero();
    FlapVector flapDot = FlapVector::Zero();  // [rad/s]
    RcsValveVector rcsValveDot = RcsValveVector::Zero();  // [1/s]
    RcsGasVector rcsGasDot = RcsGasVector::Zero();        // [kg/s]
};

HopperDeriv operator+(const HopperDeriv& a, const HopperDeriv& b);
HopperDeriv operator*(double s, const HopperDeriv& d);
HopperState addScaled(const HopperState& x, const HopperDeriv& dx, double h);

struct TouchdownReport {
    bool occurred = false;
    double time = 0.0;
    double verticalSpeed = 0.0;    // [m/s], positive down
    double horizontalSpeed = 0.0;  // [m/s]
    double east = 0.0;             // base position at touchdown [m]
    double north = 0.0;            // [m]
};

// First contact of the hull with the ground, with HopperParams::hullContact: a hull point reaches
// the ground while the base center is still more than kHullImpactBaseClearance above it (closer
// to the ground than that, the base contact handles it).
constexpr double kHullImpactBaseClearance = 0.5;  // [m] numerical choice

struct HullImpactReport {
    bool occurred = false;
    double time = 0.0;           // [s]
    double heightOnHull = 0.0;   // of the contact point above the base, body [m]
    double speed = 0.0;          // [m/s] speed of the contact point
};

// Placeholder mass properties: dry mass as a thin cylindrical shell centered at
// its CG, propellant as a solid column. The CG is fixed at the initial load (the
// FixedColumn model). With MassModelType::TwoTank these are a TABLE FOR FLIGHT
// SOFTWARE KNOWLEDGE only: the CG at the initial load, the inertia with empty
// tanks as "dry" and the rest up to the initial load as "propellant" (a linear
// stand-in). The dynamics then uses TwoTankMassModel live; read cgHeight() and
// massState() for the current values.
// TODO(phase 1, item 8): tank geometry and fill levels, slosh.
struct HopperMassProperties {
    double cgHeight = 0.0;                     // [m] above base
    double transverseInertiaDry = 0.0;         // [kg m^2] about the vehicle CG
    double axialInertiaDry = 0.0;              // [kg m^2]
    double transverseInertiaPropellant = 0.0;  // [kg m^2] at the initial load
    double axialInertiaPropellant = 0.0;       // [kg m^2] at the initial load
};

HopperMassProperties hopperMassProperties(const HopperParams& params);

// What holds the vehicle. Free has no numeric effect. HeldByArms: caught by the tower arms
// (pose frozen, velocity and rates zero). Crashed: frozen in place (placeholder,
// TODO(phase 7, item 40): structural damage). Actuators and propellant keep integrating.
enum class Constraint { Free, HeldByArms, Crashed };

// 6DOF rigid body with three gimbaled sea-level engines and three fixed Raptor Vacuums, per-engine
// throttle and gimbal actuator dynamics, four flap actuators, aerodynamics selected by
// HopperParams::aeroModel, a fixed or two-tank mass model (live CG and inertia), cold gas reaction
// control thrusters (HopperParams::rcs, off by default) and a simple ground contact.
// TODO(phase 1, item 7): variable-mass terms (Idot, CG motion, jet damping).
class HopperDynamics final : public ContinuousSystem {
public:
    // Build `initial` with stateOnPad() to start standing on the ground.
    HopperDynamics(const HopperParams& params, const HopperState& initial);

    void initialize(Bus& bus) override;
    void prepare(double t) override;
    void integrate(double t, double dt) override;
    bool halted() const override { return halted_; }

    // Truth, for sensor models and logging only. Flight software never sees this.
    const HopperState& state() const { return x_; }
    // Total mass [kg]: dry plus liquid propellant, less the RCS gas vented so far.
    double mass() const {
        double total = params_.dryMass + x_.propellantMass;
        if (params_.rcs.enabled) {
            total -= rcsGasVented();
        }
        return total;
    }
    bool engineRunning() const;  // any engine
    bool engineRunning(int i) const { return engineRunning_[i]; }
    // Commanded on but refused (RVac flow separation at high ambient pressure).
    bool engineInhibited(int i) const { return engineInhibited_[i]; }
    EngineState engineState(int i) const;
    // Mean over the three sea-level engines (the RVacs are not included).
    double meanThrottle() const { return x_.throttle.head<kSeaLevelEngineCount>().mean(); }
    Eigen::Vector2d meanGimbal() const { return x_.gimbal.rowwise().mean(); }
    Eigen::Vector3d accelerationWorld() const { return lastDeriv_.velocityDot; }
    Eigen::Vector3d specificForceBody() const;  // what an ideal accelerometer at the CG reads
    // Live CG height above the base [m]. Constant with the FixedColumn mass model. Every user of
    // the CG height outside the mass model takes it from here.
    double cgHeight() const { return cgHeight_; }
    // Mass, CG and inertia at the current state.
    MassState massState() const;
    // What an ideal accelerometer at this body point (from the base) reads [m/s^2]: the CG specific
    // force plus the angular and centripetal terms. Uses the state of the latest prepare().
    Eigen::Vector3d specificForceBodyAt(const Eigen::Vector3d& bodyFromBase) const;
    // RCS. Actual valve openings are state().rcsValve.
    double rcsSupplyPressure(int supply) const;  // actual [Pa], 0 without an RCS
    double rcsGasVented() const;  // initial gas minus gas now, summed over the supplies [kg]
    // RCS force and torque about the CG at the state of the latest prepare(), body [N], [N m].
    Eigen::Vector3d rcsForceBody() const { return rcsForceBody_; }
    Eigen::Vector3d rcsTorqueBody() const { return rcsTorqueBody_; }
    // Inject or clear a valve failure (scenario setup, tests and fault injection between steps).
    void setRcsFault(int thruster, RcsFault fault) { params_.rcs.fault[static_cast<std::size_t>(thruster)] = fault; }
    const HullImpactReport& hullImpact() const { return hullImpact_; }
    // Actual flap angles are state().flapAngle. Actual flap rates from the latest prepare() [rad/s].
    FlapVector flapRate() const { return lastDeriv_.flapDot; }
    // Aerodynamic loads and flight condition at the state of the latest prepare() (RK4 substages
    // never write it); all zero before the first one. With SimpleDrag the force, moment, angles,
    // Mach, dynamic pressure and validity flag are filled and the hinge moments are zero (no flap
    // model).
    const aero::AeroOutput& aeroOutput() const { return aeroOutput_; }
    // A point given in the body frame relative to the base, in world coordinates.
    Eigen::Vector3d pointWorld(const Eigen::Vector3d& bodyFromBase) const;
    Eigen::Vector3d pointVelocityWorld(const Eigen::Vector3d& bodyFromBase) const;
    Eigen::Vector3d basePosition() const { return pointWorld(Eigen::Vector3d::Zero()); }
    double maxAltitude() const { return maxAltitude_; }  // of the base
    // Catch pins (two, at +/- catchPinOffset along body y, catchPinHeight above the base), pin 0 on +y.
    Eigen::Vector3d pinWorld(int i) const { return pointWorld(pinBody(i)); }
    Eigen::Vector3d pinVelocityWorld(int i) const { return pointVelocityWorld(pinBody(i)); }
    // Constrain the vehicle: shift the pose by `cgShift` (world [m]), zero velocity and angular rate,
    // and from then on integrate only actuators and propellant. Called by the tower model.
    void hold(Constraint constraint, const Eigen::Vector3d& cgShift);
    // Teleport to `state` (scenario setup and tests only, never from the step loop).
    void setState(const HopperState& state) {
        x_ = state;
        cgHeight_ = cgHeightOf(x_);
        onGround_ = baseHeightOf(x_) <= 1e-9;
    }
    Constraint constraint() const { return constraint_; }
    // Constrained and no engine running for `enginesOff` [s], or constrained for `afterHold` [s]: halt.
    void setHoldHaltTimes(double enginesOff, double afterHold) {
        haltEnginesOff_ = enginesOff;
        haltAfterHold_ = afterHold;
    }
    // TEST HOOK (start-state scenarios): the engines of `mask` (bit i = engine i) are already running at
    // their `throttle` as the scenario starts. Never from the step loop.
    void setEnginesRunning(unsigned mask, double throttle) {
        for (int i = 0; i < kEngineCount; ++i) {
            const bool on = (mask >> i) & 1u;
            engineRunning_[i] = on;
            ignitionPending_[i] = false;
            x_.throttle[i] = on ? throttle : 0.0;
        }
    }
    const TouchdownReport& touchdown() const { return touchdown_; }
    const HopperParams& params() const { return params_; }
    const HopperMassProperties& massProperties() const { return massProperties_; }

    // Initial state with the base at `baseEnu` (on the ground) and the given attitude. With an RCS
    // the supplies hold RcsParams::initialGasMass.
    static HopperState stateOnPad(const HopperParams& params, const Eigen::Vector3d& baseEnu,
                                  const Eigen::Quaterniond& attitude);

private:
    // `aeroOut`, when not null, receives the aerodynamic loads of this evaluation.
    HopperDeriv derivatives(const HopperState& x, const ActuatorCommandMsg& u,
                            aero::AeroOutput* aeroOut = nullptr) const;
    // RCS force and torque about the CG and gas flow out of each supply at state `x`.
    struct RcsLoad {
        Eigen::Vector3d force = Eigen::Vector3d::Zero();   // body [N]
        Eigen::Vector3d torque = Eigen::Vector3d::Zero();  // body [N m]
        RcsGasVector flow = RcsGasVector::Zero();          // [kg/s], positive out of the supply
    };
    RcsLoad rcsLoad(const HopperState& x, double cg) const;
    double rcsGasVentedOf(const HopperState& x) const;  // [kg]
    double cgHeightOf(const HopperState& x) const;      // [m]
    Eigen::Matrix3d inertia(double propellantMass) const;
    Eigen::Vector3d pinBody(int i) const {
        return Eigen::Vector3d(0.0, i == 0 ? params_.catchPinOffset : -params_.catchPinOffset, params_.catchPinHeight);
    }
    double baseHeightOf(const HopperState& x) const;
    void applyGroundContact(double t);
    // True if the hull hit the ground; the vehicle is then frozen as crashed.
    bool applyHullContact(double t);

    HopperParams params_;
    HopperMassProperties massProperties_;
    std::optional<TwoTankMassModel> twoTank_;  // empty with FixedColumn
    double cgHeight_ = 0.0;                    // [m] above base, at the current state
    // RCS geometry at rated thrust (structure of arrays), filled from the params.
    double rcsPosition_[3][kRcsThrusterCapacity] = {};  // x, y, z from the base, body [m]
    double rcsRatedForce_[3][kRcsThrusterCapacity] = {};  // force on the vehicle, body [N]
    RcsValveDriver rcsValves_;
    // Hull contact rings: height above the base and radius [m] (structure of arrays).
    static constexpr int kHullRingCapacity = aero::kMaxStrips + 1;
    double hullHeight_[kHullRingCapacity] = {};
    double hullRadius_[kHullRingCapacity] = {};
    int hullRingCount_ = 0;
    Eigen::Matrix<double, 3, kEngineCount> enginePositions_;  // thrust application points from the CG, body [m]
    // Per-engine constants (structure of arrays), filled from the params.
    double ratedVacuumThrust_[kEngineCount] = {};  // [N]
    double exitArea_[kEngineCount] = {};           // [m^2]
    double vacuumIsp_[kEngineCount] = {};          // [s]
    double minThrottle_[kEngineCount] = {};        // fraction
    double ignitionDelay_[kEngineCount] = {};      // [s]
    double throttleTau_[kEngineCount] = {};        // [s]
    double throttleRate_[kEngineCount] = {};       // [1/s]
    double maxAmbientPressure_[kEngineCount] = {}; // [Pa] start inhibit above this
    HopperState x_;
    HopperDeriv lastDeriv_;
    std::unique_ptr<const aero::AeroModel> componentAero_;  // null with SimpleDrag
    aero::AeroOutput aeroOutput_;                           // from prepare() only
    env::StandardAtmosphere1976 atmosphere_;
    env::UniformGravity gravity_;
    env::WeatherSample weather_;

    const Channel<ActuatorCommandMsg>* commandChannel_ = nullptr;
    const Channel<env::WeatherSample>* weatherChannel_ = nullptr;
    Channel<env::WeatherConditions>* weatherConditionsChannel_ = nullptr;
    ActuatorCommandMsg command_;

    bool engineRunning_[kEngineCount] = {};
    bool engineInhibited_[kEngineCount] = {};
    bool ignitionPending_[kEngineCount] = {};
    double ignitionAt_[kEngineCount] = {};

    bool onGround_ = true;
    bool hasFlown_ = false;
    bool halted_ = false;
    Constraint constraint_ = Constraint::Free;
    double heldTime_ = 0.0;      // [s] since hold()
    double noEngineTime_ = 0.0;  // [s] constrained with no engine running
    double haltEnginesOff_ = 2.0;  // [s]
    double haltAfterHold_ = 20.0;  // [s]
    double maxAltitude_ = 0.0;
    TouchdownReport touchdown_;
    HullImpactReport hullImpact_;
    Eigen::Vector3d rcsForceBody_ = Eigen::Vector3d::Zero();   // [N] from prepare()
    Eigen::Vector3d rcsTorqueBody_ = Eigen::Vector3d::Zero();  // [N m] from prepare()
};

}  // namespace sim::vehicle
