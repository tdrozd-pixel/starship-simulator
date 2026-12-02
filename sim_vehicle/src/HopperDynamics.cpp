#include "sim/vehicle/HopperDynamics.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>

#include "sim/core/Integrator.hpp"
#include "sim/core/Profiling.hpp"

namespace sim::vehicle {

HopperDeriv operator+(const HopperDeriv& a, const HopperDeriv& b) {
    HopperDeriv r;
    r.positionDot = a.positionDot + b.positionDot;
    r.velocityDot = a.velocityDot + b.velocityDot;
    r.attitudeDot = a.attitudeDot + b.attitudeDot;
    r.angularRateDot = a.angularRateDot + b.angularRateDot;
    r.propellantMassDot = a.propellantMassDot + b.propellantMassDot;
    r.throttleDot = a.throttleDot + b.throttleDot;
    r.gimbalDot = a.gimbalDot + b.gimbalDot;
    r.flapDot = a.flapDot + b.flapDot;
    r.rcsValveDot = a.rcsValveDot + b.rcsValveDot;
    r.rcsGasDot = a.rcsGasDot + b.rcsGasDot;
    return r;
}

HopperDeriv operator*(double s, const HopperDeriv& d) {
    HopperDeriv r;
    r.positionDot = s * d.positionDot;
    r.velocityDot = s * d.velocityDot;
    r.attitudeDot = s * d.attitudeDot;
    r.angularRateDot = s * d.angularRateDot;
    r.propellantMassDot = s * d.propellantMassDot;
    r.throttleDot = s * d.throttleDot;
    r.gimbalDot = s * d.gimbalDot;
    r.flapDot = s * d.flapDot;
    r.rcsValveDot = s * d.rcsValveDot;
    r.rcsGasDot = s * d.rcsGasDot;
    return r;
}

HopperState addScaled(const HopperState& x, const HopperDeriv& dx, double h) {
    HopperState r;
    r.position = x.position + h * dx.positionDot;
    r.velocity = x.velocity + h * dx.velocityDot;
    r.attitude.coeffs() = x.attitude.coeffs() + h * dx.attitudeDot;
    r.attitude.normalize();
    r.angularRate = x.angularRate + h * dx.angularRateDot;
    r.propellantMass = x.propellantMass + h * dx.propellantMassDot;
    r.throttle = x.throttle + h * dx.throttleDot;
    r.gimbal = x.gimbal + h * dx.gimbalDot;
    r.flapAngle = x.flapAngle + h * dx.flapDot;
    r.rcsValve = x.rcsValve + h * dx.rcsValveDot;
    r.rcsGas = x.rcsGas + h * dx.rcsGasDot;
    return r;
}

namespace {

double firstOrderRate(double current, double target, double timeConstant, double rateLimit) {
    const double rate = (target - current) / timeConstant;
    return std::clamp(rate, -rateLimit, rateLimit);
}

// Flight condition for SimpleDrag, same definitions as aero::AeroOutput. Reporting only.
void flightCondition(const Eigen::Vector3d& airVelocityBody, const env::AtmosphereSample& air, double machLimit,
                     aero::AeroOutput& out) {
    const double speed = airVelocityBody.norm();
    if (speed < 1e-6) {
        return;
    }
    out.angleOfAttack = std::atan2(airVelocityBody.head<2>().norm(), airVelocityBody.z());
    out.aeroRoll = std::atan2(airVelocityBody.y(), airVelocityBody.x());
    out.mach = speed / air.speedOfSound;
    out.dynamicPressure = 0.5 * air.density * speed * speed;
    out.outsideValidity = out.mach > machLimit;
}

}  // namespace

HopperMassProperties hopperMassProperties(const HopperParams& p) {
    HopperMassProperties m;
    if (p.massModel == MassModelType::TwoTank) {
        const TwoTankMassModel tanks(p.twoTank, p.dryMass, p.dryCgHeight, p.radius, p.length);
        const MassState loaded = tanks.evaluate(p.initialPropellant, 0.0);
        const MassState empty = tanks.evaluate(0.0, 0.0);
        m.cgHeight = loaded.cgHeight;
        m.transverseInertiaDry = empty.transverseInertia;
        m.axialInertiaDry = empty.axialInertia;
        m.transverseInertiaPropellant = loaded.transverseInertia - empty.transverseInertia;
        m.axialInertiaPropellant = loaded.axialInertia - empty.axialInertia;
        return m;
    }
    m.cgHeight = p.cgHeight();
    const double r2 = p.radius * p.radius;

    // Dry: thin cylindrical shell of the full length, centered at the dry CG.
    const double dryOffset = p.dryCgHeight - m.cgHeight;
    m.transverseInertiaDry =
        p.dryMass * (0.5 * r2 + p.length * p.length / 12.0) + p.dryMass * dryOffset * dryOffset;
    m.axialInertiaDry = p.dryMass * r2;

    // Propellant: solid column (rotates with the tank wall; no slosh yet, item 13).
    const double propOffset = p.propellantCgHeight - m.cgHeight;
    const double lp = p.propellantColumnLength;
    m.transverseInertiaPropellant =
        p.initialPropellant * (3.0 * r2 + lp * lp) / 12.0 + p.initialPropellant * propOffset * propOffset;
    m.axialInertiaPropellant = 0.5 * p.initialPropellant * r2;
    return m;
}

HopperState HopperDynamics::stateOnPad(const HopperParams& params, const Eigen::Vector3d& baseEnu,
                                       const Eigen::Quaterniond& attitude) {
    HopperState s;
    s.attitude = attitude;
    s.propellantMass = params.initialPropellant;
    const double cg = params.massModel == MassModelType::TwoTank ? hopperMassProperties(params).cgHeight
                                                                 : params.cgHeight();
    s.position = baseEnu + attitude * Eigen::Vector3d(0.0, 0.0, cg);
    s.flapAngle.setConstant(params.flapDefaultAngle);
    if (params.rcs.enabled) {
        for (int j = 0; j < kRcsSupplyCount; ++j) {
            s.rcsGas[j] = params.rcs.initialGasMass[static_cast<std::size_t>(j)];
        }
    }
    return s;
}

HopperDynamics::HopperDynamics(const HopperParams& params, const HopperState& initial)
    : params_(params), massProperties_(hopperMassProperties(params)), x_(initial) {
    if (params_.massModel == MassModelType::TwoTank) {
        twoTank_.emplace(params_.twoTank, params_.dryMass, params_.dryCgHeight, params_.radius, params_.length);
    }
    cgHeight_ = cgHeightOf(x_);
    if (params_.rcs.enabled) {
        const RcsParams& r = params_.rcs;
        // Written so that NaN is rejected too.
        bool valid = r.count >= 0 && r.count <= kRcsThrusterCapacity && r.valveTimeConstant > 0.0 &&
                     r.valveOpenDelay >= 0.0 && r.valveCloseDelay >= 0.0 && r.minOnTime >= 0.0 && r.isp > 0.0;
        for (std::size_t j = 0; j < static_cast<std::size_t>(kRcsSupplyCount); ++j) {
            valid = valid && r.referencePressure[j] > 0.0 && r.gasMassAtReference[j] > 0.0 &&
                    r.cutoffPressure[j] >= 0.0 && r.initialGasMass[j] >= 0.0 && r.repressRate[j] >= 0.0;
        }
        for (int i = 0; valid && i < r.count; ++i) {
            const int supply = static_cast<int>(r.supply[static_cast<std::size_t>(i)]);
            valid = supply >= 0 && supply < kRcsSupplyCount;
        }
        if (!valid) {
            throw std::invalid_argument("HopperDynamics: bad RCS parameters");
        }
        for (int i = 0; i < r.count; ++i) {
            const Eigen::Vector3d position = rcsThrusterPosition(r, i);
            const Eigen::Vector3d force = rcsThrusterForce(r, i);
            for (int axis = 0; axis < 3; ++axis) {
                rcsPosition_[axis][i] = position[axis];
                rcsRatedForce_[axis][i] = force[axis];
            }
        }
    }
    if (params_.hullContact) {
        const aero::AeroParams& hull = params_.aero;
        if (hull.stripCount < 1 || hull.stripCount > aero::kMaxStrips) {
            throw std::invalid_argument("HopperDynamics: hull contact needs a valid strip count");
        }
        for (int k = 0; k < hull.stripCount; ++k) {
            hullHeight_[k] = k * hull.stripLength;
            hullRadius_[k] = 0.5 * hull.stripDiameter[static_cast<std::size_t>(k)];
        }
        hullHeight_[hull.stripCount] = hull.stripCount * hull.stripLength;  // tip
        hullRadius_[hull.stripCount] = 0.0;
        hullRingCount_ = hull.stripCount + 1;
    }
    // The RVacs are fixed; their thrust acts in the same plane as the gimbal points (estimate).
    const double gimbalZ = params_.gimbalHeight - massProperties_.cgHeight;
    for (int i = 0; i < kEngineCount; ++i) {
        const bool sea = i < kSeaLevelEngineCount;
        const double azimuth = sea ? params_.engineAzimuth0 + 2.0 * std::numbers::pi * i / kSeaLevelEngineCount
                                   : params_.rvacAzimuth0 +
                                         2.0 * std::numbers::pi * (i - kFirstRvac) / kRvacCount;
        const double radius = sea ? params_.engineClusterRadius : params_.rvacClusterRadius;
        enginePositions_.col(i) = Eigen::Vector3d(radius * std::cos(azimuth), radius * std::sin(azimuth), gimbalZ);
        ratedVacuumThrust_[i] = sea ? params_.vacuumThrust() : params_.rvacVacuumThrust;
        exitArea_[i] = sea ? params_.nozzleExitArea() : params_.rvacNozzleExitArea();
        vacuumIsp_[i] = sea ? params_.vacuumIsp : params_.rvacVacuumIsp;
        minThrottle_[i] = sea ? params_.minThrottle : params_.rvacMinThrottle;
        ignitionDelay_[i] = sea ? params_.ignitionDelay : params_.rvacIgnitionDelay;
        throttleTau_[i] = sea ? params_.throttleTimeConstant : params_.rvacThrottleTimeConstant;
        throttleRate_[i] = sea ? params_.throttleRateLimit : params_.rvacThrottleRateLimit;
        maxAmbientPressure_[i] = sea ? std::numeric_limits<double>::infinity() : params_.rvacMaxAmbientPressure;
    }
    if (params_.aeroModel == AeroModelType::Component) {
        componentAero_ = std::make_unique<aero::ComponentAero>(params_.aero, params_.aeroDispersions);
    }
    onGround_ = baseHeightOf(x_) <= 1e-9;
    maxAltitude_ = std::max(0.0, baseHeightOf(x_));
}

void HopperDynamics::initialize(Bus& bus) {
    commandChannel_ = &bus.channel<ActuatorCommandMsg>(channels::kActuatorCmd);
    weatherChannel_ = &bus.channel<env::WeatherSample>("weather");
    weatherConditionsChannel_ = &bus.channel<env::WeatherConditions>("weather_conditions");
}

bool HopperDynamics::engineRunning() const {
    for (bool running : engineRunning_) {
        if (running) {
            return true;
        }
    }
    return false;
}

EngineState HopperDynamics::engineState(int i) const {
    if (engineRunning_[i]) {
        return EngineState::Running;
    }
    if (ignitionPending_[i]) {
        return EngineState::Starting;
    }
    return engineInhibited_[i] ? EngineState::Inhibited : EngineState::Off;
}

double HopperDynamics::rcsGasVentedOf(const HopperState& x) const {
    if (!params_.rcs.enabled) {
        return 0.0;
    }
    double vented = 0.0;
    for (int j = 0; j < kRcsSupplyCount; ++j) {
        vented += params_.rcs.initialGasMass[static_cast<std::size_t>(j)] - x.rcsGas[j];
    }
    return vented;
}

HopperDynamics::RcsLoad HopperDynamics::rcsLoad(const HopperState& x, double cg) const {
    RcsLoad load;
    const RcsParams& r = params_.rcs;
    double scale[kRcsSupplyCount];
    for (int j = 0; j < kRcsSupplyCount; ++j) {
        scale[j] = rcsThrustScale(r, j, x.rcsGas[j]);
    }
    for (int i = 0; i < r.count; ++i) {
        const int supply = static_cast<int>(r.supply[static_cast<std::size_t>(i)]);
        const double effective = scale[supply] * std::clamp(x.rcsValve[i], 0.0, 1.0);  // of rated thrust
        if (effective <= 0.0) {
            continue;
        }
        const Eigen::Vector3d force =
            effective * Eigen::Vector3d(rcsRatedForce_[0][i], rcsRatedForce_[1][i], rcsRatedForce_[2][i]);
        const Eigen::Vector3d arm(rcsPosition_[0][i], rcsPosition_[1][i], rcsPosition_[2][i] - cg);
        load.force += force;
        load.torque += arm.cross(force);
        load.flow[supply] +=
            effective * r.ratedThrust[static_cast<std::size_t>(i)] / (r.isp * env::kStandardGravity);
    }
    return load;
}

double HopperDynamics::cgHeightOf(const HopperState& x) const {
    if (!twoTank_) {
        return massProperties_.cgHeight;
    }
    // Vented RCS gas does not move the CG (docs/rcs_design.md, section 5).
    return twoTank_->evaluate(x.propellantMass, 0.0).cgHeight;
}

double HopperDynamics::baseHeightOf(const HopperState& x) const {
    return (x.position + x.attitude * Eigen::Vector3d(0.0, 0.0, -cgHeightOf(x))).z();
}

Eigen::Vector3d HopperDynamics::pointWorld(const Eigen::Vector3d& bodyFromBase) const {
    const Eigen::Vector3d fromCg = bodyFromBase - Eigen::Vector3d(0.0, 0.0, cgHeight_);
    return x_.position + x_.attitude * fromCg;
}

Eigen::Vector3d HopperDynamics::pointVelocityWorld(const Eigen::Vector3d& bodyFromBase) const {
    const Eigen::Vector3d fromCg = bodyFromBase - Eigen::Vector3d(0.0, 0.0, cgHeight_);
    return x_.velocity + x_.attitude * x_.angularRate.cross(fromCg);
}

Eigen::Matrix3d HopperDynamics::inertia(double propellantMass) const {
    if (twoTank_) {
        const MassState state = twoTank_->evaluate(propellantMass, 0.0);
        return Eigen::Vector3d(state.transverseInertia, state.transverseInertia, state.axialInertia).asDiagonal();
    }
    const double fraction =
        params_.initialPropellant > 0.0 ? std::max(0.0, propellantMass) / params_.initialPropellant : 0.0;
    const double transverse =
        massProperties_.transverseInertiaDry + fraction * massProperties_.transverseInertiaPropellant;
    const double axial = massProperties_.axialInertiaDry + fraction * massProperties_.axialInertiaPropellant;
    return Eigen::Vector3d(transverse, transverse, axial).asDiagonal();
}

HopperDeriv HopperDynamics::derivatives(const HopperState& x, const ActuatorCommandMsg& u,
                                        aero::AeroOutput* aeroOut) const {
    HopperDeriv d;
    double mass = params_.dryMass + std::max(0.0, x.propellantMass);
    if (params_.rcs.enabled) {
        mass -= rcsGasVentedOf(x);
    }
    const double cg = cgHeightOf(x);  // [m] above base
    const Eigen::Matrix3d R = x.attitude.toRotationMatrix();
    const env::AtmosphereSample air = atmosphere_.at(std::max(0.0, baseHeightOf(x)));

    // Thrust: per engine F = throttle * F_vac - p_amb * A_exit, applied at the gimbal point.
    const bool havePropellant = x.propellantMass > 0.0;
    Eigen::Vector3d forceBody = Eigen::Vector3d::Zero();
    Eigen::Vector3d torqueBody = Eigen::Vector3d::Zero();
    double massFlow = 0.0;
    for (int i = 0; i < kEngineCount; ++i) {
        if (!engineRunning_[i] || !havePropellant) {
            continue;
        }
        const double throttle = std::max(0.0, x.throttle[i]);
        const double thrust = std::max(0.0, throttle * ratedVacuumThrust_[i] - air.pressure * exitArea_[i]);
        Eigen::Vector3d dir(0.0, 0.0, 1.0);  // RVacs are fixed
        if (i < kSeaLevelEngineCount) {
            const double pitch = x.gimbal(0, i);
            const double yaw = x.gimbal(1, i);
            dir = Eigen::Vector3d(std::cos(pitch) * std::sin(yaw), -std::sin(pitch), std::cos(pitch) * std::cos(yaw));
        }
        const Eigen::Vector3d f = thrust * dir;
        forceBody += f;
        if (twoTank_) {
            const Eigen::Vector3d arm(enginePositions_(0, i), enginePositions_(1, i), params_.gimbalHeight - cg);
            torqueBody += arm.cross(f);
        } else {
            torqueBody += enginePositions_.col(i).cross(f);
        }
        massFlow += throttle * ratedVacuumThrust_[i] / (vacuumIsp_[i] * env::kStandardGravity);
    }

    // Reaction control: thrust from the ACTUAL valve openings and supply pressures. Ambient back
    // pressure and plume impingement are neglected (placeholders, docs/rcs_design.md).
    double repressurization = 0.0;  // [kg/s] liquid propellant turned into supply gas
    if (params_.rcs.enabled) {
        const RcsParams& r = params_.rcs;
        const RcsLoad load = rcsLoad(x, cg);
        forceBody += load.force;
        torqueBody += load.torque;
        d.rcsGasDot = -load.flow;
        // The valve opening follows the drive (delay and minimum on time are in prepare()).
        for (int i = 0; i < r.count; ++i) {
            d.rcsValveDot[i] = ((rcsValves_.driven(i) ? 1.0 : 0.0) - x.rcsValve[i]) / r.valveTimeConstant;
        }
        // Placeholder for autogenous pressurization (items 11 and 12): only while engines run.
        if (engineRunning() && havePropellant) {
            for (int j = 0; j < kRcsSupplyCount; ++j) {
                if (x.rcsGas[j] < r.gasMassAtReference[static_cast<std::size_t>(j)]) {
                    d.rcsGasDot[j] += r.repressRate[static_cast<std::size_t>(j)];
                    repressurization += r.repressRate[static_cast<std::size_t>(j)];
                }
            }
        }
    }

    // Flap actuators come first: the aerodynamics needs the actual flap rates.
    for (int i = 0; i < aero::kFlapCount; ++i) {
        const double target = u.flapsCommanded
                                  ? std::clamp(u.flapAngle[i], params_.flapMinAngle, params_.flapMaxAngle)
                                  : params_.flapDefaultAngle;
        d.flapDot[i] = firstOrderRate(x.flapAngle[i], target, params_.flapTimeConstant, params_.flapRateLimit);
    }

    const Eigen::Vector3d airVelocityBody = R.transpose() * (x.velocity - weather_.wind);
    if (componentAero_ == nullptr) {
        // SimpleDrag (placeholder for item 17): axial drag on the base area plus
        // cross-flow drag on the side area, acting at the center of pressure.
        const double axialSpeed = airVelocityBody.z();
        const Eigen::Vector3d crossflow(airVelocityBody.x(), airVelocityBody.y(), 0.0);
        const double baseArea = std::numbers::pi * params_.radius * params_.radius;
        const double sideArea = 2.0 * params_.radius * params_.length;
        const Eigen::Vector3d aeroBody =
            Eigen::Vector3d(0.0, 0.0, -0.5 * air.density * params_.axialDragCoefficient * baseArea * std::abs(axialSpeed) * axialSpeed) -
            0.5 * air.density * params_.crossflowDragCoefficient * sideArea * crossflow.norm() * crossflow;
        const Eigen::Vector3d cpFromCg(0.0, 0.0, params_.centerOfPressureHeight - cg);
        forceBody += aeroBody;
        torqueBody += cpFromCg.cross(aeroBody);
        if (aeroOut != nullptr) {
            *aeroOut = aero::AeroOutput{};
            aeroOut->force = aeroBody;
            aeroOut->moment = cpFromCg.cross(aeroBody);
            flightCondition(airVelocityBody, air, params_.aero.machLimit, *aeroOut);
        }
    } else {
        // Component model: body strips and flaps at the actual angles and rates.
        aero::AeroInput in;
        in.airVelocity = airVelocityBody;
        in.angularRate = x.angularRate;
        in.cgHeight = cg;
        in.density = air.density;
        in.speedOfSound = air.speedOfSound;
        for (int i = 0; i < aero::kFlapCount; ++i) {
            in.flapAngle[i] = x.flapAngle[i];
            in.flapRate[i] = d.flapDot[i];
        }
        aero::AeroOutput out;
        componentAero_->evaluate(in, out);
        forceBody += out.force;
        torqueBody += out.moment;
        if (aeroOut != nullptr) {
            *aeroOut = out;
        }
    }

    Eigen::Vector3d forceWorld = R * forceBody + mass * gravity_.acceleration(x.position);

    // Ground contact: the pad pushes back and holds the vehicle still.
    // TODO(phase 7, item 40): real contact (legs or catch arms) as spring-dampers.
    if (onGround_) {
        forceWorld.x() = 0.0;
        forceWorld.y() = 0.0;
        forceWorld.z() = std::max(0.0, forceWorld.z());
        torqueBody.setZero();
    }

    d.positionDot = x.velocity;
    d.velocityDot = forceWorld / mass;

    const Eigen::Matrix3d I = inertia(x.propellantMass);
    const Eigen::Vector3d& w = x.angularRate;
    d.angularRateDot = I.ldlt().solve(torqueBody - w.cross(I * w));

    const Eigen::Quaterniond omega(0.0, w.x(), w.y(), w.z());
    d.attitudeDot = 0.5 * (x.attitude * omega).coeffs();

    d.propellantMassDot = -massFlow;
    if (repressurization > 0.0) {
        d.propellantMassDot -= repressurization;
    }

    // Actuators: first-order response with rate limits, per engine.
    for (int i = 0; i < kEngineCount; ++i) {
        const EngineCommandMsg& c = u.engines[i];
        const double throttleTarget = engineRunning_[i] ? std::clamp(c.throttle, minThrottle_[i], 1.0) : 0.0;
        d.throttleDot[i] = firstOrderRate(x.throttle[i], throttleTarget, throttleTau_[i], throttleRate_[i]);
    }
    for (int i = 0; i < kSeaLevelEngineCount; ++i) {
        const GimbalCommandMsg& g = u.gimbals[i];
        const double targets[2] = {std::clamp(g.pitch, -params_.gimbalLimit, params_.gimbalLimit),
                                   std::clamp(g.yaw, -params_.gimbalLimit, params_.gimbalLimit)};
        for (int axis = 0; axis < 2; ++axis) {
            d.gimbalDot(axis, i) = firstOrderRate(x.gimbal(axis, i), targets[axis], params_.gimbalTimeConstant,
                                                  params_.gimbalRateLimit);
        }
    }
    if (constraint_ != Constraint::Free) {
        // Held by the arms or crashed: the rigid body does not move.
        d.positionDot.setZero();
        d.velocityDot.setZero();
        d.attitudeDot.setZero();
        d.angularRateDot.setZero();
    }
    return d;
}

void HopperDynamics::prepare(double t) {
    SIM_ZONE("HopperDynamics::prepare");
    const Eigen::Vector3d ambientWind =
        (weatherChannel_ != nullptr && weatherChannel_->latest().valid())
            ? weatherChannel_->latest().data.wind
            : Eigen::Vector3d::Zero();
    weatherConditionsChannel_->publish(
        env::WeatherConditions{std::max(0.0, baseHeightOf(x_)), (x_.velocity - ambientWind).norm()}, t);

    if (commandChannel_ != nullptr && commandChannel_->latest().valid()) {
        command_ = commandChannel_->latest().data;
    }

    // Engine start/stop sequencing (placeholder for the Raptor start sequence, item 9).
    // Start inhibit: an engine whose ambient pressure limit is exceeded (RVac flow
    // separation) refuses to run: it stays off (or shuts down) and reports Inhibited.
    const double ambientPressure = atmosphere_.at(std::max(0.0, baseHeightOf(x_))).pressure;
    for (int i = 0; i < kEngineCount; ++i) {
        engineInhibited_[i] = command_.engines[i].on && ambientPressure > maxAmbientPressure_[i];
        if (!command_.engines[i].on || x_.propellantMass <= 0.0 || engineInhibited_[i]) {
            engineRunning_[i] = false;
            ignitionPending_[i] = false;
        } else if (!engineRunning_[i] && !ignitionPending_[i]) {
            ignitionPending_[i] = true;
            ignitionAt_[i] = t + ignitionDelay_[i];
        }
        if (ignitionPending_[i] && t >= ignitionAt_[i]) {
            ignitionPending_[i] = false;
            engineRunning_[i] = true;
        }
    }

    // RCS valve drive: delays, minimum on time and failures (the discrete part of the valves).
    if (params_.rcs.enabled) {
        std::array<bool, kRcsThrusterCapacity> open = {};
        for (int i = 0; i < kRcsThrusterCapacity; ++i) {
            open[static_cast<std::size_t>(i)] = command_.rcsOpen[i];
        }
        rcsValves_.update(params_.rcs, t, command_.rcsCommanded, open, params_.rcs.fault);
        const RcsLoad load = rcsLoad(x_, cgHeight_);
        rcsForceBody_ = load.force;
        rcsTorqueBody_ = load.torque;
    }

    lastDeriv_ = derivatives(x_, command_, &aeroOutput_);
}

Eigen::Vector3d HopperDynamics::specificForceBody() const {
    const Eigen::Vector3d g = gravity_.acceleration(x_.position);
    return x_.attitude.conjugate() * (lastDeriv_.velocityDot - g);
}

MassState HopperDynamics::massState() const {
    if (twoTank_) {
        return twoTank_->evaluate(x_.propellantMass, rcsGasVented());
    }
    MassState state;
    state.mass = mass();
    state.cgHeight = massProperties_.cgHeight;
    const Eigen::Matrix3d I = inertia(x_.propellantMass);
    state.transverseInertia = I(0, 0);
    state.axialInertia = I(2, 2);
    state.mainPropellant = x_.propellantMass;
    return state;
}

Eigen::Vector3d HopperDynamics::specificForceBodyAt(const Eigen::Vector3d& bodyFromBase) const {
    // Rigid body: the point adds wdot x r + w x (w x r) to the CG acceleration. The motion of
    // the CG relative to the structure is neglected.
    const Eigen::Vector3d r = bodyFromBase - Eigen::Vector3d(0.0, 0.0, cgHeight_);
    const Eigen::Vector3d& w = x_.angularRate;
    return specificForceBody() + lastDeriv_.angularRateDot.cross(r) + w.cross(w.cross(r));
}

double HopperDynamics::rcsSupplyPressure(int supply) const {
    if (!params_.rcs.enabled || supply < 0 || supply >= kRcsSupplyCount) {
        return 0.0;
    }
    return sim::vehicle::rcsSupplyPressure(params_.rcs, supply, x_.rcsGas[supply]);
}

double HopperDynamics::rcsGasVented() const { return rcsGasVentedOf(x_); }

void HopperDynamics::integrate(double t, double dt) {
    SIM_ZONE("HopperDynamics::integrate");
    if (weatherChannel_ != nullptr && weatherChannel_->latest().valid()) {
        weather_ = weatherChannel_->latest().data;
    }

    // Pick up any command the flight software published this step.
    if (commandChannel_ != nullptr && commandChannel_->latest().valid()) {
        command_ = commandChannel_->latest().data;
    }

    const HopperState before = x_;
    x_ = rk4Step(x_, t, dt, [this](const HopperState& s, double) { return derivatives(s, command_); });
    if (constraint_ != Constraint::Free) {
        // Keep the pose bit-exact (the quaternion renormalization would otherwise drift it by an ulp).
        x_.position = before.position;
        x_.velocity = before.velocity;
        x_.attitude = before.attitude;
        x_.angularRate = before.angularRate;
    }
    x_.propellantMass = std::max(0.0, x_.propellantMass);
    x_.throttle = x_.throttle.cwiseMax(0.0);
    x_.flapAngle = x_.flapAngle.cwiseMax(params_.flapMinAngle).cwiseMin(params_.flapMaxAngle);
    if (params_.rcs.enabled) {
        for (int i = 0; i < params_.rcs.count; ++i) {
            x_.rcsValve[i] = std::clamp(x_.rcsValve[i], 0.0, 1.0);
            if (!rcsValves_.driven(i) && x_.rcsValve[i] < 0.001) {
                x_.rcsValve[i] = 0.0;  // the first-order tail ends
            }
        }
        for (int j = 0; j < kRcsSupplyCount; ++j) {
            const double full = params_.rcs.gasMassAtReference[static_cast<std::size_t>(j)];
            if (engineRunning() && x_.rcsGas[j] > full && before.rcsGas[j] <= full) {
                // Repressurization stops at the reference mass: the rest of the step's draw stays liquid.
                x_.propellantMass += x_.rcsGas[j] - full;
                x_.rcsGas[j] = full;
            }
            x_.rcsGas[j] = std::max(0.0, x_.rcsGas[j]);
        }
    }
    if (twoTank_) {
        // The CG moved along the axis as propellant left. The structure stays where it was
        // integrated to, so the CG point moves along it (see MassModel.hpp).
        const double cg = cgHeightOf(x_);
        x_.position += x_.attitude * Eigen::Vector3d(0.0, 0.0, cg - cgHeight_);
        cgHeight_ = cg;
    }

    if (!(params_.hullContact && constraint_ == Constraint::Free && applyHullContact(t + dt))) {
        applyGroundContact(t + dt);
    }
    maxAltitude_ = std::max(maxAltitude_, baseHeightOf(x_));

    if (touchdown_.occurred && !engineRunning() && (t + dt) - touchdown_.time > 2.0) {
        halted_ = true;
    }
    if (constraint_ != Constraint::Free) {
        heldTime_ += dt;
        noEngineTime_ = engineRunning() ? 0.0 : noEngineTime_ + dt;
        if (noEngineTime_ >= haltEnginesOff_ || heldTime_ >= haltAfterHold_) {
            halted_ = true;
        }
    }
}

void HopperDynamics::hold(Constraint constraint, const Eigen::Vector3d& cgShift) {
    if (constraint_ == Constraint::Free && constraint != Constraint::Free) {
        heldTime_ = 0.0;
        noEngineTime_ = 0.0;
    }
    constraint_ = constraint;
    x_.position += cgShift;
    x_.velocity.setZero();
    x_.angularRate.setZero();
}

bool HopperDynamics::applyHullContact(double t) {
    const double baseHeight = baseHeightOf(x_);
    // Closer than this the base contact applies. Farther than the vehicle's size, nothing can touch.
    if (baseHeight <= kHullImpactBaseClearance || x_.position.z() > params_.length + params_.radius) {
        return false;
    }
    // World up in body axes: z of a body point = base height + up . point (point from the base).
    const Eigen::Vector3d up = x_.attitude.conjugate() * Eigen::Vector3d::UnitZ();
    const double lateral = std::hypot(up.x(), up.y());
    double lowest = std::numeric_limits<double>::infinity();  // [m] world z
    int ring = 0;
    for (int k = 0; k < hullRingCount_; ++k) {
        // The lowest point of a circle of this radius around the axis.
        const double z = baseHeight + up.z() * hullHeight_[k] - hullRadius_[k] * lateral;
        if (z < lowest) {
            lowest = z;
            ring = k;
        }
    }
    if (lowest > 0.0) {
        return false;
    }
    Eigen::Vector3d point(0.0, 0.0, hullHeight_[ring]);  // from the base, body [m]
    if (lateral > 0.0) {
        point.x() = -hullRadius_[ring] * up.x() / lateral;
        point.y() = -hullRadius_[ring] * up.y() / lateral;
    }
    hullImpact_.occurred = true;
    hullImpact_.time = t;
    hullImpact_.heightOnHull = hullHeight_[ring];
    hullImpact_.speed = pointVelocityWorld(point).norm();
    // PLACEHOLDER for contact and damage (TODO(phase 7, item 40)): freeze with the point on the ground.
    hold(Constraint::Crashed, Eigen::Vector3d(0.0, 0.0, -lowest));
    return true;
}

void HopperDynamics::applyGroundContact(double t) {
    const double baseHeight = baseHeightOf(x_);
    if (baseHeight > 0.01) {
        onGround_ = false;
        if (baseHeight > 0.5) {
            hasFlown_ = true;
        }
        return;
    }
    if (baseHeight <= 0.0) {
        if (!onGround_ && hasFlown_ && !touchdown_.occurred) {
            const Eigen::Vector3d base = basePosition();
            touchdown_.occurred = true;
            touchdown_.time = t;
            touchdown_.verticalSpeed = -x_.velocity.z();
            touchdown_.horizontalSpeed = x_.velocity.head<2>().norm();
            touchdown_.east = base.x();
            touchdown_.north = base.y();
        }
        onGround_ = true;
        x_.position.z() -= baseHeight;
        x_.velocity.setZero();
        x_.angularRate.setZero();
    }
}

}  // namespace sim::vehicle
