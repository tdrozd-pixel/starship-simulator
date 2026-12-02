#include "sim/vehicle/TelemetryLogger.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <utility>

namespace sim::vehicle {
namespace {
constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;
}  // namespace

TelemetryLogger::TelemetryLogger(std::string name, double rateHz, const HopperDynamics& truth, std::string path)
    : Model(std::move(name), rateHz), truth_(truth), path_(std::move(path)) {}

void TelemetryLogger::initialize(Bus& bus) {
    fsw_ = &bus.channel<FswTelemetryMsg>(channels::kFswTelemetry);
    commands_ = &bus.channel<ActuatorCommandMsg>(channels::kActuatorCmd);
    const bool ok = csv_.open(path_, {"t", "altitude", "vertical_velocity", "east", "north", "east_velocity",
                                      "north_velocity", "tilt_deg", "mass", "propellant", "throttle_actual",
                                      "engine_running", "throttle_cmd", "fsw_mode", "alt_est", "vel_est",
                                      "alt_setpoint", "vel_setpoint", "mass_est", "east_est", "north_est",
                                      "east_setpoint", "north_setpoint", "east_accel_cmd", "north_accel_cmd",
                                      "gimbal_pitch_deg", "gimbal_yaw_deg", "gnss_fix",
                                      // Flaps, aerodynamics and rigid body truth. New columns go at the end.
                                      "flaps_commanded", "flap_fwd_l_cmd_deg", "flap_fwd_r_cmd_deg",
                                      "flap_aft_l_cmd_deg", "flap_aft_r_cmd_deg", "flap_fwd_l_deg",
                                      "flap_fwd_r_deg", "flap_aft_l_deg", "flap_aft_r_deg", "hinge_fwd_l_nm",
                                      "hinge_fwd_r_nm", "hinge_aft_l_nm", "hinge_aft_r_nm", "alpha_deg",
                                      "aero_roll_deg", "mach", "dynamic_pressure_pa", "aero_outside_validity",
                                      "aero_force_x_n", "aero_force_y_n", "aero_force_z_n", "aero_moment_x_nm",
                                      "aero_moment_y_nm", "aero_moment_z_nm", "cg_east", "cg_north", "cg_altitude",
                                      "cg_east_velocity", "cg_north_velocity", "cg_vertical_velocity", "q_w", "q_x",
                                      "q_y", "q_z", "rate_x_deg_s", "rate_y_deg_s", "rate_z_deg_s",
                                      // Live mass properties, RCS and hull contact truth.
                                      "cg_height_m", "inertia_transverse_kgm2", "inertia_axial_kgm2",
                                      "header_propellant_kg", "main_propellant_kg", "rcs_commanded",
                                      "rcs_command_mask", "rcs_valve_0", "rcs_valve_1", "rcs_valve_2",
                                      "rcs_valve_3", "rcs_valve_4", "rcs_valve_5", "rcs_valve_6", "rcs_valve_7",
                                      "rcs_valve_8", "rcs_valve_9", "rcs_valve_10", "rcs_valve_11",
                                      "rcs_gas_header_kg", "rcs_gas_main_kg", "rcs_pressure_header_pa",
                                      "rcs_pressure_main_pa", "rcs_gas_vented_kg", "rcs_force_x_n",
                                      "rcs_force_y_n", "rcs_force_z_n", "rcs_torque_x_nm", "rcs_torque_y_nm",
                                      "rcs_torque_z_nm", "hull_impact",
                                      // 10 km flight: commanded engine mask (bit i engine i) and RCS valves commanded open.
                                      "engine_cmd_mask", "rcs_open_count"});
    if (!ok) {
        throw std::runtime_error("TelemetryLogger: cannot open " + path_);
    }
}

void TelemetryLogger::update(const StepContext& ctx) {
    const auto& s = truth_.state();
    const auto& tm = fsw_->latest().data;
    const auto& cmd = commands_->latest().data;
    // Truth columns are the vehicle base (what the flight software navigates).
    const Eigen::Vector3d base = truth_.basePosition();
    const Eigen::Vector3d baseVelocity = truth_.pointVelocityWorld(Eigen::Vector3d::Zero());
    const Eigen::Vector2d gimbal = truth_.meanGimbal();  // actual [rad]
    const double cosTilt = std::clamp((s.attitude * Eigen::Vector3d::UnitZ()).z(), -1.0, 1.0);
    const aero::AeroOutput& loads = truth_.aeroOutput();  // at the state of this step's prepare()
    const MassState massState = truth_.massState();
    uint32_t rcsMask = 0;  // bit i: thruster i commanded open (index order as in fsw/Hal.hpp)
    for (int i = 0; i < kRcsThrusterCapacity; ++i) {
        rcsMask |= cmd.rcsCommanded && cmd.rcsOpen[i] ? 1u << i : 0u;
    }
    uint32_t engineMask = 0;
    for (int i = 0; i < kEngineCount; ++i) {
        engineMask |= cmd.engines[i].on ? 1u << i : 0u;
    }
    static_assert(fsw::kRcsThrusterCount == 12, "update the RCS valve columns");
    const RcsValveVector& v = s.rcsValve;  // actual openings
    const Eigen::Vector3d rcsForce = truth_.rcsForceBody();
    const Eigen::Vector3d rcsTorque = truth_.rcsTorqueBody();
    csv_.row({ctx.t, base.z(), baseVelocity.z(), base.x(), base.y(), baseVelocity.x(), baseVelocity.y(),
              std::acos(cosTilt) * kRadToDeg, truth_.mass(), s.propellantMass,
              truth_.meanThrottle(), truth_.engineRunning() ? 1.0 : 0.0, cmd.engines[0].throttle,
              static_cast<double>(tm.mode), tm.altitudeEstimate, tm.verticalVelocityEstimate, tm.altitudeSetpoint,
              tm.velocitySetpoint, tm.massEstimate, tm.eastEstimate, tm.northEstimate, tm.eastSetpoint,
              tm.northSetpoint, tm.eastAccelCommand, tm.northAccelCommand, gimbal.x() * kRadToDeg,
              gimbal.y() * kRadToDeg, static_cast<double>(tm.gnssFixType),
              cmd.flapsCommanded ? 1.0 : 0.0, cmd.flapAngle[0] * kRadToDeg, cmd.flapAngle[1] * kRadToDeg,
              cmd.flapAngle[2] * kRadToDeg, cmd.flapAngle[3] * kRadToDeg, s.flapAngle[0] * kRadToDeg,
              s.flapAngle[1] * kRadToDeg, s.flapAngle[2] * kRadToDeg, s.flapAngle[3] * kRadToDeg,
              loads.hingeMoment[0], loads.hingeMoment[1], loads.hingeMoment[2], loads.hingeMoment[3],
              loads.angleOfAttack * kRadToDeg, loads.aeroRoll * kRadToDeg, loads.mach, loads.dynamicPressure,
              loads.outsideValidity ? 1.0 : 0.0, loads.force.x(), loads.force.y(), loads.force.z(), loads.moment.x(),
              loads.moment.y(), loads.moment.z(), s.position.x(), s.position.y(), s.position.z(), s.velocity.x(),
              s.velocity.y(), s.velocity.z(), s.attitude.w(), s.attitude.x(), s.attitude.y(), s.attitude.z(),
              s.angularRate.x() * kRadToDeg, s.angularRate.y() * kRadToDeg, s.angularRate.z() * kRadToDeg,
              massState.cgHeight, massState.transverseInertia, massState.axialInertia, massState.headerPropellant,
              massState.mainPropellant, cmd.rcsCommanded ? 1.0 : 0.0, static_cast<double>(rcsMask), v[0], v[1], v[2],
              v[3], v[4], v[5], v[6], v[7], v[8], v[9], v[10], v[11], s.rcsGas[0], s.rcsGas[1],
              truth_.rcsSupplyPressure(0), truth_.rcsSupplyPressure(1), truth_.rcsGasVented(), rcsForce.x(),
              rcsForce.y(), rcsForce.z(), rcsTorque.x(), rcsTorque.y(), rcsTorque.z(),
              truth_.hullImpact().occurred ? 1.0 : 0.0, static_cast<double>(engineMask),
              static_cast<double>(std::popcount(rcsMask))});
}

}  // namespace sim::vehicle
