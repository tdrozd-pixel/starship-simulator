#include "sim/vehicle/TelemetryLogger.hpp"

#include <algorithm>
#include <cmath>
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
                                      "q_y", "q_z", "rate_x_deg_s", "rate_y_deg_s", "rate_z_deg_s"});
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
              s.angularRate.x() * kRadToDeg, s.angularRate.y() * kRadToDeg, s.angularRate.z() * kRadToDeg});
}

}  // namespace sim::vehicle
