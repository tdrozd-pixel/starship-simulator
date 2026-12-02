#pragma once

// Reporting for sim_cli flights: samples truth and the flight computer's beliefs once per step and
// writes the flat per-run summary JSON (--summary-json). Reporting only: nothing here feeds back into
// the simulation, and the truth-minus-estimate navigation errors exist only here (flight software
// never sees truth).

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

#include "fsw/HopFlightComputer.hpp"
#include "sim/vehicle/HopScenario.hpp"

namespace simcli {

constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;

struct FlightProbe {
    // Inputs.
    bool tenk = false;
    double seatEast = 0.0;
    double seatNorth = 0.0;
    double seatBase = 0.0;
    double mastFaceEast = 0.0;     // [m]
    double mastHeight = 0.0;       // [m]
    double imuHeight = 23.8;       // [m] above the base
    double vehicleLength = 52.0;   // [m]
    double hullRadius = 4.5;       // [m]
    double machLimit = 0.5;        // [] the aero model's validity limit

    // Results.
    double apogee = 0.0;
    double mecoEast = 0.0;
    double mecoNorth = 0.0;
    bool mecoSeen = false;
    double maxMach = 0.0;
    double machOver = 0.0;  // [s]
    double maxQ = 0.0;
    double maxSpecificForceG = 0.0;
    double peakHinge = 0.0;  // [N m]
    double alphaErrSq = 0.0;
    double glideTime = 0.0;
    double saturatedTime = 0.0;
    double flipTriggerAlt = -1.0;
    double flipStart = -1.0;
    double flipEast = 0.0;   // [m] base at the flip trigger
    double flipNorth = 0.0;
    double flipEastVel = 0.0;
    double flipNorthVel = 0.0;
    double flipDuration = -1.0;
    double minMastClearance = 1e9;
    bool gateSeen = false;
    double gateSink = 0.0;
    double gateHSpeed = 0.0;
    double gateError = 0.0;
    double gateTilt = 0.0;
    bool contactSeen = false;
    double contactTime = 0.0;
    double contactSink = 0.0;
    double contactHSpeed = 0.0;
    double contactLateral = 0.0;
    double contactAlong = 0.0;
    double contactTilt = 0.0;
    double contactHeadingErr = 0.0;
    double contactMass = 0.0;
    double contactPropellant = 0.0;
    double minTwFloor = 1e9;
    double maxTwFloor = 0.0;
    double navErrApogee = -1.0;
    double navErrFlip = -1.0;
    double navErrContact = -1.0;
    double headingErrContact = -1.0;
    double lastApogeeTime = -1.0;
    fsw::HopMode lastMode = fsw::HopMode::Prelaunch;
    bool haveLastMode = false;
    double maxAltSeen = -1e9;
    double maxVented = 0.0;  // [kg] largest RCS gas vented over the run (the supply is topped up while engines run)

    static double wrap(double a) {
        while (a > 3.14159265358979323846) a -= 2.0 * 3.14159265358979323846;
        while (a < -3.14159265358979323846) a += 2.0 * 3.14159265358979323846;
        return a;
    }

    double navError(const sim::vehicle::HopScenario& sc) const {
        const auto& st = sc.fsw->computer().shipStatus();
        const Eigen::Vector3d truth = sc.vehicle->pointWorld(Eigen::Vector3d(0.0, 0.0, imuHeight));
        return (truth - Eigen::Vector3d(st.navPosition[0], st.navPosition[1], st.navPosition[2])).norm();
    }

    // Heading error of the estimate: rotation about world up between the estimated and true attitudes.
    double headingError(const sim::vehicle::HopScenario& sc) const {
        const auto& st = sc.fsw->computer().shipStatus();
        const Eigen::Quaterniond est(st.navAttitude[0], st.navAttitude[1], st.navAttitude[2], st.navAttitude[3]);
        const Eigen::Quaterniond truth = sc.vehicle->state().attitude;
        // Compare the horizontal heading of the body axis that is most horizontal.
        const Eigen::Vector3d axis = std::abs((truth * Eigen::Vector3d::UnitZ()).z()) < 0.7 ? Eigen::Vector3d::UnitZ()
                                                                                              : Eigen::Vector3d::UnitX();
        const Eigen::Vector3d a = truth * axis;
        const Eigen::Vector3d b = est * axis;
        return wrap(std::atan2(a.y(), a.x()) - std::atan2(b.y(), b.x()));
    }

    void sample(const sim::vehicle::HopScenario& sc) {
        const auto& v = *sc.vehicle;
        const double t = sc.sim->time();
        const auto& s = v.state();
        const Eigen::Vector3d base = v.basePosition();
        const Eigen::Vector3d baseVel = v.pointVelocityWorld(Eigen::Vector3d::Zero());
        const auto& loads = v.aeroOutput();
        const fsw::HopFlightComputer& fc = sc.fsw->computer();
        const fsw::HopMode mode = fc.mode();

        apogee = std::max(apogee, base.z());
        if (base.z() > maxAltSeen) {
            maxAltSeen = base.z();
        }
        if (sc.sim->stepCount() == 0) {
            return;
        }
        maxVented = std::max(maxVented, v.rcsGasVented());
        maxMach = std::max(maxMach, loads.mach);
        if (loads.mach > machLimit) {
            machOver += 0.001;
        }
        maxQ = std::max(maxQ, loads.dynamicPressure);
        maxSpecificForceG = std::max(maxSpecificForceG, v.specificForceBody().norm() / 9.80665);
        for (int i = 0; i < 4; ++i) {
            peakHinge = std::max(peakHinge, std::abs(loads.hingeMoment[i]));
        }

        if (!tenk) {
            return;
        }
        const auto& st = fc.shipStatus();
        if (haveLastMode && mode != lastMode) {
            if (mode == fsw::HopMode::Coast) {
                mecoEast = base.x();
                mecoNorth = base.y();
                mecoSeen = true;
            }
            if (mode == fsw::HopMode::Flip) {
                flipTriggerAlt = base.z();
                flipStart = t;
                flipEast = base.x();
                flipNorth = base.y();
                flipEastVel = baseVel.x();
                flipNorthVel = baseVel.y();
                navErrFlip = navError(sc);
            }
            if (lastMode == fsw::HopMode::Flip && mode == fsw::HopMode::LandingBurn) {
                flipDuration = t - flipStart;
            }
            if (lastMode == fsw::HopMode::LandingBurn && !gateSeen) {
                gateSeen = true;
                gateSink = -baseVel.z();
                gateHSpeed = std::hypot(baseVel.x(), baseVel.y());
                gateError = std::hypot(base.x() - seatEast, base.y() - seatNorth);
                gateTilt = std::acos(std::clamp((s.attitude * Eigen::Vector3d::UnitZ()).z(), -1.0, 1.0)) * kRadToDeg;
            }
        }
        lastMode = mode;
        haveLastMode = true;

        if (mode == fsw::HopMode::Glide) {
            glideTime += 0.001;
            const double e = loads.dynamicPressure > 100.0 ? loads.angleOfAttack - 0.5 * 3.14159265358979323846 : 0.0;
            alphaErrSq += e * e * 0.001;
            if (st.flapsSaturated) {
                saturatedTime += 0.001;
            }
        }
        if (lastApogeeTime < 0.0 && baseVel.z() < 0.0 && t > 5.0 && mecoSeen) {
            lastApogeeTime = t;
            navErrApogee = navError(sc);
        }
        // Mast clearance over the powered landing (hull points that are below the mast top).
        if (mode == fsw::HopMode::Flip || mode == fsw::HopMode::LandingBurn || mode == fsw::HopMode::Descent) {
            double maxEast = -1e9;
            const double heights[] = {0.0, 12.0, 26.0, 40.0, vehicleLength};
            for (double h : heights) {
                for (int k = 0; k < 4; ++k) {
                    const double x = (k == 0 ? hullRadius : k == 1 ? -hullRadius : 0.0);
                    const double y = (k == 2 ? hullRadius : k == 3 ? -hullRadius : 0.0);
                    const Eigen::Vector3d p = v.pointWorld(Eigen::Vector3d(x, y, h));
                    if (p.z() < mastHeight && p.z() > 0.0) {
                        maxEast = std::max(maxEast, p.x());
                    }
                }
            }
            if (maxEast > -1e8) {
                minMastClearance = std::min(minMastClearance, mastFaceEast - maxEast);
            }
        }
        // Thrust-to-weight at the throttle floor of the pair (the landing mass floor).
        if (mode == fsw::HopMode::Descent || mode == fsw::HopMode::LandingBurn || mode == fsw::HopMode::CatchApproach ||
            mode == fsw::HopMode::CatchHold || mode == fsw::HopMode::CatchFinal) {
            const auto& p = v.params();
            const double pressure = 101325.0 * std::pow(1.0 - 2.25577e-5 * std::max(0.0, base.z()), 5.25588);
            const double thrust = 2.0 * (p.minThrottle * p.vacuumThrust() - pressure * p.nozzleExitArea());
            const double ratio = thrust / (v.mass() * 9.80665);
            minTwFloor = std::min(minTwFloor, ratio);
            maxTwFloor = std::max(maxTwFloor, ratio);
        }

        // Contact: first catch result, touchdown or hull impact.
        const bool tower = sc.tower->result() != sim::vehicle::CatchResult::None;
        if (!contactSeen && (tower || v.touchdown().occurred || v.hullImpact().occurred)) {
            contactSeen = true;
            contactTime = t;
            contactSink = -baseVel.z();
            contactHSpeed = std::hypot(baseVel.x(), baseVel.y());
            // Lateral and along relative to the seat, approach axis along +x (the tower side is east).
            contactAlong = base.x() - seatEast;
            contactLateral = base.y() - seatNorth;
            contactTilt = std::acos(std::clamp((s.attitude * Eigen::Vector3d::UnitZ()).z(), -1.0, 1.0)) * kRadToDeg;
            const Eigen::Vector3d bodyX = s.attitude * Eigen::Vector3d::UnitX();
            contactHeadingErr = std::atan2(bodyX.y(), bodyX.x()) * kRadToDeg;
            contactMass = v.mass();
            contactPropellant = s.propellantMass;
            navErrContact = navError(sc);
            headingErrContact = headingError(sc) * kRadToDeg;
        }
    }

    const char* outcome(const sim::vehicle::HopScenario& sc) const {
        using sim::vehicle::CatchResult;
        switch (sc.tower->result()) {
            case CatchResult::Caught: return "Caught";
            case CatchResult::ArmStrike: return "ArmStrike";
            case CatchResult::TowerStrike: return "TowerStrike";
            case CatchResult::None: break;
        }
        if (sc.vehicle->hullImpact().occurred) {
            return "HullImpact";
        }
        if (sc.vehicle->touchdown().occurred) {
            const auto& td = sc.vehicle->touchdown();
            const bool gentle = td.verticalSpeed < 2.0 && td.horizontalSpeed < 2.0;
            return gentle && sc.fsw->computer().catchAborted() ? "PadFallback" : "GroundImpact";
        }
        return "Timeout";
    }

    void writeJson(const std::string& path, const sim::vehicle::HopScenario& sc, unsigned long long seed,
                   double wall) const {
        std::FILE* f = std::fopen(path.c_str(), "w");
        if (f == nullptr) {
            std::fprintf(stderr, "cannot write %s\n", path.c_str());
            return;
        }
        const auto& st = sc.fsw->computer().shipStatus();
        const char* abortReason = "None";
        if (sc.fsw->computer().catchAborted()) {
            static const char* const kNames[] = {"None", "RtkLost", "Corridor", "Window", "Timeout"};
            abortReason = kNames[static_cast<int>(sc.fsw->computer().catchAbortReason())];
        } else if (st.abortKind == 1) {
            abortReason = "FlipNoGo";
        }
        const double gasRemaining = sc.vehicle->state().rcsGas.sum();
        const double glideRms = glideTime > 0.0 ? std::sqrt(alphaErrSq / glideTime) * kRadToDeg : 0.0;
        const double satFrac = glideTime > 0.0 ? saturatedTime / glideTime : 0.0;
        auto num = [](double x) { return std::isfinite(x) ? x : 0.0; };
        std::fprintf(f, "{\n");
        std::fprintf(f, "\"seed\": %llu,\n\"flight\": \"%s\",\n\"outcome\": \"%s\",\n\"abort_reason\": \"%s\",\n", seed,
                     tenk ? "tenk" : "hop", outcome(sc), abortReason);
        std::fprintf(f, "\"apogee_m\": %.3f,\n\"meco_east_m\": %.3f,\n\"meco_north_m\": %.3f,\n", apogee, mecoEast,
                     mecoNorth);
        std::fprintf(f, "\"max_mach\": %.4f,\n\"mach_over_limit_s\": %.3f,\n\"max_q_pa\": %.1f,\n", maxMach, machOver,
                     maxQ);
        std::fprintf(f, "\"max_specific_force_g\": %.3f,\n\"peak_hinge_knm\": %.1f,\n", maxSpecificForceG,
                     peakHinge / 1e3);
        std::fprintf(f, "\"glide_rms_alpha_err_deg\": %.3f,\n\"flap_saturation_frac\": %.4f,\n", glideRms, satFrac);
        std::fprintf(f, "\"flip_trigger_alt_m\": %.2f,\n\"flip_duration_s\": %.2f,\n\"flip_min_mast_clearance_m\": %.2f,\n",
                     flipTriggerAlt, flipDuration, num(minMastClearance > 1e8 ? -1.0 : minMastClearance));
        std::fprintf(f, "\"gate_sink_ms\": %.3f,\n\"gate_hspeed_ms\": %.3f,\n\"gate_error_m\": %.3f,\n\"gate_tilt_deg\": %.3f,\n",
                     gateSink, gateHSpeed, gateError, gateTilt);
        std::fprintf(f, "\"contact_sink_ms\": %.3f,\n\"contact_hspeed_ms\": %.3f,\n\"contact_lateral_m\": %.3f,\n\"contact_along_m\": %.3f,\n",
                     contactSink, contactHSpeed, contactLateral, contactAlong);
        std::fprintf(f, "\"contact_tilt_deg\": %.3f,\n\"contact_heading_err_deg\": %.3f,\n\"contact_mass_kg\": %.1f,\n\"propellant_at_contact_kg\": %.1f,\n",
                     contactTilt, contactHeadingErr, contactMass, contactPropellant);
        std::fprintf(f, "\"rcs_gas_used_kg\": %.2f,\n\"rcs_gas_remaining_kg\": %.2f,\n\"min_tw_floor_ratio\": %.4f,\n\"max_tw_floor_ratio\": %.4f,\n",
                     maxVented, gasRemaining, minTwFloor > 1e8 ? 0.0 : minTwFloor, maxTwFloor);
        std::fprintf(f, "\"nav_err_apogee_m\": %.3f,\n\"nav_err_flip_m\": %.3f,\n\"nav_err_contact_m\": %.3f,\n\"heading_err_contact_deg\": %.3f,\n",
                     navErrApogee, navErrFlip, navErrContact, headingErrContact);
        std::fprintf(f, "\"flip_east_m\": %.2f,\n\"flip_north_m\": %.2f,\n\"flip_east_vel_ms\": %.2f,\n\"flip_north_vel_ms\": %.2f,\n",
                     flipEast, flipNorth, flipEastVel, flipNorthVel);
        std::fprintf(f, "\"flip_go_flags\": %d,\n", st.flipGoFlags);  // extra: bit 0 RTK, 1 propellant, 2 position, 3 engines
        std::fprintf(f, "\"sim_time_s\": %.3f,\n\"wall_time_s\": %.3f\n}\n", sc.sim->time(), wall);
        std::fclose(f);
    }
};

}  // namespace simcli
