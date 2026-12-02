// Headless runner for the hop scenario (Starship V3 Ship, hop to Starbase Pad 2) and the aerodynamic
// drop test.
//
//   sim_cli                         real time
//   sim_cli --fast                  as fast as possible
//   sim_cli --time-scale 0.25       slow motion
//   sim_cli --ideal-sensors         perfect sensors ("truth mode")
//   sim_cli --landing pad           land on the pad center (default: catch with the tower arms)
//   sim_cli --no-gust               remove the wind gust (a 100 m/s eastward one-cosine gust at t = 8 s, 1 s long)
//   sim_cli --wind-speed 12 --wind-from 0   steady wind, 12 m/s at the ground (1.6x at 1 km) from the north; default: no mean wind
//   sim_cli --seed 42 --log hop.csv
//
// 10 km flight (launch, belly-flop glide, flip, landing burn, catch; docs/flight10k_plan.md):
//   sim_cli --flight tenk --fast --seed 3 --log tenk.csv --summary-json run.json
//   --flight tenk|hop                       default hop
//   --start pad|apogee|glide|preflip|postflip   labeled test hooks: the truth is set to a nominal state and the
//                                           flight computer is loaded with a consistent aligned attitude
//   --summary-json FILE                     one flat JSON object per run (outcome, apogee, contact figures ...)
//   --max-time S                            default 200 s for the hop and 400 s for the 10 km flight
//   --landing catch                         the 10 km flight lands on the tower only (pad landing is the abort path)
//
// Drop test (component aerodynamics, engines off, no flight software, open-loop flaps, still air unless
// --wind-speed is given). Flap angles are fold angles [deg], 0 fully extended; a flap list is A (all),
// FWD,AFT or FWD_L,FWD_R,AFT_L,AFT_R:
//   sim_cli --scenario drop --fast --flaps 45 --log drop.csv
//   sim_cli --scenario drop --fast --altitude 5000 --flaps 40,50 --flap-at 10:40,30 --aero-dispersions --seed 7
//   --altitude M, --end-altitude M          CG height at release and at the end of the run
//   --alpha DEG, --aero-roll DEG            initial angle of attack (90: belly flop) and aerodynamic roll
//   --speed M_PER_S                         initial descent speed
//   --rate P,Q,R                            initial body rates [deg/s]
//   --mass-case header|landing|hop|glide    then optionally --dry-mass KG, --dry-cg M, --propellant KG,
//                                           --propellant-cg M (not for glide: two tanks, live CG)
//   --flaps LIST, --flap-at T:LIST          command from the start, and from time T [s] (repeatable, ascending)
//   --aero-dispersions                      draw aerodynamic dispersions from the seed (default: nominal)
//   --base-first SCALE                      base-first potential term, 0 off (default); with dispersions it is
//                                           multiplied by a seeded draw from 0 to 1.5
//   --rcs                                   fit the RCS (docs/rcs_design.md); open loop only
//   --rcs-pulse T0:T1:IDS                   command thrusters open from T0 to T1 [s] (repeatable). IDS is a
//                                           comma list of F1..F4, N1, N2, L1, L2, A1..A4
//   --rcs-fault ID:off|on                   stuck-off or stuck-on valve (repeatable)
//   --hull-contact                          the hull (not only the base) can hit the ground: a crash

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <string>
#include <vector>
#include <numbers>

#include <chrono>

#include "FlightProbe.hpp"
#include "fsw/HopFlightComputer.hpp"
#include "sim/core/Pacer.hpp"
#include "sim/vehicle/DropScenario.hpp"
#include "sim/vehicle/HopScenario.hpp"

namespace {

void printUsage() {
    std::puts(
        "usage: sim_cli [--fast] [--time-scale X] [--max-time S] [--seed N]\n"
        "               [--ideal-sensors] [--landing pad|catch] [--no-gust]\n"
        "               [--wind-speed M_PER_S] [--wind-from DEG] [--hull-contact] [--log FILE.csv]\n"
        "               [--tune NAME=VALUE,...] [--no-turbulence] [--flight tenk|hop] [--start pad|apogee|glide|preflip|postflip] [--summary-json FILE]\n"
        "       sim_cli --scenario drop [--fast] [--time-scale X] [--max-time S] [--seed N]\n"
        "               [--altitude M] [--end-altitude M] [--alpha DEG] [--aero-roll DEG] [--speed M_PER_S]\n"
        "               [--rate P,Q,R] [--mass-case header|landing|hop|glide] [--dry-mass KG] [--dry-cg M]\n"
        "               [--propellant KG] [--propellant-cg M] [--flaps LIST] [--flap-at T:LIST]...\n"
        "               [--aero-dispersions] [--base-first SCALE] [--rcs] [--rcs-pulse T0:T1:IDS]...\n"
        "               [--rcs-fault ID:off|on]... [--hull-contact] [--wind-speed M_PER_S] [--wind-from DEG]\n"
        "               [--log FILE.csv]\n"
        "       flap LIST (fold angles, deg): A | FWD,AFT | FWD_L,FWD_R,AFT_L,AFT_R");
}

constexpr double kDeg = std::numbers::pi / 180.0;  // [rad/deg]

// A whole string as a number (std::stod accepts trailing text).
double parseNumber(const std::string& text) {
    std::size_t used = 0;
    const double value = std::stod(text, &used);
    if (used != text.size() || !std::isfinite(value)) {
        throw std::invalid_argument("not a number: " + text);
    }
    return value;
}

std::vector<double> parseList(const std::string& text) {
    std::vector<double> values;
    std::size_t start = 0;
    while (true) {
        const std::size_t comma = text.find(',', start);
        values.push_back(parseNumber(text.substr(start, comma == std::string::npos ? comma : comma - start)));
        if (comma == std::string::npos) {
            return values;
        }
        start = comma + 1;
    }
}

sim::vehicle::FlapCommand parseFlaps(const std::string& text) {
    const std::vector<double> v = parseList(text);
    if (v.size() == 1) {
        return {v[0] * kDeg, v[0] * kDeg, v[0] * kDeg, v[0] * kDeg};
    }
    if (v.size() == 2) {
        return {v[0] * kDeg, v[0] * kDeg, v[1] * kDeg, v[1] * kDeg};
    }
    if (v.size() == 4) {
        return {v[0] * kDeg, v[1] * kDeg, v[2] * kDeg, v[3] * kDeg};
    }
    throw std::invalid_argument("a flap list has 1, 2 or 4 angles: " + text);
}

// Thruster names in the index order of fsw/Hal.hpp.
constexpr std::array<const char*, fsw::kRcsThrusterCount> kThrusterNames = {"F1", "F2", "F3", "F4", "N1", "N2",
                                                                            "L1", "L2", "A1", "A2", "A3", "A4"};

std::size_t parseThruster(const std::string& name) {
    for (std::size_t i = 0; i < kThrusterNames.size(); ++i) {
        if (name == kThrusterNames[i]) {
            return i;
        }
    }
    throw std::invalid_argument("unknown thruster " + name);
}

// T0:T1:ID,ID,...
sim::vehicle::RcsPulse parsePulse(const std::string& text) {
    const std::size_t first = text.find(':');
    const std::size_t second = first == std::string::npos ? first : text.find(':', first + 1);
    if (second == std::string::npos) {
        throw std::invalid_argument("--rcs-pulse takes T0:T1:IDS");
    }
    sim::vehicle::RcsPulse pulse;
    pulse.start = parseNumber(text.substr(0, first));
    pulse.end = parseNumber(text.substr(first + 1, second - first - 1));
    std::size_t start = second + 1;
    while (true) {
        const std::size_t comma = text.find(',', start);
        pulse.open[parseThruster(text.substr(start, comma == std::string::npos ? comma : comma - start))] = true;
        if (comma == std::string::npos) {
            return pulse;
        }
        start = comma + 1;
    }
}

// Steady wind profile: windSpeed at the ground, 1.6x at 1 km, 3x at 10 km, blowing from windFrom [deg].
sim::env::WindProfile steadyWind(double windSpeed, double windFrom) {
    const double pi = std::numbers::pi;
    const double k = windSpeed / 5.0;
    const Eigen::Vector3d dir(-std::sin(windFrom * pi / 180.0), -std::cos(windFrom * pi / 180.0), 0.0);
    return sim::env::WindProfile(std::vector<sim::env::WindProfilePoint>{
        {0.0, 5.0 * k * dir}, {1000.0, 8.0 * k * dir}, {10000.0, 15.0 * k * dir}});
}

// Runs the drop test and prints what happened (statistics sampled at 1 kHz, reporting only).
void runDrop(const sim::vehicle::DropScenarioOptions& options, const sim::PacerOptions& pacer) {
    auto scenario = sim::vehicle::buildDropScenario(options);
    const sim::vehicle::HopperDynamics& vehicle = *scenario.vehicle;
    const sim::vehicle::HopperParams& params = vehicle.params();
    std::printf("%s\n", params.name);
    std::printf("Drop test: seed %llu, mass case %s, mass %.1f t, CG %.2f m above base, %s aerodynamics, %s\n",
                static_cast<unsigned long long>(options.seed), options.massCase.name.c_str(), vehicle.mass() / 1000.0,
                vehicle.cgHeight(), options.disperseAero ? "dispersed" : "nominal",
                pacer.realtime ? "real-time pacing" : "unpaced");
    if (params.aero.baseFirstPotentialScale != 0.0) {
        std::printf("Base-first term     : scale %.2f times dispersion %.3f\n", params.aero.baseFirstPotentialScale,
                    vehicle.params().aeroDispersions.baseFirstPotential);
    }
    if (params.massModel == sim::vehicle::MassModelType::TwoTank) {
        const sim::vehicle::MassState m = vehicle.massState();
        std::printf("Two-tank mass       : header %.1f t, main %.1f t, I transverse %.4g, I axial %.4g kg m^2\n",
                    m.headerPropellant / 1000.0, m.mainPropellant / 1000.0, m.transverseInertia, m.axialInertia);
    }

    double minAlpha = 1e9;
    double maxAlpha = -1e9;
    double maxRoll = 0.0;
    double maxRate = 0.0;
    double maxAirspeed = 0.0;
    double maxMach = 0.0;
    bool outsideValidity = false;
    std::array<double, sim::vehicle::aero::kFlapCount> maxHinge = {};
    Eigen::Vector3d maxRcsTorque = Eigen::Vector3d::Zero();  // largest magnitude per axis, signed [N m]
    // Samples the loads of the latest prepare(); skipped before the first step.
    auto sample = [&]() {
        if (scenario.sim->stepCount() == 0) {
            return;
        }
        const auto& loads = vehicle.aeroOutput();
        const Eigen::Vector3d rcsTorque = vehicle.rcsTorqueBody();
        for (int axis = 0; axis < 3; ++axis) {
            if (std::abs(rcsTorque[axis]) > std::abs(maxRcsTorque[axis])) {
                maxRcsTorque[axis] = rcsTorque[axis];
            }
        }
        const double speed = vehicle.state().velocity.norm();
        maxAirspeed = std::max(maxAirspeed, speed);
        maxMach = std::max(maxMach, loads.mach);
        outsideValidity = outsideValidity || loads.outsideValidity;
        maxRate = std::max(maxRate, vehicle.state().angularRate.norm());
        // Angles mean nothing while the vehicle has hardly started to fall.
        if (loads.dynamicPressure > 100.0) {
            minAlpha = std::min(minAlpha, loads.angleOfAttack);
            maxAlpha = std::max(maxAlpha, loads.angleOfAttack);
            maxRoll = std::max(maxRoll, std::abs(loads.aeroRoll));
        }
        for (int i = 0; i < sim::vehicle::aero::kFlapCount; ++i) {
            if (std::abs(loads.hingeMoment[i]) > std::abs(maxHinge[i])) {
                maxHinge[i] = loads.hingeMoment[i];
            }
        }
    };
    const sim::PacerStats stats = sim::runPaced(*scenario.sim, pacer, [&]() {
        sample();
        return scenario.finished();
    });

    const auto& s = vehicle.state();
    const auto& loads = vehicle.aeroOutput();
    const double tilt = std::acos(std::clamp((s.attitude * Eigen::Vector3d::UnitZ()).z(), -1.0, 1.0));
    std::printf("\nEnd                 : t=%.2f s, CG %.1f m (%s)\n", scenario.sim->time(), s.position.z(),
                scenario.finished() ? "reached the end altitude or the ground" : "time limit");
    std::printf("Final velocity      : east %+.2f, north %+.2f, up %+.2f m/s\n", s.velocity.x(), s.velocity.y(),
                s.velocity.z());
    std::printf("Final attitude      : alpha %.2f deg, aero roll %.2f deg, nose %.2f deg from vertical\n",
                loads.angleOfAttack / kDeg, loads.aeroRoll / kDeg, tilt / kDeg);
    std::printf("Final body rates    : %+.2f, %+.2f, %+.2f deg/s\n", s.angularRate.x() / kDeg,
                s.angularRate.y() / kDeg, s.angularRate.z() / kDeg);
    if (minAlpha <= maxAlpha) {
        std::printf("Alpha range         : %.2f to %.2f deg, max |aero roll| %.2f deg (q > 100 Pa)\n",
                    minAlpha / kDeg, maxAlpha / kDeg, maxRoll / kDeg);
    }
    std::printf("Max body rate       : %.2f deg/s\n", maxRate / kDeg);
    std::printf("Max CG speed        : %.2f m/s, max Mach %.3f%s\n", maxAirspeed, maxMach,
                outsideValidity ? " (outside the model's validity)" : "");
    std::printf("Peak hinge moments  : fwd L %+.1f, fwd R %+.1f, aft L %+.1f, aft R %+.1f kN m (+ toward folding)\n",
                maxHinge[0] / 1e3, maxHinge[1] / 1e3, maxHinge[2] / 1e3, maxHinge[3] / 1e3);
    if (params.rcs.enabled) {
        std::printf("RCS peak torque     : x %+.1f, y %+.1f, z %+.1f kN m (largest per axis, any time)\n",
                    maxRcsTorque.x() / 1e3, maxRcsTorque.y() / 1e3, maxRcsTorque.z() / 1e3);
        std::printf("RCS gas             : vented %.1f kg, header %.1f kg at %.2f bar, main %.1f kg at %.2f bar\n",
                    vehicle.rcsGasVented(), s.rcsGas[0], vehicle.rcsSupplyPressure(0) / 1e5, s.rcsGas[1],
                    vehicle.rcsSupplyPressure(1) / 1e5);
        std::printf("Final mass, CG      : %.1f kg, %.3f m\n", vehicle.mass(), vehicle.cgHeight());
    }
    if (vehicle.hullImpact().occurred) {
        const auto& hit = vehicle.hullImpact();
        std::printf("Hull impact         : t=%.2f s, %.1f m above the base, %.2f m/s\n", hit.time, hit.heightOnHull,
                    hit.speed);
    }
    std::printf("Sim time / wall time: %.2f s / %.3f s (%.1fx real time)\n", stats.simTime, stats.wallTime,
                stats.speedFactor());
    if (!options.logPath.empty()) {
        std::printf("Log written to      : %s\n", options.logPath.c_str());
    }
}


// Landing sequence timing, computed from the run (reporting only). The clocks start the first time on the descent
// (flight software mode Descent or later) that the base is at or below the threshold and stop when the flight
// software enters Caught:
//   T1 = from 200 ft (60.96 m) above the ground, T2 = from 200 ft above the catch seat.
struct TimingProbe {
    static constexpr double kHeightFeet200 = 60.96;  // [m] 200 ft
    double seatBaseAltitude = 0.0;                   // [m]
    double t1Start = -1.0;                           // [s] negative: not yet
    double t2Start = -1.0;                           // [s]
    double caughtTime = -1.0;                        // [s]

    void sample(const sim::vehicle::HopScenario& sc) {
        // Mode numbers are not ordered by phase: list the landing modes.
        const fsw::HopMode mode = sc.fsw->computer().mode();
        const bool landing = mode == fsw::HopMode::Descent || mode == fsw::HopMode::FinalDescent ||
                             mode == fsw::HopMode::Landed || mode == fsw::HopMode::CatchApproach ||
                             mode == fsw::HopMode::CatchHold || mode == fsw::HopMode::CatchFinal ||
                             mode == fsw::HopMode::Caught;
        if (!landing) {
            return;
        }
        const double t = sc.sim->time();
        const double altitude = sc.vehicle->basePosition().z();
        if (t1Start < 0.0 && altitude <= kHeightFeet200) {
            t1Start = t;
        }
        if (t2Start < 0.0 && altitude <= seatBaseAltitude + kHeightFeet200) {
            t2Start = t;
        }
        if (caughtTime < 0.0 && sc.fsw->computer().mode() == fsw::HopMode::Caught) {
            caughtTime = t;
        }
    }
};

}  // namespace

int main(int argc, char** argv) {
    sim::vehicle::HopScenarioOptions options;
    sim::PacerOptions pacer;
    bool maxTimeGiven = false;
    std::string flightName = "hop";
    std::string startName = "pad";
    std::string summaryPath;
    bool landingGiven = false;
    bool noGustGiven = false;
    std::vector<std::pair<std::string, double>> tune;
    bool noTurbulence = false;
    pacer.maxSimTime = 200.0;
    double windSpeed = -1.0;  // [m/s] ground wind speed, negative: the default profile
    double windFrom = 270.0;  // [deg] meteorological direction the wind comes from (0 north, 90 east)
    std::string scenarioName = "hop";
    sim::vehicle::DropScenarioOptions drop;
    std::string hopOnlyArgument;   // last argument that only the hop takes
    std::string dropOnlyArgument;  // last argument that only the drop test takes
    // Mass case overrides, applied after the named case so the argument order does not matter.
    double dryMass = -1.0;
    double dryCg = -1.0;
    double propellant = -1.0;
    double propellantCg = -1.0;
    bool hullContact = false;

    try {
        for (int i = 1; i < argc; ++i) {
            const std::string arg = argv[i];
            auto next = [&]() -> std::string {
                if (i + 1 >= argc) {
                    throw std::invalid_argument("missing value for " + arg);
                }
                return argv[++i];
            };
            if (arg == "--ideal-sensors" || arg == "--landing" || arg == "--no-gust") {
                hopOnlyArgument = arg;
            }
            auto dropOnly = [&]() {
                dropOnlyArgument = arg;
                return next();
            };
            if (arg == "--scenario") {
                scenarioName = next();
                if (scenarioName != "hop" && scenarioName != "drop") {
                    throw std::invalid_argument("--scenario must be hop or drop");
                }
            } else if (arg == "--altitude") {
                drop.altitude = parseNumber(dropOnly());
            } else if (arg == "--end-altitude") {
                drop.endAltitude = parseNumber(dropOnly());
            } else if (arg == "--alpha") {
                drop.angleOfAttack = parseNumber(dropOnly()) * kDeg;
            } else if (arg == "--aero-roll") {
                drop.aeroRoll = parseNumber(dropOnly()) * kDeg;
            } else if (arg == "--speed") {
                drop.descentSpeed = parseNumber(dropOnly());
            } else if (arg == "--rate") {
                const std::vector<double> rate = parseList(dropOnly());
                if (rate.size() != 3) {
                    throw std::invalid_argument("--rate takes P,Q,R");
                }
                drop.angularRate = Eigen::Vector3d(rate[0], rate[1], rate[2]) * kDeg;
            } else if (arg == "--mass-case") {
                const std::string name = dropOnly();
                if (name == "header") {
                    drop.massCase = sim::vehicle::headerDropMassCase();
                } else if (name == "landing") {
                    drop.massCase = sim::vehicle::landingDropMassCase();
                } else if (name == "hop") {
                    drop.massCase = sim::vehicle::hopDropMassCase();
                } else if (name == "glide") {
                    drop.massCase = sim::vehicle::glideDropMassCase();
                } else {
                    throw std::invalid_argument("--mass-case must be header, landing, hop or glide");
                }
            } else if (arg == "--dry-mass") {
                dryMass = parseNumber(dropOnly());
            } else if (arg == "--dry-cg") {
                dryCg = parseNumber(dropOnly());
            } else if (arg == "--propellant") {
                propellant = parseNumber(dropOnly());
            } else if (arg == "--propellant-cg") {
                propellantCg = parseNumber(dropOnly());
            } else if (arg == "--flaps") {
                drop.flapAngle = parseFlaps(dropOnly());
            } else if (arg == "--flap-at") {
                const std::string point = dropOnly();
                const std::size_t colon = point.find(':');
                if (colon == std::string::npos) {
                    throw std::invalid_argument("--flap-at takes T:LIST");
                }
                drop.flapScript.push_back(
                    {parseNumber(point.substr(0, colon)), parseFlaps(point.substr(colon + 1))});
            } else if (arg == "--aero-dispersions") {
                dropOnlyArgument = arg;
                drop.disperseAero = true;
            } else if (arg == "--base-first") {
                drop.vehicle.aero.baseFirstPotentialScale = parseNumber(dropOnly());
            } else if (arg == "--rcs") {
                dropOnlyArgument = arg;
                drop.vehicle.rcs.enabled = true;
            } else if (arg == "--rcs-pulse") {
                drop.rcsPulses.push_back(parsePulse(dropOnly()));
            } else if (arg == "--rcs-fault") {
                const std::string fault = dropOnly();
                const std::size_t colon = fault.find(':');
                const std::string kind = colon == std::string::npos ? "" : fault.substr(colon + 1);
                if (kind != "off" && kind != "on") {
                    throw std::invalid_argument("--rcs-fault takes ID:off or ID:on");
                }
                drop.vehicle.rcs.fault[parseThruster(fault.substr(0, colon))] =
                    kind == "off" ? sim::vehicle::RcsFault::StuckOff : sim::vehicle::RcsFault::StuckOn;
            } else if (arg == "--hull-contact") {
                hullContact = true;
            } else if (arg == "--fast") {
                pacer.realtime = false;
            } else if (arg == "--time-scale") {
                pacer.timeScale = std::stod(next());
            } else if (arg == "--max-time") {
                pacer.maxSimTime = std::stod(next());
                maxTimeGiven = true;
            } else if (arg == "--flight") {
                flightName = next();
                if (flightName != "tenk" && flightName != "hop") {
                    throw std::invalid_argument("--flight must be tenk or hop");
                }
            } else if (arg == "--tune") {
                // name=value,name=value : tuning hook of the 10 km flight (src/ship/ShipModules.hpp)
                const std::string text = next();
                std::size_t at = 0;
                while (at < text.size()) {
                    const std::size_t comma = text.find(',', at);
                    const std::string item = text.substr(at, comma == std::string::npos ? comma : comma - at);
                    const std::size_t eq = item.find('=');
                    if (eq == std::string::npos) {
                        throw std::invalid_argument("--tune takes name=value,...");
                    }
                    tune.emplace_back(item.substr(0, eq), parseNumber(item.substr(eq + 1)));
                    at = comma == std::string::npos ? text.size() : comma + 1;
                }
            } else if (arg == "--start") {
                startName = next();
            } else if (arg == "--summary-json") {
                summaryPath = next();
            } else if (arg == "--seed") {
                options.seed = std::stoull(next());
            } else if (arg == "--ideal-sensors") {
                options.idealSensors = true;
            } else if (arg == "--landing") {
                landingGiven = true;
                const std::string mode = next();
                if (mode == "pad") {
                    options.landing = fsw::LandingMode::Pad;
                } else if (mode == "catch") {
                    options.landing = fsw::LandingMode::Catch;
                } else {
                    throw std::invalid_argument("--landing must be pad or catch");
                }
            } else if (arg == "--no-gust") {
                noGustGiven = true;
                options.weather.gusts.clear();
            } else if (arg == "--no-turbulence") {
                noTurbulence = true;
                options.weather.turbulence.sigma.setZero();
            } else if (arg == "--wind-speed") {
                windSpeed = std::stod(next());
            } else if (arg == "--wind-from") {
                windFrom = std::stod(next());
            } else if (arg == "--log") {
                options.logPath = next();
            } else if (arg == "--help" || arg == "-h") {
                printUsage();
                return EXIT_SUCCESS;
            } else {
                throw std::invalid_argument("unknown argument " + arg);
            }
        }

        if (scenarioName == "drop") {
            if (!hopOnlyArgument.empty()) {
                throw std::invalid_argument(hopOnlyArgument + " does not apply to the drop test");
            }
            drop.seed = options.seed;
            drop.logPath = options.logPath;
            drop.vehicle.hullContact = hullContact;
            if (!drop.vehicle.rcs.enabled) {
                for (const sim::vehicle::RcsFault fault : drop.vehicle.rcs.fault) {
                    if (fault != sim::vehicle::RcsFault::None) {
                        throw std::invalid_argument("--rcs-fault needs --rcs");
                    }
                }
            }
            if (propellantCg >= 0.0 && drop.massCase.massModel == sim::vehicle::MassModelType::TwoTank) {
                throw std::invalid_argument("--propellant-cg does not apply to the two-tank glide case");
            }
            if (windSpeed >= 0.0) {
                drop.weather.profile = steadyWind(windSpeed, windFrom);
            }
            if (dryMass >= 0.0) {
                drop.massCase.dryMass = dryMass;
            }
            if (dryCg >= 0.0) {
                drop.massCase.dryCgHeight = dryCg;
            }
            if (propellant >= 0.0) {
                drop.massCase.propellant = propellant;
            }
            if (propellantCg >= 0.0) {
                drop.massCase.propellantCgHeight = propellantCg;
            }
            if (dryMass >= 0.0 || dryCg >= 0.0 || propellant >= 0.0 || propellantCg >= 0.0) {
                drop.massCase.name += " (modified)";
            }
            runDrop(drop, pacer);
            return EXIT_SUCCESS;
        }
        if (!dropOnlyArgument.empty()) {
            throw std::invalid_argument(dropOnlyArgument + " needs --scenario drop");
        }
        const bool tenk = flightName == "tenk";
        if (!tenk && startName != "pad") {
            throw std::invalid_argument("--start needs --flight tenk");
        }
        if (tenk) {
            using sim::vehicle::Flight10kStart;
            Flight10kStart start = Flight10kStart::Pad;
            if (startName == "apogee") {
                start = Flight10kStart::Apogee;
            } else if (startName == "glide") {
                start = Flight10kStart::Glide;
            } else if (startName == "preflip") {
                start = Flight10kStart::PreFlip;
            } else if (startName == "postflip") {
                start = Flight10kStart::PostFlip;
            } else if (startName != "pad") {
                throw std::invalid_argument("--start must be pad, apogee, glide, preflip or postflip");
            }
            if (landingGiven && options.landing != fsw::LandingMode::Catch) {
                throw std::invalid_argument("the 10 km flight lands on the tower only (--landing catch)");
            }
            // Keep what the command line set, replace the vehicle and flight defaults with the 10 km flight.
            sim::vehicle::HopScenarioOptions ten = sim::vehicle::flight10kOptions(start);
            ten.seed = options.seed;
            ten.idealSensors = options.idealSensors;
            ten.logPath = options.logPath;
            if (windSpeed >= 0.0) {
                ten.weather.profile = steadyWind(windSpeed, windFrom);
            }
            if (noGustGiven) {
                ten.weather.gusts.clear();
            }
            if (noTurbulence) {
                ten.weather.turbulence.sigma.setZero();
            }
            ten.shipTune = tune;
            options = ten;
            if (!maxTimeGiven) {
                pacer.maxSimTime = 400.0;
            }
        } else if (windSpeed >= 0.0) {
            options.weather.profile = steadyWind(windSpeed, windFrom);
        }
        options.vehicle.hullContact = options.vehicle.hullContact || hullContact;
        auto scenario = sim::vehicle::buildHopScenario(options);
        std::printf("%s, target %s\n", options.vehicle.name, options.site.name);
        std::printf("Hop scenario: seed %llu, %s sensors, %s\n", static_cast<unsigned long long>(options.seed),
                    options.idealSensors ? "ideal" : "modeled",
                    pacer.realtime ? "real-time pacing" : "unpaced");
        std::printf("Landing mode: %s, wind gust %s\n", options.landing == fsw::LandingMode::Catch ? "catch" : "pad",
                    options.weather.gusts.empty() ? "off" : "on");

        TimingProbe timing;
        timing.seatBaseAltitude = scenario.tower->seat().baseAltitude;
        simcli::FlightProbe probe;
        probe.tenk = tenk;
        probe.seatEast = scenario.tower->seat().east;
        probe.seatNorth = scenario.tower->seat().north;
        probe.seatBase = scenario.tower->seat().baseAltitude;
        probe.mastFaceEast = options.tower.position[0] - options.tower.mastHalfWidth;
        probe.mastHeight = options.tower.mastHeight;
        probe.imuHeight = options.imu.mountPosition[2];
        probe.vehicleLength = options.vehicle.length;
        probe.hullRadius = options.vehicle.radius;
        double endTime = -1.0;  // [s] first terminal event of the 10 km flight
        auto observe = [&]() {
            timing.sample(scenario);
            probe.sample(scenario);
            if (tenk) {
                const bool terminal = scenario.tower->result() != sim::vehicle::CatchResult::None ||
                                      scenario.vehicle->hullImpact().occurred || scenario.vehicle->touchdown().occurred;
                if (terminal && endTime < 0.0) {
                    endTime = scenario.sim->time();
                }
                return endTime >= 0.0 && scenario.sim->time() > endTime + 3.0;
            }
            return false;
        };
        const sim::PacerStats stats = sim::runPaced(*scenario.sim, pacer, observe);

        const auto& vehicle = *scenario.vehicle;
        const auto& td = vehicle.touchdown();
        const double propUsed = options.vehicle.initialPropellant - vehicle.state().propellantMass;

        std::printf("\nFinal FSW mode      : %s\n", fsw::toString(scenario.fsw->computer().mode()));
        std::printf("Max altitude        : %.2f m\n", vehicle.maxAltitude());
        if (vehicle.hullImpact().occurred) {
            const auto& hit = vehicle.hullImpact();
            std::printf("Hull impact         : t=%.2f s, %.1f m above the base, %.2f m/s\n", hit.time,
                        hit.heightOnHull, hit.speed);
        }
        if (td.occurred) {
            std::printf("Touchdown           : t=%.2f s, %.3f m/s vertical, %.3f m/s horizontal\n", td.time,
                        td.verticalSpeed, td.horizontalSpeed);
            std::printf("Miss from target    : %.3f m (east %+.3f m, north %+.3f m)\n", std::hypot(td.east, td.north),
                        td.east, td.north);
        } else {
            std::printf("Touchdown           : none\n");
        }
        if (options.landing == fsw::LandingMode::Catch) {
            static const char* const kTowerState[] = {"Open", "Closing", "Closed", "Holding", "Opening"};
            static const char* const kResult[] = {"None", "Caught", "ArmStrike", "TowerStrike"};
            const auto& tower = *scenario.tower;
            std::printf("Catch result        : %s (tower %s, arm angles %.1f / %.1f deg, FSW %s)\n",
                        kResult[static_cast<int>(tower.result())], kTowerState[static_cast<int>(tower.state())],
                        tower.armAngle(0) * 180.0 / 3.14159265358979323846,
                        tower.armAngle(1) * 180.0 / 3.14159265358979323846,
                        scenario.fsw->computer().catchAborted() ? "aborted to pad" : "no abort");
        }
        if (options.landing == fsw::LandingMode::Catch) {
            if (timing.caughtTime >= 0.0 && timing.t1Start >= 0.0 && timing.t2Start >= 0.0) {
                std::printf("Landing time T1     : %.2f s (200 ft above the ground to Caught)\n", timing.caughtTime - timing.t1Start);
                std::printf("Landing time T2     : %.2f s (200 ft above the catch seat to Caught)\n", timing.caughtTime - timing.t2Start);
            } else {
                std::printf("Landing time T1/T2  : not caught\n");
            }
        }
        std::printf("Propellant used     : %.1f kg\n", propUsed);
        if (tenk) {
            std::printf("Outcome             : %s (final mode %s)\n", probe.outcome(scenario),
                        fsw::toString(scenario.fsw->computer().mode()));
            std::printf("Apogee / MECO point : %.0f m, east %+.0f north %+.0f m\n", probe.apogee, probe.mecoEast,
                        probe.mecoNorth);
            std::printf("Flip                : trigger %.0f m, duration %.1f s; gate sink %.1f hspeed %.1f err %.1f tilt %.1f\n",
                        probe.flipTriggerAlt, probe.flipDuration, probe.gateSink, probe.gateHSpeed, probe.gateError,
                        probe.gateTilt);
        }
        if (!summaryPath.empty()) {
            probe.writeJson(summaryPath, scenario, static_cast<unsigned long long>(options.seed), stats.wallTime);
        }
        std::printf("Sim time / wall time: %.2f s / %.3f s (%.1fx real time)\n", stats.simTime, stats.wallTime,
                    stats.speedFactor());
        if (pacer.realtime) {
            std::printf("Max lag             : %.2f ms (%llu lag events)\n", stats.maxLag * 1e3,
                        static_cast<unsigned long long>(stats.lagEvents));
        }
        if (!options.logPath.empty()) {
            std::printf("Log written to      : %s\n", options.logPath.c_str());
        }
    } catch (const std::exception& e) {
        std::fprintf(stderr, "error: %s\n", e.what());
        printUsage();
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
