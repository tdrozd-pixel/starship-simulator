// Offline trim and authority sweep of the component aerodynamic model (docs/aero_trim_study.md).
// Every result rests on estimated geometry, coefficients and mass properties.
//
//   aero_sweep sweep [options]   CSV of forces, moments and hinge moments over a grid
//   aero_sweep study [options]   Markdown tables behind docs/aero_trim_study.md
//   aero_sweep cases             the study's mass cases
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <string>
#include <vector>

#include "Analysis.hpp"
#include "Study.hpp"
#include "sim/core/Random.hpp"
#include "sim/env/Atmosphere.hpp"

namespace {

using namespace aero_sweep;

const char* const kUsage =
    "usage: aero_sweep sweep [options] | study [options] | cases\n"
    "sweep options (a RANGE is VALUE or FIRST:LAST:STEP, angles in deg):\n"
    "  --alpha RANGE         angle of attack: 0 nose first, 90 belly first (default 90)\n"
    "  --roll RANGE          aero roll, 0 = belly into the flow (default 0)\n"
    "  --fwd RANGE           forward flap pair fold (default 45)\n"
    "  --aft RANGE           aft flap pair fold (default 45)\n"
    "  --fwd-left RANGE, --fwd-right RANGE, --aft-left RANGE, --aft-right RANGE\n"
    "                        one flap on its own axis, overrides its pair\n"
    "  --case NAME           mass case (default H20A10, see 'cases')\n"
    "  --header T, --aft-prop T, --dry-mass T, --dry-cg M, --header-cg M, --aft-cg M\n"
    "                        edit the mass case (tonnes, meters above the base)\n"
    "  --cg M                set the CG directly (inertia stays that of the mass case)\n"
    "  --speed V             airspeed m/s (default 85)\n"
    "  --terminal            per row, the speed at which |aero force| = weight\n"
    "  --altitude M          US76 density and speed of sound (default 0)\n"
    "  --density RHO         overrides the density, kg/m^3\n"
    "  --rates P,Q,R         body rates deg/s\n"
    "  --seed N              dispersion draw of master seed N, as a drop scenario makes it\n"
    "  --base-first-term     turn on the base-first potential force (off by default, sensitivity only)\n"
    "  --base-first-scale X  the same, scaled by X (the 10 km plan disperses it 0 to 1.5)\n"
    "  --out FILE            CSV file (default stdout)\n"
    "study options: --draws N  --case NAME  --min-fold DEG  --max-fold DEG  --mean-fold DEG\n";

double number(const std::string& text) {
    std::size_t used = 0;
    double value = 0.0;
    try {
        value = std::stod(text, &used);
    } catch (const std::exception&) {
        used = 0;
    }
    if (used == 0 || used != text.size() || !std::isfinite(value)) throw std::invalid_argument("not a number: " + text);
    return value;
}

std::vector<std::string> split(const std::string& text, char separator) {
    std::vector<std::string> parts;
    std::size_t start = 0;
    while (true) {
        const std::size_t end = text.find(separator, start);
        parts.push_back(text.substr(start, end - start));
        if (end == std::string::npos) return parts;
        start = end + 1;
    }
}

std::vector<double> range(const std::string& text) {
    const std::vector<std::string> parts = split(text, ':');
    if (parts.size() == 1) return {number(parts[0])};
    if (parts.size() != 3) throw std::invalid_argument("range must be VALUE or FIRST:LAST:STEP: " + text);
    const double first = number(parts[0]);
    const double last = number(parts[1]);
    const double step = number(parts[2]);
    if (!(step > 0.0) || last < first) throw std::invalid_argument("bad range: " + text);
    const double count = std::floor((last - first) / step + 1e-9);
    if (count > 1e6) throw std::invalid_argument("range too long: " + text);
    std::vector<double> values;
    for (int i = 0; i <= static_cast<int>(count); ++i) values.push_back(first + i * step);
    return values;
}

int sweep(const std::vector<std::string>& args) {
    std::vector<double> alphas = {90.0}, rolls = {0.0}, fwd = {45.0}, aft = {45.0};
    std::vector<double> single[4];  // empty: follow the pair
    MassCase massCase = findCase(kRecommendedCase);
    std::vector<std::pair<std::string, double>> edits;
    double cgOverride = -1.0, speed = 85.0, altitude = 0.0, densityOverride = -1.0;
    bool terminal = false, dispersed = false;
    double baseFirst = 0.0;
    uint64_t seed = 0;
    Eigen::Vector3d rates = Eigen::Vector3d::Zero();
    std::string outPath;

    for (std::size_t i = 0; i < args.size(); ++i) {
        const std::string& a = args[i];
        const auto value = [&]() -> const std::string& {
            if (i + 1 >= args.size()) throw std::invalid_argument("missing value for " + a);
            return args[++i];
        };
        if (a == "--alpha") alphas = range(value());
        else if (a == "--roll") rolls = range(value());
        else if (a == "--fwd") fwd = range(value());
        else if (a == "--aft") aft = range(value());
        else if (a == "--fwd-left") single[0] = range(value());
        else if (a == "--fwd-right") single[1] = range(value());
        else if (a == "--aft-left") single[2] = range(value());
        else if (a == "--aft-right") single[3] = range(value());
        else if (a == "--case") massCase = findCase(value());
        else if (a == "--header" || a == "--aft-prop" || a == "--dry-mass" || a == "--dry-cg" || a == "--header-cg" ||
                 a == "--aft-cg") {
            const std::string key = a;
            edits.emplace_back(key, number(value()));
        } else if (a == "--cg") cgOverride = number(value());
        else if (a == "--speed") speed = number(value());
        else if (a == "--terminal") terminal = true;
        else if (a == "--altitude") altitude = number(value());
        else if (a == "--density") densityOverride = number(value());
        else if (a == "--rates") {
            const auto parts = split(value(), ',');
            if (parts.size() != 3) throw std::invalid_argument("--rates needs P,Q,R");
            for (int k = 0; k < 3; ++k) rates[k] = number(parts[static_cast<std::size_t>(k)]) * kDeg;
        } else if (a == "--seed") {
            const double v = number(value());
            if (v < 0 || v != std::floor(v)) throw std::invalid_argument("--seed needs a non-negative integer");
            seed = static_cast<uint64_t>(v);
            dispersed = true;
        } else if (a == "--base-first-term") baseFirst = 1.0;
        else if (a == "--base-first-scale") baseFirst = number(value());
        else if (a == "--out") outPath = value();
        else throw std::invalid_argument("unknown option: " + a);
    }
    // Edits apply after --case, whatever the argument order.
    for (const auto& [key, v] : edits) {
        if (key == "--header") massCase.headerMass = 1000.0 * v;
        else if (key == "--aft-prop") massCase.aftMass = 1000.0 * v;
        else if (key == "--dry-mass") massCase.dryMass = 1000.0 * v;
        else if (key == "--dry-cg") massCase.dryCgHeight = v;
        else if (key == "--header-cg") massCase.headerCgHeight = v;
        else massCase.aftCgHeight = v;
    }
    if (!(massCase.dryMass > 0.0 && massCase.headerMass >= 0.0 && massCase.aftMass >= 0.0)) {
        throw std::invalid_argument("bad mass case");
    }
    if (!(baseFirst >= 0.0)) throw std::invalid_argument("--base-first-scale must not be negative");
    if (!(speed >= 0.0)) throw std::invalid_argument("--speed must not be negative");
    if (terminal && rates.norm() > 0.0) throw std::invalid_argument("--terminal needs zero rates");

    const sim::env::StandardAtmosphere1976 atmosphere;
    const auto air = atmosphere.at(altitude);
    const double density = densityOverride >= 0.0 ? densityOverride : air.density;
    if (terminal && !(density > 0.0)) throw std::invalid_argument("--terminal needs a positive density");
    const double cg = cgOverride >= 0.0 ? cgOverride : massCase.cgHeight();
    const Inertia inertia = inertiaOf(massCase);
    const aero::AeroDispersions dispersions =
        dispersed ? aero::drawDispersions(sim::deriveSeed(seed, "aero")) : aero::AeroDispersions{};
    const Aero model(dispersions, baseFirst);

    std::FILE* file = stdout;
    if (!outPath.empty()) {
#ifdef _MSC_VER
        if (fopen_s(&file, outPath.c_str(), "w") != 0) file = nullptr;
#else
        file = std::fopen(outPath.c_str(), "w");
#endif
        if (file == nullptr) throw std::runtime_error("cannot open " + outPath);
    }
    std::fprintf(file,
                 "alpha_deg,roll_deg,fwd_l_deg,fwd_r_deg,aft_l_deg,aft_r_deg,cg_m,mass_kg,speed_mps,density_kgpm3,"
                 "mach,q_pa,fx_n,fy_n,fz_n,mx_nm,my_nm,mz_nm,hinge_fwd_l_nm,hinge_fwd_r_nm,hinge_aft_l_nm,"
                 "hinge_aft_r_nm,accel_x_degps2,accel_y_degps2,accel_z_degps2,outside_validity\n");

    // A flap without its own range follows its pair: one index per axis of the grid.
    const auto axisSize = [](const std::vector<double>& v) { return v.empty() ? std::size_t{1} : v.size(); };
    for (double alpha : alphas) {
        for (double roll : rolls) {
            for (double f : fwd) {
                for (double r : aft) {
                    for (std::size_t i0 = 0; i0 < axisSize(single[0]); ++i0) {
                        for (std::size_t i1 = 0; i1 < axisSize(single[1]); ++i1) {
                            for (std::size_t i2 = 0; i2 < axisSize(single[2]); ++i2) {
                                for (std::size_t i3 = 0; i3 < axisSize(single[3]); ++i3) {
                                    const std::size_t index[4] = {i0, i1, i2, i3};
                                    double deg[4] = {f, f, r, r};
                                    Flaps flaps = {};
                                    for (std::size_t k = 0; k < 4; ++k) {
                                        if (!single[k].empty()) deg[k] = single[k][index[k]];
                                        flaps[k] = deg[k] * kDeg;
                                    }
                                    double v = speed;
                                    if (terminal) {
                                        const Load l = loadsPerQ(model, cg, alpha * kDeg, roll * kDeg, flaps);
                                        v = terminalSpeed(l, massCase.mass(), density);
                                    }
                                    aero::AeroInput in =
                                        flowInput(v, alpha * kDeg, roll * kDeg, cg, density, flaps, rates);
                                    in.speedOfSound = air.speedOfSound;
                                    aero::AeroOutput o;
                                    model.evaluate(in, o);
                                    std::fprintf(
                                        file,
                                        "%g,%g,%g,%g,%g,%g,%.4f,%.0f,%.3f,%.5f,%.4f,%.2f,%.1f,%.1f,%.1f,%.1f,%.1f,"
                                        "%.1f,%.1f,%.1f,%.1f,%.1f,%.5f,%.5f,%.5f,%d\n",
                                        alpha, roll, deg[0], deg[1], deg[2], deg[3], cg, massCase.mass(), v, density,
                                        o.mach, o.dynamicPressure, o.force.x(), o.force.y(), o.force.z(), o.moment.x(),
                                        o.moment.y(), o.moment.z(), o.hingeMoment[0], o.hingeMoment[1],
                                        o.hingeMoment[2], o.hingeMoment[3], o.moment.x() / inertia.transverse / kDeg,
                                        o.moment.y() / inertia.transverse / kDeg, o.moment.z() / inertia.axial / kDeg,
                                        o.outsideValidity ? 1 : 0);
                                }
                            }
                        }
                    }
                }
            }
        }
    }
    const bool failed = std::ferror(file) != 0;
    if (file != stdout && std::fclose(file) != 0) throw std::runtime_error("error writing " + outPath);
    if (failed) throw std::runtime_error("error writing the CSV");
    return 0;
}

int study(const std::vector<std::string>& args) {
    StudyOptions options;
    for (std::size_t i = 0; i < args.size(); ++i) {
        const std::string& a = args[i];
        if (i + 1 >= args.size()) throw std::invalid_argument("missing value for " + a);
        const std::string& v = args[++i];
        if (a == "--draws") options.draws = static_cast<int>(number(v));
        else if (a == "--case") options.caseName = v;
        else if (a == "--min-fold") options.minFoldDeg = number(v);
        else if (a == "--max-fold") options.maxFoldDeg = number(v);
        else if (a == "--mean-fold") options.meanFoldDeg = number(v);
        else throw std::invalid_argument("unknown option: " + a);
    }
    if (options.draws < 1 || options.draws > 1000000) throw std::invalid_argument("--draws out of range");
    if (!(options.minFoldDeg >= 0 && options.maxFoldDeg <= 85 && options.minFoldDeg < options.meanFoldDeg &&
          options.meanFoldDeg < options.maxFoldDeg)) {
        throw std::invalid_argument("need 0 <= min fold < mean fold < max fold <= 85");
    }
    if (options.minFoldDeg != std::floor(options.minFoldDeg) || options.maxFoldDeg != std::floor(options.maxFoldDeg)) {
        throw std::invalid_argument("fold limits must be whole degrees");
    }
    runStudy(options);
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    try {
        const std::string command = argc > 1 ? argv[1] : "";
        const std::vector<std::string> args(argv + (argc > 1 ? 2 : 1), argv + argc);
        if (command == "sweep") return sweep(args);
        if (command == "study") return study(args);
        if (command == "cases") {
            std::printf("name,header_t,aft_t,mass_t,cg_m,inertia_transverse_kgm2,inertia_axial_kgm2\n");
            for (const MassCase& c : studyCases()) {
                const Inertia i = inertiaOf(c);
                std::printf("%s,%.1f,%.1f,%.1f,%.3f,%.0f,%.0f\n", c.name.c_str(), c.headerMass / 1000, c.aftMass / 1000,
                            c.mass() / 1000, c.cgHeight(), i.transverse, i.axial);
            }
            return 0;
        }
        std::fputs(kUsage, command == "--help" || command == "-h" ? stdout : stderr);
        return command == "--help" || command == "-h" ? 0 : 2;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "aero_sweep: %s\n", error.what());
        return 2;
    }
}
