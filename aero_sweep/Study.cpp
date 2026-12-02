#include "Study.hpp"

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <string>
#include <vector>

#include "Analysis.hpp"
#include "sim/core/Random.hpp"
#include "sim/env/Atmosphere.hpp"

// Every number printed here rests on estimated geometry, coefficients and mass properties.
namespace aero_sweep {

namespace {

constexpr double kSeaDensity = 1.225;  // [kg/m^3]

struct Context {
    StudyOptions opt;
    MassCase mc;
    double lo = 0.0;    // [rad]
    double hi = 0.0;    // [rad]
    double mean = 0.0;  // [rad]
    std::vector<aero::AeroDispersions> draws;
    std::vector<aero::AeroDispersions> corners;
};

void heading(const char* text) { std::printf("\n## %s\n\n", text); }

// Draws as the simulation makes them: drawDispersions(deriveSeed(masterSeed, "aero")).
std::vector<aero::AeroDispersions> makeDraws(int count) {
    std::vector<aero::AeroDispersions> list;
    list.reserve(static_cast<std::size_t>(count));
    for (int s = 1; s <= count; ++s) {
        list.push_back(aero::drawDispersions(sim::deriveSeed(static_cast<uint64_t>(s), "aero")));
    }
    return list;
}

// All 128 combinations of the range ends of the parameters that act in pitch (plan section 4).
std::vector<aero::AeroDispersions> makeCorners() {
    const aero::AeroParams nominal;
    std::vector<aero::AeroDispersions> list;
    for (int bits = 0; bits < 128; ++bits) {
        const auto pick = [bits](int bit, double low, double high) { return (bits >> bit) & 1 ? high : low; };
        aero::AeroDispersions d;
        d.bodyCrossflow = pick(0, 0.4, 1.0) / nominal.bodyCrossflowCd;
        const double normal = pick(1, 0.9, 1.6) / nominal.flapNormalCd;
        d.flapNormal = {normal, normal, normal, normal};
        const double slopeFwd = pick(2, 0.5, 1.5);
        const double slopeAft = pick(3, 0.5, 1.5);
        d.flapSlope = {slopeFwd, slopeFwd, slopeAft, slopeAft};
        const double kappaFwd = pick(4, 0.7, 1.5);
        const double kappaAft = pick(5, 0.7, 1.5);
        d.interference = {kappaFwd, kappaFwd, kappaAft, kappaAft};
        d.bodyLoadHeightShift = pick(6, -1.5, 1.5);
        list.push_back(d);
    }
    return list;
}

double percentile(std::vector<double> values, double fraction) {
    std::sort(values.begin(), values.end());
    const double index = fraction * static_cast<double>(values.size() - 1);
    return values[static_cast<std::size_t>(std::lround(index))];
}

// Angular acceleration [deg/s^2] of a moment per q at dynamic pressure q.
double accel(double momentPerQ, double q, double inertia) { return momentPerQ * q / inertia / kDeg; }

// Terminal dynamic pressure [Pa]: weight over |F|/q. It does not depend on altitude.
double terminalQ(const Load& load, double mass) { return mass * kGravity / load.force.norm(); }

// Trimmed belly-flop flap setting at alpha 90 for a dispersion set. Falls back to the nearest end.
struct BellyTrim {
    bool ok = false;
    Flaps flaps = {};
    Load load;
    double q = 0.0;  // [Pa]
};
BellyTrim bellyTrim(const Aero& model, const MassCase& mc, double mean, double lo, double hi) {
    BellyTrim t;
    const Trim trim = solveTrim(model, mc.cgHeight(), 90.0 * kDeg, mean, lo, hi);
    if (!trim.ok) return t;
    t.ok = true;
    t.flaps = pairFlaps(trim.fwd, trim.aft);
    t.load = loadsPerQ(model, mc.cgHeight(), 90.0 * kDeg, 0.0, t.flaps);
    t.q = terminalQ(t.load, mc.mass());
    return t;
}

void sectionMass(const Context&) {
    heading("1. Mass cases (all estimates: dry 150 t at 22 m, header at 45 m, aft at 10 m)");
    std::printf("| Case | Header t | Aft t | Mass t | CG m | I transverse 1e6 kg m2 | I axial 1e6 | I transverse if one column |\n");
    std::printf("|---|---:|---:|---:|---:|---:|---:|---:|\n");
    for (const MassCase& c : studyCases()) {
        const Inertia i = inertiaOf(c);
        const Inertia s = singleColumnInertia(c);
        std::printf("| %s | %.0f | %.0f | %.0f | %.2f | %.1f | %.2f | %.1f |\n", c.name.c_str(), c.headerMass / 1000,
                    c.aftMass / 1000, c.mass() / 1000, c.cgHeight(), i.transverse / 1e6, i.axial / 1e6,
                    s.transverse / 1e6);
    }
}

void sectionRanges(const Context& ctx) {
    heading("2. Pitch trim window (center of pressure range) at alpha 90, nominal");
    const double ranges[][2] = {{0, 85}, {10, 80}, {20, 75}, {25, 75}, {25, 80}, {30, 70}, {35, 70}};
    std::printf("| Fold range deg | Lowest cp m | Highest cp m | Width m |\n|---|---:|---:|---:|\n");
    for (const auto& r : ranges) {
        const PitchWindow w = pitchWindow({}, 0.0, 24.0, 90 * kDeg, r[0] * kDeg, r[1] * kDeg);
        std::printf("| %.0f to %.0f | %.2f | %.2f | %.2f |\n", r[0], r[1], w.cpLow, w.cpHigh, w.cpHigh - w.cpLow);
    }

    heading("2b. Flap effectiveness versus fold angle (alpha 90): where each load peaks");
    const double cg = ctx.mc.cgHeight();
    const auto peaks = [&](const aero::AeroDispersions& d, double out[6]) {
        const FlapTables t = makeTables(d, 0.0, cg, 90 * kDeg, 0.0, 0, 85);
        const int flapIndex[2] = {0, 2};
        for (int p = 0; p < 2; ++p) {
            int drag = 0, side = 0, hinge = 0;
            for (int deg = 0; deg <= 85; ++deg) {
                if (std::abs(t.at(flapIndex[p], deg).force.x()) > std::abs(t.at(flapIndex[p], drag).force.x())) drag = deg;
                if (std::abs(t.at(flapIndex[p], deg).force.y()) > std::abs(t.at(flapIndex[p], side).force.y())) side = deg;
                if (std::abs(t.at(flapIndex[p], deg).hinge) > std::abs(t.at(flapIndex[p], hinge).hinge)) hinge = deg;
            }
            out[3 * p] = drag;
            out[3 * p + 1] = side;
            out[3 * p + 2] = hinge;
        }
    };
    double nominal[6];
    peaks({}, nominal);
    std::vector<double> all[6];
    for (const auto& d : ctx.draws) {
        double v[6];
        peaks(d, v);
        for (int k = 0; k < 6; ++k) all[k].push_back(v[k]);
    }
    const char* names[6] = {"fwd drag (pitch moment)", "fwd side force (heading)", "fwd hinge moment",
                            "aft drag (pitch moment)", "aft side force (heading)", "aft hinge moment"};
    std::printf("| Load | Peak fold nominal deg | Draws min | median | 99th pct | max |\n|---|---:|---:|---:|---:|---:|\n");
    for (int k = 0; k < 6; ++k) {
        std::printf("| %s | %.0f | %.0f | %.0f | %.0f | %.0f |\n", names[k], nominal[k], percentile(all[k], 0.0),
                    percentile(all[k], 0.5), percentile(all[k], 0.99), percentile(all[k], 1.0));
    }
    std::printf("\nPer flap, nominal, CG %.2f m: loads per unit q versus fold.\n\n", cg);
    std::printf("| Fold deg | aft Fx/q m2 | aft Fy/q m2 | aft My/q m3 | aft Mx/q m3 | fwd Fx/q | fwd My/q | fwd Mx/q | aft H/q m3 | fwd H/q |\n");
    std::printf("|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n");
    const FlapTables t = makeTables({}, 0.0, cg, 90 * kDeg, 0.0, 0, 85);
    for (int deg = 0; deg <= 85; deg += 5) {
        std::printf("| %d | %.1f | %.1f | %.0f | %.0f | %.1f | %.0f | %.0f | %.1f | %.1f |\n", deg, t.at(2, deg).force.x(),
                    t.at(2, deg).force.y(), t.at(2, deg).moment.y(), t.at(2, deg).moment.x(), t.at(0, deg).force.x(),
                    t.at(0, deg).moment.y(), t.at(0, deg).moment.x(), t.at(2, deg).hinge, t.at(0, deg).hinge);
    }
}

void sectionPitchCases(const Context& ctx) {
    heading("3. Pitch trim and margin per mass case, nominal, alpha 90, usable range");
    std::printf("| Case | CG m | Margin nose-down m | Margin nose-up m | Nose-down deg/s2 | Nose-up deg/s2 | Trim fwd/aft deg | V terminal SL m/s |\n");
    std::printf("|---|---:|---:|---:|---:|---:|---|---:|\n");
    const Aero model;
    for (const MassCase& c : studyCases()) {
        const PitchWindow w = pitchWindow({}, 0.0, c.cgHeight(), 90 * kDeg, ctx.lo, ctx.hi);
        const BellyTrim t = bellyTrim(model, c, ctx.mean, ctx.lo, ctx.hi);
        // Moment authority at the terminal q of the trimmed (or mean) setting.
        const Load ref = t.ok ? t.load : loadsPerQ(model, c.cgHeight(), 90 * kDeg, 0.0, pairFlaps(ctx.mean, ctx.mean));
        const double q = terminalQ(ref, c.mass());
        const double iy = inertiaOf(c).transverse;
        char trimText[64] = "none at this mean";
        if (t.ok) std::snprintf(trimText, sizeof trimText, "%.1f / %.1f", t.flaps[0] / kDeg, t.flaps[2] / kDeg);
        std::printf("| %s | %.2f | %.2f | %.2f | %.2f | %.2f | %s | %.1f |\n", c.name.c_str(), c.cgHeight(), w.noseDownCg,
                    w.noseUpCg, accel(w.noseDown, q, iy), accel(w.noseUp, q, iy), trimText,
                    terminalSpeed(ref, c.mass(), kSeaDensity));
    }
}

struct Fractions {
    double trims = 0.0;
    double half = 0.0;     // at least 0.5 m of CG margin both ways
    double shortDown = 0.0;  // fraction that cannot hold the nose down (CG below cp_low)
    double shortUp = 0.0;
    std::vector<double> margin;  // min of the two CG margins [m]
};
Fractions fractions(const std::vector<aero::AeroDispersions>& set, double cg, double lo, double hi, double baseFirst = 0.0,
                    double alpha = 90 * kDeg) {
    Fractions f;
    for (const auto& d : set) {
        const PitchWindow w = pitchWindow(d, baseFirst, cg, alpha, lo, hi);
        const double m = std::min(w.noseDownCg, w.noseUpCg);
        f.margin.push_back(m);
        if (w.trims()) f.trims += 1.0;
        if (m >= 0.5) f.half += 1.0;
        if (w.noseDownCg <= 0.0) f.shortDown += 1.0;
        if (w.noseUpCg <= 0.0) f.shortUp += 1.0;
    }
    const double n = static_cast<double>(set.size());
    f.trims /= n;
    f.half /= n;
    f.shortDown /= n;
    f.shortUp /= n;
    return f;
}

void sectionDispersions(const Context& ctx) {
    heading("4. Pitch trim over dispersions, per mass case (usable range)");
    std::printf("%zu random draws and %zu corners. Percentages are the share that trims.\n\n", ctx.draws.size(),
                ctx.corners.size());
    std::printf("| Case | CG m | Draws trim %% | Draws margin >= 0.5 m %% | Cannot hold nose down %% | Cannot hold nose up %% | Margin 5th pct m | median m | Corners trim %% | Worst corner margin m |\n");
    std::printf("|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n");
    for (const MassCase& c : studyCases()) {
        const Fractions f = fractions(ctx.draws, c.cgHeight(), ctx.lo, ctx.hi);
        const Fractions k = fractions(ctx.corners, c.cgHeight(), ctx.lo, ctx.hi);
        std::printf("| %s | %.2f | %.1f | %.1f | %.1f | %.1f | %.2f | %.2f | %.1f | %.2f |\n", c.name.c_str(), c.cgHeight(),
                    100 * f.trims, 100 * f.half, 100 * f.shortDown, 100 * f.shortUp, percentile(f.margin, 0.05),
                    percentile(f.margin, 0.5), 100 * k.trims, percentile(k.margin, 0.0));
    }

    heading("4b. CG scan: share of random draws with pitch trim");
    const double ranges[][2] = {{0, 85}, {20, 75}, {25, 75}, {25, 80}, {30, 75}};
    std::printf("| CG m |");
    for (const auto& r : ranges) std::printf(" %.0f-%.0f trim / 0.5 m %% |", r[0], r[1]);
    std::printf("\n|---:|---|---|---|---|---|\n");
    for (double cg = 21.0; cg <= 26.01; cg += 0.5) {
        std::printf("| %.1f |", cg);
        for (const auto& r : ranges) {
            const Fractions f = fractions(ctx.draws, cg, r[0] * kDeg, r[1] * kDeg);
            std::printf(" %.0f / %.0f |", 100 * f.trims, 100 * f.half);
        }
        std::printf("\n");
    }

    heading("4c. One dispersion at a time (CG of the study case, usable range)");
    const double cg = ctx.mc.cgHeight();
    const aero::AeroParams nom;
    struct Single {
        const char* name;
        aero::AeroDispersions d;
    };
    std::vector<Single> singles = {{"nominal", {}}};
    const auto add = [&](const char* name, auto&& edit) {
        aero::AeroDispersions d;
        edit(d);
        singles.push_back({name, d});
    };
    add("body Cdn 0.4", [&](auto& d) { d.bodyCrossflow = 0.4 / nom.bodyCrossflowCd; });
    add("body Cdn 1.0", [&](auto& d) { d.bodyCrossflow = 1.0 / nom.bodyCrossflowCd; });
    add("flap C_Np 0.9", [&](auto& d) { d.flapNormal.fill(0.9 / nom.flapNormalCd); });
    add("flap C_Np 1.6", [&](auto& d) { d.flapNormal.fill(1.6 / nom.flapNormalCd); });
    add("K_p fwd 0.5", [](auto& d) { d.flapSlope[0] = d.flapSlope[1] = 0.5; });
    add("K_p fwd 1.5", [](auto& d) { d.flapSlope[0] = d.flapSlope[1] = 1.5; });
    add("K_p aft 0.5", [](auto& d) { d.flapSlope[2] = d.flapSlope[3] = 0.5; });
    add("K_p aft 1.5", [](auto& d) { d.flapSlope[2] = d.flapSlope[3] = 1.5; });
    add("kappa fwd 0.7", [](auto& d) { d.interference[0] = d.interference[1] = 0.7; });
    add("kappa fwd 1.5", [](auto& d) { d.interference[0] = d.interference[1] = 1.5; });
    add("kappa aft 0.7", [](auto& d) { d.interference[2] = d.interference[3] = 0.7; });
    add("kappa aft 1.5", [](auto& d) { d.interference[2] = d.interference[3] = 1.5; });
    add("body load shift -1.5 m", [](auto& d) { d.bodyLoadHeightShift = -1.5; });
    add("body load shift +1.5 m", [](auto& d) { d.bodyLoadHeightShift = 1.5; });
    std::printf("| Dispersion | cp low m | cp high m | Margin down m | Margin up m |\n|---|---:|---:|---:|---:|\n");
    for (const Single& s : singles) {
        const PitchWindow w = pitchWindow(s.d, false, cg, 90 * kDeg, ctx.lo, ctx.hi);
        std::printf("| %s | %.2f | %.2f | %.2f | %.2f |\n", s.name, w.cpLow, w.cpHigh, w.noseDownCg, w.noseUpCg);
    }
    std::vector<double> lows, highs, mids, widths;
    for (const auto& d : ctx.draws) {
        const PitchWindow w = pitchWindow(d, 0.0, cg, 90 * kDeg, ctx.lo, ctx.hi);
        lows.push_back(w.cpLow);
        highs.push_back(w.cpHigh);
        mids.push_back(0.5 * (w.cpLow + w.cpHigh));
        widths.push_back(w.cpHigh - w.cpLow);
    }
    std::printf("\nOver the draws: cp low %.2f to %.2f (median %.2f), cp high %.2f to %.2f (median %.2f), window middle %.2f to %.2f (5th %.2f, 95th %.2f), width %.2f to %.2f.\n",
                percentile(lows, 0), percentile(lows, 1), percentile(lows, 0.5), percentile(highs, 0),
                percentile(highs, 1), percentile(highs, 0.5), percentile(mids, 0), percentile(mids, 1),
                percentile(mids, 0.05), percentile(mids, 0.95), percentile(widths, 0), percentile(widths, 1));
    std::printf("A single CG with trim in every draw needs max(cp low) < CG < min(cp high): %.2f < CG < %.2f.\n",
                percentile(lows, 1), percentile(highs, 0));

    heading("4d. Mass property uncertainty (study case), share of draws that trim");
    struct Shift {
        const char* name;
        MassCase c;
    };
    std::vector<Shift> shifts = {{"baseline", ctx.mc}};
    const auto vary = [&](const char* name, auto&& edit) {
        MassCase c = ctx.mc;
        edit(c);
        shifts.push_back({name, c});
    };
    vary("dry CG 21 m", [](auto& c) { c.dryCgHeight = 21.0; });
    vary("dry CG 23 m", [](auto& c) { c.dryCgHeight = 23.0; });
    vary("dry CG 20 m", [](auto& c) { c.dryCgHeight = 20.0; });
    vary("dry CG 24 m", [](auto& c) { c.dryCgHeight = 24.0; });
    vary("dry mass 130 t", [](auto& c) { c.dryMass = 130000.0; });
    vary("dry mass 170 t", [](auto& c) { c.dryMass = 170000.0; });
    vary("header tank at 42 m", [](auto& c) { c.headerCgHeight = 42.0; });
    vary("header tank at 48 m", [](auto& c) { c.headerCgHeight = 48.0; });
    vary("+5 t residual in aft tanks", [](auto& c) { c.aftMass += 5000.0; });
    vary("+15 t residual in aft tanks", [](auto& c) { c.aftMass += 15000.0; });
    vary("header empty (burn from header)", [](auto& c) { c.headerMass = 0.0; });
    vary("header 15 t left", [](auto& c) { c.headerMass = 15000.0; });
    std::printf("| Variation | CG m | Nominal margin down / up m | Draws trim %% | 0.5 m %% |\n|---|---:|---|---:|---:|\n");
    for (const Shift& s : shifts) {
        const PitchWindow w = pitchWindow({}, 0.0, s.c.cgHeight(), 90 * kDeg, ctx.lo, ctx.hi);
        const Fractions f = fractions(ctx.draws, s.c.cgHeight(), ctx.lo, ctx.hi);
        std::printf("| %s | %.2f | %.2f / %.2f | %.0f | %.0f |\n", s.name, s.c.cgHeight(), w.noseDownCg, w.noseUpCg,
                    100 * f.trims, 100 * f.half);
    }
}

void sectionAlpha(const Context& ctx) {
    heading("5. Pitch capability versus angle of attack, roll 0 (study case, usable range, nominal)");
    const double cg = ctx.mc.cgHeight();
    const double iy = inertiaOf(ctx.mc).transverse;
    const Aero model;
    const BellyTrim belly = bellyTrim(model, ctx.mc, ctx.mean, ctx.lo, ctx.hi);
    std::printf("Moments shown as angular acceleration at the belly terminal q of %.2f kPa. + is nose toward the flow (toward alpha 0). 'Authority' is the range reachable with the flaps; trim exists when it brackets zero.\n\n",
                belly.q / 1000);
    std::printf("| Alpha deg | Model: min | max | cp window m | With base-first term: min | max | cp window m | Draws trim %% (model) | Draws trim %% (with term) |\n");
    std::printf("|---:|---:|---:|---|---:|---:|---|---:|---:|\n");
    for (int a = 30; a <= 180; a += 10) {
        std::printf("| %d |", a);
        for (int term = 0; term < 2; ++term) {
            const PitchWindow w = pitchWindow({}, term == 1, cg, a * kDeg, ctx.lo, ctx.hi);
            std::printf(" %.2f | %.2f |", -accel(w.noseUp, belly.q, iy), accel(w.noseDown, belly.q, iy));
            if (a < 180) {
                std::printf(" %.1f to %.1f |", w.cpLow, w.cpHigh);
            } else {
                std::printf(" none (no crossflow) |");
            }
        }
        std::printf(" %.0f | %.0f |\n", 100 * fractions(ctx.draws, cg, ctx.lo, ctx.hi, 0.0, a * kDeg).trims,
                    100 * fractions(ctx.draws, cg, ctx.lo, ctx.hi, 1.0, a * kDeg).trims);
    }
}

std::string modeText(const std::complex<double>& v) {
    char text[128];
    if (std::abs(v) < 1e-3) return "0 (neutral to first order)";
    if (std::abs(v.imag()) > 1e-6) {
        const double period = 2.0 * 3.14159265358979 / std::abs(v.imag());
        const double zeta = -v.real() / std::abs(v);
        std::snprintf(text, sizeof text, "%+.4f %+.4fi (period %.1f s, zeta %.3f)", v.real(), v.imag(), period, zeta);
    } else if (v.real() > 1e-6) {
        std::snprintf(text, sizeof text, "%+.4f (diverges, doubles in %.1f s)", v.real(), std::log(2.0) / v.real());
    } else if (v.real() < -1e-6) {
        std::snprintf(text, sizeof text, "%+.4f (decays, tau %.1f s)", v.real(), -1.0 / v.real());
    } else {
        std::snprintf(text, sizeof text, "0 (neutral)");
    }
    return text;
}

void printModes(const Modes& m) {
    for (const auto& v : m.longitudinal) {
        if (v.imag() >= -1e-9) std::printf("| longitudinal | %s |\n", modeText(v).c_str());
    }
    for (const auto& v : m.lateral) {
        if (v.imag() >= -1e-9) std::printf("| lateral | %s |\n", modeText(v).c_str());
    }
}

double maxReal(const std::vector<std::complex<double>>& list) {
    double m = -1e9;
    for (const auto& v : list) m = std::max(m, v.real());
    return m;
}

void sectionStability(const Context& ctx) {
    heading("6. Static stability at the belly trim (study case, flaps fixed)");
    const double cg = ctx.mc.cgHeight();
    const Inertia in = inertiaOf(ctx.mc);
    std::printf("Angular acceleration [deg/s2] at terminal q after a 5 deg attitude error. Pitch is read on each side of 90 deg separately because the crossflow moment is stationary there (the slope at exactly 90 deg is near zero). Pitch restores if M_y < 0 at alpha 85 and M_y > 0 at alpha 95. Roll restores if M_z > 0 at aero roll +5. Rotation about the velocity (heading) has no static moment at all.\n\n");
    std::printf("| Mean fold | Trim fwd/aft | My at 85 | My at 95 | My at 95 with term | Mz at roll 5 | Mx at roll 5 | Draws trimmable | Restores at 85 %% | at 95 %% | at 95 with term %% | Roll restores %% |\n");
    std::printf("|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n");
    const auto values = [&](const aero::AeroDispersions& d, const Flaps& f, double q, double out[5]) {
        const Aero model(d);
        const Aero withTerm(d, 1.0);
        out[0] = accel(loadsPerQ(model, cg, 85 * kDeg, 0.0, f).moment.y(), q, in.transverse);
        out[1] = accel(loadsPerQ(model, cg, 95 * kDeg, 0.0, f).moment.y(), q, in.transverse);
        out[2] = accel(loadsPerQ(withTerm, cg, 95 * kDeg, 0.0, f).moment.y(), q, in.transverse);
        const Load rolled = loadsPerQ(model, cg, 90 * kDeg, 5 * kDeg, f);
        out[3] = accel(rolled.moment.z(), q, in.axial);
        out[4] = accel(rolled.moment.x(), q, in.transverse);
    };
    for (double mean : {40.0, 45.0, 50.0, 55.0, 58.0, 60.0, 65.0}) {
        const BellyTrim t = bellyTrim(Aero(), ctx.mc, mean * kDeg, ctx.lo, ctx.hi);
        if (!t.ok) continue;
        double v[5];
        values({}, t.flaps, t.q, v);
        int low = 0, high = 0, highTerm = 0, roll = 0, count = 0;
        for (const auto& d : ctx.draws) {
            const BellyTrim dt = bellyTrim(Aero(d), ctx.mc, mean * kDeg, ctx.lo, ctx.hi);
            if (!dt.ok) continue;
            ++count;
            double x[5];
            values(d, dt.flaps, dt.q, x);
            if (x[0] < 0) ++low;
            if (x[1] > 0) ++high;
            if (x[2] > 0) ++highTerm;
            if (x[3] > 0) ++roll;
        }
        const double n = std::max(1, count) / 100.0;
        std::printf("| %.0f | %.1f / %.1f | %+.2f | %+.3f | %+.2f | %+.2f | %+.2f | %d | %.1f | %.1f | %.1f | %.1f |\n", mean,
                    t.flaps[0] / kDeg, t.flaps[2] / kDeg, v[0], v[1], v[2], v[3], v[4], count, low / n, high / n,
                    highTerm / n, roll / n);
    }

    heading("6b. Pitch moment curve with fixed belly-trim flaps (angular acceleration deg/s2 at belly terminal q)");
    const BellyTrim t = bellyTrim(Aero(), ctx.mc, ctx.mean, ctx.lo, ctx.hi);
    std::printf("| Alpha deg | Model | With base-first term |\n|---:|---:|---:|\n");
    for (int a : {30, 45, 60, 70, 75, 80, 82, 85, 88, 90, 92, 95, 98, 100, 105, 110, 120, 135, 150, 165, 180}) {
        std::printf("| %d | %+.3f | %+.3f |\n", a,
                    accel(loadsPerQ(Aero(), cg, a * kDeg, 0.0, t.flaps).moment.y(), t.q, in.transverse),
                    accel(loadsPerQ(Aero({}, true), cg, a * kDeg, 0.0, t.flaps).moment.y(), t.q, in.transverse));
    }

    heading("6c. Linearized free-fall modes at the belly trim, flaps fixed (nominal)");
    struct Case {
        const char* name;
        double density;
        bool term;
    };
    for (const Case& c : {Case{"sea level", kSeaDensity, false}, Case{"10 km", 0.4135, false},
                          Case{"sea level, with base-first term", kSeaDensity, true}}) {
        const Aero model({}, c.term);
        const BellyTrim bt = bellyTrim(model, ctx.mc, ctx.mean, ctx.lo, ctx.hi);
        const Modes m = linearModes(model, ctx.mc, 90 * kDeg, bt.flaps, c.density);
        std::printf("\n%s: speed %.1f m/s, block coupling %.1e\n\n| Block | Eigenvalue 1/s |\n|---|---|\n", c.name, m.speed,
                    m.symmetryError);
        printModes(m);
    }

    heading("6d. Rate damping from the strips and flaps at the belly trim (nominal)");
    std::printf("| Density | Axis | Damping moment per rate, N m s | Time constant I/D s |\n|---|---|---:|---:|\n");
    for (double rho : {kSeaDensity, 0.4135}) {
        const double speed = terminalSpeed(t.load, ctx.mc.mass(), rho);
        const char* names[3] = {"heading (x)", "pitch (y)", "roll (z)"};
        for (int axis = 0; axis < 3; ++axis) {
            Eigen::Vector3d w = Eigen::Vector3d::Zero();
            w[axis] = 1e-4;
            aero::AeroOutput p, n;
            const Aero model;
            model.evaluate(flowInput(speed, 90 * kDeg, 0, cg, rho, t.flaps, w), p);
            model.evaluate(flowInput(speed, 90 * kDeg, 0, cg, rho, t.flaps, -w), n);
            const double d = -(p.moment[axis] - n.moment[axis]) / 2e-4;
            std::printf("| %.3f | %s | %.3g | %.1f |\n", rho, names[axis], d, in.diagonal()[axis] / d);
        }
    }

    heading("6e. Linear modes over the draws (study case, sea level, draws that trim)");
    std::printf("| Mean fold | Base-first term | Draws used | All longitudinal modes decay %% | All lateral modes decay %% | Worst longitudinal growth 1/s | Worst lateral growth 1/s | 95th pct lateral growth |\n");
    std::printf("|---:|---|---:|---:|---:|---:|---:|---:|\n");
    for (double mean : {45.0, 58.0}) {
        for (int term = 0; term < 2; ++term) {
            int count = 0, lonOk = 0, latOk = 0;
            std::vector<double> lon, lat;
            for (const auto& d : ctx.draws) {
                const Aero m(d, term == 1);
                const BellyTrim bt = bellyTrim(m, ctx.mc, mean * kDeg, ctx.lo, ctx.hi);
                if (!bt.ok) continue;
                const Modes modes = linearModes(m, ctx.mc, 90 * kDeg, bt.flaps, kSeaDensity);
                ++count;
                lon.push_back(maxReal(modes.longitudinal));
                lat.push_back(maxReal(modes.lateral));
                if (lon.back() < 1e-6) ++lonOk;
                if (lat.back() < 1e-6) ++latOk;
            }
            if (count == 0) continue;
            std::printf("| %.0f | %s | %d | %.0f | %.0f | %.3f | %.3f | %.3f |\n", mean, term ? "on" : "off", count,
                        100.0 * lonOk / count, 100.0 * latOk / count, percentile(lon, 1.0), percentile(lat, 1.0),
                        percentile(lat, 0.95));
        }
    }
}

// Held-axis tolerance of the envelope search: 0.15 deg/s^2 in pitch and heading, 0.3 in roll.
Eigen::Vector3d tolerance(const Inertia& in, double q) {
    return {0.15 * kDeg * in.transverse / q, 0.15 * kDeg * in.transverse / q, 0.3 * kDeg * in.axial / q};
}

void sectionAuthority(const Context& ctx) {
    heading("7. Control authority per flap combination (study case, belly trim, 10 deg deflection, terminal q)");
    const double cg = ctx.mc.cgHeight();
    const Inertia in = inertiaOf(ctx.mc);
    const Aero model;
    const BellyTrim t = bellyTrim(model, ctx.mc, ctx.mean, ctx.lo, ctx.hi);
    std::printf("Trim fwd %.1f deg, aft %.1f deg, q %.2f kPa. A positive entry of the pattern folds that flap.\n\n",
                t.flaps[0] / kDeg, t.flaps[2] / kDeg, t.q / 1000);
    struct Combo {
        const char* name;
        std::array<double, 4> pattern;  // fwd L, fwd R, aft L, aft R
    };
    const Combo combos[] = {{"fwd L alone", {1, 0, 0, 0}},
                            {"aft L alone", {0, 0, 1, 0}},
                            {"fwd pair", {1, 1, 0, 0}},
                            {"aft pair", {0, 0, 1, 1}},
                            {"pitch: fwd +, aft -", {1, 1, -1, -1}},
                            {"roll: L -, R +", {-1, 1, -1, 1}},
                            {"fwd roll: fwd L -, fwd R +", {-1, 1, 0, 0}},
                            {"aft roll: aft L -, aft R +", {0, 0, -1, 1}},
                            {"diagonal: fwdL aftR -, fwdR aftL +", {-1, 1, 1, -1}}};
    std::printf("| Combination | +10 deg: heading x | pitch y | roll z (deg/s2) | -10 deg: x | y | z | Side force at +10, m/s2 |\n");
    std::printf("|---|---:|---:|---:|---:|---:|---:|---:|\n");
    for (const Combo& c : combos) {
        std::printf("| %s |", c.name);
        double side = 0.0;
        for (double sign : {1.0, -1.0}) {
            Flaps f = t.flaps;
            for (int i = 0; i < 4; ++i) f[static_cast<std::size_t>(i)] += sign * 10 * kDeg * c.pattern[static_cast<std::size_t>(i)];
            const Load l = loadsPerQ(model, cg, 90 * kDeg, 0.0, f);
            const Eigen::Vector3d dm = l.moment - t.load.moment;
            for (int axis = 0; axis < 3; ++axis) std::printf(" %+.2f |", accel(dm[axis], t.q, in.diagonal()[axis]));
            if (sign > 0) side = l.force.y() * t.q / ctx.mc.mass();
        }
        std::printf(" %+.2f |\n", side);
    }

    heading("7b. Pure single-axis authority with the other two axes nulled, all four flaps free in the usable range");
    std::printf("Held axes within 0.15 deg/s2 (pitch, heading) and 0.3 deg/s2 (roll). Nominal and percentiles over the first 200 draws.\n\n");
    std::printf("| Axis | + deg/s2 | flaps (fL fR aL aR) | - deg/s2 | flaps | Draws smaller side: 5th pct | median | Draws with both signs %% |\n");
    std::printf("|---|---:|---|---:|---|---:|---:|---:|\n");
    const char* names[3] = {"heading (x)", "pitch (y)", "roll (z)"};
    const int lo = static_cast<int>(std::lround(ctx.lo / kDeg));
    const int hi = static_cast<int>(std::lround(ctx.hi / kDeg));
    const std::size_t sample = std::min<std::size_t>(200, ctx.draws.size());
    for (int axis = 0; axis < 3; ++axis) {
        const FlapTables tables = makeTables({}, 0.0, cg, 90 * kDeg, 0.0, lo, hi);
        const EnvelopePair e = axisEnvelope(tables, axis, tolerance(in, t.q));
        std::vector<double> smaller;
        int both = 0;
        for (std::size_t k = 0; k < sample; ++k) {
            const FlapTables dt = makeTables(ctx.draws[k], 0.0, cg, 90 * kDeg, 0.0, lo, hi);
            // Terminal q of this draw at its trim, or at the mean fold if it cannot trim.
            const Aero m(ctx.draws[k]);
            const BellyTrim bt = bellyTrim(m, ctx.mc, ctx.mean, ctx.lo, ctx.hi);
            const double q = bt.ok ? bt.q
                                   : terminalQ(loadsPerQ(m, cg, 90 * kDeg, 0.0, pairFlaps(ctx.mean, ctx.mean)), ctx.mc.mass());
            const EnvelopePair de = axisEnvelope(dt, axis, tolerance(in, q));
            double value = 0.0;
            if (de.positive.feasible && de.negative.feasible && de.positive.moment > 0 && de.negative.moment < 0) {
                value = accel(std::min(de.positive.moment, -de.negative.moment), q, in.diagonal()[axis]);
                ++both;
            }
            smaller.push_back(value);
        }
        std::printf("| %s | %+.2f | %d %d %d %d | %+.2f | %d %d %d %d | %.2f | %.2f | %.0f |\n", names[axis],
                    accel(e.positive.moment, t.q, in.diagonal()[axis]), e.positive.deg[0], e.positive.deg[1],
                    e.positive.deg[2], e.positive.deg[3], accel(e.negative.moment, t.q, in.diagonal()[axis]),
                    e.negative.deg[0], e.negative.deg[1], e.negative.deg[2], e.negative.deg[3], percentile(smaller, 0.05),
                    percentile(smaller, 0.5), 100.0 * both / static_cast<double>(sample));
    }

    heading("8. Heading authority map: largest pure M_x (smaller of the two signs), pitch and roll nulled, nominal, deg/s2");
    const double ranges[][2] = {{0, 85}, {10, 80}, {20, 75}, {25, 70}, {35, 75}, {45, 80}, {0, 40}, {20, 45}};
    std::printf("| CG m |");
    for (const auto& r : ranges) std::printf(" %.0f-%.0f |", r[0], r[1]);
    std::printf("\n|---:|");
    for (std::size_t i = 0; i < std::size(ranges); ++i) std::printf("---:|");
    std::printf("\n");
    for (double c : {22.5, 23.0, 23.5, 24.0, 24.5, 25.0, 25.5}) {
        std::printf("| %.1f |", c);
        for (const auto& r : ranges) {
            const FlapTables tables = makeTables({}, 0.0, c, 90 * kDeg, 0.0, static_cast<int>(r[0]), static_cast<int>(r[1]));
            const EnvelopePair e = axisEnvelope(tables, 0, tolerance(in, t.q));
            if (e.positive.feasible && e.negative.feasible) {
                std::printf(" %.2f |", accel(std::min(e.positive.moment, -e.negative.moment), t.q, in.transverse));
            } else {
                std::printf(" no trim |");
            }
        }
        std::printf("\n");
    }

    heading("8b. Diagonal pair (+/-5 deg) about the pitch trim versus mean fold, and where its heading sensitivity changes sign");
    std::printf("Pattern: fwd L and aft R by -d, fwd R and aft L by +d. Sensitivities per degree of d.\n\n");
    std::printf("| Mean fold | Trim fwd | Trim aft | dMx/dd deg/s2 per deg | dMy/dd | dMz/dd | Mx at d=+5 | Draws with negative dMx/dd %% (of trimmable) |\n");
    std::printf("|---:|---:|---:|---:|---:|---:|---:|---:|\n");
    const auto diagonal = [&](const Aero& m, const Flaps& base, double d) {
        Flaps f = base;
        f[0] -= d;
        f[1] += d;
        f[2] += d;
        f[3] -= d;
        return loadsPerQ(m, cg, 90 * kDeg, 0.0, f).moment;
    };
    for (double mean = 25.0; mean <= 70.01; mean += 5.0) {
        const BellyTrim b = bellyTrim(model, ctx.mc, mean * kDeg, 0.0, 85 * kDeg);
        if (!b.ok) continue;
        const Eigen::Vector3d slope = (diagonal(model, b.flaps, kDeg) - diagonal(model, b.flaps, -kDeg)) / 2.0;
        int count = 0, negative = 0;
        for (const auto& d : ctx.draws) {
            const Aero m(d);
            const BellyTrim bt = bellyTrim(m, ctx.mc, mean * kDeg, 0.0, 85 * kDeg);
            if (!bt.ok) continue;
            ++count;
            if (diagonal(m, bt.flaps, kDeg).x() - diagonal(m, bt.flaps, -kDeg).x() < 0) ++negative;
        }
        std::printf("| %.0f | %.1f | %.1f | %+.4f | %+.4f | %+.4f | %+.2f | %.0f |\n", mean, b.flaps[0] / kDeg,
                    b.flaps[2] / kDeg, accel(slope.x(), b.q, in.transverse), accel(slope.y(), b.q, in.transverse),
                    accel(slope.z(), b.q, in.axial), accel(diagonal(model, b.flaps, 5 * kDeg).x(), b.q, in.transverse),
                    100.0 * negative / std::max(1, count));
    }
    const auto reversalMean = [&](const Aero& m) {
        double previous = 0.0;
        bool have = false;
        for (double mean = 5.0; mean <= 80.01; mean += 0.5) {
            const BellyTrim bt = bellyTrim(m, ctx.mc, mean * kDeg, 0.0, 85 * kDeg);
            if (!bt.ok) continue;
            const double s = diagonal(m, bt.flaps, kDeg).x() - diagonal(m, bt.flaps, -kDeg).x();
            if (have && s * previous < 0) return mean;
            previous = s;
            have = true;
        }
        return -1.0;
    };
    std::vector<double> reversals;
    int none = 0;
    for (const auto& d : ctx.draws) {
        const double r = reversalMean(Aero(d));
        if (r > 0) reversals.push_back(r);
        else ++none;
    }
    std::printf("\nSign change of dMx/dd: nominal at mean fold %.1f deg. Over draws: min %.1f, 5th %.1f, median %.1f, 95th %.1f, max %.1f deg (%d draws showed none).\n",
                reversalMean(model), percentile(reversals, 0), percentile(reversals, 0.05), percentile(reversals, 0.5),
                percentile(reversals, 0.95), percentile(reversals, 1), none);

    heading("8c. Pure heading authority versus angle of attack (usable range, nominal), deg/s2 at belly terminal q");
    std::printf("| Alpha | +Mx | -Mx |\n|---:|---:|---:|\n");
    for (int a : {60, 75, 90, 105, 120, 150, 180}) {
        const FlapTables tables = makeTables({}, 0.0, cg, a * kDeg, 0.0, lo, hi);
        const EnvelopePair e = axisEnvelope(tables, 0, tolerance(in, t.q));
        if (e.positive.feasible && e.negative.feasible) {
            std::printf("| %d | %+.2f | %+.2f |\n", a, accel(e.positive.moment, t.q, in.transverse),
                        accel(e.negative.moment, t.q, in.transverse));
        } else {
            std::printf("| %d | pitch cannot be trimmed with roll nulled | |\n", a);
        }
    }

    heading("8d. Disturbances for scale (belly trim, a step of 10 m/s horizontal wind), deg/s2");
    const double speed = terminalSpeed(t.load, ctx.mc.mass(), kSeaDensity);
    const double angle = std::atan2(10.0, speed);
    std::printf("Terminal speed %.1f m/s, flow direction change %.1f deg, q rise %.0f %%.\n\n", speed, angle / kDeg,
                100 * (10.0 * 10.0) / (speed * speed));
    std::printf("| Wind along | heading x | pitch y | roll z |\n|---|---:|---:|---:|\n");
    const struct {
        const char* name;
        double alpha;
        double roll;
    } winds[] = {{"nose axis (alpha +)", 90 * kDeg + angle, 0}, {"nose axis (alpha -)", 90 * kDeg - angle, 0},
                 {"lateral (roll)", 90 * kDeg, angle}};
    for (const auto& w : winds) {
        const Load l = loadsPerQ(model, cg, w.alpha, w.roll, t.flaps);
        std::printf("| %s |", w.name);
        for (int axis = 0; axis < 3; ++axis) std::printf(" %+.2f |", accel(l.moment[axis] - t.load.moment[axis], t.q, in.diagonal()[axis]));
        std::printf("\n");
    }
}

// Steady glide at alpha: pitch trimmed, flaps fixed, force balancing gravity.
void sectionGlide(const Context& ctx) {
    heading("9. Steady trimmed glide (study case). L/D = horizontal speed / sink speed in still air");
    const double cg = ctx.mc.cgHeight();
    const double mass = ctx.mc.mass();
    for (int term = 0; term < 2; ++term) {
        std::printf("\n%s\n\n", term ? "With the base-first term (sensitivity):" : "Model as implemented:");
        std::printf("| Alpha | Trim fwd/aft (mean nearest to preference) | Nose above horizon deg | L/D (+ horizontal toward the nose) | V SL m/s | Sink SL m/s | Horizontal SL m/s | Reach from 10 km, km | Pitch slope | Lateral modes |\n");
        std::printf("|---:|---|---:|---:|---:|---:|---:|---:|---|---|\n");
        const Aero model({}, term == 1);
        for (int a = 55; a <= 130; a += 5) {
            Trim best;
            // Prefer the study mean, then the closest mean that trims.
            for (double offset = 0.0; offset <= 40.0 && !best.ok; offset += 1.0) {
                for (double sign : {1.0, -1.0}) {
                    if (best.ok) break;
                    best = solveTrim(model, cg, a * kDeg, ctx.mean + sign * offset * kDeg, ctx.lo, ctx.hi);
                }
            }
            if (!best.ok) {
                std::printf("| %d | no trim in range | | | | | | | | |\n", a);
                continue;
            }
            const Flaps f = pairFlaps(best.fwd, best.aft);
            const Load l = loadsPerQ(model, cg, a * kDeg, 0.0, f);
            const Eigen::Vector3d up = l.force.normalized();
            const Eigen::Vector3d velocity(std::sin(a * kDeg), 0.0, std::cos(a * kDeg));
            const double sinkShare = -velocity.dot(up);  // fraction of the speed that is downward
            const double ld = std::sqrt(std::max(0.0, 1.0 - sinkShare * sinkShare)) / sinkShare;
            // Sign: is the horizontal velocity toward the nose or away from it?
            const Eigen::Vector3d horizontal = velocity + sinkShare * up;
            const Eigen::Vector3d noseHorizontal = Eigen::Vector3d::UnitZ() - up.z() * up;
            const double toward = horizontal.dot(noseHorizontal) >= 0 ? 1.0 : -1.0;
            const double v = terminalSpeed(l, mass, kSeaDensity);
            const double h = 0.5 * kDeg;
            const double slope = loadsPerQ(model, cg, a * kDeg + h, 0.0, f).moment.y() -
                                 loadsPerQ(model, cg, a * kDeg - h, 0.0, f).moment.y();
            const Modes modes = linearModes(model, ctx.mc, a * kDeg, f, kSeaDensity);
            char lonText[64];
            std::snprintf(lonText, sizeof lonText, "%s (max re %+.3f)", slope > 0 ? "restores" : "diverges",
                          maxReal(modes.longitudinal));
            char latText[64];
            std::snprintf(latText, sizeof latText, "max re %+.3f", maxReal(modes.lateral));
            std::printf("| %d | %.1f / %.1f | %+.1f | %+.3f | %.1f | %.1f | %.1f | %.2f | %s | %s |\n", a, best.fwd / kDeg,
                        best.aft / kDeg, std::asin(up.z()) / kDeg, toward * ld, v, v * sinkShare, v * ld * sinkShare,
                        10.0 * ld, lonText, latText);
        }
    }

    heading("9b. Lateral force from roll about the long axis (alpha 90, belly trim flaps)");
    const Aero model;
    const BellyTrim t = bellyTrim(model, ctx.mc, ctx.mean, ctx.lo, ctx.hi);
    const Inertia in = inertiaOf(ctx.mc);
    std::printf("| Aero roll deg | Side L/D | Horizontal accel at terminal q m/s2 | Roll moment deg/s2 | Heading moment | Pitch moment |\n|---:|---:|---:|---:|---:|---:|\n");
    for (int r : {2, 5, 10, 15, 20, 30}) {
        const Load l = loadsPerQ(model, cg, 90 * kDeg, r * kDeg, t.flaps);
        const Eigen::Vector3d velocity(std::cos(r * kDeg), std::sin(r * kDeg), 0.0);
        const Eigen::Vector3d up = l.force.normalized();
        const double sinkShare = -velocity.dot(up);
        const double ld = std::sqrt(std::max(0.0, 1.0 - sinkShare * sinkShare)) / sinkShare;
        std::printf("| %d | %.3f | %.2f | %+.2f | %+.2f | %+.2f |\n", r, ld, ld * sinkShare * sinkShare * kGravity,
                    accel(l.moment.z(), t.q, in.axial), accel(l.moment.x(), t.q, in.transverse),
                    accel(l.moment.y(), t.q, in.transverse));
    }
}

// Planar descent from rest at 10 km with the long axis held at a fixed tilt: the steering the
// vehicle can actually use. Point mass, ideal attitude hold, trimmed flaps, still air, nominal
// coefficients, engines off, constant mass.
void sectionTilt(const Context& ctx) {
    heading("9c. Held nose tilt from t = 20 s, fall from rest at 10 km, down to 1500 m (planar point mass, ideal attitude hold)");
    const sim::env::StandardAtmosphere1976 atmosphere;
    const double cg = ctx.mc.cgHeight();
    const double mass = ctx.mc.mass();
    std::printf("theta is the nose below the horizon (+ accelerates toward the nose). Start alpha = 90 - theta. Alpha then moves as horizontal speed builds.\n\n");
    std::printf("| theta deg | Base-first term | Horizontal accel at t 20 s m/s2 | g tan theta | Time to 1500 m s | Horizontal travel m | Horizontal speed at 1500 m | Alpha range deg | Time share without nominal pitch trim %% | Smallest pitch margin deg/s2 | Max Mach |\n");
    std::printf("|---:|---|---:|---:|---:|---:|---:|---|---:|---:|---:|\n");
    const double iy = inertiaOf(ctx.mc).transverse;
    for (int term = 0; term < 2; ++term) {
        for (double theta : {-15.0, -8.0, -4.0, 0.0, 4.0, 8.0, 15.0}) {
            if (term == 1 && theta > 0.0) continue;  // alpha stays below 90: the term is zero
            const Aero model({}, term);
            const double t0 = theta * kDeg;
            double h = 10000, x = 0, vx = 0, vd = 0, time = 0, first = 0, minAlpha = 180, maxAlpha = 0, maxMach = 0;
            double lost = 0, held = 0, smallest = 1e9;
            bool recorded = false;
            int step = 0;
            const double dt = 0.02;
            while (h > 1500.0) {
                const auto air = atmosphere.at(h);
                const double tilt = time >= 20.0 ? t0 : 0.0;
                // Body x (belly) and z (nose) in (horizontal, down) axes.
                const double bx = -std::sin(tilt), bz = std::cos(tilt);
                const double nx = std::cos(tilt), nz = std::sin(tilt);
                const double ux = vx * bx + vd * bz;
                const double uz = vx * nx + vd * nz;
                const double speed = std::hypot(vx, vd);
                const double alpha = speed > 1e-6 ? std::atan2(std::abs(ux), uz) : 90 * kDeg - tilt;
                const Trim trim = solveTrim(model, cg, alpha, ctx.mean, ctx.lo, ctx.hi);
                Flaps flaps = pairFlaps(ctx.mean, ctx.mean);
                if (trim.ok) flaps = pairFlaps(trim.fwd, trim.aft);
                aero::AeroInput in = flowInput(0.0, 90 * kDeg, 0.0, cg, air.density, flaps);
                in.airVelocity = Eigen::Vector3d(ux, 0.0, uz);
                aero::AeroOutput out;
                model.evaluate(in, out);
                const double ah = (out.force.x() * bx + out.force.z() * nx) / mass;
                const double ad = kGravity + (out.force.x() * bz + out.force.z() * nz) / mass;
                if (time >= 20.0) {
                    if (!recorded) {
                        first = ah;
                        recorded = true;
                    }
                    minAlpha = std::min(minAlpha, alpha / kDeg);
                    maxAlpha = std::max(maxAlpha, alpha / kDeg);
                    held += dt;
                    // The symmetric split can run out before the independent extremes do.
                    if (step % 25 == 0) {
                        const PitchWindow w = pitchWindow({}, term, cg, alpha, ctx.lo, ctx.hi);
                        const double q = 0.5 * air.density * speed * speed;
                        smallest = std::min(smallest, accel(std::min(w.noseDown, w.noseUp), q, iy));
                        if (!w.trims()) lost += 25 * dt;
                    }
                    ++step;
                }
                maxMach = std::max(maxMach, speed / air.speedOfSound);
                x += vx * dt + 0.5 * ah * dt * dt;
                h -= vd * dt + 0.5 * ad * dt * dt;
                vx += ah * dt;
                vd += ad * dt;
                time += dt;
            }
            std::printf("| %+.0f | %s | %+.2f | %+.2f | %.1f | %+.0f | %+.1f | %.0f to %.0f | %.0f | %.2f | %.2f |\n", theta,
                        term ? "on" : "off", first, kGravity * std::tan(t0), time, x, vx, minAlpha, maxAlpha,
                        100.0 * std::min(1.0, lost / held), smallest, maxMach);
        }
    }
}

void sectionDescent(const Context& ctx) {
    heading("10. Terminal speed and Mach, belly first, trimmed flaps (US76, still air)");
    const sim::env::StandardAtmosphere1976 atmosphere;
    const Aero model;
    const std::vector<MassCase> cases = {findCase("H20"), ctx.mc, findCase("H25A25"), findCase("G285")};
    std::printf("| Altitude km |");
    for (const MassCase& c : cases) std::printf(" %s %.0f t: V m/s (M) |", c.name.c_str(), c.mass() / 1000);
    std::printf("\n|---:|---|---|---|---|\n");
    for (int h = 10; h >= 0; --h) {
        const auto air = atmosphere.at(1000.0 * h);
        std::printf("| %d |", h);
        for (const MassCase& c : cases) {
            const BellyTrim t = bellyTrim(model, c, ctx.mean, ctx.lo, ctx.hi);
            const Load l = t.ok ? t.load : loadsPerQ(model, c.cgHeight(), 90 * kDeg, 0.0, pairFlaps(ctx.mean, ctx.mean));
            const double v = terminalSpeed(l, c.mass(), air.density);
            std::printf(" %.1f (%.2f) |", v, v / air.speedOfSound);
        }
        std::printf("\n");
    }

    heading("10b. Spread over the draws and flap setting (study case)");
    std::printf("| Altitude km | Nominal, flaps 20/20 V (M) | 55/55 | 75/75 | Draws at trim: V 5th pct | median | 95th pct | M 95th pct |\n|---:|---|---|---|---:|---:|---:|---:|\n");
    for (int h : {10, 5, 0}) {
        const auto air = atmosphere.at(1000.0 * h);
        std::printf("| %d |", h);
        for (double f : {20.0, 55.0, 75.0}) {
            const double v = terminalSpeed(loadsPerQ(model, ctx.mc.cgHeight(), 90 * kDeg, 0, pairFlaps(f * kDeg, f * kDeg)),
                                           ctx.mc.mass(), air.density);
            std::printf(" %.1f (%.2f) |", v, v / air.speedOfSound);
        }
        std::vector<double> speeds;
        for (const auto& d : ctx.draws) {
            const Aero m(d);
            const BellyTrim t = bellyTrim(m, ctx.mc, ctx.mean, ctx.lo, ctx.hi);
            if (t.ok) speeds.push_back(terminalSpeed(t.load, ctx.mc.mass(), air.density));
        }
        std::printf(" %.1f | %.1f | %.1f | %.2f |\n", percentile(speeds, 0.05), percentile(speeds, 0.5),
                    percentile(speeds, 0.95), percentile(speeds, 0.95) / air.speedOfSound);
    }

    heading("10c. Vertical fall from rest at 10 km, belly first, trimmed flaps held (point mass, engines off)");
    const BellyTrim t = bellyTrim(model, ctx.mc, ctx.mean, ctx.lo, ctx.hi);
    const double cdA = t.load.force.norm();  // [m^2]
    double h = 10000.0, v = 0.0, time = 0.0, maxV = 0.0, maxMach = 0.0, maxH = 0.0, nextPrint = 0.0;
    double halfQTime = -1.0, halfQAlt = 0.0;
    std::printf("| t s | Altitude m | Speed m/s | Mach | q kPa | q / terminal q |\n|---:|---:|---:|---:|---:|---:|\n");
    const double dt = 0.01;
    const auto rate = [&](double alt, double speed) {
        return kGravity - 0.5 * atmosphere.at(std::max(0.0, alt)).density * speed * speed * cdA / ctx.mc.mass();
    };
    while (h > 0.0) {
        const auto air = atmosphere.at(h);
        const double q = 0.5 * air.density * v * v;
        if (v > maxV) maxV = v;
        if (v / air.speedOfSound > maxMach) {
            maxMach = v / air.speedOfSound;
            maxH = h;
        }
        if (halfQTime < 0 && q >= 0.5 * t.q) {
            halfQTime = time;
            halfQAlt = h;
        }
        if (time >= nextPrint - 1e-9) {
            std::printf("| %.0f | %.0f | %.1f | %.3f | %.2f | %.2f |\n", time, h, v, v / air.speedOfSound, q / 1000, q / t.q);
            nextPrint += time < 20.0 ? 5.0 : 10.0;
        }
        // RK2 midpoint.
        const double a1 = rate(h, v);
        const double hm = h - 0.5 * dt * v;
        const double vm = v + 0.5 * dt * a1;
        h -= dt * vm;
        v += dt * rate(hm, vm);
        time += dt;
    }
    const auto sea = atmosphere.at(0.0);
    std::printf("\nGround after %.1f s at %.1f m/s (Mach %.2f). Highest speed %.1f m/s, highest Mach %.3f at %.0f m. Half of terminal q after %.1f s at %.0f m.\n",
                time, v, v / sea.speedOfSound, maxV, maxMach, maxH, halfQTime, halfQAlt);

    // Highest Mach of the same fall for every draw that trims (flaps held at that draw's trim).
    std::vector<double> peaks;
    for (const auto& d : ctx.draws) {
        const BellyTrim drawTrim = bellyTrim(Aero(d), ctx.mc, ctx.mean, ctx.lo, ctx.hi);
        if (!drawTrim.ok) continue;
        const double area = drawTrim.load.force.norm();  // [m^2]
        const double h2 = 0.1;                     // [s]
        double alt = 10000.0, speed = 0.0, peak = 0.0;
        while (alt > 0.0) {
            const auto air = atmosphere.at(alt);
            peak = std::max(peak, speed / air.speedOfSound);
            const double a1 = kGravity - 0.5 * air.density * speed * speed * area / ctx.mc.mass();
            const double vm = speed + 0.5 * h2 * a1;
            const double am =
                kGravity - 0.5 * atmosphere.at(std::max(0.0, alt - 0.5 * h2 * speed)).density * vm * vm * area / ctx.mc.mass();
            alt -= h2 * vm;
            speed += h2 * am;
        }
        peaks.push_back(peak);
    }
    int above = 0;
    for (double m : peaks) {
        if (m > 0.5) ++above;
    }
    std::printf("Over %zu draws: highest Mach in the fall median %.3f, 95th pct %.3f, max %.3f; %.1f %% of draws exceed the model limit of 0.5.\n",
                peaks.size(), percentile(peaks, 0.5), percentile(peaks, 0.95), percentile(peaks, 1.0),
                100.0 * above / static_cast<double>(std::max<std::size_t>(1, peaks.size())));
}

void sectionHinge(const Context& ctx) {
    heading("11. Hinge moments (positive pushes toward folding). Flap weight and inertia neglected, no torque limit");
    const double cg = ctx.mc.cgHeight();
    const Aero model;
    const BellyTrim t = bellyTrim(model, ctx.mc, ctx.mean, ctx.lo, ctx.hi);
    aero::AeroOutput out;
    model.evaluate(flowInput(std::sqrt(2 * t.q / kSeaDensity), 90 * kDeg, 0, cg, kSeaDensity, t.flaps), out);
    std::printf("At the belly trim (q %.2f kPa): fwd %.0f kN m, aft %.0f kN m per flap.\n\n", t.q / 1000,
                out.hingeMoment[0] / 1000, out.hingeMoment[2] / 1000);
    std::printf("Largest magnitude per flap over alpha 0 to 180 deg, aero roll -30 to +30 deg, no rates, kN m at the belly terminal q:\n\n");
    std::printf("| Dispersion set | Fold range | fwd max (fold, alpha, roll) | aft max (fold, alpha, roll) |\n|---|---|---|---|\n");
    aero::AeroDispersions high;
    high.flapNormal.fill(1.6 / 1.2);
    high.flapSlope.fill(1.5);
    high.interference.fill(1.5);
    const struct {
        const char* name;
        aero::AeroDispersions d;
        double lo;
        double hi;
    } sets[] = {{"nominal", {}, ctx.lo, ctx.hi}, {"nominal", {}, 0, 85 * kDeg}, {"all flap factors high", high, 0, 85 * kDeg}};
    for (const auto& s : sets) {
        const Aero m(s.d);
        double best[2] = {0, 0};
        int where[2][3] = {};
        for (int fold = static_cast<int>(std::lround(s.lo / kDeg)); fold <= static_cast<int>(std::lround(s.hi / kDeg)); ++fold) {
            for (int a = 0; a <= 180; a += 2) {
                for (int r = -30; r <= 30; r += 2) {
                    aero::AeroOutput o;
                    m.evaluate(flowInput(std::sqrt(2 * t.q / kSeaDensity), a * kDeg, r * kDeg, cg, kSeaDensity,
                                         pairFlaps(fold * kDeg, fold * kDeg)),
                               o);
                    for (int p = 0; p < 2; ++p) {
                        const double v = std::abs(o.hingeMoment[static_cast<std::size_t>(2 * p)]);
                        if (v > best[p]) {
                            best[p] = v;
                            where[p][0] = fold;
                            where[p][1] = a;
                            where[p][2] = r;
                        }
                    }
                }
            }
        }
        std::printf("| %s | %.0f to %.0f | %.0f (%d, %d, %d) | %.0f (%d, %d, %d) |\n", s.name, s.lo / kDeg, s.hi / kDeg,
                    best[0] / 1000, where[0][0], where[0][1], where[0][2], best[1] / 1000, where[1][0], where[1][1],
                    where[1][2]);
    }
}

void sectionFlip(const Context& ctx) {
    heading("12. Flip entry: aerodynamic pitch moment with the flaps at the nose-up and nose-down extremes");
    const double cg = ctx.mc.cgHeight();
    const Inertia in = inertiaOf(ctx.mc);
    const BellyTrim t = bellyTrim(Aero(), ctx.mc, ctx.mean, ctx.lo, ctx.hi);
    const Flaps noseUp = pairFlaps(ctx.lo, ctx.hi);    // forward extended, aft folded
    const Flaps noseDown = pairFlaps(ctx.hi, ctx.lo);  // forward folded, aft extended
    std::printf("Moment in MN m at q = %.2f kPa (belly terminal). Negative M_y raises the nose toward tail first (alpha 180).\n\n", t.q / 1000);
    std::printf("| Alpha | Nose-up setting | with term | Nose-down setting | with term | Belly-trim flaps | with term |\n|---:|---:|---:|---:|---:|---:|---:|\n");
    for (int a = 60; a <= 180; a += 10) {
        std::printf("| %d |", a);
        for (const Flaps& f : {noseUp, noseDown, t.flaps}) {
            for (int term = 0; term < 2; ++term) {
                std::printf(" %+.2f |", loadsPerQ(Aero({}, term == 1), cg, a * kDeg, 0.0, f).moment.y() * t.q / 1e6);
            }
        }
        std::printf("\n");
    }

    // Time to rotate from 90 to 180 deg on aero moments alone, quasi-static (no rate damping, q held).
    std::printf("\nPure rotation estimate at constant q, flow held, from the flap nose-up setting (damping and flight path change ignored, so optimistic):\n\n");
    for (int term = 0; term < 2; ++term) {
        const Aero model({}, term == 1);
        double alpha = 90 * kDeg, rate = 0, time = 0, peak = 90 * kDeg;
        while (time < 60 && alpha < 180 * kDeg) {
            const double my = loadsPerQ(model, cg, std::min(alpha, 180 * kDeg), 0, noseUp).moment.y() * t.q;
            rate += -my / in.transverse * 0.01;  // alpha grows with negative M_y
            alpha += rate * 0.01;
            time += 0.01;
            peak = std::max(peak, alpha);
            if (rate < 0) break;
        }
        std::printf("- base-first term %s: %s %.0f deg after %.1f s (rate %.1f deg/s).\n", term ? "on" : "off",
                    alpha >= 180 * kDeg ? "reaches" : "rotation stops or times out at", peak / kDeg, time, rate / kDeg);
    }

    heading("12b. Engine torque for comparison (vacuum thrust minus sea-level back pressure, gimbal limit 15 deg)");
    const double thrust = 280.0 * 9806.65;  // [N] one sea-level Raptor 3 at full throttle, sea level
    const double arm = cg - 3.5;            // [m] gimbal height 3.5 m
    std::printf("Lever arm %.1f m.\n\n| Engines | Throttle | Thrust MN | Pitch torque at 15 deg MN m | Angular accel deg/s2 | Thrust / weight (study case mass) |\n|---:|---:|---:|---:|---:|---:|\n", arm);
    const double vacuum = thrust + 101325.0 * 3.14159265 * 0.65 * 0.65;
    for (int n = 1; n <= 3; ++n) {
        for (double throttle : {0.4, 1.0}) {
            const double f = n * (throttle * vacuum - (vacuum - thrust));
            const double torque = f * std::sin(15 * kDeg) * arm;
            std::printf("| %d | %.0f %% | %.2f | %.1f | %.1f | %.2f |\n", n, 100 * throttle, f / 1e6, torque / 1e6,
                        torque / in.transverse / kDeg, f / (ctx.mc.mass() * kGravity));
        }
    }
}

// Stable pitch equilibria (M_y = 0 with a restoring slope) over alpha 0 to 180 deg, flaps fixed.
std::vector<double> stableAlphas(const Aero& model, double cg, const Flaps& flaps) {
    std::vector<double> roots;
    const auto pitch = [&](double a) { return loadsPerQ(model, cg, a, 0.0, flaps).moment.y(); };
    double previous = pitch(0.5 * kDeg);
    for (double a = 1.0; a <= 179.5; a += 0.5) {
        const double value = pitch(a * kDeg);
        // dM_y/dalpha > 0 is restoring, so a stable root crosses from negative to positive.
        if (previous < 0.0 && value >= 0.0) {
            double low = (a - 0.5) * kDeg, high = a * kDeg;
            for (int i = 0; i < 40; ++i) {
                const double mid = 0.5 * (low + high);
                (pitch(mid) < 0.0 ? low : high) = mid;
            }
            roots.push_back(low);
        }
        previous = value;
    }
    return roots;
}

std::string alphaText(const std::vector<double>& roots, const Aero& model, double cg, const Flaps& flaps) {
    if (roots.empty()) {
        const double my = loadsPerQ(model, cg, 90 * kDeg, 0.0, flaps).moment.y();
        return my < 0 ? "none: nose-up everywhere, goes tail first" : "none: nose-down everywhere, goes nose first";
    }
    std::string text;
    for (double r : roots) {
        char part[32];
        std::snprintf(part, sizeof part, "%s%.1f", text.empty() ? "" : ", ", r / kDeg);
        text += part;
    }
    return text;
}

// Cross-check of the open-loop drop runs of slice C: header case, 170 t, CG 24.71 m, equal folds.
void sectionDropCheck(const Context& ctx) {
    heading("13. Cross-check of the slice C drop runs (case H20, 170 t, CG 24.71 m, all four flaps at one fold)");
    const MassCase mc = findCase("H20");
    const double cg = mc.cgHeight();
    std::printf("| Fold deg | Stable alpha deg (model) | With base-first term | Longitudinal max re 1/s | Lateral max re 1/s | Least damped lateral oscillation |\n");
    std::printf("|---:|---|---|---:|---:|---|\n");
    for (double fold : {0.0, 5.0, 8.0, 10.0, 12.0, 14.0, 20.0, 30.0, 45.0, 65.0, 85.0}) {
        const Flaps f = pairFlaps(fold * kDeg, fold * kDeg);
        const Aero model;
        const auto roots = stableAlphas(model, cg, f);
        const auto rootsTerm = stableAlphas(Aero({}, 1.0), cg, f);
        std::printf("| %.0f | %s | %s |", fold, alphaText(roots, model, cg, f).c_str(),
                    alphaText(rootsTerm, Aero({}, 1.0), cg, f).c_str());
        if (roots.empty()) {
            std::printf(" | | |\n");
            continue;
        }
        const Modes m = linearModes(model, mc, roots.back(), f, 0.96);  // about 2.5 km
        std::string oscillation = "none";
        for (const auto& v : m.lateral) {
            if (v.imag() > 1e-6) {
                oscillation = modeText(v);
                break;
            }
        }
        std::printf(" %+.4f | %+.4f | %s |\n", maxReal(m.longitudinal), maxReal(m.lateral), oscillation.c_str());
    }

    std::printf("\nDispersion seeds 1 to 10 (sim_cli --seed N --aero-dispersions), fold 45 deg:\n\n");
    std::printf("| Seed | Body Cdn | C_Np | K_p fwd | K_p aft | kappa fwd | kappa aft | Load shift m | Stable alpha deg | cp window at alpha 90, folds 0 to 85 |\n");
    std::printf("|---:|---:|---:|---:|---:|---:|---:|---:|---|---|\n");
    const aero::AeroParams nom;
    const Flaps f45 = pairFlaps(45 * kDeg, 45 * kDeg);
    for (int seed = 1; seed <= 10; ++seed) {
        const aero::AeroDispersions& d = ctx.draws.size() >= 10 ? ctx.draws[static_cast<std::size_t>(seed - 1)]
                                                               : aero::drawDispersions(sim::deriveSeed(static_cast<uint64_t>(seed), "aero"));
        const Aero model(d);
        const PitchWindow w = pitchWindow(d, 0.0, cg, 90 * kDeg, 0.0, 85 * kDeg);
        std::printf("| %d | %.2f | %.2f | %.2f | %.2f | %.2f | %.2f | %+.2f | %s | %.2f to %.2f |\n", seed,
                    d.bodyCrossflow * nom.bodyCrossflowCd, d.flapNormal[0] * nom.flapNormalCd, d.flapSlope[0],
                    d.flapSlope[2], d.interference[0], d.interference[2], d.bodyLoadHeightShift,
                    alphaText(stableAlphas(model, cg, f45), model, cg, f45).c_str(), w.cpLow, w.cpHigh);
    }

    std::printf("\nSeed 1 attribution: M_y at alpha 90, fold 45, divided by |F_x| (CG distance, + is nose-down), and the equilibrium.\n\n");
    std::printf("| Variant | M_y / abs F_x m | Stable alpha deg |\n|---|---:|---|\n");
    const aero::AeroDispersions one = aero::drawDispersions(sim::deriveSeed(1, "aero"));
    const auto row = [&](const char* name, const aero::AeroDispersions& d) {
        const Aero model(d);
        const Load l = loadsPerQ(model, cg, 90 * kDeg, 0.0, f45);
        std::printf("| %s | %+.2f | %s |\n", name, l.moment.y() / std::abs(l.force.x()),
                    alphaText(stableAlphas(model, cg, f45), model, cg, f45).c_str());
    };
    row("nominal", {});
    row("seed 1", one);
    using Edit = void (*)(aero::AeroDispersions&, const aero::AeroDispersions&);
    const struct {
        const char* name;
        Edit take;  // copies one parameter group from the second argument into the first
    } groups[] = {
        {"body Cdn", [](aero::AeroDispersions& a, const aero::AeroDispersions& b) { a.bodyCrossflow = b.bodyCrossflow; }},
        {"flap C_Np", [](aero::AeroDispersions& a, const aero::AeroDispersions& b) { a.flapNormal = b.flapNormal; }},
        {"K_p fwd and aft", [](aero::AeroDispersions& a, const aero::AeroDispersions& b) { a.flapSlope = b.flapSlope; }},
        {"kappa fwd and aft", [](aero::AeroDispersions& a, const aero::AeroDispersions& b) { a.interference = b.interference; }},
        {"body load shift", [](aero::AeroDispersions& a, const aero::AeroDispersions& b) { a.bodyLoadHeightShift = b.bodyLoadHeightShift; }},
        {"axial", [](aero::AeroDispersions& a, const aero::AeroDispersions& b) {
             a.axialNose = b.axialNose;
             a.axialBase = b.axialBase;
         }}};
    for (const auto& g : groups) {
        aero::AeroDispersions only;
        g.take(only, one);
        aero::AeroDispersions without = one;
        g.take(without, aero::AeroDispersions{});
        char name[96];
        std::snprintf(name, sizeof name, "only %s from seed 1", g.name);
        row(name, only);
        std::snprintf(name, sizeof name, "seed 1 with %s nominal", g.name);
        row(name, without);
    }
}

// Numbers of docs/flight10k_plan.md that this tool can check.
void sectionPlan10k(const Context& ctx) {
    heading("14. Check of docs/flight10k_plan.md (case G285, folds 25 to 80, trim mean 58)");
    const MassCase g = findCase("G285");
    const double lo = 25 * kDeg, hi = 80 * kDeg, mean = 58 * kDeg;
    const Inertia in = inertiaOf(g);
    std::printf("Glide: %.0f t, CG %.2f m, I transverse %.3g, I axial %.3g kg m2. Contact C231: CG %.2f m.\n\n", g.mass() / 1000,
                g.cgHeight(), in.transverse, in.axial, findCase("C231").cgHeight());
    const PitchWindow nominal = pitchWindow({}, 0.0, g.cgHeight(), 90 * kDeg, lo, hi);
    std::printf("Nominal cp window at alpha 90: %.2f to %.2f m.\n", nominal.cpLow, nominal.cpHigh);
    for (std::size_t count : {std::size_t{2000}, ctx.draws.size()}) {
        if (count > ctx.draws.size()) continue;
        double low = -1e9, high = 1e9;
        for (std::size_t k = 0; k < count; ++k) {
            const PitchWindow w = pitchWindow(ctx.draws[k], 0.0, g.cgHeight(), 90 * kDeg, lo, hi);
            low = std::max(low, w.cpLow);
            high = std::min(high, w.cpHigh);
        }
        std::printf("Window common to %zu draws at alpha 90: %.2f to %.2f m.\n", count, low, high);
    }

    std::printf("\nM1 gate: share of draws with pitch trim, percent. 'term' is the base-first force scaled by a uniform draw 0 to 1.5 from its own stream.\n\n");
    std::printf("| CG m | alpha 60 | 70 | 80 | 90 | 100 | 105 | all of 80 to 100 | all of 70 to 105 |\n|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n");
    const int alphas[] = {60, 70, 80, 90, 100, 105};
    for (double cg : {23.6, 23.81, 24.0, 24.2}) {
        int each[6] = {};
        int middle = 0, wide = 0;
        for (std::size_t k = 0; k < ctx.draws.size(); ++k) {
            // As a drop test of master seed k + 1 draws it.
            const double scale =
                aero::drawBaseFirstDispersion(sim::deriveSeed(static_cast<uint64_t>(k + 1), "aero_base_first"));
            bool ok[6];
            for (int a = 0; a < 6; ++a) {
                ok[a] = pitchWindow(ctx.draws[k], scale, cg, alphas[a] * kDeg, lo, hi).trims();
                if (ok[a]) ++each[a];
            }
            if (ok[2] && ok[3] && ok[4]) ++middle;
            if (ok[1] && ok[2] && ok[3] && ok[4] && ok[5]) ++wide;
        }
        const double n = static_cast<double>(ctx.draws.size()) / 100.0;
        std::printf("| %.2f |", cg);
        for (int a = 0; a < 6; ++a) std::printf(" %.1f |", each[a] / n);
        std::printf(" %.1f | %.1f |\n", middle / n, wide / n);
    }

    const Aero model({}, 1.0);
    const BellyTrim t = bellyTrim(model, g, mean, lo, hi);
    std::printf("\nTrim at mean 58, alpha 90: fwd %.1f, aft %.1f deg. Terminal q %.2f kPa, speed at sea level %.1f m/s.\n\n",
                t.flaps[0] / kDeg, t.flaps[2] / kDeg, t.q / 1000, std::sqrt(2 * t.q / kSeaDensity));
    std::printf("| Allocation command (+) | Moment per rad per Pa, x m3 | y | z | 10 deg at terminal q: x deg/s2 | y | z |\n|---|---:|---:|---:|---:|---:|---:|\n");
    const struct {
        const char* name;
        std::array<double, 4> pattern;
    } patterns[] = {{"pitch (+,+,-,-)", {1, 1, -1, -1}}, {"yaw (-,+,+,-)", {-1, 1, 1, -1}}, {"roll (-,+,-,+)", {-1, 1, -1, 1}}};
    for (const auto& c : patterns) {
        Flaps plus = t.flaps, minus = t.flaps;
        for (std::size_t i = 0; i < 4; ++i) {
            plus[i] += c.pattern[i] * kDeg;
            minus[i] -= c.pattern[i] * kDeg;
        }
        const Eigen::Vector3d slope = (loadsPerQ(model, g.cgHeight(), 90 * kDeg, 0, plus).moment -
                                       loadsPerQ(model, g.cgHeight(), 90 * kDeg, 0, minus).moment) /
                                      (2 * kDeg);
        std::printf("| %s | %+.0f | %+.0f | %+.0f |", c.name, slope.x(), slope.y(), slope.z());
        for (int axis = 0; axis < 3; ++axis) std::printf(" %+.2f |", accel(slope[axis] * 10 * kDeg, t.q, in.diagonal()[axis]));
        std::printf("\n");
    }

    std::printf("\nHeading gain dM_x/d(yaw command) relative to nominal at the same mean fold, over the draws that trim (CG %.2f m).\n\n", g.cgHeight());
    std::printf("| Mean fold | Nominal m3/rad | Draws trim %% | Sign reversed %% | Under 25 %% of nominal | Under 50 %% of nominal |\n|---:|---:|---:|---:|---:|---:|\n");
    const auto gain = [&](const Aero& m, const Flaps& base) {
        Flaps plus = base, minus = base;
        const double pattern[4] = {-1, 1, 1, -1};
        for (std::size_t i = 0; i < 4; ++i) {
            plus[i] += pattern[i] * kDeg;
            minus[i] -= pattern[i] * kDeg;
        }
        return (loadsPerQ(m, g.cgHeight(), 90 * kDeg, 0, plus).moment.x() -
                loadsPerQ(m, g.cgHeight(), 90 * kDeg, 0, minus).moment.x()) /
               (2 * kDeg);
    };
    for (double m : {50.0, 55.0, 58.0, 60.0, 65.0}) {
        const BellyTrim bt = bellyTrim(Aero(), g, m * kDeg, lo, hi);
        if (!bt.ok) continue;
        const double reference = gain(Aero(), bt.flaps);
        int count = 0, reversed = 0, quarter = 0, half = 0;
        for (const auto& d : ctx.draws) {
            const Aero dm(d);
            const BellyTrim dt = bellyTrim(dm, g, m * kDeg, lo, hi);
            if (!dt.ok) continue;
            ++count;
            const double value = gain(dm, dt.flaps) / reference;
            if (value <= 0) ++reversed;
            if (value < 0.25) ++quarter;
            if (value < 0.5) ++half;
        }
        const double n = std::max(1, count) / 100.0;
        std::printf("| %.0f | %+.0f | %.1f | %.1f | %.1f | %.1f |\n", m, reference,
                    100.0 * count / static_cast<double>(ctx.draws.size()), reversed / n, quarter / n, half / n);
    }

    // Flap side force against weight: the largest differential the plan budgets (yaw 7, roll 5 deg).
    double worst = 0.0;
    for (int yaw : {-7, 7}) {
        for (int roll : {-5, 5}) {
            Flaps f = t.flaps;
            const double y[4] = {-1, 1, 1, -1}, r[4] = {-1, 1, -1, 1};
            for (std::size_t i = 0; i < 4; ++i) f[i] += (yaw * y[i] + roll * r[i]) * kDeg;
            worst = std::max(worst, std::abs(loadsPerQ(model, g.cgHeight(), 90 * kDeg, 0, f).force.y()) * t.q /
                                        (g.mass() * kGravity));
        }
    }
    std::printf("\nLargest flap side force within the yaw 7 and roll 5 deg budgets: %.2f %% of weight.\n", 100 * worst);

    std::printf("\nMass case comparison on the same flap range and mean (nominal, alpha 90, model without the term).\n\n");
    std::printf("| Case | Mass t | CG m | Margin down / up m | Draws trim %% | Terminal q kPa | V SL m/s | Mach at 5 km (terminal) | Pitch authority down / up deg/s2 | Pure heading deg/s2 |\n");
    std::printf("|---|---:|---:|---|---:|---:|---:|---:|---|---:|\n");
    const auto air5 = sim::env::StandardAtmosphere1976().at(5000.0);
    for (const char* name : {"H20A10", "G285"}) {
        const MassCase c = findCase(name);
        const Inertia ci = inertiaOf(c);
        const BellyTrim bt = bellyTrim(Aero(), c, mean, lo, hi);
        const PitchWindow w = pitchWindow({}, 0.0, c.cgHeight(), 90 * kDeg, lo, hi);
        const FlapTables tables = makeTables({}, 0.0, c.cgHeight(), 90 * kDeg, 0.0, 25, 80);
        const EnvelopePair e = axisEnvelope(tables, 0, tolerance(ci, bt.q));
        const double v5 = terminalSpeed(bt.load, c.mass(), air5.density);
        std::printf("| %s | %.0f | %.2f | %.2f / %.2f | %.1f | %.2f | %.1f | %.2f | %.2f / %.2f | %.2f |\n", name,
                    c.mass() / 1000, c.cgHeight(), w.noseDownCg, w.noseUpCg,
                    100 * fractions(ctx.draws, c.cgHeight(), lo, hi).trims, bt.q / 1000,
                    terminalSpeed(bt.load, c.mass(), kSeaDensity), v5 / air5.speedOfSound,
                    accel(w.noseDown, bt.q, ci.transverse), accel(w.noseUp, bt.q, ci.transverse),
                    accel(std::min(e.positive.moment, -e.negative.moment), bt.q, ci.transverse));
    }
}

}  // namespace


void runStudy(const StudyOptions& options) {
    Context ctx;
    ctx.opt = options;
    ctx.mc = findCase(options.caseName);
    ctx.lo = options.minFoldDeg * kDeg;
    ctx.hi = options.maxFoldDeg * kDeg;
    ctx.mean = options.meanFoldDeg * kDeg;
    ctx.draws = makeDraws(options.draws);
    ctx.corners = makeCorners();

    std::printf("# aero_sweep study: case %s, fold %.0f to %.0f deg, mean %.0f deg, %d draws\n", options.caseName.c_str(),
                options.minFoldDeg, options.maxFoldDeg, options.meanFoldDeg, options.draws);
    std::printf("All numbers rest on estimates (geometry, coefficients, masses, CG, tank positions).\n");
    std::fflush(stdout);
    for (auto* section : {sectionMass, sectionRanges, sectionPitchCases, sectionDispersions, sectionAlpha,
                          sectionStability, sectionAuthority, sectionGlide, sectionTilt, sectionDescent, sectionHinge, sectionFlip,
                          sectionDropCheck, sectionPlan10k}) {
        section(ctx);
        std::fflush(stdout);
    }
}

}  // namespace aero_sweep
