// Exact-value pins of the flights that existed before the RCS and 10 km work (docs/flight10k_plan.md,
// work package W0). RCS is off by default and the old mass model is the default, so these flights
// must not change by one bit. The constants were recorded on the tree at commit aed2d66, before any
// dynamics or flight software edit (Apple clang, arm64, Release). Exact floating-point pins may
// differ with another compiler or CPU.
//
// Do not update a constant to follow a change unless that flight is meant to change. The pad flight
// with the default gust is also pinned by pad_mode_flight_unchanged (test_catch_scenario.cpp).
#include <bit>
#include <cstdint>

#include "TestFramework.hpp"
#include "sim/vehicle/DropScenario.hpp"
#include "sim/vehicle/HopScenario.hpp"

namespace {

// FNV-1a over the bit patterns of the state fields that existed at aed2d66, taken after every step.
// Fields added later (for example RCS state) are deliberately not hashed.
struct StateHash {
    uint64_t value = 14695981039346656037ull;

    void add(double x) {
        uint64_t bits = std::bit_cast<uint64_t>(x);
        for (int i = 0; i < 8; ++i) {
            value ^= bits & 0xffu;
            value *= 1099511628211ull;
            bits >>= 8;
        }
    }

    void add(const sim::vehicle::HopperState& s) {
        for (int i = 0; i < 3; ++i) {
            add(s.position[i]);
            add(s.velocity[i]);
            add(s.angularRate[i]);
        }
        for (int i = 0; i < 4; ++i) {
            add(s.attitude.coeffs()[i]);
        }
        add(s.propellantMass);
        for (int i = 0; i < sim::vehicle::kEngineCount; ++i) {
            add(s.throttle[i]);
        }
        for (int i = 0; i < sim::vehicle::kSeaLevelEngineCount; ++i) {
            add(s.gimbal(0, i));
            add(s.gimbal(1, i));
        }
        for (int i = 0; i < sim::vehicle::aero::kFlapCount; ++i) {
            add(s.flapAngle[i]);
        }
    }
};

struct FlightPin {
    uint64_t steps;
    uint64_t trajectoryHash;
    double position[3];  // CG at the end [m]
    double velocity[3];  // [m/s]
    double attitude[4];  // x, y, z, w
    double propellant;   // [kg]
    double maxAltitude;  // of the base [m]
};

void checkPin(const sim::Simulation& sim, const sim::vehicle::HopperDynamics& vehicle, const StateHash& hash,
              const FlightPin& pin) {
    const sim::vehicle::HopperState& s = vehicle.state();
    CHECK(sim.stepCount() == pin.steps);
    CHECK(hash.value == pin.trajectoryHash);
    for (int i = 0; i < 3; ++i) {
        CHECK(s.position[i] == pin.position[i]);
        CHECK(s.velocity[i] == pin.velocity[i]);
    }
    for (int i = 0; i < 4; ++i) {
        CHECK(s.attitude.coeffs()[i] == pin.attitude[i]);
    }
    CHECK(s.propellantMass == pin.propellant);
    CHECK(vehicle.maxAltitude() == pin.maxAltitude);
}

void runHopPin(fsw::LandingMode landing, bool gust, const FlightPin& pin, int expectedMode, int expectedResult) {
    sim::vehicle::HopScenarioOptions options;
    options.seed = 1;
    options.landing = landing;
    if (!gust) {
        options.weather.gusts.clear();
    }
    auto scenario = sim::vehicle::buildHopScenario(options);
    StateHash hash;
    while (!scenario.sim->halted() && scenario.sim->time() < 200.0) {
        scenario.sim->step();
        hash.add(scenario.vehicle->state());
    }
    CHECK(scenario.sim->halted());
    CHECK(static_cast<int>(scenario.fsw->computer().mode()) == expectedMode);
    CHECK(static_cast<int>(scenario.tower->result()) == expectedResult);
    checkPin(*scenario.sim, *scenario.vehicle, hash, pin);
}

void runDropPin(const sim::vehicle::DropScenarioOptions& options, const FlightPin& pin) {
    auto scenario = sim::vehicle::buildDropScenario(options);
    StateHash hash;
    while (!scenario.finished() && scenario.sim->time() < 200.0) {
        scenario.sim->step();
        hash.add(scenario.vehicle->state());
    }
    checkPin(*scenario.sim, *scenario.vehicle, hash, pin);
}

}  // namespace

TEST_CASE(catch_mode_flight_unchanged) {
    const FlightPin pin{44632u, 0xf7ecb8fbff7cde76ull,
        {0x1.5086be9232648p+5, -0x1.391bb20735bb4p-4, 0x1.8d3374fa2ad4p+5},
        {0x0p+0, 0x0p+0, 0x0p+0},
        {-0x1.874e5e4da1bfep-10, -0x1.ee4633e598e74p-12, -0x1.520379f2f4d04p-11, 0x1.ffffcfea6e415p-1},
        0x1.73628d3e7aa8ep+18, 0x1.f1d49d6e309a4p+7};
    runHopPin(fsw::LandingMode::Catch, true, pin, 10, 1);
}

TEST_CASE(catch_mode_no_gust_flight_unchanged) {
    const FlightPin pin{48342u, 0xf42bec31afae3ca2ull,
        {0x1.4ff4398e707a4p+5, -0x1.db97693f79a32p-5, 0x1.8d336cc7a53edp+5},
        {0x0p+0, 0x0p+0, 0x0p+0},
        {-0x1.294ad172fb2abp-10, 0x1.e5e34ecc9f5efp-11, -0x1.981d4abafdb1ap-13, 0x1.ffffdb609011p-1},
        0x1.6d902fcaa8ee4p+18, 0x1.f204029ca4a03p+7};
    runHopPin(fsw::LandingMode::Catch, false, pin, 10, 1);
}

TEST_CASE(pad_mode_trajectory_unchanged) {
    const FlightPin pin{59702u, 0xc1b500cd1e34e758ull,
        {-0x1.691ef71f63887p-2, -0x1.a37aa48404569p-2, 0x1.9fff47d30db9fp+3},
        {0x0p+0, 0x0p+0, 0x0p+0},
        {0x1.ae9da7a74a959p-12, -0x1.d59ac97866ec1p-10, -0x1.2f763ab8eec6bp-12, 0x1.ffffc5ece5625p-1},
        0x1.59b9967369545p+18, 0x1.f2263a0559407p+7};
    runHopPin(fsw::LandingMode::Pad, true, pin, 6, 0);
}

TEST_CASE(pad_mode_no_gust_trajectory_unchanged) {
    const FlightPin pin{62152u, 0x8b80861e58546de3ull,
        {-0x1.b51f1ea9dd2dep-2, -0x1.7481c629abfd8p-2, 0x1.9fffcf5917adep+3},
        {0x0p+0, 0x0p+0, 0x0p+0},
        {-0x1.041af08e358aep-11, -0x1.a5707a3d0c513p-11, -0x1.66cf60ae7fa53p-12, 0x1.ffffef10cf923p-1},
        0x1.568c56a7fc544p+18, 0x1.f213351807e82p+7};
    runHopPin(fsw::LandingMode::Pad, false, pin, 6, 0);
}

// Component aerodynamics (the base-first term must default to off).
TEST_CASE(drop_default_flight_unchanged) {
    sim::vehicle::DropScenarioOptions options;
    options.seed = 1;
    const FlightPin pin{38350u, 0xf752f201439d0ee7ull,
        {0x1.c4ff1e6658442p+8, 0x0p+0, 0x1.8fe54e316b44ap+6},
        {0x1.3a30e5dc9201fp+4, 0x0p+0, -0x1.509096c10850dp+6},
        {0x0p+0, 0x1.6f8980f89ba12p-1, 0x0p+0, 0x1.647496070ba74p-1},
        0x1.388p+14, 0x1.77p+11};
    runDropPin(options, pin);
}

TEST_CASE(drop_dispersed_10km_flight_unchanged) {
    sim::vehicle::DropScenarioOptions options;
    options.seed = 1;
    options.altitude = 10000.0;
    options.disperseAero = true;
    const FlightPin pin{56861u, 0xebd4139835811134ull,
        {-0x1.b20eb82b77f61p+8, 0x0p+0, 0x1.8fbaa59d4216ep+6},
        {-0x1.f3b630cc835d3p-2, 0x0p+0, -0x1.0ffd82bbcb93p+8},
        {0x0p+0, 0x1.d56aeca9dce6p-5, 0x0p+0, 0x1.ff28a2777cd32p-1},
        0x1.388p+14, 0x1.388p+13};
    runDropPin(options, pin);
}
