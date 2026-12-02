// 10 km flight integration: mode names and numbering, the hop never enters the new modes, the
// flight computer's mode sequence and guards against a fake HAL, determinism of the closed loop,
// start-state hooks, and that the downlink and video link do not change the flight. Physics,
// interfaces and determinism only: no flight performance tests (tests/CLAUDE.md).
#include <cmath>
#include <cstring>
#include <vector>

#include "TestFramework.hpp"
#include "fsw/HopFlightComputer.hpp"
#include "sim/vehicle/HopScenario.hpp"

namespace {

using sim::vehicle::Flight10kStart;
using sim::vehicle::HopScenarioOptions;

// A flight computer on a stationary pad: constant IMU, optional RTK or standalone GNSS at the target.
class PadHal final : public fsw::Hal {
public:
    double timeSec() const override { return time; }
    fsw::ImuSample readImu() override {
        fsw::ImuSample s;
        s.stamp = time;
        s.valid = true;
        s.specificForce[2] = 9.80665;
        return s;
    }
    fsw::AltimeterSample readAltimeter() override { return {}; }
    fsw::GnssSample readGnss() override {
        fsw::GnssSample g;
        g.valid = fixType != fsw::GnssFixType::None;
        // A 10 Hz receiver at the target (the origin of the target frame).
        g.stamp = std::floor(time * 10.0) / 10.0;
        g.fixTime = g.stamp - 0.05;
        g.fixType = fixType;
        g.latitude = target.latitude;
        g.longitude = target.longitude;
        g.height = target.height + 46.0;  // antenna 46 m up
        g.horizontalSigma = 0.02;
        g.verticalSigma = 0.04;
        return g;
    }
    fsw::GimbalFeedbackSample readGimbalFeedback() override { return {}; }
    fsw::EngineFeedbackSample readEngineFeedback() override { return {}; }
    fsw::FlapFeedbackSample readFlapFeedback() override { return {}; }
    fsw::RcsFeedbackSample readRcsFeedback() override { return {}; }
    void commandActuators(const fsw::ActuatorCommand& value) override { command = value; }
    void publishTelemetry(const fsw::Telemetry&) override {}
    void downlink(const uint8_t*, std::size_t) override {}

    double time = 0.0;
    fsw::GnssFixType fixType = fsw::GnssFixType::RtkFixed;
    fsw::GeodeticPosition target{0.45, -1.7, 10.0};
    fsw::ActuatorCommand command;
};

fsw::HopConfig padConfig(const fsw::GeodeticPosition& target) {
    fsw::HopConfig c;
    c.profile = fsw::FlightProfile::Flight10k;
    c.target = target;
    c.ship.target = target;
    c.shipCalibrationTime = 10.0;  // short, only the order of events is checked
    c.ship.sensors.imuPosition = {0.0, 0.0, 23.8};
    c.ship.sensors.gnssAntenna = {0.0, 0.0, 46.0};
    c.imuPosition[2] = 23.8;
    c.gnssAntennaPosition[2] = 46.0;
    return c;
}

// Cycles until the mode changes; returns the time of the change or -1.
double runUntilModeChange(PadHal& hal, fsw::HopFlightComputer& fc, double seconds) {
    const fsw::HopMode first = fc.mode();
    for (int i = 0; i < static_cast<int>(seconds * 100.0); ++i) {
        hal.time = i * 0.01;
        fc.tick();
        if (fc.mode() != first) {
            return hal.time;
        }
    }
    return -1.0;
}

// FNV-1a over the doubles of the truth state, to compare runs bit for bit.
std::uint64_t hashState(const sim::vehicle::HopperState& s, std::uint64_t h) {
    auto mix = [&h](double v) {
        std::uint64_t bits;
        std::memcpy(&bits, &v, sizeof bits);
        h = (h ^ bits) * 1099511628211ull;
    };
    for (int i = 0; i < 3; ++i) {
        mix(s.position[i]);
        mix(s.velocity[i]);
        mix(s.angularRate[i]);
    }
    mix(s.attitude.w());
    mix(s.attitude.x());
    mix(s.attitude.y());
    mix(s.attitude.z());
    mix(s.propellantMass);
    for (int i = 0; i < 4; ++i) {
        mix(s.flapAngle[i]);
    }
    mix(s.rcsGas[0]);
    mix(s.rcsGas[1]);
    return h;
}

std::uint64_t runHash(const HopScenarioOptions& options, double seconds, int sampleEvery) {
    auto scenario = sim::vehicle::buildHopScenario(options);
    std::uint64_t h = 1469598103934665603ull;
    const int steps = static_cast<int>(seconds * 1000.0);
    for (int i = 0; i < steps; ++i) {
        scenario.sim->step();
        if (i % sampleEvery == 0) {
            h = hashState(scenario.vehicle->state(), h);
            h = (h ^ static_cast<std::uint64_t>(scenario.fsw->computer().mode())) * 1099511628211ull;
            // What the flight software believes depends on the sensor noise (the truth on the pad does not).
            const fsw::ShipFlightStatus& st = scenario.fsw->computer().shipStatus();
            for (int k = 0; k < 4; ++k) {
                std::uint64_t bits;
                std::memcpy(&bits, &st.navAttitude[k], sizeof bits);
                h = (h ^ bits) * 1099511628211ull;
            }
        }
    }
    return h;
}

struct CountingSink final : sim::vehicle::TelemetrySink {
    void deliver(const uint8_t*, std::size_t, double) noexcept override { ++count; }
    std::size_t count = 0;
};

}  // namespace

TEST_CASE(every_flight_mode_has_a_name_and_numbers_are_stable) {
    // Values of the hop modes never change; the 10 km flight modes are 11 to 15.
    CHECK(static_cast<int>(fsw::HopMode::Caught) == 10);
    CHECK(static_cast<int>(fsw::HopMode::AscentPitchover) == 11);
    CHECK(static_cast<int>(fsw::HopMode::Coast) == 12);
    CHECK(static_cast<int>(fsw::HopMode::Glide) == 13);
    CHECK(static_cast<int>(fsw::HopMode::Flip) == 14);
    CHECK(static_cast<int>(fsw::HopMode::LandingBurn) == 15);
    for (int mode = 0; mode <= 15; ++mode) {
        if (mode == 3) {
            continue;  // retired Hover
        }
        CHECK(std::strcmp(fsw::toString(static_cast<fsw::HopMode>(mode)), "Unknown") != 0);
    }
}

TEST_CASE(the_hop_never_enters_the_ten_km_modes) {
    HopScenarioOptions options;  // the C++ default is the old hop
    CHECK(options.flight == fsw::FlightProfile::Hop);
    auto scenario = sim::vehicle::buildHopScenario(options);
    CHECK(scenario.fsw->computer().profile() == fsw::FlightProfile::Hop);
    bool saw[16] = {};
    while (!scenario.sim->halted() && scenario.sim->time() < 120.0) {
        scenario.sim->step();
        const int mode = static_cast<int>(scenario.fsw->computer().mode());
        CHECK(mode >= 0 && mode <= 10);
        saw[mode] = true;
    }
    CHECK(saw[static_cast<int>(fsw::HopMode::Ascent)]);
    CHECK(!scenario.fsw->computer().shipStatus().active);
}

TEST_CASE(ten_km_flight_waits_for_the_pad_calibration_and_an_rtk_fix_before_ignition) {
    PadHal hal;
    fsw::HopFlightComputer fc(hal, padConfig(hal.target));
    const double t = runUntilModeChange(hal, fc, 30.0);
    CHECK(fc.mode() == fsw::HopMode::Ignition);
    CHECK(t >= 9.9);  // not before the calibration time (10 s)
    CHECK(t < 15.0);
}

TEST_CASE(ten_km_flight_does_not_ignite_without_an_rtk_fix) {
    PadHal hal;
    hal.fixType = fsw::GnssFixType::Standalone;
    fsw::HopFlightComputer fc(hal, padConfig(hal.target));
    CHECK(runUntilModeChange(hal, fc, 30.0) < 0.0);
    CHECK(fc.mode() == fsw::HopMode::Prelaunch);

    PadHal none;
    none.fixType = fsw::GnssFixType::None;
    fsw::HopFlightComputer blind(none, padConfig(none.target));
    CHECK(runUntilModeChange(none, blind, 30.0) < 0.0);
    CHECK(blind.mode() == fsw::HopMode::Prelaunch);
}

TEST_CASE(ten_km_prelaunch_commands_no_engines_and_no_rcs) {
    PadHal hal;
    fsw::HopFlightComputer fc(hal, padConfig(hal.target));
    for (int i = 0; i < 500; ++i) {
        hal.time = i * 0.01;
        fc.tick();
    }
    for (const fsw::EngineCommand& e : hal.command.engines) {
        CHECK(!e.on);
    }
    for (bool open : hal.command.rcsOpen) {
        CHECK(!open);
    }
}

TEST_CASE(ten_km_flight_options_fly_the_documented_vehicle) {
    const HopScenarioOptions o = sim::vehicle::flight10kOptions();
    CHECK(o.flight == fsw::FlightProfile::Flight10k);
    CHECK(o.vehicle.aeroModel == sim::vehicle::AeroModelType::Component);
    CHECK(o.vehicle.massModel == sim::vehicle::MassModelType::TwoTank);
    CHECK(o.vehicle.rcs.enabled);
    CHECK(o.vehicle.hullContact);
    CHECK(o.vehicle.aero.baseFirstPotentialScale == 1.0);
    CHECK(o.imu.mounted);
    CHECK(o.weather.gusts.empty());
    CHECK(o.landing == fsw::LandingMode::Catch);
    CHECK_NEAR(o.vehicle.initialPropellant, 270000.0, 1e-9);
    // The C++ defaults of the hop options are untouched.
    const HopScenarioOptions hop;
    CHECK(hop.flight == fsw::FlightProfile::Hop);
    CHECK(hop.weather.gusts.size() == 1);
    CHECK(!hop.vehicle.rcs.enabled);
}

TEST_CASE(ten_km_first_thirty_seconds_are_deterministic_bit_for_bit) {
    HopScenarioOptions options = sim::vehicle::flight10kOptions();
    options.seed = 7;
    const std::uint64_t a = runHash(options, 30.0, 50);
    const std::uint64_t b = runHash(options, 30.0, 50);
    CHECK(a == b);
    options.seed = 8;
    CHECK(runHash(options, 30.0, 50) != a);  // the sensors and the wind draw from the seed
}

TEST_CASE(start_state_hooks_are_reproducible_and_start_in_their_mode) {
    const struct {
        Flight10kStart start;
        fsw::HopMode mode;
    } cases[] = {{Flight10kStart::Apogee, fsw::HopMode::Coast},
                 {Flight10kStart::Glide, fsw::HopMode::Coast},
                 {Flight10kStart::PreFlip, fsw::HopMode::Coast},
                 {Flight10kStart::PostFlip, fsw::HopMode::LandingBurn}};
    for (const auto& c : cases) {
        HopScenarioOptions options = sim::vehicle::flight10kOptions(c.start);
        options.seed = 3;
        auto scenario = sim::vehicle::buildHopScenario(options);
        CHECK(scenario.fsw->computer().mode() == c.mode);
        CHECK(scenario.vehicle->basePosition().z() > 1000.0);
        CHECK(options.start == c.start);
        CHECK(runHash(options, 5.0, 100) == runHash(options, 5.0, 100));
    }
}

TEST_CASE(downlink_and_video_link_do_not_change_the_ten_km_flight) {
    HopScenarioOptions options = sim::vehicle::flight10kOptions(Flight10kStart::Glide);
    options.seed = 4;
    options.videoLink = false;
    const std::uint64_t bare = runHash(options, 8.0, 100);

    CountingSink sink;
    options.telemetrySink = &sink;
    options.videoLink = true;
    const std::uint64_t full = runHash(options, 8.0, 100);
    CHECK(full == bare);
    CHECK(sink.count > 0);
}

TEST_CASE(truth_snapshot_marks_a_hull_impact_as_crashed) {
    // Dropping a hull-contact vehicle from low altitude on its side: the publisher reports crashed.
    struct Sink final : sim::vehicle::TruthSnapshotSink {
        void push(const sim::vehicle::TruthSnapshot& s) noexcept override { last = s; }
        sim::vehicle::TruthSnapshot last;
    } sink;
    HopScenarioOptions options = sim::vehicle::flight10kOptions(Flight10kStart::PreFlip);
    options.snapshotSink = &sink;
    options.idealSensors = true;
    auto scenario = sim::vehicle::buildHopScenario(options);
    // Teleport the belly flop to 60 m above the ground, falling.
    sim::vehicle::HopperState s = scenario.vehicle->state();
    s.position.z() = 60.0;
    s.velocity = Eigen::Vector3d(0.0, 0.0, -60.0);
    scenario.vehicle->setState(s);
    for (int i = 0; i < 3000 && !scenario.vehicle->hullImpact().occurred; ++i) {
        scenario.sim->step();
    }
    CHECK(scenario.vehicle->hullImpact().occurred);
    scenario.sim->step();
    scenario.sim->step();
    for (int i = 0; i < 20; ++i) {
        scenario.sim->step();
    }
    CHECK((sink.last.flags & sim::vehicle::kSnapCrashed) != 0);
}
