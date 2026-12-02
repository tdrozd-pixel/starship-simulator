// Flap data path (build order item 33 and slice D of docs/aero_component_model_plan.md): the flap
// position sensor, the HAL flap command and feedback through SimHal, and the flap_status packet.
// Physics, interfaces and determinism only.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <vector>

#include "TestFramework.hpp"
#include "fsw/Ccsds.hpp"
#include "fsw/GncTelemetry.hpp"
#include "sim/vehicle/FlightSoftwareModel.hpp"
#include "sim/vehicle/HopScenario.hpp"
#include "sim/vehicle/Sensors.hpp"

namespace {

using sim::vehicle::FlapFeedbackModel;
using sim::vehicle::FlapFeedbackMsg;
using sim::vehicle::FlapFeedbackSpec;
using sim::vehicle::HopperDynamics;
using sim::vehicle::HopperParams;
using sim::vehicle::HopperState;
using sim::vehicle::HopScenario;
using sim::vehicle::HopScenarioOptions;
using sim::vehicle::kDegToRad;
namespace aero = sim::vehicle::aero;
namespace channels = sim::vehicle::channels;

// One sensor on a vehicle whose flap angles the test sets directly.
struct SensorRig {
    HopperParams params;
    HopperDynamics vehicle;
    sim::Bus bus;
    FlapFeedbackModel model;
    const sim::Channel<FlapFeedbackMsg>* channel = nullptr;
    uint64_t step = 0;

    SensorRig(const FlapFeedbackSpec& spec, uint64_t seed)
        : vehicle(params, HopperDynamics::stateOnPad(params, Eigen::Vector3d::Zero(), Eigen::Quaterniond::Identity())),
          model("flap_feedback", 100.0, vehicle, spec, seed) {
        model.initialize(bus);
        channel = &bus.channel<FlapFeedbackMsg>(channels::kFlapFeedback);
    }
    void setAngles(double fwdL, double fwdR, double aftL, double aftR) {  // [rad]
        HopperState s = vehicle.state();
        s.flapAngle << fwdL, fwdR, aftL, aftR;
        vehicle.setState(s);
    }
    FlapFeedbackMsg sample() {
        const double t = 0.01 * static_cast<double>(step);
        model.update(sim::StepContext{t, 0.01, step});
        ++step;
        return channel->latest().data;
    }
};

}  // namespace

TEST_CASE(flap_feedback_ideal_is_exact_truth_without_latency) {
    FlapFeedbackSpec spec;
    spec.ideal = true;
    spec.failed[aero::kFlapAftL] = true;  // ignored when ideal
    SensorRig rig(spec, 11);
    for (int k = 0; k < 5; ++k) {
        rig.setAngles(0.1 + 0.01 * k, 0.2, 0.3, 0.4 - 0.01 * k);
        const FlapFeedbackMsg m = rig.sample();
        for (int i = 0; i < aero::kFlapCount; ++i) {
            CHECK(m.valid[i]);
            CHECK(m.angle[i] == rig.vehicle.state().flapAngle[i]);
        }
    }
}

TEST_CASE(flap_feedback_has_one_sample_of_latency) {
    FlapFeedbackSpec spec;
    spec.noiseSigma = 0.0;
    spec.biasSigma = 0.0;
    spec.quantum = 0.0;
    SensorRig rig(spec, 11);
    rig.setAngles(0.1, 0.2, 0.3, 0.4);
    CHECK(rig.sample().angle[0] == 0.1);  // the first sample has nothing older
    rig.setAngles(0.5, 0.6, 0.7, 0.8);
    const FlapFeedbackMsg second = rig.sample();
    CHECK(second.angle[0] == 0.1 && second.angle[3] == 0.4);
    const FlapFeedbackMsg third = rig.sample();
    CHECK(third.angle[0] == 0.5 && third.angle[3] == 0.8);
}

TEST_CASE(flap_feedback_noise_bias_and_quantization) {
    const FlapFeedbackSpec spec;
    SensorRig rig(spec, 42);
    const double truth[aero::kFlapCount] = {0.30, 0.55, 0.80, 1.05};
    rig.setAngles(truth[0], truth[1], truth[2], truth[3]);
    constexpr int kSamples = 4000;
    double sum[aero::kFlapCount] = {};
    double sumSq[aero::kFlapCount] = {};
    bool quantized = true;
    for (int k = 0; k < kSamples; ++k) {
        const FlapFeedbackMsg m = rig.sample();
        for (int i = 0; i < aero::kFlapCount; ++i) {
            const double counts = m.angle[i] / spec.quantum;
            quantized = quantized && std::abs(counts - std::round(counts)) < 1e-6;
            const double e = m.angle[i] - truth[i];
            sum[i] += e;
            sumSq[i] += e * e;
        }
    }
    CHECK(quantized);
    double largestBias = 0.0;
    for (int i = 0; i < aero::kFlapCount; ++i) {
        const double mean = sum[i] / kSamples;
        const double sigma = std::sqrt(std::max(0.0, sumSq[i] / kSamples - mean * mean));
        CHECK_NEAR(sigma, spec.noiseSigma, 0.1 * spec.noiseSigma);
        CHECK(std::abs(mean) < 4.0 * spec.biasSigma);  // a turn-on bias, constant over the run
        largestBias = std::max(largestBias, std::abs(mean));
    }
    CHECK(largestBias > 10.0 * spec.noiseSigma / std::sqrt(static_cast<double>(kSamples)));
}

TEST_CASE(flap_feedback_is_deterministic_and_a_failure_changes_only_its_sensor) {
    const FlapFeedbackSpec healthy;
    FlapFeedbackSpec broken;
    broken.failed[aero::kFlapFwdR] = true;
    SensorRig a(healthy, 7);
    SensorRig b(healthy, 7);
    SensorRig c(broken, 7);
    SensorRig d(healthy, 8);
    bool same = true;
    bool othersSame = true;
    bool failedInvalid = true;
    bool differentSeedDiffers = false;
    for (int k = 0; k < 200; ++k) {
        const FlapFeedbackMsg ma = a.sample();
        const FlapFeedbackMsg mb = b.sample();
        const FlapFeedbackMsg mc = c.sample();
        const FlapFeedbackMsg md = d.sample();
        for (int i = 0; i < aero::kFlapCount; ++i) {
            same = same && ma.angle[i] == mb.angle[i] && ma.valid[i] == mb.valid[i];
            differentSeedDiffers = differentSeedDiffers || ma.angle[i] != md.angle[i];
            if (i == aero::kFlapFwdR) {
                failedInvalid = failedInvalid && !mc.valid[i] && mc.angle[i] == 0.0;
            } else {
                othersSame = othersSame && mc.valid[i] && mc.angle[i] == ma.angle[i];
            }
        }
    }
    CHECK(same);
    CHECK(othersSame);
    CHECK(failedInvalid);
    CHECK(differentSeedDiffers);
}

namespace {

template <typename T>
const T& latest(HopScenario& s, const char* name) {
    return s.sim->bus().channel<T>(name).latest().data;
}

}  // namespace

// The flap sensor has its own RNG stream: whatever it draws, every other sensor sample and the
// flight are bit-identical. The ideal sensor draws nothing, the modeled one draws every update.
TEST_CASE(flap_feedback_does_not_change_other_sensors_or_the_flight) {
    namespace sv = sim::vehicle;
    HopScenarioOptions modeled;
    modeled.seed = 5;
    HopScenarioOptions ideal = modeled;
    ideal.flapFeedback.ideal = true;
    HopScenario a = sv::buildHopScenario(modeled);
    HopScenario b = sv::buildHopScenario(ideal);
    bool sensorsSame = true;
    bool flapsDiffer = false;
    bool neverCommanded = true;
    while (a.sim->time() < 30.0 && !a.sim->halted()) {
        a.sim->step();
        b.sim->step();
        const auto& ia = latest<sv::ImuMsg>(a, channels::kImu);
        const auto& ib = latest<sv::ImuMsg>(b, channels::kImu);
        const auto& ha = latest<sv::AltimeterMsg>(a, channels::kAltimeter);
        const auto& hb = latest<sv::AltimeterMsg>(b, channels::kAltimeter);
        const auto& na = latest<sv::GnssMsg>(a, channels::kGnss);
        const auto& nb = latest<sv::GnssMsg>(b, channels::kGnss);
        const auto& ga = latest<sv::GimbalFeedbackMsg>(a, channels::kGimbalFeedback);
        const auto& gb = latest<sv::GimbalFeedbackMsg>(b, channels::kGimbalFeedback);
        const auto& ea = latest<sv::EngineFeedbackMsg>(a, channels::kEngineFeedback);
        const auto& eb = latest<sv::EngineFeedbackMsg>(b, channels::kEngineFeedback);
        sensorsSame = sensorsSame && ia.specificForce == ib.specificForce && ia.angularRate == ib.angularRate &&
                      ha.range == hb.range && ha.valid == hb.valid && na.latitude == nb.latitude &&
                      na.longitude == nb.longitude && na.height == nb.height && na.velocityEnu == nb.velocityEnu &&
                      na.satellitesUsed == nb.satellitesUsed;
        for (int i = 0; i < sv::kSeaLevelEngineCount; ++i) {
            sensorsSame = sensorsSame && ga.pitch[i] == gb.pitch[i] && ga.yaw[i] == gb.yaw[i];
        }
        for (int i = 0; i < sv::kEngineCount; ++i) {
            sensorsSame = sensorsSame && ea.throttle[i] == eb.throttle[i];
        }
        const auto& fa = latest<FlapFeedbackMsg>(a, channels::kFlapFeedback);
        const auto& fb = latest<FlapFeedbackMsg>(b, channels::kFlapFeedback);
        for (int i = 0; i < aero::kFlapCount; ++i) {
            flapsDiffer = flapsDiffer || fa.angle[i] != fb.angle[i];
        }
        // The hop flight software does not command the flaps: they stay at the default angle.
        const auto& cmd = latest<sv::ActuatorCommandMsg>(a, channels::kActuatorCmd);
        neverCommanded = neverCommanded && !cmd.flapsCommanded;
        for (int i = 0; i < aero::kFlapCount; ++i) {
            neverCommanded = neverCommanded &&
                             a.vehicle->state().flapAngle[i] == a.vehicle->params().flapDefaultAngle;
        }
    }
    CHECK(sensorsSame);
    CHECK(flapsDiffer);
    CHECK(neverCommanded);
    const HopperState& x = a.vehicle->state();
    const HopperState& y = b.vehicle->state();
    CHECK(x.position == y.position && x.velocity == y.velocity && x.attitude.coeffs() == y.attitude.coeffs() &&
          x.angularRate == y.angularRate && x.propellantMass == y.propellantMass);
}

TEST_CASE(sim_hal_carries_the_flap_command_and_feedback) {
    namespace sv = sim::vehicle;
    sim::Bus bus;
    sv::SimHal hal;
    hal.bind(bus);
    const auto& commands = bus.channel<sv::ActuatorCommandMsg>(channels::kActuatorCmd);

    CHECK(!fsw::ActuatorCommand{}.flapsCommanded);
    hal.commandActuators(fsw::ActuatorCommand{});
    CHECK(!commands.latest().data.flapsCommanded);
    fsw::ActuatorCommand command;
    command.flapsCommanded = true;
    for (int i = 0; i < fsw::kFlapCount; ++i) {
        command.flapAngle[i] = 0.1 * (i + 1);
    }
    hal.commandActuators(command);
    CHECK(commands.latest().data.flapsCommanded);
    for (int i = 0; i < fsw::kFlapCount; ++i) {
        CHECK(commands.latest().data.flapAngle[i] == 0.1 * (i + 1));
    }

    const fsw::FlapFeedbackSample none = hal.readFlapFeedback();  // nothing published yet
    for (int i = 0; i < fsw::kFlapCount; ++i) {
        CHECK(!none.valid[i]);
    }
    FlapFeedbackMsg msg;
    for (int i = 0; i < aero::kFlapCount; ++i) {
        msg.valid[i] = i != aero::kFlapAftR;
        msg.angle[i] = 0.2 * (i + 1);
    }
    bus.channel<FlapFeedbackMsg>(channels::kFlapFeedback).publish(msg, 1.25);
    const fsw::FlapFeedbackSample sample = hal.readFlapFeedback();
    CHECK(sample.stamp == 1.25);
    for (int i = 0; i < fsw::kFlapCount; ++i) {
        CHECK(sample.valid[i] == msg.valid[i]);
        CHECK(sample.angle[i] == msg.angle[i]);
    }
}

namespace {

class FlapPacketHal final : public fsw::Hal {
public:
    double timeSec() const override { return 0.0; }
    fsw::ImuSample readImu() override { return {}; }
    fsw::AltimeterSample readAltimeter() override { return {}; }
    fsw::GnssSample readGnss() override { return {}; }
    fsw::GimbalFeedbackSample readGimbalFeedback() override { return {}; }
    fsw::EngineFeedbackSample readEngineFeedback() override { return {}; }
    fsw::FlapFeedbackSample readFlapFeedback() override { return {}; }
    fsw::RcsFeedbackSample readRcsFeedback() override { return {}; }
    void commandActuators(const fsw::ActuatorCommand&) override {}
    void publishTelemetry(const fsw::Telemetry&) override {}
    void downlink(const uint8_t* packet, std::size_t length) override {
        if (fsw::ccsds::readPrimaryHeader(packet).apid == fsw::apid::kFlapStatus) {
            last.assign(packet, packet + length);
            ++count;
        }
    }
    std::vector<uint8_t> last;
    int count = 0;
};

}  // namespace

// Byte layout from docs/telemetry/gnc_packets.md: u8 commanded, 3 pad, then per flap
// u8 valid, 3 pad, f32 command, f32 angle.
TEST_CASE(flap_status_packet_contents) {
    namespace ccsds = fsw::ccsds;
    fsw::GncTelemetry telemetry;
    FlapPacketHal hal;
    fsw::GncTelemetryInput in;
    for (int i = 0; i < fsw::kFlapCount; ++i) {
        in.flaps.valid[i] = i != 2;
        in.flaps.angle[i] = 0.25 * (i + 1);
        in.command.flapAngle[i] = 0.125 * (i + 1);
    }
    for (uint32_t cycle = 0; cycle < 100; ++cycle) {
        telemetry.emit(hal, in, cycle, 0.01 * cycle);
    }
    CHECK(hal.count == 10);  // 10 Hz
    CHECK(hal.last.size() == ccsds::kHeaderSize + 52);
    if (hal.last.size() != ccsds::kHeaderSize + 52) {
        return;
    }
    const uint8_t* user = hal.last.data() + ccsds::kHeaderSize;
    CHECK(user[0] == 0);  // not commanded
    for (int i = 0; i < fsw::kFlapCount; ++i) {
        const uint8_t* record = user + 4 + 12 * i;
        CHECK(record[0] == (i != 2 ? 1 : 0));
        CHECK(ccsds::readF32(record + 4) == 0.0F);  // command is zeroed while not commanded
        CHECK(ccsds::readF32(record + 8) == static_cast<float>(0.25 * (i + 1)));
    }
    in.command.flapsCommanded = true;
    telemetry.emit(hal, in, 100, 1.0);
    user = hal.last.data() + ccsds::kHeaderSize;
    CHECK(user[0] == 1);
    for (int i = 0; i < fsw::kFlapCount; ++i) {
        CHECK(ccsds::readF32(user + 4 + 12 * i + 4) == static_cast<float>(0.125 * (i + 1)));
    }
}
