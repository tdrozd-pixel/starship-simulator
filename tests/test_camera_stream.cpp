// Camera stream server side: wire format, JSON messages, ring and run markers
// (docs/protocol/camera_stream.md). The sockets are covered by tools/e2e/server_smoke.py.

#include "TestFramework.hpp"

#if SIM_HAVE_SERVER

#include <array>
#include <chrono>
#include <cstdint>
#include <string>
#include <thread>
#include <vector>

#include "sim/server/JsonMessages.hpp"
#include "sim/server/SceneRing.hpp"
#include "sim/server/SceneWireFormat.hpp"
#include "sim/server/SimRunner.hpp"
#include "sim/server/SnapshotRing.hpp"
#include "sim/server/TelemetryRing.hpp"
#include "sim/server/VideoOutageArg.hpp"

namespace {

using namespace sim::server;
using sim::vehicle::SceneFrame;
using Clock = std::chrono::steady_clock;

bool contains(const std::string& text, const std::string& part) { return text.find(part) != std::string::npos; }

}  // namespace

TEST_CASE(scene_frame_wire_matches_golden_bytes) {
    SceneFrame f;
    f.runId = 0x01020304u;
    f.linkId = 1;
    f.engineRunMask = 0x25;
    f.flags = 0x05;  // caught and touchdown
    f.frameSeq = 0x0A0B0C0Du;
    f.cameraOkMask = 0x1FF;
    f.captureTime = 12.04;
    f.receiveTime = 12.29;
    const double position[3] = {1.5, -2.25, 100.125};
    const double attitude[4] = {0.5, -0.5, 0.25, -0.75};
    const double throttle[6] = {0.4, 0.5, 0.6, 0.125, 0.0, 1.0};
    const double pitch[3] = {0.01, -0.02, 0.03};
    const double yaw[3] = {-0.04, 0.05, -0.06};
    for (int i = 0; i < 3; ++i) {
        f.position[i] = position[i];
        f.gimbalPitch[i] = pitch[i];
        f.gimbalYaw[i] = yaw[i];
    }
    for (int i = 0; i < 4; ++i) {
        f.attitude[i] = attitude[i];
    }
    for (int i = 0; i < 6; ++i) {
        f.engineThrottle[i] = throttle[i];
    }
    f.armAngle[0] = 0.25;
    f.armAngle[1] = 0.4375;
    const double flaps[4] = {0.75, 1.25, -0.5, 0.1};  // fwd L, fwd R, aft L, aft R
    for (int i = 0; i < 4; ++i) {
        f.flapAngle[i] = flaps[i];
    }

    // Packed independently with Python struct from the offsets of the protocol table.
    constexpr uint8_t kGolden[160] = {
        0x53, 0x43, 0x41, 0x4D, 0x01, 0x00, 0x01, 0x00, 0x04, 0x03, 0x02, 0x01,
        0x01, 0x25, 0x05, 0x00, 0x0D, 0x0C, 0x0B, 0x0A, 0xFF, 0x01, 0x00, 0x00,
        0x14, 0xAE, 0x47, 0xE1, 0x7A, 0x14, 0x28, 0x40, 0x14, 0xAE, 0x47, 0xE1,
        0x7A, 0x94, 0x28, 0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xF8, 0x3F,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02, 0xC0, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x08, 0x59, 0x40, 0x00, 0x00, 0x00, 0x3F, 0x00, 0x00, 0x00, 0xBF,
        0x00, 0x00, 0x80, 0x3E, 0x00, 0x00, 0x40, 0xBF, 0xCD, 0xCC, 0xCC, 0x3E,
        0x00, 0x00, 0x00, 0x3F, 0x9A, 0x99, 0x19, 0x3F, 0x00, 0x00, 0x00, 0x3E,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x80, 0x3F, 0x0A, 0xD7, 0x23, 0x3C,
        0x0A, 0xD7, 0xA3, 0xBC, 0x8F, 0xC2, 0xF5, 0x3C, 0x0A, 0xD7, 0x23, 0xBD,
        0xCD, 0xCC, 0x4C, 0x3D, 0x8F, 0xC2, 0x75, 0xBD, 0x00, 0x00, 0x80, 0x3E,
        0x00, 0x00, 0xE0, 0x3E, 0x00, 0x00, 0x40, 0x3F, 0x00, 0x00, 0xA0, 0x3F,
        0x00, 0x00, 0x00, 0xBF, 0xCD, 0xCC, 0xCC, 0x3D, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00,
    };
    static_assert(kSceneFrameWireSize == 160);
    static_assert(sizeof(WireSceneFrame) == 160);
    WireSceneFrame w;
    w.fill(0xEE);  // the encoder must write every byte, reserved ones included
    encodeSceneFrame(f, w);
    for (std::size_t i = 0; i < w.size(); ++i) {
        if (w[i] != kGolden[i]) {
            ::test::reportFailure(__FILE__, __LINE__, "golden mismatch at byte " + std::to_string(i));
        }
    }
    // Undefined mask and flag bits never reach the wire.
    f.engineRunMask = 0xFF;
    f.flags = 0xFF;
    encodeSceneFrame(f, w);
    CHECK(w[13] == 0x3F);
    CHECK(w[14] == 0x07);
}

TEST_CASE(camera_hello_content) {
    HelloInfo info;
    info.runId = 3;
    info.timeScale = 0.5;
    sim::vehicle::HopperParams vehicle;
    vehicle.catchPinHeight = 31.0;  // the height of the protocol document's table
    const std::string hello =
        makeCameraHello(info, sim::vehicle::defaultVideoLinks(), sim::vehicle::cameraCatalog(vehicle));
    CHECK(contains(hello, "\"id\":\"pin_left\",\"name\":\"Pin left\",\"link\":0,\"mount\":\"body\","
                          "\"position\":[0,4.8,36],\"target\":[0,7,31]"));
    CHECK(contains(hello, "{\"type\":\"hello\",\"stream\":\"camera\",\"protocol\":1,\"runId\":3,\"timeScale\":0.5,"
                          "\"frameRateHz\":25,"));
    CHECK(contains(hello, "\"links\":[{\"id\":0,\"name\":\"vehicle\",\"frozenAfter\":0.2,\"noSignalAfter\":2},"
                          "{\"id\":1,\"name\":\"ground\",\"frozenAfter\":0.2,\"noSignalAfter\":2}]"));
    CHECK(contains(hello, "{\"index\":0,\"id\":\"engine_bay_a\",\"name\":\"Engine bay A\",\"link\":0,\"mount\":\"body\","
                          "\"position\":[3.69,0.65,2.8],\"target\":[0,0,1.7],\"up\":[0,0,1],\"vfovDeg\":75,\"near\":0.05,"
                          "\"far\":8000,\"width\":960,\"height\":540,\"track\":false,\"presets\":[\"prop\"]}"));
    CHECK(contains(hello, "{\"index\":8,\"id\":\"tracker\",\"name\":\"Tracker\",\"link\":1,\"mount\":\"world\","
                          "\"position\":[-900,-1200,15],\"target\":[0,0,26],\"up\":[0,0,1],\"vfovDeg\":5,\"near\":2,"
                          "\"far\":8000,\"width\":960,\"height\":540,\"track\":true,\"presets\":[\"flight\"]}"));
    CHECK(contains(hello, "\"presets\":[\"flight\",\"prop\",\"gnc\",\"struct\"]"));
    // The vehicle and tower objects are the ones of the truth hello, byte for byte.
    const std::string truth = makeHello(info);
    const auto object = [](const std::string& text, const std::string& key) {
        const std::size_t start = text.find("\"" + key + "\":{");
        return start == std::string::npos ? std::string() : text.substr(start, text.find('}', start) - start + 1);
    };
    CHECK(!object(truth, "vehicle").empty() && object(truth, "vehicle") == object(hello, "vehicle"));
    CHECK(!object(truth, "tower").empty() && object(truth, "tower") == object(hello, "tower"));
    CHECK(hello.front() == '{' && hello.back() == '}');
    CHECK(makeRunEnded(3) == "{\"type\":\"run_ended\",\"runId\":3}");
}

TEST_CASE(camera_hello_last_frame_age_is_per_link_and_optional) {
    HelloInfo info;
    const auto links = sim::vehicle::defaultVideoLinks();
    const auto cameras = sim::vehicle::cameraCatalog(sim::vehicle::HopperParams{});
    // No frame replayed (the default): the field is absent, never null or zero.
    CHECK(!contains(makeCameraHello(info, links, cameras), "lastFrameAge"));
    ReplayAges ages;
    ages[0] = 12.5;  // [s] a link dead for a while
    ages[1] = 0.0;
    CHECK(contains(makeCameraHello(info, links, cameras, ages),
                   "\"links\":[{\"id\":0,\"name\":\"vehicle\",\"frozenAfter\":0.2,\"noSignalAfter\":2,\"lastFrameAge\":12.5},"
                   "{\"id\":1,\"name\":\"ground\",\"frozenAfter\":0.2,\"noSignalAfter\":2,\"lastFrameAge\":0}]"));
    ages[0].reset();
    ages[1] = 0.03125;
    CHECK(contains(makeCameraHello(info, links, cameras, ages),
                   "\"links\":[{\"id\":0,\"name\":\"vehicle\",\"frozenAfter\":0.2,\"noSignalAfter\":2},"
                   "{\"id\":1,\"name\":\"ground\",\"frozenAfter\":0.2,\"noSignalAfter\":2,\"lastFrameAge\":0.03125}]"));
}

TEST_CASE(video_outage_argument_parsing) {
    const auto ok = parseVideoOutage("ground:20:5.5");
    CHECK(ok.has_value());
    CHECK(ok && ok->linkId == 1 && ok->outage.start == 20.0 && ok->outage.duration == 5.5);
    const auto vehicle = parseVideoOutage("vehicle:0:0.04");
    CHECK(vehicle && vehicle->linkId == 0 && vehicle->outage.start == 0.0 && vehicle->outage.duration == 0.04);
    for (const char* bad : {"", "ground", "ground:1", "ground:1:", "ground::1", ":1:1", "radio:1:1", "Ground:1:1",
                            "ground:-1:1", "ground:1:0", "ground:1:-2", "ground:1:1:1", "ground:a:1", "ground:1:1s",
                            "ground:nan:1", "ground:1:inf", "ground: 1:1", "ground:1 :1"}) {
        if (parseVideoOutage(bad).has_value()) {
            ::test::reportFailure(__FILE__, __LINE__, std::string("accepted: ") + bad);
        }
    }
}

TEST_CASE(scene_ring_orders_and_is_bounded) {
    SceneRing ring;
    SceneItem item;
    SceneItem out;
    CHECK(!ring.tryPop(out));
    for (uint32_t i = 0; i < SceneRing::kCapacity; ++i) {
        item.frame.frameSeq = i;
        CHECK(ring.tryPush(item));
    }
    item.frame.frameSeq = 999999;
    CHECK(!ring.tryPush(item));  // full: never overwrites, never blocks
    for (uint32_t i = 0; i < SceneRing::kCapacity; ++i) {
        CHECK(ring.tryPop(out));
        CHECK(out.frame.frameSeq == i);
    }
    CHECK(!ring.tryPop(out));
}

TEST_CASE(runner_orders_camera_run_markers_and_frames) {
    SnapshotRing ring;
    TelemetryRing tring;
    SceneRing scene;
    SimRunnerConfig config;
    config.timeScale = 50.0;
    config.maxSimTime = 6.0;  // a short run that finishes
    config.autostart = true;
    SimRunner runner(config, ring, tring, &scene);
    runner.start();

    std::vector<SceneItem> seen;
    const auto drainUntilEnded = [&](uint32_t run) {
        const auto deadline = Clock::now() + std::chrono::seconds(30);
        SceneItem item;
        while (Clock::now() < deadline) {
            sim::vehicle::TruthSnapshot s;  // keep the other rings from filling
            while (ring.tryPop(s)) {
            }
            TelemetryItem t;
            while (tring.tryPop(t)) {
            }
            if (scene.tryPop(item)) {
                seen.push_back(item);
                if (item.kind == SceneItem::Kind::RunEnded && item.runId == run) {
                    return true;
                }
            } else {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
        }
        return false;
    };
    CHECK(drainUntilEnded(1));
    // run_ended is sent once: nothing follows it while the sim stays halted.
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    SceneItem extra;
    CHECK(!scene.tryPop(extra));
    runner.requestRestart();
    CHECK(drainUntilEnded(2));
    runner.stop();

    uint32_t run = 0;
    bool ended = true;
    std::array<int, 2> frames{};
    std::array<uint32_t, 2> nextSeq{};
    for (const SceneItem& item : seen) {
        if (item.kind == SceneItem::Kind::RunStarted) {
            CHECK(ended);
            CHECK(item.runId == run + 1);
            run = item.runId;
            ended = false;
            nextSeq = {};
        } else if (item.kind == SceneItem::Kind::RunEnded) {
            CHECK(!ended && item.runId == run);
            ended = true;
        } else {
            CHECK(!ended);
            CHECK(item.runId == run && item.frame.runId == run);
            CHECK(item.frame.linkId < 2);
            if (item.frame.linkId < 2) {
                CHECK(item.frame.frameSeq >= nextSeq[item.frame.linkId]);
                nextSeq[item.frame.linkId] = item.frame.frameSeq + 1;
                ++frames[item.frame.linkId];
            }
        }
    }
    CHECK(run == 2 && ended);
    CHECK(frames[0] > 250 && frames[1] > 250);  // about 144 and 148 per 6 s run
    CHECK(runner.droppedSceneFrames() == 0);
    CHECK(!runner.failed());
}

TEST_CASE(runner_never_blocks_on_an_undrained_camera_ring) {
    SnapshotRing ring;
    TelemetryRing tring;
    SceneRing scene;
    SimRunnerConfig config;
    config.timeScale = 100.0;
    config.autostart = true;
    SimRunner runner(config, ring, tring, &scene);
    runner.start();
    // Nobody drains the scene ring: frames are dropped while the run goes on to its end.
    const auto deadline = Clock::now() + std::chrono::seconds(30);
    bool halted = false;
    sim::vehicle::TruthSnapshot s;
    TelemetryItem t;
    while (!halted && Clock::now() < deadline) {
        while (ring.tryPop(s)) {
            halted = halted || (s.flags & sim::vehicle::kSnapHalted) != 0;
        }
        while (tring.tryPop(t)) {
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    CHECK(halted);
    CHECK(runner.droppedSceneFrames() > 0);
    // The run ended marker waits for room, and stop() still returns promptly.
    const auto t0 = Clock::now();
    runner.stop();
    CHECK(std::chrono::duration<double>(Clock::now() - t0).count() < 1.0);
    CHECK(!runner.failed());
}

#endif  // SIM_HAVE_SERVER
