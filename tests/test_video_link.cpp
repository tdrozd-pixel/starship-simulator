// Camera catalog and video link model (docs/protocol/camera_stream.md).

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <set>
#include <string>
#include <vector>

#include "TestFramework.hpp"
#include "sim/core/Pacer.hpp"
#include "sim/vehicle/CameraParams.hpp"
#include "sim/vehicle/HopScenario.hpp"
#include "sim/vehicle/VideoLink.hpp"

namespace {

using namespace sim::vehicle;

class FrameSink final : public SceneFrameSink {
public:
    FrameSink() { frames.reserve(20000); }
    void deliverFrame(const SceneFrame& frame) noexcept override { frames.push_back(frame); }

    std::vector<SceneFrame> link(int id) const {
        std::vector<SceneFrame> out;
        for (const SceneFrame& f : frames) {
            if (f.linkId == id) {
                out.push_back(f);
            }
        }
        return out;
    }

    // frameSeq values below the highest delivered one that never arrived on a link.
    std::set<uint32_t> missing(int id) const {
        std::set<uint32_t> out;
        uint32_t expected = 0;
        for (const SceneFrame& f : link(id)) {
            for (; expected < f.frameSeq; ++expected) {
                out.insert(expected);
            }
            expected = f.frameSeq + 1;
        }
        return out;
    }

    std::vector<SceneFrame> frames;
};

class SnapshotSink final : public TruthSnapshotSink {
public:
    SnapshotSink() { snapshots.reserve(20000); }
    void push(const TruthSnapshot& s) noexcept override { snapshots.push_back(s); }
    std::vector<TruthSnapshot> snapshots;
};

class PacketSink final : public TelemetrySink {
public:
    void deliver(const uint8_t* packet, std::size_t length, double groundTime) noexcept override {
        bytes.insert(bytes.end(), packet, packet + length);
        times.push_back(groundTime);
    }
    std::vector<uint8_t> bytes;
    std::vector<double> times;
};

HopScenario runHop(const HopScenarioOptions& options, double maxSimTime = 120.0) {
    HopScenario scenario = buildHopScenario(options);
    sim::PacerOptions pacer;
    pacer.realtime = false;
    pacer.maxSimTime = maxSimTime;
    sim::runPaced(*scenario.sim, pacer);
    return scenario;
}

// Options with a link that neither jitters nor loses frames.
HopScenarioOptions perfectLinks() {
    HopScenarioOptions options;
    for (VideoLinkSpec& link : options.videoLinks) {
        link.jitter = 0.0;
        link.lossProbability = 0.0;
    }
    return options;
}

bool sameDoubles(const double* a, const double* b, int n) { return std::equal(a, a + n, b); }

bool sameSnapshot(const TruthSnapshot& a, const TruthSnapshot& b) {
    return a.step == b.step && a.flags == b.flags && a.simTime == b.simTime && sameDoubles(a.position, b.position, 3) &&
           sameDoubles(a.velocity, b.velocity, 3) && sameDoubles(a.attitude, b.attitude, 4) &&
           sameDoubles(a.angularRate, b.angularRate, 3) && a.propellantMass == b.propellantMass &&
           sameDoubles(a.engineThrottle, b.engineThrottle, kEngineCount) &&
           sameDoubles(a.engineGimbalPitch, b.engineGimbalPitch, kSeaLevelEngineCount) &&
           sameDoubles(a.engineGimbalYaw, b.engineGimbalYaw, kSeaLevelEngineCount) &&
           sameDoubles(a.armAngle, b.armAngle, 2) && a.towerState == b.towerState && a.catchResult == b.catchResult;
}

}  // namespace

TEST_CASE(camera_catalog_is_consistent) {
    CHECK(kCameraCount == 9);
    CHECK(kCameraAllOkMask == 0x1FFu);
    const CameraCatalog catalog = cameraCatalog(HopperParams{});
    const char* ids[] = {"engine_bay_a", "engine_bay_b", "aft_down",  "pin_left", "pin_right",
                         "pad_wide",     "tower_top",    "tower_arm", "tracker"};
    for (std::size_t i = 0; i < catalog.size(); ++i) {
        const CameraSpec& c = catalog[i];
        CHECK(std::string(c.id) == ids[i]);
        const bool body = c.mount == CameraMount::Body;
        CHECK(c.link == (body ? kVideoLinkVehicle : kVideoLinkGround));
        CHECK(!c.track || !body);
        CHECK(c.presets != 0);
        CHECK(c.vfovDeg > 0.0 && c.vfovDeg < 180.0);
        CHECK(c.nearClip > 0.0 && c.farClip == 8000.0);
        CHECK(c.width == 960 && c.height == 540);
        // The view direction exists and `up` is not parallel to it (not checkable for tracking
        // cameras, whose target is a body point).
        if (!c.track) {
            const Eigen::Vector3d view(c.target[0] - c.position[0], c.target[1] - c.position[1],
                                       c.target[2] - c.position[2]);
            const Eigen::Vector3d up(c.up[0], c.up[1], c.up[2]);
            CHECK(view.norm() > 0.1);
            CHECK(view.normalized().cross(up.normalized()).norm() > 0.05);
        }
    }
}

TEST_CASE(camera_world_targets_match_the_catch_seat) {
    const TowerParams tower;
    const HopperParams vehicle;
    const TowerParams::SeatPoint seat = tower.seatPointEnu(vehicle);
    const auto distance = [](const CameraSpec& c, double e, double n, double z) {
        return std::hypot(c.target[0] - e, c.target[1] - n, c.target[2] - z);
    };
    const CameraCatalog catalog = cameraCatalog(vehicle);
    // tower_top looks at the seat on the approach axis, tower_arm at the north (+y) pin on its cradle.
    CHECK(std::string(catalog[6].id) == "tower_top");
    CHECK(distance(catalog[6], seat.east, seat.north, seat.pinHeight) < 0.5);
    CHECK(std::string(catalog[7].id) == "tower_arm");
    CHECK(distance(catalog[7], seat.east, seat.north + vehicle.catchPinOffset, seat.pinHeight) < 0.5);
}

// A world mounted camera must never end up inside the Ship, where its picture would be the inside of the
// hull. This checks geometry, not flight performance: where the Ship goes comes from the flown hop.
// The hull is a capsule: the segment from base to nose along the attitude with radius vehicle.radius
// (the rounded ends reach one radius below the base and above the nose, so they are conservative).
// Required clearance of each camera is its near plane reach (the distance from the camera to the corners
// of its near rectangle) plus kCameraHullMargin, so no part of the hull can be cut by the near plane.
// NOT covered: flaps and catch pins
// (they stand out beyond the hull radius, along body y), engine nozzles below the base, the tower arms,
// plumes, and whether anything blocks the view. Wind is a few steady cases beside the default weather,
// not a dispersion study.
TEST_CASE(camera_world_mounts_stay_clear_of_the_ship_and_the_mast) {
    constexpr double kCameraHullMargin = 1.0;  // [m] beyond the near plane reach, estimate
    struct Weather {
        double windSpeed;  // [m/s] steady wind replacing the default profile; negative: keep the default
        double windFrom;   // [deg] compass direction it comes from
    };
    const Weather weathers[] = {{-1.0, 0.0}, {10.0, 0.0}, {10.0, 90.0}, {10.0, 180.0}, {10.0, 270.0}};
    const TowerParams tower;
    const CameraCatalog catalog = cameraCatalog(HopperParams{});

    // How far the near rectangle's corners are from the camera [m].
    const auto nearReach = [](const CameraSpec& c) {
        const double t = std::tan(0.5 * c.vfovDeg * kDegToRad);
        const double aspect = static_cast<double>(c.width) / c.height;
        return c.nearClip * std::sqrt(1.0 + t * t * (1.0 + aspect * aspect));
    };

    for (const CameraSpec& c : catalog) {
        if (c.mount != CameraMount::World) {
            continue;
        }
        // Distance to the mast box: a square footprint about the tower position, ground to mast height.
        const double dx = std::max(std::abs(c.position[0] - tower.position[0]) - tower.mastHalfWidth, 0.0);
        const double dy = std::max(std::abs(c.position[1] - tower.position[1]) - tower.mastHalfWidth, 0.0);
        const double dz = std::max({-c.position[2], c.position[2] - tower.mastHeight, 0.0});
        const double mastDistance = std::sqrt(dx * dx + dy * dy + dz * dz);
        if (!(mastDistance > nearReach(c))) {
            ::test::reportFailure(__FILE__, __LINE__, std::string(c.id) + " is in or against the tower mast");
        }
    }

    std::array<double, kCameraCount> closest;  // [m] smallest hull clearance over all flights
    closest.fill(1e9);
    for (const fsw::LandingMode landing : {fsw::LandingMode::Catch, fsw::LandingMode::Pad}) {
        for (const uint64_t seed : {1u, 2u, 3u}) {
            for (const Weather& weather : weathers) {
                if (weather.windSpeed >= 0.0 && seed != 1u) {
                    continue;  // the steady wind cases fly one seed
                }
                HopScenarioOptions options;
                options.seed = seed;
                options.landing = landing;
                if (weather.windSpeed >= 0.0) {
                    const double from = weather.windFrom * kDegToRad;
                    options.weather.profile = sim::env::WindProfile(
                        {{0.0, Eigen::Vector3d(-std::sin(from), -std::cos(from), 0.0) * weather.windSpeed}});
                }
                SnapshotSink truth;
                options.snapshotSink = &truth;
                runHop(options);

                double highest = 0.0;  // [m]
                for (const TruthSnapshot& s : truth.snapshots) {
                    highest = std::max(highest, s.position[2]);
                    const Eigen::Vector3d base(s.position[0], s.position[1], s.position[2]);
                    const Eigen::Quaterniond attitude(s.attitude[0], s.attitude[1], s.attitude[2], s.attitude[3]);
                    const Eigen::Vector3d axis = attitude * Eigen::Vector3d::UnitZ();
                    for (std::size_t i = 0; i < catalog.size(); ++i) {
                        if (catalog[i].mount != CameraMount::World) {
                            continue;
                        }
                        const Eigen::Vector3d toCamera =
                            Eigen::Vector3d(catalog[i].position[0], catalog[i].position[1], catalog[i].position[2]) - base;
                        const double along = std::clamp(toCamera.dot(axis), 0.0, options.vehicle.length);
                        const double clearance = (toCamera - along * axis).norm() - options.vehicle.radius;
                        closest[i] = std::min(closest[i], clearance);
                    }
                }
                CHECK(highest > 20.0);  // the Ship did fly
            }
        }
    }
    for (std::size_t i = 0; i < catalog.size(); ++i) {
        if (catalog[i].mount == CameraMount::World && !(closest[i] > nearReach(catalog[i]) + kCameraHullMargin)) {
            ::test::reportFailure(__FILE__, __LINE__, std::string(catalog[i].id) + ": hull clearance " +
                                                          std::to_string(closest[i]) + " m");
        }
    }
}

TEST_CASE(camera_pin_mounts_follow_the_catch_pin_height) {
    HopperParams vehicle;
    for (const double height : {31.0, 38.6, vehicle.catchPinHeight}) {
        vehicle.catchPinHeight = height;
        const CameraCatalog catalog = cameraCatalog(vehicle);
        for (const std::size_t i : {3u, 4u}) {
            CHECK(std::string(catalog[i].id) == (i == 3 ? "pin_left" : "pin_right"));
            CHECK_NEAR(catalog[i].position[2], height + 5.0, 1e-12);
            CHECK_NEAR(catalog[i].target[2], height, 1e-12);
            CHECK(catalog[i].position[0] == 0.0 && catalog[i].target[0] == 0.0);
            const double side = i == 3 ? 1.0 : -1.0;
            CHECK(catalog[i].position[1] == side * 4.8 && catalog[i].target[1] == side * 7.0);
        }
    }
}

TEST_CASE(video_link_default_parameters) {
    const VideoLinkSpecs links = defaultVideoLinks();
    CHECK(std::string(links[kVideoLinkVehicle].name) == "vehicle");
    CHECK(links[kVideoLinkVehicle].latency == 0.250 && links[kVideoLinkVehicle].jitter == 0.020 &&
          links[kVideoLinkVehicle].lossProbability == 0.005);
    CHECK(std::string(links[kVideoLinkGround].name) == "ground");
    CHECK(links[kVideoLinkGround].latency == 0.080 && links[kVideoLinkGround].jitter == 0.005 &&
          links[kVideoLinkGround].lossProbability == 0.0005);
    for (const VideoLinkSpec& link : links) {
        CHECK(link.frozenAfter == 0.2 && link.noSignalAfter == 2.0);
        CHECK(link.outageCount == 0);
    }
    VideoLinkSpec spec;
    for (int i = 0; i < kMaxVideoOutages; ++i) {
        CHECK(spec.addOutage({1.0, 1.0}));
    }
    CHECK(!spec.addOutage({1.0, 1.0}));
    CHECK(spec.outageCount == kMaxVideoOutages);
}

TEST_CASE(video_link_captures_at_25hz_and_delays_by_the_latency) {
    HopScenarioOptions options = perfectLinks();
    FrameSink sink;
    options.videoSink = &sink;
    const HopScenario scenario = runHop(options, 4.0);
    const double latency[kVideoLinkCount] = {0.250, 0.080};
    for (int id = 0; id < kVideoLinkCount; ++id) {
        const VideoLinkModel& model = *scenario.videoLinks[static_cast<std::size_t>(id)];
        const std::vector<SceneFrame> frames = sink.link(id);
        CHECK(model.captured() == 100);  // t = 0.00, 0.04, ..., 3.96
        CHECK(model.lost() == 0 && model.overflowed() == 0);
        CHECK(model.delivered() == frames.size());
        // Frames still in the link when the run stops are never delivered.
        CHECK(frames.size() == (id == kVideoLinkVehicle ? 94u : 98u));
        for (std::size_t i = 0; i < frames.size(); ++i) {
            CHECK(frames[i].frameSeq == i);
            CHECK_NEAR(frames[i].captureTime, 0.04 * static_cast<double>(i), 1e-9);
            CHECK_NEAR(frames[i].receiveTime - frames[i].captureTime, latency[id], 1e-9);
            CHECK(frames[i].cameraOkMask == kCameraAllOkMask);
            CHECK(frames[i].runId == 0);  // stamped by the sink owner
        }
    }
}

TEST_CASE(video_link_jitter_is_bounded_and_never_reorders) {
    for (const double jitter : {0.005, 0.2}) {  // the second spans several frame periods
        HopScenarioOptions options = perfectLinks();
        for (VideoLinkSpec& link : options.videoLinks) {
            link.latency = 0.25;
            link.jitter = jitter;
        }
        FrameSink sink;
        options.videoSink = &sink;
        runHop(options, 10.0);
        for (int id = 0; id < kVideoLinkCount; ++id) {
            const std::vector<SceneFrame> frames = sink.link(id);
            CHECK(frames.size() > 200);
            double shortest = 1e9;
            double longest = 0.0;
            for (std::size_t i = 0; i < frames.size(); ++i) {
                const double delay = frames[i].receiveTime - frames[i].captureTime;
                shortest = std::min(shortest, delay);
                longest = std::max(longest, delay);
                CHECK(frames[i].frameSeq == i);  // nothing lost, nothing reordered
                CHECK(i == 0 || frames[i].receiveTime >= frames[i - 1].receiveTime);
                // 10 ms delivery resolution of the 100 Hz model.
                CHECK_NEAR(frames[i].receiveTime * 100.0, std::round(frames[i].receiveTime * 100.0), 1e-6);
            }
            CHECK(shortest >= 0.25 - jitter - 1e-9);
            CHECK(longest <= 0.25 + jitter + 0.01 + 1e-9);
            CHECK(longest > shortest);
        }
    }
}

TEST_CASE(video_link_outage_loses_exactly_the_frames_captured_inside_it) {
    HopScenarioOptions options;
    for (VideoLinkSpec& link : options.videoLinks) {
        link.lossProbability = 0.0;
    }
    FrameSink clean;
    options.videoSink = &clean;
    runHop(options, 6.0);

    CHECK(options.videoLinks[kVideoLinkGround].addOutage({1.0, 1.0}));
    CHECK(options.videoLinks[kVideoLinkGround].addOutage({3.0, 0.1}));
    FrameSink cut;
    options.videoSink = &cut;
    const HopScenario scenario = runHop(options, 6.0);

    // Captures at 1.00 to 1.96 (frames 25 to 49) and 3.00, 3.04, 3.08 (frames 75 to 77).
    std::set<uint32_t> expected;
    for (uint32_t seq = 25; seq < 50; ++seq) {
        expected.insert(seq);
    }
    expected.insert({75u, 76u, 77u});
    CHECK(cut.missing(kVideoLinkGround) == expected);
    CHECK(scenario.videoLinks[kVideoLinkGround]->lost() == expected.size());
    CHECK(cut.missing(kVideoLinkVehicle).empty());  // the other link is untouched
    CHECK(scenario.videoLinks[kVideoLinkVehicle]->lost() == 0);
    // An outage does not shift the later random draws: every surviving frame arrives when it did before.
    std::size_t j = 0;
    const std::vector<SceneFrame> before = clean.link(kVideoLinkGround);
    for (const SceneFrame& f : cut.link(kVideoLinkGround)) {
        while (j < before.size() && before[j].frameSeq < f.frameSeq) {
            ++j;
        }
        CHECK(j < before.size() && before[j].frameSeq == f.frameSeq && before[j].receiveTime == f.receiveTime);
    }
}

TEST_CASE(video_link_losses_repeat_with_the_seed_with_or_without_a_consumer) {
    HopScenarioOptions options;
    options.seed = 5;
    for (VideoLinkSpec& link : options.videoLinks) {
        link.lossProbability = 0.05;
    }
    FrameSink first;
    options.videoSink = &first;
    const HopScenario a = runHop(options);
    FrameSink second;
    options.videoSink = &second;
    const HopScenario b = runHop(options);
    options.videoSink = nullptr;
    const HopScenario unwatched = runHop(options);
    options.seed = 6;
    FrameSink other;
    options.videoSink = &other;
    runHop(options);

    for (int id = 0; id < kVideoLinkCount; ++id) {
        const auto i = static_cast<std::size_t>(id);
        CHECK(!first.missing(id).empty());
        CHECK(first.missing(id) == second.missing(id));
        CHECK(a.videoLinks[i]->captured() == unwatched.videoLinks[i]->captured());
        CHECK(a.videoLinks[i]->lost() == unwatched.videoLinks[i]->lost());
        CHECK(a.videoLinks[i]->delivered() == unwatched.videoLinks[i]->delivered());
        CHECK(b.videoLinks[i]->lost() == a.videoLinks[i]->lost());
        CHECK(first.missing(id) != other.missing(id));
        const std::vector<SceneFrame> x = first.link(id);
        const std::vector<SceneFrame> y = second.link(id);
        CHECK(x.size() == y.size());
        for (std::size_t k = 0; k < x.size() && k < y.size(); ++k) {
            CHECK(x[k].frameSeq == y[k].frameSeq && x[k].receiveTime == y[k].receiveTime &&
                  sameDoubles(x[k].position, y[k].position, 3));
        }
    }
    // Each link has its own random stream.
    CHECK(first.missing(kVideoLinkVehicle) != first.missing(kVideoLinkGround));
}

TEST_CASE(video_frames_carry_actual_truth_at_the_capture_instant) {
    HopScenarioOptions options;  // default: catch, so the arms move and the caught flag is exercised
    FrameSink frames;
    SnapshotSink truth;
    options.videoSink = &frames;
    options.snapshotSink = &truth;
    runHop(options);
    CHECK(frames.frames.size() > 1000);
    bool sawEngine = false;
    bool sawArm = false;
    bool sawCaught = false;
    for (const SceneFrame& f : frames.frames) {
        const auto index = static_cast<std::size_t>(std::llround(f.captureTime * 100.0));
        CHECK(index < truth.snapshots.size());
        if (index >= truth.snapshots.size()) {
            continue;
        }
        const TruthSnapshot& s = truth.snapshots[index];
        CHECK(s.simTime == f.captureTime);
        CHECK(sameDoubles(f.position, s.position, 3));
        CHECK(sameDoubles(f.attitude, s.attitude, 4));
        CHECK(sameDoubles(f.engineThrottle, s.engineThrottle, kEngineCount));
        CHECK(sameDoubles(f.gimbalPitch, s.engineGimbalPitch, kSeaLevelEngineCount));
        CHECK(sameDoubles(f.gimbalYaw, s.engineGimbalYaw, kSeaLevelEngineCount));
        CHECK(sameDoubles(f.armAngle, s.armAngle, 2));
        // The hop uses the simple drag model: the flaps hold their default angle.
        for (const double angle : f.flapAngle) {
            CHECK_NEAR(angle, options.vehicle.flapDefaultAngle, 1e-12);
        }
        for (int i = 0; i < kEngineCount; ++i) {
            CHECK((((f.engineRunMask >> i) & 1u) != 0) == s.engineRunning[i]);
        }
        CHECK(((f.flags & kSceneCaught) != 0) == ((s.flags & kSnapCaught) != 0));
        CHECK(((f.flags & kSceneCrashed) != 0) == ((s.flags & kSnapCrashed) != 0));
        CHECK(((f.flags & kSceneTouchdown) != 0) == ((s.flags & kSnapTouchdown) != 0));
        sawEngine = sawEngine || f.engineRunMask != 0;
        sawArm = sawArm || f.armAngle[0] > 0.01;
        sawCaught = sawCaught || (f.flags & kSceneCaught) != 0;
    }
    CHECK(sawEngine);
    CHECK(sawArm);
    // Caught depends on flight performance, so it is only compared with truth above, not required.
    (void)sawCaught;
}

TEST_CASE(video_frame_flap_angles_are_the_actual_positions_in_wire_order) {
    const HopScenario scenario = buildHopScenario(HopScenarioOptions{});
    HopperState state = scenario.vehicle->state();
    const double angles[aero::kFlapCount] = {0.1, 0.2, 0.3, 0.4};  // fwd L, fwd R, aft L, aft R
    for (int i = 0; i < aero::kFlapCount; ++i) {
        state.flapAngle[i] = angles[i];
    }
    scenario.vehicle->setState(state);
    VideoLinkSpec spec = defaultVideoLinks()[0];
    spec.latency = 0.0;
    spec.jitter = 0.0;
    spec.lossProbability = 0.0;
    FrameSink sink;
    VideoLinkModel model("v", 100.0, 0, spec, *scenario.vehicle, nullptr, &sink, 1);
    model.update(sim::StepContext{0.0, 0.001, 0});
    CHECK(sink.frames.size() == 1);
    if (!sink.frames.empty()) {
        CHECK(sameDoubles(sink.frames[0].flapAngle, angles, aero::kFlapCount));
    }
}

TEST_CASE(video_link_does_not_change_the_flight) {
    // Absent, present without a consumer, and present with a consumer.
    struct Result {
        SnapshotSink truth;
        PacketSink telemetry;
        FrameSink frames;
        HopScenario scenario;
    };
    std::array<Result, 3> runs;
    for (std::size_t i = 0; i < runs.size(); ++i) {
        HopScenarioOptions options;
        options.seed = 7;
        options.videoLink = i != 0;
        options.videoSink = i == 2 ? &runs[i].frames : nullptr;
        options.snapshotSink = &runs[i].truth;
        options.telemetrySink = &runs[i].telemetry;
        runs[i].scenario = runHop(options);
    }
    CHECK(runs[0].scenario.videoLinks[0] == nullptr && runs[0].scenario.videoLinks[1] == nullptr);
    CHECK(runs[1].scenario.videoLinks[0] != nullptr && runs[1].scenario.videoLinks[0]->delivered() > 0);
    CHECK(runs[1].frames.frames.empty());
    CHECK(!runs[2].frames.frames.empty());
    const Result& base = runs[0];
    CHECK(!base.telemetry.bytes.empty() && !base.truth.snapshots.empty());
    for (std::size_t i = 1; i < runs.size(); ++i) {
        const Result& r = runs[i];
        CHECK(r.scenario.sim->stepCount() == base.scenario.sim->stepCount());
        CHECK(r.telemetry.bytes == base.telemetry.bytes);
        CHECK(r.telemetry.times == base.telemetry.times);
        CHECK(r.truth.snapshots.size() == base.truth.snapshots.size());
        bool identical = r.truth.snapshots.size() == base.truth.snapshots.size();
        for (std::size_t k = 0; identical && k < base.truth.snapshots.size(); ++k) {
            identical = sameSnapshot(r.truth.snapshots[k], base.truth.snapshots[k]);
        }
        CHECK(identical);
    }
}

TEST_CASE(video_link_rejects_bad_rates_and_parameters) {
    const HopScenario scenario = buildHopScenario(HopScenarioOptions{});
    const HopperDynamics& vehicle = *scenario.vehicle;
    const VideoLinkSpec good = defaultVideoLinks()[0];
    VideoLinkModel ok("v", 100.0, 0, good, vehicle, nullptr, nullptr, 1);
    CHECK(ok.captured() == 0);
    CHECK_THROWS(VideoLinkModel("v", 60.0, 0, good, vehicle, nullptr, nullptr, 1));
    CHECK_THROWS(VideoLinkModel("v", 10.0, 0, good, vehicle, nullptr, nullptr, 1));
    CHECK_THROWS(VideoLinkModel("v", 100.0, 2, good, vehicle, nullptr, nullptr, 1));
    VideoLinkSpec bad = good;
    bad.latency = -0.1;
    CHECK_THROWS(VideoLinkModel("v", 100.0, 0, bad, vehicle, nullptr, nullptr, 1));
    bad = good;
    bad.lossProbability = 1.5;
    CHECK_THROWS(VideoLinkModel("v", 100.0, 0, bad, vehicle, nullptr, nullptr, 1));
    bad = good;
    bad.outageCount = kMaxVideoOutages + 1;
    CHECK_THROWS(VideoLinkModel("v", 100.0, 0, bad, vehicle, nullptr, nullptr, 1));
}

TEST_CASE(video_link_full_ring_counts_lost_frames) {
    HopScenarioOptions options = perfectLinks();
    options.videoLinks[kVideoLinkVehicle].latency = 10.0;  // far more frames in flight than the ring holds
    FrameSink sink;
    options.videoSink = &sink;
    const HopScenario scenario = runHop(options, 5.0);
    const VideoLinkModel& model = *scenario.videoLinks[kVideoLinkVehicle];
    CHECK(model.captured() == 125);
    CHECK(model.overflowed() == 125 - VideoLinkModel::kInFlightCapacity);
    CHECK(model.lost() == model.overflowed());
    CHECK(sink.link(kVideoLinkVehicle).empty());
}
