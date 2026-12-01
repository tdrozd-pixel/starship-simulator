#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>

#include "sim/core/Model.hpp"
#include "sim/core/Random.hpp"
#include "sim/vehicle/CameraParams.hpp"
#include "sim/vehicle/HopperDynamics.hpp"
#include "sim/vehicle/Tower.hpp"

namespace sim::vehicle {

constexpr uint8_t kSceneCaught = 1u << 0;
constexpr uint8_t kSceneCrashed = 1u << 1;
constexpr uint8_t kSceneTouchdown = 1u << 2;

// The degraded scene state of one captured video frame: what a camera would make visible at one
// instant, and nothing else (no velocity, rates, masses or flight software data). Host representation;
// the wire encoding (docs/protocol/camera_stream.md) lives in sim_server. Frames: world is local ENU
// (z up), body +z toward the nose. Actuator values are ACTUAL positions, never commands.
struct SceneFrame {
    uint32_t runId = 0;  // stamped by the sink, the link model leaves 0
    uint8_t linkId = 0;
    uint8_t engineRunMask = 0;  // bit i: engine i is producing thrust
    uint8_t flags = 0;          // kScene* bits
    uint32_t frameSeq = 0;      // per link from 0, counts every captured frame including lost ones
    uint32_t cameraOkMask = 0;  // bit i: camera index i works. TODO(phase 7, item 40): camera failures
    double captureTime = 0.0;   // [s] sim time
    double receiveTime = 0.0;   // [s] sim time the ground received the frame
    double position[3] = {};    // vehicle base, world [m]
    double attitude[4] = {1.0, 0.0, 0.0, 0.0};     // w, x, y, z, body to world
    double engineThrottle[kEngineCount] = {};      // ACTUAL, fraction of rated flow
    double gimbalPitch[kSeaLevelEngineCount] = {};  // ACTUAL [rad], sea-level engines
    double gimbalYaw[kSeaLevelEngineCount] = {};    // ACTUAL [rad], sea-level engines
    double armAngle[2] = {};                       // ACTUAL catch arm angle from open [rad]
    // ACTUAL flap fold angle [rad]: fwd L (body +y), fwd R, aft L, aft R. 0 is fully extended,
    // positive folds toward leeward (body -x).
    double flapAngle[aero::kFlapCount] = {};
};

// Receives delivered frames on the sim thread. Implementations must not block or allocate.
class SceneFrameSink {
public:
    virtual ~SceneFrameSink() = default;
    virtual void deliverFrame(const SceneFrame& frame) noexcept = 0;
};

// One video link: captures the scene at kVideoFrameRateHz of sim time, then delays, jitters or loses
// each frame. Never reorders. Frames still in the link when the run ends are never delivered. It only
// reads vehicle and tower truth and writes nothing back, so it cannot change the flight. It runs, and
// draws the same random numbers, with or without a sink. All storage is fixed.
class VideoLinkModel final : public Model {
public:
    static constexpr std::size_t kInFlightCapacity = 64;  // [frames] about 2.5 s of delay

    // `rateHz` must be a whole multiple of kVideoFrameRateHz (std::invalid_argument). `tower` may be
    // null; `sink` may be null (frames are then discarded at delivery time).
    VideoLinkModel(std::string name, double rateHz, int linkId, const VideoLinkSpec& spec, const HopperDynamics& truth,
                   const TowerModel* tower, SceneFrameSink* sink, uint64_t seed);

    void update(const StepContext& ctx) override;

    uint64_t captured() const { return captured_; }
    uint64_t delivered() const { return delivered_; }    // frames that reached the ground
    uint64_t lost() const { return lost_; }              // random loss, outages and overflow
    uint64_t overflowed() const { return overflowed_; }  // part of lost(): the in-flight ring was full
    const VideoLinkSpec& spec() const { return spec_; }

private:
    struct InFlight {
        SceneFrame frame;
        double deliveryTime = 0.0;  // [s]
    };

    void capture(double t);
    void fill(SceneFrame& frame, double t) const;
    bool inOutage(double t) const;

    int linkId_;
    VideoLinkSpec spec_;
    const HopperDynamics& truth_;
    const TowerModel* tower_;
    SceneFrameSink* sink_;
    Rng rng_;
    uint64_t captureDivisor_ = 1;  // model updates per captured frame
    uint64_t updates_ = 0;
    std::array<InFlight, kInFlightCapacity> ring_{};
    std::size_t head_ = 0;
    std::size_t count_ = 0;
    double lastDelivery_ = 0.0;  // [s]
    uint32_t nextSeq_ = 0;
    uint64_t captured_ = 0;
    uint64_t delivered_ = 0;
    uint64_t lost_ = 0;
    uint64_t overflowed_ = 0;
};

}  // namespace sim::vehicle
