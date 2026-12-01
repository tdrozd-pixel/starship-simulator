#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <thread>

#include "sim/server/GroundTypes.hpp"
#include "sim/server/SceneRing.hpp"
#include "sim/server/SnapshotRing.hpp"
#include "sim/server/TelemetryRing.hpp"
#include "sim/vehicle/HopScenario.hpp"
#include "sim/vehicle/TelemetrySink.hpp"
#include "sim/vehicle/TruthSnapshot.hpp"
#include "sim/vehicle/VideoLink.hpp"

namespace sim::server {

struct SimRunnerConfig {
    vehicle::HopScenarioOptions hop;
    double timeScale = 1.0;
    double maxSimTime = 120.0;  // [s]

    // When false, a run does not start until clientPresent() returns true (a
    // viewer should see the run from T+0). A null predicate counts as "present".
    bool autostart = true;
    std::function<bool()> clientPresent;
    std::function<void()> onWaitingForClient;  // called once, the first time a run has to wait
    // Called on the sim thread right after the run id increments, before the scenario is built. Must not
    // block; it does not influence the sim (tests prove the downlink bytes are identical with and without).
    std::function<void(const RunInfo&)> onRunStart;
};

// Owns the sim thread. Runs the hop paced, publishes snapshots into the ring
// (it is the snapshot sink) and downlinked telemetry packets into the telemetry ring (it is the telemetry sink), and rebuilds the scenario on restart.
// With a scene ring it also forwards the camera video link frames, between a run started and (when the sim
// finishes a run) a run ended marker. Without one the video links still run and their frames are discarded.
class SimRunner final : public vehicle::TruthSnapshotSink,
                        public vehicle::TelemetrySink,
                        public vehicle::SceneFrameSink {
public:
    SimRunner(const SimRunnerConfig& config, SnapshotRing& ring, TelemetryRing& telemetryRing,
              SceneRing* sceneRing = nullptr);
    ~SimRunner() override;

    SimRunner(const SimRunner&) = delete;
    SimRunner& operator=(const SimRunner&) = delete;

    void start();
    void requestRestart();
    void stop();  // joins the sim thread

    uint32_t runId() const { return runId_.load(); }
    bool failed() const { return failed_.load(); }
    uint64_t droppedSnapshots() const { return dropped_.load(); }
    uint64_t droppedTelemetry() const { return telemetryDropped_.load(); }
    uint64_t droppedSceneFrames() const { return sceneDropped_.load(); }

    // Sim thread only. Stamps the run id and enqueues; counts a drop when full.
    void push(const vehicle::TruthSnapshot& snapshot) noexcept override;

    // Sim thread only. Stamps the run id and enqueues; counts a drop when full or malformed.
    void deliver(const uint8_t* packet, std::size_t length, double groundTime) noexcept override;

    // Sim thread only. Stamps the run id and enqueues; counts a drop when full.
    void deliverFrame(const vehicle::SceneFrame& frame) noexcept override;

private:
    void threadMain();
    // Sim thread only, outside the step loop. A run marker must not be lost: waits (for the camera
    // broadcaster, which never does network I/O while draining) until there is room or stop().
    void pushSceneMarker(SceneItem::Kind kind, uint32_t runId);

    SimRunnerConfig config_;
    SnapshotRing& ring_;
    TelemetryRing& telemetryRing_;
    SceneRing* sceneRing_;  // optional; not owned
    std::thread thread_;
    std::mutex mutex_;
    std::condition_variable cv_;
    std::atomic<bool> stop_{false};
    std::atomic<bool> restart_{false};
    std::atomic<bool> failed_{false};
    bool warnedWaiting_ = false;  // sim thread only
    std::atomic<uint32_t> runId_{0};
    std::atomic<uint64_t> dropped_{0};
    std::atomic<uint64_t> telemetryDropped_{0};
    std::atomic<uint64_t> sceneDropped_{0};
};

}  // namespace sim::server
