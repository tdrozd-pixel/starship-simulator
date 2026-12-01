#include "sim/server/SimRunner.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <exception>

#include "sim/core/Pacer.hpp"

namespace sim::server {

SimRunner::SimRunner(const SimRunnerConfig& config, SnapshotRing& ring, TelemetryRing& telemetryRing,
                     SceneRing* sceneRing)
    : config_(config), ring_(ring), telemetryRing_(telemetryRing), sceneRing_(sceneRing) {}

SimRunner::~SimRunner() { stop(); }

void SimRunner::start() {
    thread_ = std::thread([this] { threadMain(); });
}

void SimRunner::requestRestart() {
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        restart_ = true;
    }
    cv_.notify_all();
}

void SimRunner::stop() {
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        stop_ = true;
    }
    cv_.notify_all();
    if (thread_.joinable()) {
        thread_.join();
    }
}

void SimRunner::push(const vehicle::TruthSnapshot& snapshot) noexcept {
    vehicle::TruthSnapshot s = snapshot;
    s.runId = runId_.load(std::memory_order_relaxed);
    if (ring_.tryPush(s)) {
        return;
    }
    if ((s.flags & vehicle::kSnapHalted) != 0) {
        // The one-shot final snapshot must not be lost: wait for room.
        while (!stop_.load()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            if (ring_.tryPush(s)) {
                return;
            }
        }
    }
    dropped_.fetch_add(1, std::memory_order_relaxed);
}

void SimRunner::deliver(const uint8_t* packet, std::size_t length, double groundTime) noexcept {
    if (packet == nullptr || length > vehicle::kMaxTelemetryPacket) {
        telemetryDropped_.fetch_add(1, std::memory_order_relaxed);
        return;
    }
    TelemetryItem item;
    item.runId = runId_.load(std::memory_order_relaxed);
    item.groundTime = groundTime;
    item.length = static_cast<uint16_t>(length);
    std::copy(packet, packet + length, item.bytes);
    if (!telemetryRing_.tryPush(item)) {
        telemetryDropped_.fetch_add(1, std::memory_order_relaxed);
    }
}

void SimRunner::deliverFrame(const vehicle::SceneFrame& frame) noexcept {
    if (sceneRing_ == nullptr) {
        return;
    }
    SceneItem item;
    item.kind = SceneItem::Kind::Frame;
    item.runId = runId_.load(std::memory_order_relaxed);
    item.frame = frame;
    item.frame.runId = item.runId;
    if (!sceneRing_->tryPush(item)) {
        sceneDropped_.fetch_add(1, std::memory_order_relaxed);
    }
}

void SimRunner::pushSceneMarker(SceneItem::Kind kind, uint32_t runId) {
    if (sceneRing_ == nullptr) {
        return;
    }
    SceneItem item;
    item.kind = kind;
    item.runId = runId;
    while (!sceneRing_->tryPush(item) && !stop_.load()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}

void SimRunner::threadMain() {
    try {
        while (!stop_) {
            if (!config_.autostart && config_.clientPresent) {
                if (!config_.clientPresent() && !warnedWaiting_ && config_.onWaitingForClient) {
                    warnedWaiting_ = true;
                    config_.onWaitingForClient();
                }
                std::unique_lock<std::mutex> lock(mutex_);
                while (!stop_ && !restart_ && !config_.clientPresent()) {
                    cv_.wait_for(lock, std::chrono::milliseconds(20));
                }
            }
            if (stop_) {
                break;
            }
            restart_ = false;
            const uint32_t newRunId = runId_.fetch_add(1) + 1;
            if (config_.onRunStart) {
                RunInfo info;
                info.runId = newRunId;
                info.seed = config_.hop.seed;
                info.idealSensors = config_.hop.idealSensors;
                info.landingMode = static_cast<uint8_t>(config_.hop.landing);
                info.timeScale = config_.timeScale;
                config_.onRunStart(info);
            }
            pushSceneMarker(SceneItem::Kind::RunStarted, newRunId);

            vehicle::HopScenarioOptions options = config_.hop;
            options.snapshotSink = this;
            options.telemetrySink = this;
            options.videoSink = this;
            // Allocation is fine here: this is outside the step loop.
            vehicle::HopScenario scenario = vehicle::buildHopScenario(options);

            PacerOptions pacer;
            pacer.realtime = true;
            pacer.timeScale = config_.timeScale;
            pacer.maxSimTime = config_.maxSimTime;
            runPaced(*scenario.sim, pacer, [this] { return stop_.load() || restart_.load(); });

            if (stop_) {
                break;
            }
            if (!restart_) {
                // stepCount() is one past the last executed step, so it is strictly
                // greater than the step of every periodic snapshot.
                scenario.snapshotPublisher->publishFinal(scenario.sim->stepCount(), scenario.sim->time());
                // Frames still in the video links are not delivered.
                pushSceneMarker(SceneItem::Kind::RunEnded, newRunId);
                std::unique_lock<std::mutex> lock(mutex_);
                cv_.wait(lock, [this] { return stop_.load() || restart_.load(); });
            }
        }
    } catch (const std::exception& e) {
        std::fprintf(stderr, "sim thread failed: %s\n", e.what());
        failed_ = true;
    }
}

}  // namespace sim::server
