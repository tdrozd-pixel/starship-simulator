#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "sim/vehicle/VideoLink.hpp"

namespace sim::server {

// One entry of the camera stream, in sim order. Run markers travel through the same ring as the
// frames, so run_started precedes every frame of a run and run_ended follows the last one.
struct SceneItem {
    enum class Kind : uint8_t { RunStarted, Frame, RunEnded };

    Kind kind = Kind::Frame;
    uint32_t runId = 0;
    vehicle::SceneFrame frame;  // Kind::Frame only
};

#ifdef _MSC_VER
#pragma warning(push)
#pragma warning(disable : 4324)  // structure was padded due to alignment specifier
#endif

// Single-producer single-consumer lock-free ring (sim thread to camera
// broadcaster), same scheme as SnapshotRing. Never blocks; when full, tryPush
// returns false and the caller decides (drop a frame, retry a run marker).
// Storage is allocated once.
class SceneRing {
public:
    static constexpr std::size_t kCapacity = 1024;  // power of two, about 20 s of sim time at 50 frames/s
    static_assert((kCapacity & (kCapacity - 1)) == 0, "capacity must be a power of two");

    SceneRing() : buffer_(kCapacity) {}

    // Producer thread only.
    bool tryPush(const SceneItem& item) noexcept {
        const std::size_t head = head_.load(std::memory_order_relaxed);
        const std::size_t tail = tail_.load(std::memory_order_acquire);
        if (head - tail >= kCapacity) {
            return false;
        }
        buffer_[head & (kCapacity - 1)] = item;
        head_.store(head + 1, std::memory_order_release);
        return true;
    }

    // Consumer thread only.
    bool tryPop(SceneItem& out) noexcept {
        const std::size_t tail = tail_.load(std::memory_order_relaxed);
        const std::size_t head = head_.load(std::memory_order_acquire);
        if (head == tail) {
            return false;
        }
        out = buffer_[tail & (kCapacity - 1)];
        tail_.store(tail + 1, std::memory_order_release);
        return true;
    }

private:
    std::vector<SceneItem> buffer_;
    alignas(64) std::atomic<std::size_t> head_{0};
    alignas(64) std::atomic<std::size_t> tail_{0};
};

#ifdef _MSC_VER
#pragma warning(pop)
#endif

}  // namespace sim::server
