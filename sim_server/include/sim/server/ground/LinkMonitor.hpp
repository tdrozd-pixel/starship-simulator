#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string_view>

#include "sim/server/ground/AlarmManager.hpp"
#include "sim/server/ground/SequenceTracker.hpp"

namespace sim::server::ground {

enum class LinkState : std::uint8_t { None, Ok, Stale };  // None: never received

// Rule constants. staleAfter = max(1.0 s, 2.5 x nominal period) matches the console's 1.0 s and 2.5 x.
inline constexpr double kStaleFloor = 1.0;          // [s]
inline constexpr double kStalePeriods = 2.5;        // [x nominal period]
inline constexpr int kLossWindowSeconds = 10;       // [s] sim time
inline constexpr double kLossCautionPercent = 2.0;  // EST placeholder
inline constexpr double kLossWarningPercent = 10.0; // EST placeholder
inline constexpr double kLossHysteresisPercent = 0.5;
inline constexpr std::uint32_t kLossMinPackets = 50;  // received + lost needed in the window to judge

struct ApidLink {
    std::uint16_t apid = 0;
    double period = 0.0;           // [s] nominal
    std::uint64_t received = 0;
    std::uint64_t lost = 0;
    int lastSeq = -1;              // -1 none yet
    double lastGroundTime = 0.0;   // [s]
    double lastOnboardTime = 0.0;  // [s]
    double latency = 0.0;          // [s] groundTime - onboardTime of the latest packet
};

inline constexpr double staleAfter(double periodSec) noexcept {
    const double scaled = kStalePeriods * periodSec;
    return scaled > kStaleFloor ? scaled : kStaleFloor;
}

// Link health from accepted packets and explicit times (no clock is read). Tracks one record per
// dictionary APID. `now` is ground sim time.
class LinkMonitor {
public:
    LinkMonitor();

    // Record one observed packet. `seq` is the SequenceTracker result; a rejected packet (duplicate or
    // out of order) changes nothing.
    void onPacket(std::uint16_t apid, const SeqResult& seq, double onboardTime, double groundTime) noexcept;

    const std::array<ApidLink, kPacketCount>& apids() const noexcept { return links_; }
    const ApidLink* find(std::uint16_t apid) const noexcept;
    LinkState state(const ApidLink& link, double now) const noexcept;
    double age(const ApidLink& link, double now) const noexcept { return now - link.lastGroundTime; }

    // MET: the largest onboard time received [s]; 0 before any packet.
    double met() const noexcept { return met_; }
    // Percent of packets lost in the last kLossWindowSeconds of ground time ending at `now`.
    double lossPercent(double now) const noexcept;
    // Loss level with hysteresis (updated by evaluate()).
    Level lossLevel() const noexcept { return lossLevel_; }
    // True when at least one APID was received and every received APID is stale.
    bool allStale(double now) const noexcept;

    // Applies the link rules at time `now` to `alarms`: link.<apid> (caution when stale),
    // link.all (warning when all stale), link.loss (caution above 2 percent, warning above 10).
    // Calls AlarmManager::onLink only when a level changed since the last call.
    void evaluate(double now, AlarmManager& alarms);

    void reset() noexcept;  // new run

private:
    struct Bucket {
        std::int64_t second = -1;
        std::uint32_t received = 0;
        std::uint32_t lost = 0;
    };
    static constexpr std::size_t kKeys = kPacketCount + 2;  // per APID, all, loss

    std::array<ApidLink, kPacketCount> links_{};
    std::array<Bucket, kLossWindowSeconds> buckets_{};
    std::array<AlarmKey, kKeys> keys_{};
    std::array<Level, kKeys> reported_{};
    double met_ = 0.0;
    Level lossLevel_ = Level::Nominal;
};

}  // namespace sim::server::ground
