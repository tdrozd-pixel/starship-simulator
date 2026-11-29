#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "sim/server/ground/Archive.hpp"

namespace sim::server::ground {

inline constexpr std::size_t kHistoryDefaultPoints = 1500;
inline constexpr std::size_t kHistoryMaxPoints = 4000;
inline constexpr std::size_t kHistoryMinPoints = 4;
inline constexpr std::uint64_t kHistoryScanCap = 250000;  // records visited by one query
inline constexpr std::size_t kHistoryMaxRank = 4;         // rank parameters honoured
inline constexpr double kHistoryLatencyMargin = 2.0;      // [s] default widening of the ground-time window (EST)

enum class HistoryStatus : std::uint8_t {
    Ok,
    BadQuery,            // unknown APID, empty or inverted window, or a rank parameter of another APID
    TooLarge,            // more than kHistoryScanCap records would be scanned
    DictionaryMismatch   // rank requested but the archive was written with another dictionary
};

struct HistoryQuery {
    std::uint16_t apid = 0;
    double fromOnboard = -1.0e300;  // [s] onboard time window, inclusive
    double toOnboard = 1.0e300;
    std::size_t points = kHistoryDefaultPoints;  // 0 = default; clamped to [4, 4000]
    // Indices into kParams (one APID). Empty = uniform stride decimation.
    std::vector<std::uint16_t> rank;
    double latencyMargin = kHistoryLatencyMargin;  // [s]
};

struct HistoryResult {
    HistoryStatus status = HistoryStatus::Ok;
    std::vector<std::uint8_t> frames;  // concatenated ground frames (STLM, type 1), archive order
    std::size_t matched = 0;           // packets inside the window before decimation
    std::size_t returned = 0;          // frames in `frames`
    bool decimated = false;
    std::uint64_t scanned = 0;         // records visited
};

// Runs a query over a reader (see docs/ground_segment_plan.md, WP4 history). The ground-time scan
// window is [from - margin, to + margin] (latency is non-negative but jittery, so the index keyed on
// ground time is widened); packets are then filtered on onboard time. Decimation mirrors
// web/js/console/decimate.js: points/2 buckets, in each the rank series with the largest range
// (normalised by its overall span) contributes its min and max packet; without rank, uniform stride.
// The last matching packet is always kept; at most `points` frames are returned. Frames are encoded by
// sim::server::encodeGroundFrame with the archive's run id.
HistoryResult queryHistory(ArchiveReader& reader, const HistoryQuery& query);

}  // namespace sim::server::ground
