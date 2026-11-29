#include "sim/server/ground/History.hpp"

#include <algorithm>
#include <array>
#include <cmath>

#include "sim/server/TelemetryFrame.hpp"
#include "sim/server/ground/PacketDecoder.hpp"

namespace sim::server::ground {
namespace {

static_assert(kMaxArchivePacket == vehicle::kMaxTelemetryPacket, "archive packet bound must match the downlink");

struct Candidate {
    std::uint64_t offset = 0;
    std::array<double, kHistoryMaxRank> rank{};
};

void pushIndex(std::vector<std::size_t>& idx, std::size_t i) {
    if (idx.empty() || idx.back() != i) {
        idx.push_back(i);
    }
}

}  // namespace

HistoryResult queryHistory(ArchiveReader& reader, const HistoryQuery& q) {
    HistoryResult res;
    const PacketDef* def = findPacket(q.apid);
    if (def == nullptr || !(q.fromOnboard <= q.toOnboard)) {
        res.status = HistoryStatus::BadQuery;
        return res;
    }
    const std::size_t nRank = std::min(q.rank.size(), kHistoryMaxRank);
    for (std::size_t r = 0; r < nRank; ++r) {
        if (q.rank[r] >= kParamCount || kParams[q.rank[r]].apid != q.apid) {
            res.status = HistoryStatus::BadQuery;
            return res;
        }
    }
    if (nRank > 0 && reader.header().dictionaryHash != kDictionaryHash) {
        res.status = HistoryStatus::DictionaryMismatch;
        return res;
    }
    std::size_t points = q.points == 0 ? kHistoryDefaultPoints : q.points;
    points = std::clamp(points, kHistoryMinPoints, kHistoryMaxPoints);
    const double margin = std::max(q.latencyMargin, 0.0);

    // Pass 1: matching packets with their rank values.
    std::vector<Candidate> cands;
    std::vector<double> onboard;
    reader.seekTime(q.fromOnboard - margin);
    ArchiveRecord rec;
    while (reader.next(rec)) {
        if (rec.groundTime > q.toOnboard + margin) {
            break;
        }
        if (++res.scanned > kHistoryScanCap) {
            res.status = HistoryStatus::TooLarge;
            return res;
        }
        if (rec.length < kPacketHeaderSize || packetApid(rec.bytes.data()) != q.apid) {
            continue;
        }
        const double t = packetOnboardTime(rec.bytes.data());
        if (t < q.fromOnboard || t > q.toOnboard) {
            continue;
        }
        Candidate c;
        c.offset = rec.offset;
        if (nRank > 0) {
            PacketView view;
            if (parsePacket(rec.bytes.data(), rec.length, view) != DecodeError::None) {
                continue;
            }
            for (std::size_t r = 0; r < nRank; ++r) {
                c.rank[r] = readParam(kParams[q.rank[r]], view);
            }
        }
        cands.push_back(c);
    }
    res.matched = cands.size();

    // Selection.
    std::vector<std::size_t> pick;
    const std::size_t n = cands.size();
    if (n <= points) {
        pick.reserve(n);
        for (std::size_t i = 0; i < n; ++i) {
            pick.push_back(i);
        }
    } else {
        res.decimated = true;
        pick.reserve(points + 1);
        if (nRank == 0) {
            for (std::size_t k = 0; k < points; ++k) {
                pushIndex(pick, k * (n - 1) / (points - 1));
            }
        } else {
            std::array<double, kHistoryMaxRank> span{};
            for (std::size_t r = 0; r < nRank; ++r) {
                double lo = INFINITY;
                double hi = -INFINITY;
                for (const Candidate& c : cands) {
                    lo = std::min(lo, c.rank[r]);  // std::min keeps lo when the value is NaN
                    hi = std::max(hi, c.rank[r]);
                }
                span[r] = hi > lo ? hi - lo : 1.0;
            }
            const std::size_t buckets = (points - 1) / 2;
            for (std::size_t k = 0; k < buckets; ++k) {
                const std::size_t a = k * n / buckets;
                const std::size_t b = (k + 1) * n / buckets;
                if (b - a <= 2) {
                    for (std::size_t i = a; i < b; ++i) {
                        pushIndex(pick, i);
                    }
                    continue;
                }
                double bestRange = -1.0;
                std::size_t bestMin = a;
                std::size_t bestMax = a;
                for (std::size_t r = 0; r < nRank; ++r) {
                    std::size_t mn = a;
                    std::size_t mx = a;
                    double vmn = cands[a].rank[r];
                    double vmx = vmn;
                    for (std::size_t i = a + 1; i < b; ++i) {
                        const double v = cands[i].rank[r];
                        if (v < vmn || std::isnan(vmn)) {
                            vmn = v;
                            mn = i;
                        }
                        if (v > vmx || std::isnan(vmx)) {
                            vmx = v;
                            mx = i;
                        }
                    }
                    const double range = (vmx - vmn) / span[r];
                    if (range > bestRange) {
                        bestRange = range;
                        bestMin = mn;
                        bestMax = mx;
                    }
                }
                if (bestRange < 0.0) {  // all NaN
                    pushIndex(pick, a);
                } else {
                    pushIndex(pick, std::min(bestMin, bestMax));
                    pushIndex(pick, std::max(bestMin, bestMax));
                }
            }
            pushIndex(pick, n - 1);
        }
    }

    // Pass 2: read and encode.
    res.frames.reserve(pick.size() * (kGroundHeaderSize + def->userDataLength + kPacketHeaderSize));
    TelemetryItem item;
    item.runId = reader.header().runId;
    std::array<std::uint8_t, kMaxGroundFrame> frame{};
    for (const std::size_t i : pick) {
        if (!reader.readAt(cands[i].offset, rec)) {
            continue;
        }
        item.groundTime = rec.groundTime;
        item.length = rec.length;
        std::copy_n(rec.bytes.data(), rec.length, item.bytes);
        const std::size_t size = encodeGroundFrame(item, frame.data());
        res.frames.insert(res.frames.end(), frame.begin(), frame.begin() + static_cast<std::ptrdiff_t>(size));
        ++res.returned;
    }
    return res;
}

}  // namespace sim::server::ground
