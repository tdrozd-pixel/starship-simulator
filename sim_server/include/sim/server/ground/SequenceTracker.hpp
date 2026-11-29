#pragma once

#include <array>
#include <cstdint>

#include "sim/server/ground/PacketDecoder.hpp"

namespace sim::server::ground {

struct SeqResult {
    bool accepted = false;   // false for a duplicate, an out-of-order packet or an APID out of range
    std::uint16_t lost = 0;  // packets missing between the previous accepted one and this one
};

// Per-APID 14-bit sequence accounting. Same rule as sequenceGap() in web/js/console/telemetryStore.js:
// the first packet is accepted with no loss; seq == last is a duplicate; otherwise
// gap = (seq - last - 1) & 0x3FFF and a gap above 0x2000 is out of order (rejected, state kept).
class SequenceTracker {
public:
    SequenceTracker() noexcept { reset(); }

    SeqResult observe(std::uint16_t apid, std::uint16_t seq) noexcept {
        if (apid > kMaxApid) {
            return {false, 0};
        }
        std::int32_t& last = last_[apid];
        const std::uint16_t s = static_cast<std::uint16_t>(seq & 0x3FFFU);
        if (last < 0) {
            last = s;
            return {true, 0};
        }
        if (s == last) {
            return {false, 0};
        }
        const std::uint16_t gap =
            static_cast<std::uint16_t>((s - static_cast<std::uint16_t>((last + 1) & 0x3FFF)) & 0x3FFF);
        if (gap > 0x2000U) {
            return {false, 0};
        }
        last = s;
        return {true, gap};
    }

    // Last accepted sequence count, -1 when none.
    int lastSeq(std::uint16_t apid) const noexcept { return apid > kMaxApid ? -1 : last_[apid]; }

    void reset() noexcept { last_.fill(-1); }

private:
    std::array<std::int32_t, kMaxApid + 1> last_{};
};

}  // namespace sim::server::ground
