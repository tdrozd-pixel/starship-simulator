#pragma once

#include <bit>
#include <cstdint>

// Little-endian writers shared by the binary stream encoders (private to sim_server).
namespace sim::server::wire {

inline void putU16(uint8_t* p, uint16_t v) {
    p[0] = static_cast<uint8_t>(v & 0xFFu);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
}

inline void putU32(uint8_t* p, uint32_t v) {
    for (int i = 0; i < 4; ++i) {
        p[i] = static_cast<uint8_t>((v >> (8 * i)) & 0xFFu);
    }
}

inline void putU64(uint8_t* p, uint64_t v) {
    for (int i = 0; i < 8; ++i) {
        p[i] = static_cast<uint8_t>((v >> (8 * i)) & 0xFFu);
    }
}

inline void putF32(uint8_t* p, float v) { putU32(p, std::bit_cast<uint32_t>(v)); }

inline void putF64(uint8_t* p, double v) { putU64(p, std::bit_cast<uint64_t>(v)); }

}  // namespace sim::server::wire
