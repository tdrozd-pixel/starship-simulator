#pragma once

#include <cstddef>
#include <cstdint>

#include "sim/server/ground/TelemetryTables.generated.hpp"

// CCSDS Space Packet validation and parameter reads for the ground service. Pure functions, no
// allocation. The framing constants repeat those of flight_sw/src/Ccsds.cpp on purpose (the ground
// core does not link the flight software); tests/test_ground.cpp checks them against the real
// encoder.
namespace sim::server::ground {

inline constexpr std::size_t kPrimaryHeaderSize = 6;    // [bytes]
inline constexpr std::size_t kSecondaryHeaderSize = 6;  // [bytes] CUC time code
inline constexpr std::size_t kPacketHeaderSize = kPrimaryHeaderSize + kSecondaryHeaderSize;
inline constexpr std::size_t kMaxApid = 2047;

enum class DecodeError : std::uint8_t {
    None,
    TooShort,           // fewer bytes than both headers
    BadVersion,         // version field is not 0
    NotTelemetry,       // packet type is not 0 (telemetry)
    NoSecondaryHeader,  // secondary header flag is clear
    LengthMismatch,     // primary header length does not match the byte count
    UnknownApid,        // not in the dictionary
    WrongUserLength     // user data length differs from the dictionary
};

// A validated packet. `user` points into the caller's buffer.
struct PacketView {
    std::uint16_t apid = 0;
    std::uint8_t seqFlags = 0;
    std::uint16_t seq = 0;       // 14-bit sequence count
    double onboardTime = 0.0;    // [s] CUC secondary header, flight computer clock
    const std::uint8_t* user = nullptr;
    std::uint16_t userLength = 0;  // [bytes]
};

// Validates `p[0..n)` against the dictionary packet definitions.
DecodeError parsePacket(const std::uint8_t* p, std::size_t n, PacketView& out) noexcept;

// Packet definition for an APID, nullptr when unknown.
const PacketDef* findPacket(std::uint16_t apid) noexcept;

// Value of a parameter in field units: bits and booleans give 0 or 1, enums their value. A read
// outside the user data gives NaN.
double readParam(const ParamDef& def, const PacketView& view) noexcept;

// APID of a packet whose first two bytes are readable.
inline std::uint16_t packetApid(const std::uint8_t* p) noexcept {
    return static_cast<std::uint16_t>(((p[0] & 0x07U) << 8) | p[1]);
}

// Onboard time [s] of a packet of at least kPacketHeaderSize bytes (CUC: u32 s + u16 1/65536 s).
double packetOnboardTime(const std::uint8_t* p) noexcept;

}  // namespace sim::server::ground
