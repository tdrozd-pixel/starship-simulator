#include "sim/server/ground/PacketDecoder.hpp"

#include <bit>
#include <limits>

namespace sim::server::ground {
namespace {

std::uint16_t be16(const std::uint8_t* p) noexcept {
    return static_cast<std::uint16_t>((p[0] << 8) | p[1]);
}

std::uint32_t be32(const std::uint8_t* p) noexcept {
    return (static_cast<std::uint32_t>(p[0]) << 24) | (static_cast<std::uint32_t>(p[1]) << 16) |
           (static_cast<std::uint32_t>(p[2]) << 8) | static_cast<std::uint32_t>(p[3]);
}

std::uint64_t be64(const std::uint8_t* p) noexcept {
    return (static_cast<std::uint64_t>(be32(p)) << 32) | be32(p + 4);
}

}  // namespace

double packetOnboardTime(const std::uint8_t* p) noexcept {
    return static_cast<double>(be32(p + kPrimaryHeaderSize)) +
           static_cast<double>(be16(p + kPrimaryHeaderSize + 4)) / 65536.0;
}

const PacketDef* findPacket(std::uint16_t apid) noexcept {
    for (const PacketDef& def : kPackets) {
        if (def.apid == apid) {
            return &def;
        }
    }
    return nullptr;
}

DecodeError parsePacket(const std::uint8_t* p, std::size_t n, PacketView& out) noexcept {
    if (p == nullptr || n < kPacketHeaderSize) {
        return DecodeError::TooShort;
    }
    const std::uint16_t w0 = be16(p);
    const std::uint16_t w1 = be16(p + 2);
    const std::uint16_t dataLength = be16(p + 4);  // octets of data field minus 1
    if ((w0 >> 13) != 0U) {
        return DecodeError::BadVersion;
    }
    if (((w0 >> 12) & 1U) != 0U) {
        return DecodeError::NotTelemetry;
    }
    if (((w0 >> 11) & 1U) == 0U) {
        return DecodeError::NoSecondaryHeader;
    }
    if (static_cast<std::size_t>(dataLength) + 1U + kPrimaryHeaderSize != n) {
        return DecodeError::LengthMismatch;
    }
    const std::uint16_t apid = static_cast<std::uint16_t>(w0 & 0x07FFU);
    const PacketDef* def = findPacket(apid);
    if (def == nullptr) {
        return DecodeError::UnknownApid;
    }
    const std::size_t userLength = n - kPacketHeaderSize;
    if (userLength != def->userDataLength) {
        return DecodeError::WrongUserLength;
    }
    out.apid = apid;
    out.seqFlags = static_cast<std::uint8_t>(w1 >> 14);
    out.seq = static_cast<std::uint16_t>(w1 & 0x3FFFU);
    out.onboardTime = packetOnboardTime(p);
    out.user = p + kPacketHeaderSize;
    out.userLength = static_cast<std::uint16_t>(userLength);
    return DecodeError::None;
}

double readParam(const ParamDef& def, const PacketView& view) noexcept {
    constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
    std::size_t width = 1;
    switch (def.type) {
        case ParamType::U16: width = 2; break;
        case ParamType::U32:
        case ParamType::F32: width = 4; break;
        case ParamType::F64: width = 8; break;
        default: break;
    }
    if (view.user == nullptr || static_cast<std::size_t>(def.offset) + width > view.userLength) {
        return kNan;
    }
    const std::uint8_t* q = view.user + def.offset;
    switch (def.type) {
        case ParamType::U8:
        case ParamType::Enum: return static_cast<double>(q[0]);
        case ParamType::Bool: return q[0] != 0U ? 1.0 : 0.0;
        case ParamType::Bit: return ((q[0] >> (def.bit & 7U)) & 1U) != 0U ? 1.0 : 0.0;
        case ParamType::U16: return static_cast<double>(be16(q));
        case ParamType::U32: return static_cast<double>(be32(q));
        case ParamType::F32: return static_cast<double>(std::bit_cast<float>(be32(q)));
        case ParamType::F64: return std::bit_cast<double>(be64(q));
    }
    return kNan;
}

}  // namespace sim::server::ground
