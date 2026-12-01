#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "sim/vehicle/VideoLink.hpp"

// Binary SceneFrame of the camera stream, version 1. Layout is fixed by
// docs/protocol/camera_stream.md. Little-endian, assembled byte by byte so it
// does not depend on host endianness.
namespace sim::server {

constexpr std::size_t kSceneFrameWireSize = 160;
constexpr uint16_t kCameraProtocolVersion = 1;
constexpr uint16_t kMsgSceneFrame = 1;

// Byte offsets into the wire frame. Reserved bytes (15 and 152..159) are zero.
constexpr std::size_t kSceneOffMagic = 0;          // "SCAM"
constexpr std::size_t kSceneOffVersion = 4;        // u16
constexpr std::size_t kSceneOffType = 6;           // u16
constexpr std::size_t kSceneOffRunId = 8;          // u32
constexpr std::size_t kSceneOffLinkId = 12;        // u8
constexpr std::size_t kSceneOffEngineRunMask = 13; // u8
constexpr std::size_t kSceneOffFlags = 14;         // u8
constexpr std::size_t kSceneOffFrameSeq = 16;      // u32
constexpr std::size_t kSceneOffCameraOkMask = 20;  // u32
constexpr std::size_t kSceneOffCaptureTime = 24;   // f64 [s]
constexpr std::size_t kSceneOffReceiveTime = 32;   // f64 [s]
constexpr std::size_t kSceneOffPosition = 40;      // f64[3] [m]
constexpr std::size_t kSceneOffAttitude = 64;      // f32[4] w, x, y, z
constexpr std::size_t kSceneOffEngineThrottle = 80;  // f32[6]
constexpr std::size_t kSceneOffGimbalPitch = 104;  // f32[3] [rad]
constexpr std::size_t kSceneOffGimbalYaw = 116;    // f32[3] [rad]
constexpr std::size_t kSceneOffArmAngle = 128;     // f32[2] [rad]
constexpr std::size_t kSceneOffFlapAngle = 136;    // f32[4] [rad] fwd L, fwd R, aft L, aft R

using WireSceneFrame = std::array<uint8_t, kSceneFrameWireSize>;

void encodeSceneFrame(const vehicle::SceneFrame& frame, WireSceneFrame& out) noexcept;

}  // namespace sim::server
