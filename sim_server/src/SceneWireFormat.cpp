#include "sim/server/SceneWireFormat.hpp"

#include <algorithm>

#include "ByteOrder.hpp"

namespace sim::server {

using wire::putF32;
using wire::putF64;
using wire::putU16;
using wire::putU32;

void encodeSceneFrame(const vehicle::SceneFrame& f, WireSceneFrame& out) noexcept {
    out.fill(0);
    uint8_t* b = out.data();
    b[kSceneOffMagic + 0] = 'S';
    b[kSceneOffMagic + 1] = 'C';
    b[kSceneOffMagic + 2] = 'A';
    b[kSceneOffMagic + 3] = 'M';
    putU16(b + kSceneOffVersion, kCameraProtocolVersion);
    putU16(b + kSceneOffType, kMsgSceneFrame);
    putU32(b + kSceneOffRunId, f.runId);
    b[kSceneOffLinkId] = f.linkId;
    b[kSceneOffEngineRunMask] = static_cast<uint8_t>(f.engineRunMask & ((1u << vehicle::kEngineCount) - 1u));
    b[kSceneOffFlags] = static_cast<uint8_t>(
        f.flags & (vehicle::kSceneCaught | vehicle::kSceneCrashed | vehicle::kSceneTouchdown));
    putU32(b + kSceneOffFrameSeq, f.frameSeq);
    putU32(b + kSceneOffCameraOkMask, f.cameraOkMask);
    putF64(b + kSceneOffCaptureTime, f.captureTime);
    putF64(b + kSceneOffReceiveTime, f.receiveTime);
    const auto putF32Array = [b](std::size_t offset, const double* values, std::size_t count) {
        for (std::size_t i = 0; i < count; ++i) {
            putF32(b + offset + 4 * i, static_cast<float>(values[i]));
        }
    };
    for (std::size_t i = 0; i < 3; ++i) {
        putF64(b + kSceneOffPosition + 8 * i, f.position[i]);
    }
    putF32Array(kSceneOffAttitude, f.attitude, 4);
    putF32Array(kSceneOffEngineThrottle, f.engineThrottle, vehicle::kEngineCount);
    putF32Array(kSceneOffGimbalPitch, f.gimbalPitch, vehicle::kSeaLevelEngineCount);
    putF32Array(kSceneOffGimbalYaw, f.gimbalYaw, vehicle::kSeaLevelEngineCount);
    putF32Array(kSceneOffArmAngle, f.armAngle, 2);
    putF32Array(kSceneOffFlapAngle, f.flapAngle, vehicle::aero::kFlapCount);
}

}  // namespace sim::server
