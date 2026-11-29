#pragma once

#include <cstdint>
#include <string>

// Small value types shared by SimRunner, TruthServer and GroundService.
namespace sim::server {

// What the ground service needs to know about a run (docs/protocol/ground_service.md, archive header).
struct RunInfo {
    uint32_t runId = 0;
    uint64_t seed = 0;
    bool idealSensors = false;
    uint8_t landingMode = 0;  // fsw::LandingMode value: 0 pad, 1 catch
    double timeScale = 1.0;
};

// An operator action on the ground service. Any client may acknowledge until sessions exist
// (decision D3); `position` is the operator position tag, empty for now.
// TODO(phase 10, item 48): sessions, roles and commanding.
struct OperatorAction {
    enum class Kind : uint8_t { Ack, AckAll };
    Kind kind = Kind::Ack;
    uint32_t alarmId = 0;      // Ack only
    std::string position;      // empty until roles exist
    const void* client = nullptr;  // opaque id of the originating WebSocket, for ack_rejected replies
};

}  // namespace sim::server
