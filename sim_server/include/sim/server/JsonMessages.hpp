#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

#include "sim/server/Epoch.hpp"
#include "sim/vehicle/CameraParams.hpp"

namespace sim::server {

// Catch tower geometry for the hello message (tower frame conventions in docs/protocol/truth_stream.md).
// Filled from sim::vehicle::TowerParams and HopperParams by the caller (sim_server/main.cpp).
struct TowerInfo {
    double position[2] = {60.0, 0.0};      // [m] tower center, world east, north
    double approachDir[2] = {-1.0, 0.0};   // [] unit vector from the tower toward the approach side, east, north
    double mastHalfWidth = 6.0;            // [m]
    double mastHeight = 145.0;             // [m]
    double hingeHalfSpacing = 8.0;         // [m] lateral, either side of the approach axis
    double hingeSetback = 6.0;             // [m] along approachDir from the tower center
    double armLength = 16.0;               // [m]
    double armHalfWidth = 1.0;             // [m]
    double armThickness = 1.5;             // [m]
    double railHeight = 75.0;              // [m] arm top surface above the origin plane
    double armOpenAngle = 0.349066;        // [rad] open arm direction, outward from approachDir (positive outward)
    double armClosedAngle = 0.253073;      // [rad] closed arm direction, inward from approachDir (positive inward)
    double pinHeight = 38.6;               // [m] Ship catch pin above the base
    double pinOffset = 5.0;                // [m] Ship catch pin lateral offset from the axis
};

struct HelloInfo {
    uint32_t runId = 0;
    double timeScale = 1.0;
    std::string vehicleName = "Starship V3 Ship, hop configuration";
    double vehicleLength = 20.0;  // [m]
    double vehicleRadius = 4.5;   // [m]
    TowerInfo tower;
    Epoch epoch = *parseEpoch(kDefaultEpochUtc);  // UTC instant of sim time zero (metadata only)
};

std::string makeHello(const HelloInfo& info);
std::string makeRunStarted(uint32_t runId);
// Per video link: wall seconds since the server broadcast the frame it replays to a joining client right
// after the hello; empty when no frame is replayed for that link.
using ReplayAges = std::array<std::optional<double>, vehicle::kVideoLinkCount>;
// Hello of the /ws/camera stream (docs/protocol/camera_stream.md): link table, camera catalog, and the
// same vehicle and tower objects as the truth hello.
std::string makeCameraHello(const HelloInfo& info, const vehicle::VideoLinkSpecs& links,
                            const vehicle::CameraCatalog& cameras, const ReplayAges& lastFrameAge = {});
// Camera stream: the sim finished the run.
std::string makeRunEnded(uint32_t runId);
// Telemetry stream variant carrying the master seed (docs/protocol/ground_service.md).
std::string makeRunStarted(uint32_t runId, uint64_t seed);

// Hello of the /ws/telemetry stream (docs/protocol/telemetry_stream.md).
// `extraFields` is spliced before the closing brace and must start with a comma (the ground service fields).
std::string makeTelemetryHello(uint32_t runId, double timeScale, const std::string& extraFields = std::string());

enum class ClientMsg { Unknown, Restart };

// Minimal scan for the "type" string member; no JSON library.
ClientMsg parseClientMessage(std::string_view text);

}  // namespace sim::server
