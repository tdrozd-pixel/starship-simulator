#pragma once

#include <array>
#include <cstdint>

#include "sim/vehicle/HopperParams.hpp"

// Simulated cameras and the video links that carry their pictures (docs/protocol/camera_stream.md).
// EVERY NUMBER IN THIS FILE IS AN ESTIMATE. SpaceX camera placement, optics and video link data are
// not public. This file is authoritative for the catalog sent in the camera stream hello; the table
// in the protocol document holds the initial values. Mounts are tuned against rendered screenshots.
namespace sim::vehicle {

// ---- Video links ----------------------------------------------------------------------------

constexpr int kVideoLinkCount = 2;
constexpr int kVideoLinkVehicle = 0;  // onboard cameras
constexpr int kVideoLinkGround = 1;   // ground cameras

constexpr double kVideoFrameRateHz = 25.0;   // capture rate of both links [Hz of sim time], estimate
constexpr double kVideoModelRateHz = 100.0;  // link model rate [Hz]: delivery times have 10 ms resolution

constexpr int kMaxVideoOutages = 4;  // scheduled outage windows per link (fixed storage)

// A scheduled window of sim time in which a link loses every frame it captures: [start, start + duration).
// A test and demonstration hook, not a model of why a real link drops.
struct VideoOutage {
    double start = 0.0;     // [s] sim time
    double duration = 0.0;  // [s]
};

// Placeholder link: delay, jitter and independent random loss per frame. It is not a model of video
// bandwidth. TODO(phase 5, item 29): shared vehicle and ground video bandwidth budget with the comms model.
struct VideoLinkSpec {
    const char* name = "";
    double latency = 0.0;          // [s] mean capture to ground delay, estimate
    double jitter = 0.0;           // [s] uniform +/- around the latency, estimate
    double lossProbability = 0.0;  // per frame, estimate
    double frozenAfter = 0.2;      // [s] client feed status threshold, placeholder
    double noSignalAfter = 2.0;    // [s] client feed status threshold, placeholder
    std::array<VideoOutage, kMaxVideoOutages> outages{};
    int outageCount = 0;

    // Returns false when all outage slots are in use.
    bool addOutage(const VideoOutage& outage) {
        if (outageCount >= kMaxVideoOutages) {
            return false;
        }
        outages[static_cast<std::size_t>(outageCount++)] = outage;
        return true;
    }
};

using VideoLinkSpecs = std::array<VideoLinkSpec, kVideoLinkCount>;

// Indexed by link id. All values are estimates.
inline VideoLinkSpecs defaultVideoLinks() {
    VideoLinkSpecs links;
    links[kVideoLinkVehicle].name = "vehicle";
    links[kVideoLinkVehicle].latency = 0.250;          // [s] estimate
    links[kVideoLinkVehicle].jitter = 0.020;           // [s] estimate
    links[kVideoLinkVehicle].lossProbability = 0.005;  // estimate
    links[kVideoLinkGround].name = "ground";
    links[kVideoLinkGround].latency = 0.080;           // [s] estimate
    links[kVideoLinkGround].jitter = 0.005;            // [s] estimate
    links[kVideoLinkGround].lossProbability = 0.0005;  // estimate
    return links;
}

// ---- Camera catalog -------------------------------------------------------------------------

// Body: position, target and up are in the vehicle body frame relative to the base.
// World: they are in world ENU.
enum class CameraMount : uint8_t { Body, World };

// Console positions a camera is offered to (bits of CameraSpec::presets).
constexpr uint32_t kPresetFlight = 1u << 0;
constexpr uint32_t kPresetProp = 1u << 1;
constexpr uint32_t kPresetGnc = 1u << 2;
constexpr uint32_t kPresetStruct = 1u << 3;

struct CameraSpec {
    const char* id;    // stable identifier
    const char* name;  // label
    int link;          // video link id that carries this camera
    CameraMount mount;
    // World mounts only: the camera aims at the vehicle. `target` is then a BODY-frame point on the
    // vehicle, and `up` stays in world ENU.
    bool track;
    double position[3];  // [m]
    double target[3];    // [m]
    double up[3];        // image up direction
    double vfovDeg;      // vertical field of view [deg]
    double nearClip;     // [m]
    double farClip;      // [m]
    int width;           // [px] a client may render smaller
    int height;          // [px]
    uint32_t presets;    // kPreset* bits
};

constexpr int kCameraCount = 9;
constexpr uint32_t kCameraAllOkMask = (1u << kCameraCount) - 1u;  // bit i: camera index i works

constexpr double kCameraFarClip = 8000.0;  // [m] estimate, all cameras
constexpr int kCameraWidth = 960;          // [px] estimate, all cameras
constexpr int kCameraHeight = 540;         // [px] estimate, all cameras

using CameraCatalog = std::array<CameraSpec, kCameraCount>;

constexpr double kPinCameraAbovePin = 5.0;  // [m] pin_left and pin_right mount height above the catch pin, estimate

// Indexed by camera index. All mounts and optics are estimates. pin_left and pin_right look at the
// catch pins, so their heights come from `vehicle.catchPinHeight`.
// World targets of tower_top and tower_arm look at the catch seat of TowerParams::seatPointEnu
// (about 42.04 m east, pins seated 75.25 m up, north pin 7 m off the axis); tests check this, so
// moving the tower needs these targets revisited.
inline CameraCatalog cameraCatalog(const HopperParams& vehicle) {
    const double pinTargetZ = vehicle.catchPinHeight;                    // [m] above the base
    const double pinCameraZ = vehicle.catchPinHeight + kPinCameraAbovePin;  // [m] above the base
    return {{
        {"engine_bay_a", "Engine bay A", kVideoLinkVehicle, CameraMount::Body, false,
         {3.69, 0.65, 2.8}, {0.0, 0.0, 1.7}, {0.0, 0.0, 1.0}, 75.0, 0.05, kCameraFarClip, kCameraWidth, kCameraHeight,
         kPresetProp},
        {"engine_bay_b", "Engine bay B", kVideoLinkVehicle, CameraMount::Body, false,
         {-3.69, 0.65, 2.8}, {0.0, 0.0, 1.7}, {0.0, 0.0, 1.0}, 75.0, 0.05, kCameraFarClip, kCameraWidth, kCameraHeight,
         kPresetProp},
        {"aft_down", "Aft down", kVideoLinkVehicle, CameraMount::Body, false,
         {-6.8, 0.0, 3.2}, {-1.5, 0.0, -9.0}, {-1.0, 0.0, 0.0}, 75.0, 0.1, kCameraFarClip, kCameraWidth, kCameraHeight,
         kPresetProp | kPresetGnc},
        {"pin_left", "Pin left", kVideoLinkVehicle, CameraMount::Body, false,
         {0.0, 4.8, pinCameraZ}, {0.0, 7.0, pinTargetZ}, {0.0, 0.0, 1.0}, 70.0, 0.1, kCameraFarClip, kCameraWidth,
         kCameraHeight, kPresetGnc | kPresetStruct},
        {"pin_right", "Pin right", kVideoLinkVehicle, CameraMount::Body, false,
         {0.0, -4.8, pinCameraZ}, {0.0, -7.0, pinTargetZ}, {0.0, 0.0, 1.0}, 70.0, 0.1, kCameraFarClip, kCameraWidth,
         kCameraHeight, kPresetGnc | kPresetStruct},
        {"pad_wide", "Pad wide", kVideoLinkGround, CameraMount::World, true,
         {-140.0, -170.0, 6.0}, {0.0, 0.0, 26.0}, {0.0, 0.0, 1.0}, 40.0, 0.5, kCameraFarClip, kCameraWidth, kCameraHeight,
         kPresetFlight | kPresetGnc | kPresetProp | kPresetStruct},
        {"tower_top", "Tower top", kVideoLinkGround, CameraMount::World, false,
         {53.5, 0.0, 148.0}, {42.0, 0.0, 75.0}, {-1.0, 0.0, 0.0}, 30.0, 0.5, kCameraFarClip, kCameraWidth, kCameraHeight,
         kPresetGnc | kPresetFlight},
        {"tower_arm", "Tower arm", kVideoLinkGround, CameraMount::World, false,
         {53.5, 13.0, 86.0}, {42.0, 7.0, 75.5}, {0.0, 0.0, 1.0}, 55.0, 0.2, kCameraFarClip, kCameraWidth, kCameraHeight,
         kPresetStruct | kPresetFlight},
        {"tracker", "Tracker", kVideoLinkGround, CameraMount::World, true,
         {-900.0, -1200.0, 15.0}, {0.0, 0.0, 26.0}, {0.0, 0.0, 1.0}, 5.0, 2.0, kCameraFarClip, kCameraWidth, kCameraHeight,
         kPresetFlight},
    }};
}

}  // namespace sim::vehicle
