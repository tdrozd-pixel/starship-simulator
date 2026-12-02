#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "fsw/HopFlightComputer.hpp"
#include "sim/core/Simulation.hpp"
#include "sim/env/Weather.hpp"
#include "sim/vehicle/CameraParams.hpp"
#include "sim/vehicle/Downlink.hpp"
#include "sim/vehicle/FlightSoftwareModel.hpp"
#include "sim/vehicle/HopperDynamics.hpp"
#include "sim/vehicle/HopperParams.hpp"
#include "sim/vehicle/Sensors.hpp"
#include "sim/vehicle/TelemetrySink.hpp"
#include "sim/vehicle/Tower.hpp"
#include "sim/vehicle/TowerParams.hpp"
#include "sim/vehicle/TruthSnapshot.hpp"
#include "sim/vehicle/TruthSnapshotPublisher.hpp"
#include "sim/vehicle/VideoLink.hpp"

namespace sim::vehicle {

// Where the 10 km flight starts. Everything but Pad is a labeled TEST HOOK: the vehicle truth is set to a
// nominal state of the flight and the flight computer is loaded with a consistent aligned attitude as
// mission data (it still builds position and velocity from its sensors; it never reads truth).
enum class Flight10kStart { Pad, Apogee, Glide, PreFlip, PostFlip };

struct HopScenarioOptions {
    HopScenarioOptions() {
        weather.gusts.push_back({Eigen::Vector3d(100.0, 0.0, 0.0), 8.0, 1.0});
    }

    uint64_t seed = 1;
    bool idealSensors = false;  // "truth mode": perfect sensors for tuning control
    std::string logPath;        // empty: no CSV log
    double logRateHz = 100.0;
    double imuRateHz = 500.0;
    double altimeterRateHz = 50.0;
    double gimbalFeedbackRateHz = 100.0;
    double engineFeedbackRateHz = 100.0;
    double flapFeedbackRateHz = 100.0;
    double rcsFeedbackRateHz = 100.0;
    double downlinkRateHz = 100.0;
    double gnssModelRateHz = 100.0;  // times the GNSS latency; solutions come at gnss.outputRateHz
    HopperParams vehicle;
    LaunchSite site;
    TowerParams tower;          // catch tower (exists in Pad mode too, where it is never reached)
    fsw::LandingMode landing = fsw::LandingMode::Catch;  // overrides hop.landingMode
    fsw::HopConfig hop;         // vehicle-knowledge fields are filled from `vehicle`
    // Hop (default, what the tests and the apps fly) or the 10 km flight. Use flight10kOptions().
    fsw::FlightProfile flight = fsw::FlightProfile::Hop;
    Flight10kStart start = Flight10kStart::Pad;  // Flight10k only
    // Tuning hook (sim_cli --tune): see fsw::ShipTuneEntry.
    std::vector<std::pair<std::string, double>> shipTune;
    TruthSnapshotSink* snapshotSink = nullptr;  // non-owning; null: no publisher
    double snapshotRateHz = 100.0;
    ImuSpec imu;
    AltimeterSpec altimeter;
    GnssSpec gnss;
    GimbalFeedbackSpec gimbalFeedback;
    EngineFeedbackSpec engineFeedback;
    FlapFeedbackSpec flapFeedback;
    RcsFeedbackSpec rcsFeedback;  // used only when vehicle.rcs.enabled
    TelemetrySink* telemetrySink = nullptr;  // non-owning; null: no downlink
    DownlinkSpec downlink;
    // Camera video links (docs/protocol/camera_stream.md). They run whether or not anyone consumes the
    // frames; `videoLink` false leaves them out (only tests do, to prove they do not change the flight).
    bool videoLink = true;
    VideoLinkSpecs videoLinks = defaultVideoLinks();
    SceneFrameSink* videoSink = nullptr;  // non-owning; null: delivered frames are discarded
    env::WeatherParameters weather;
    Eigen::Quaterniond initialAttitude = Eigen::Quaterniond::Identity();
    Eigen::Vector3d initialAngularRate = Eigen::Vector3d::Zero();
};

struct HopScenario {
    std::unique_ptr<env::LocalTangentFrame> site;  // sim ENU origin = landing target
    std::unique_ptr<DownlinkQueue> downlinkQueue;  // onboard queue, declared before sim so it outlives the models
    std::unique_ptr<Simulation> sim;
    HopperDynamics* vehicle = nullptr;
    FlightSoftwareModel* fsw = nullptr;
    env::WeatherModel* weather = nullptr;
    TowerModel* tower = nullptr;
    DownlinkModel* downlink = nullptr;  // null when no telemetry sink was given
    TruthSnapshotPublisher* snapshotPublisher = nullptr;  // null when no sink was given
    std::array<VideoLinkModel*, kVideoLinkCount> videoLinks{};  // by link id; null when videoLink is false
};

// Options of the 10 km flight (docs/flight10k_plan.md): component aerodynamics with the base-first term,
// two-tank mass model with 270 t of propellant at liftoff, flaps and RCS, hull contact, a mounted IMU,
// the default wind profile without gust (as truth and as forecast), 60 s pad gyro calibration, catch
// landing. Everything else is the default; the hop defaults of HopScenarioOptions are unchanged.
HopScenarioOptions flight10kOptions(Flight10kStart start = Flight10kStart::Pad);

// Builds and initializes the hop: vehicle on the ground at the liftoff point, IMU,
// radar altimeter, GNSS, flight software, optional logger. The sim ENU origin is
// the landing target (site.target), so the target is at east = north = 0.
HopScenario buildHopScenario(const HopScenarioOptions& options);

}  // namespace sim::vehicle
