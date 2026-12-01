// Real-time truth server for the vertical hop scenario.
//
//   sim_server                          http://localhost:8080/ (all interfaces)
//   sim_server --host 127.0.0.1         local only
//   sim_server --port 9000 --time-scale 0.25 --seed 42 --ideal-sensors
//   sim_server --web-root path/to/web
//   sim_server --epoch 2026-11-26T12:30:00Z   UTC instant of sim time zero (metadata only)
//   sim_server --archive-dir DIR | --no-archive   per-run telemetry archive (default ./archive/)
//   sim_server --landing pad            land on the pad center instead of the tower catch (default catch)
//   sim_server --video-outage ground:20:5   lose every frame of a camera video link (vehicle or ground)
//                                       captured in a window of sim time (start, duration [s]); repeatable
//                                       up to 4 times. Test and demonstration hook, off by default
//
// On first run Windows may ask to allow the firewall for Private networks so
// other devices on the LAN can connect.

#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <thread>

#include "sim/server/Epoch.hpp"
#include "sim/server/GroundService.hpp"
#include "sim/server/JsonMessages.hpp"
#include "sim/server/NetUtil.hpp"
#include "sim/server/SceneRing.hpp"
#include "sim/server/SimRunner.hpp"
#include "sim/server/SnapshotRing.hpp"
#include "sim/server/TelemetryRing.hpp"
#include "sim/server/TruthServer.hpp"
#include "sim/server/VideoOutageArg.hpp"
#include "sim/vehicle/TowerParams.hpp"

#ifdef _WIN32
#include <winsock2.h>
#include <windows.h>
#endif

#ifndef SIM_DEFAULT_WEB_ROOT
#define SIM_DEFAULT_WEB_ROOT "web"
#endif

namespace {

std::atomic<bool> gSignalled{false};
static_assert(std::atomic<bool>::is_always_lock_free, "signal handler needs a lock-free flag");

std::atomic<bool> gMainDone{false};

extern "C" void onSignal(int) { gSignalled.store(true); }

#ifdef _WIN32
// std::signal covers only Ctrl-C reliably; console close and Ctrl-Break need this.
BOOL WINAPI onConsoleEvent(DWORD type) {
    switch (type) {
        case CTRL_C_EVENT:
        case CTRL_BREAK_EVENT:
            gSignalled.store(true);
            return TRUE;
        case CTRL_CLOSE_EVENT:
            gSignalled.store(true);
            // Windows kills the process shortly after this returns; give main time to shut down.
            for (int i = 0; i < 200 && !gMainDone.load(); ++i) {
                Sleep(10);
            }
            return TRUE;
        default:
            return FALSE;
    }
}
#endif

void printUsage() {
    std::puts(
        "usage: sim_server [--port N] [--host ADDR] [--web-root DIR] [--seed N]\n"
        "                  [--ideal-sensors] [--landing pad|catch] [--time-scale X] [--autostart]\n"
        "                  [--epoch YYYY-MM-DDThh:mm:ssZ] [--archive-dir DIR] [--no-archive]\n"
        "                  [--video-outage vehicle|ground:START_S:DURATION_S]   (up to 4 times)\n"
        "                  [--ground-selftest]   (test hook: enables /api/v1/selftest/*, never in production)");
}

}  // namespace

int main(int argc, char** argv) {
    sim::server::SimRunnerConfig runnerConfig;
    runnerConfig.autostart = false;  // wait for a viewer unless --autostart
    sim::server::TruthServerConfig serverConfig;
    serverConfig.webRoot = SIM_DEFAULT_WEB_ROOT;
    sim::server::GroundConfig groundConfig;
    sim::server::Epoch epoch = sim::server::parseEpochOrThrow(sim::server::kDefaultEpochUtc);

    try {
        int videoOutages = 0;
        for (int i = 1; i < argc; ++i) {
            const std::string arg = argv[i];
            auto next = [&]() -> std::string {
                if (i + 1 >= argc) {
                    throw std::invalid_argument("missing value for " + arg);
                }
                return argv[++i];
            };
            if (arg == "--port") {
                serverConfig.port = std::stoi(next());
            } else if (arg == "--host") {
                serverConfig.host = next();
            } else if (arg == "--web-root") {
                serverConfig.webRoot = next();
            } else if (arg == "--seed") {
                runnerConfig.hop.seed = std::stoull(next());
            } else if (arg == "--ideal-sensors") {
                runnerConfig.hop.idealSensors = true;
            } else if (arg == "--landing") {
                const std::string mode = next();
                if (mode == "pad") {
                    runnerConfig.hop.landing = fsw::LandingMode::Pad;
                } else if (mode == "catch") {
                    runnerConfig.hop.landing = fsw::LandingMode::Catch;
                } else {
                    throw std::invalid_argument("--landing must be pad or catch");
                }
            } else if (arg == "--time-scale") {
                runnerConfig.timeScale = std::stod(next());
            } else if (arg == "--epoch") {
                epoch = sim::server::parseEpochOrThrow(next());
            } else if (arg == "--archive-dir") {
                groundConfig.archiveDir = next();
            } else if (arg == "--no-archive") {
                groundConfig.archive = false;
            } else if (arg == "--video-outage") {
                const std::string value = next();
                const auto parsed = sim::server::parseVideoOutage(value);
                if (!parsed) {
                    throw std::invalid_argument("--video-outage must be vehicle|ground:startSeconds:durationSeconds, got " +
                                                value);
                }
                if (++videoOutages > sim::vehicle::kMaxVideoOutages) {
                    throw std::invalid_argument("--video-outage can be given at most 4 times");
                }
                runnerConfig.hop.videoLinks[static_cast<std::size_t>(parsed->linkId)].addOutage(parsed->outage);
            } else if (arg == "--ground-selftest") {
                groundConfig.selfTest = true;
            } else if (arg == "--autostart") {
                runnerConfig.autostart = true;
            } else if (arg == "--help" || arg == "-h") {
                printUsage();
                return EXIT_SUCCESS;
            } else {
                throw std::invalid_argument("unknown argument " + arg);
            }
        }
        if (!std::isfinite(runnerConfig.timeScale) || !(runnerConfig.timeScale > 0.0) ||
            runnerConfig.timeScale > 100.0) {
            throw std::invalid_argument("--time-scale must be finite and in (0, 100]");
        }
    } catch (const std::invalid_argument& e) {
        std::fprintf(stderr, "error: %s\n", e.what());
        printUsage();
        return EXIT_FAILURE;
    } catch (const std::out_of_range& e) {
        std::fprintf(stderr, "error: value out of range (%s)\n", e.what());
        printUsage();
        return EXIT_FAILURE;
    }
    serverConfig.timeScale = runnerConfig.timeScale;

    try {
        if (!std::filesystem::exists(std::filesystem::path(serverConfig.webRoot) / "index.html")) {
            std::fprintf(stderr, "warning: %s/index.html not found; only the WebSocket will be useful\n",
                         serverConfig.webRoot.c_str());
        }

        sim::server::SnapshotRing ring;
        sim::server::TelemetryRing telemetryRing;
        sim::server::SceneRing sceneRing;
        sim::server::TruthServer* serverPtr = nullptr;  // set before the runner starts
        runnerConfig.clientPresent = [&serverPtr] { return serverPtr != nullptr && serverPtr->clientCount() > 0; };
        runnerConfig.onWaitingForClient = [] {
            std::puts("Waiting for a client to connect...");
            std::fflush(stdout);
        };
        sim::server::GroundService ground(groundConfig);
        runnerConfig.onRunStart = [&ground](const sim::server::RunInfo& info) { ground.beginRun(info); };
        sim::server::SimRunner runner(runnerConfig, ring, telemetryRing, &sceneRing);

        sim::server::HelloInfo hello;
        const sim::vehicle::HopperParams& vehicle = runnerConfig.hop.vehicle;
        hello.epoch = epoch;
        hello.vehicleName = vehicle.name;
        hello.vehicleLength = vehicle.length;
        hello.vehicleRadius = vehicle.radius;
        {
            const sim::vehicle::TowerParams& tower = runnerConfig.hop.tower;
            sim::server::TowerInfo& t = hello.tower;
            t.position[0] = tower.position[0];
            t.position[1] = tower.position[1];
            t.approachDir[0] = tower.approachSide[0];
            t.approachDir[1] = tower.approachSide[1];
            t.mastHalfWidth = tower.mastHalfWidth;
            t.mastHeight = tower.mastHeight;
            t.hingeHalfSpacing = tower.hingeHalfSpacing;
            t.hingeSetback = tower.hingeSetback;
            t.armLength = tower.armLength;
            t.armHalfWidth = tower.armHalfWidth;
            t.armThickness = tower.armThickness;
            t.railHeight = tower.railHeight;
            t.armOpenAngle = tower.armOpenAngle;
            t.armClosedAngle = tower.psiClosed(vehicle.catchPinOffset) - tower.armOpenAngle;  // inward direction angle
            t.pinHeight = vehicle.catchPinHeight;
            t.pinOffset = vehicle.catchPinOffset;
        }

        sim::server::TruthServer server(
            serverConfig, ring, telemetryRing, [&runner] { return runner.runId(); }, [&runner] { runner.requestRestart(); }, hello,
            &ground,
            sim::server::CameraSource{&sceneRing, runnerConfig.hop.videoLinks, sim::vehicle::cameraCatalog(vehicle)});

        serverPtr = &server;
        std::signal(SIGINT, onSignal);
        std::signal(SIGTERM, onSignal);
#ifdef _WIN32
        SetConsoleCtrlHandler(onConsoleEvent, TRUE);
#endif

        ground.start();
        runner.start();
        server.start();

        const int port = server.boundPort();
        std::printf("Truth server: http://localhost:%d/   GNC console: http://localhost:%d/gnc/\n", port, port);
        if (serverConfig.host == "0.0.0.0") {
            for (const std::string& ip : sim::server::localIPv4Addresses()) {
                std::printf("              http://%s:%d/   http://%s:%d/gnc/\n", ip.c_str(), port, ip.c_str(), port);
            }
            std::puts("(If Windows asks, allow access on Private networks so other devices can connect.)");
        } else {
            std::printf("              http://%s:%d/   http://%s:%d/gnc/\n", serverConfig.host.c_str(), port,
                        serverConfig.host.c_str(), port);
        }
        std::printf("Time scale %.3g, seed %llu, %s sensors, %s landing. Ctrl-C to stop.\n", runnerConfig.timeScale,
                    static_cast<unsigned long long>(runnerConfig.hop.seed),
                    runnerConfig.hop.idealSensors ? "ideal" : "modeled",
                    runnerConfig.hop.landing == fsw::LandingMode::Catch ? "catch" : "pad");
        if (groundConfig.archive) {
            std::printf("Telemetry archive: %s\n", std::filesystem::absolute(groundConfig.archiveDir).string().c_str());
        } else {
            std::puts("Telemetry archive: off");
        }
        for (const sim::vehicle::VideoLinkSpec& link : runnerConfig.hop.videoLinks) {
            for (int i = 0; i < link.outageCount; ++i) {
                const sim::vehicle::VideoOutage& o = link.outages[static_cast<std::size_t>(i)];
                std::printf("Video outage (test hook): %s link from T+%.3g s for %.3g s\n", link.name, o.start,
                            o.duration);
            }
        }
        if (groundConfig.selfTest) {
            std::puts("WARNING: --ground-selftest is on (test hook, not for production).");
        }
        std::fflush(stdout);

        while (!gSignalled.load() && !runner.failed()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }

        std::puts("Shutting down...");
        runner.stop();
        server.stop();
        ground.stop();
        std::printf("Snapshots dropped (ring full): %llu, dropped for slow clients: %llu\n",
                    static_cast<unsigned long long>(runner.droppedSnapshots()),
                    static_cast<unsigned long long>(server.droppedForClients()));
        std::printf("Telemetry frames dropped (ring full): %llu, dropped for slow clients: %llu\n",
                    static_cast<unsigned long long>(runner.droppedTelemetry()),
                    static_cast<unsigned long long>(server.telemetryDroppedForClients()));
        std::printf("Camera frames dropped (ring full): %llu, dropped for slow clients: %llu\n",
                    static_cast<unsigned long long>(runner.droppedSceneFrames()),
                    static_cast<unsigned long long>(server.cameraDroppedForClients()));
        std::fflush(stdout);
        gMainDone = true;
        return runner.failed() ? EXIT_FAILURE : EXIT_SUCCESS;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "error: %s\n", e.what());
        return EXIT_FAILURE;
    }
}
