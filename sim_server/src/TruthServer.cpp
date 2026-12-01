#include "sim/server/TruthServer.hpp"

#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <stdexcept>

#include "civetweb.h"
#include "sim/server/GroundJson.hpp"
#include "sim/server/TelemetryFrame.hpp"
#include "sim/vehicle/TruthSnapshot.hpp"

namespace sim::server {
namespace {

using Clock = std::chrono::steady_clock;

constexpr auto kRestartMinInterval = std::chrono::seconds(1);

// civetweb's own directory redirect uses the configured authentication domain
// as the host, which is wrong on a LAN, so /gnc and /cameras get a relative
// redirect instead. `user` is the target path. The query string (for example
// ?preset=prop) is kept; one with control characters is dropped.
int directoryRedirectHandler(mg_connection* conn, void* user) {
    const char* query = mg_get_request_info(conn)->query_string;
    if (query != nullptr) {
        for (const char* c = query; *c != '\0'; ++c) {
            if (static_cast<unsigned char>(*c) < 0x20) {
                query = nullptr;
                break;
            }
        }
    }
    mg_printf(conn,
              "HTTP/1.1 302 Found\r\nLocation: %s%s%s\r\nContent-Length: 0\r\nConnection: close\r\n\r\n",
              static_cast<const char*>(user), query != nullptr ? "?" : "", query != nullptr ? query : "");
    return 1;
}

const char* statusText(int status) {
    switch (status) {
        case 200: return "OK";
        case 400: return "Bad Request";
        case 404: return "Not Found";
        case 409: return "Conflict";
        case 413: return "Payload Too Large";
        case 503: return "Service Unavailable";
        default: return "Error";
    }
}

// GET /api/v1/...: all logic lives in GroundService::handleHttp (docs/protocol/ground_service.md).
int apiHandler(mg_connection* conn, void* user) {
    GroundService* ground = static_cast<GroundService*>(user);
    const mg_request_info* info = mg_get_request_info(conn);
    HttpResponse r;
    if (std::string_view(info->request_method) != "GET") {
        r.status = 400;
        r.body = ground::errorBody("bad_request", "only GET is supported");
    } else {
        r = ground->handleHttp(info->local_uri != nullptr ? info->local_uri : "",
                               info->query_string != nullptr ? info->query_string : "");
    }
    mg_printf(conn,
              "HTTP/1.1 %d %s\r\nContent-Type: %s\r\nContent-Length: %zu\r\nCache-Control: no-store\r\n"
              "Connection: close\r\n",
              r.status, statusText(r.status), r.contentType.c_str(), r.body.size());
    for (const auto& h : r.headers) {
        mg_printf(conn, "%s: %s\r\n", h.first.c_str(), h.second.c_str());
    }
    mg_printf(conn, "\r\n");
    if (!r.body.empty()) {
        mg_write(conn, r.body.data(), r.body.size());
    }
    return 1;
}

}  // namespace

TruthServer::TruthServer(const TruthServerConfig& config, SnapshotRing& ring, TelemetryRing& telemetryRing,
                         std::function<uint32_t()> currentRunId, std::function<void()> onRestart,
                         const HelloInfo& helloTemplate, GroundService* ground, const CameraSource& camera)
    : config_(config),
      ring_(ring),
      telemetryRing_(telemetryRing),
      currentRunId_(std::move(currentRunId)),
      onRestart_(std::move(onRestart)),
      helloTemplate_(helloTemplate),
      ground_(ground),
      camera_(camera),
      truth_(kQueueCapacity, connections_, kMaxClients),
      telemetry_(kTelemetryQueueCapacity, connections_, kMaxClients),
      video_(kCameraQueueCapacity, connections_, kMaxClients) {
    helloTemplate_.timeScale = config.timeScale;
    truth_.setJoinHook([this](std::vector<WsEndpoint::Item>& initial) { truthJoin(initial); });
    truth_.setTextHandler([this](std::string_view text) {
        if (parseClientMessage(text) == ClientMsg::Restart && onRestart_ && acceptRestart()) {
            onRestart_();
        }
    });
    telemetry_.setJoinHook([this](std::vector<WsEndpoint::Item>& initial) { telemetryJoin(initial); });
    // No text handler: the camera stream ignores everything a client sends.
    video_.setJoinHook([this](std::vector<WsEndpoint::Item>& initial) { cameraJoin(initial); });
    // A console cannot command anything; the only client messages are alarm acknowledgements.
    if (ground_ != nullptr) {
        ground_->setPublish([this](std::string json, bool essential) {
            WsEndpoint::Item item;
            item.essential = essential;
            item.text = std::move(json);
            const std::lock_guard<std::mutex> lock(telemetry_.mutex());
            telemetry_.enqueueAllLocked(item);
        });
        ground_->setReply([this](const void* client, std::string json) { telemetry_.sendTo(client, std::move(json)); });
        telemetry_.setClientTextHandler(
            [this](std::string_view text, const void* client) { ground_->handleClientMessage(text, client); });
    }
}

TruthServer::~TruthServer() { stop(); }

std::size_t TruthServer::clientCount() const {
    return truth_.clientCount() + telemetry_.clientCount() + video_.clientCount();
}

uint64_t TruthServer::cameraDroppedForClients() const { return video_.droppedForClients(); }

uint64_t TruthServer::droppedForClients() const { return truth_.droppedForClients(); }

uint64_t TruthServer::telemetryDroppedForClients() const { return telemetry_.droppedForClients(); }

void TruthServer::start() {
    std::error_code ec;
    if (!std::filesystem::is_directory(config_.webRoot, ec)) {
        throw std::runtime_error("web root does not exist or is not a directory: " + config_.webRoot);
    }

    mg_init_library(0);

    const std::string listening = config_.host + ":" + std::to_string(config_.port);
    const std::string numThreads = std::to_string(kMaxClients + kHttpWorkers);
    const char* options[] = {"listening_ports",
                             listening.c_str(),
                             "document_root",
                             config_.webRoot.c_str(),
                             "enable_directory_listing",
                             "no",
                             "enable_websocket_ping_pong",
                             "yes",
                             // The WebSocket read loop wakes this often to notice a connection
                             // marked for closing and to send keepalive pings.
                             "websocket_timeout_ms",
                             "1000",
                             // Also bounds how long one blocked socket write can last.
                             "request_timeout_ms",
                             "5000",
                             "tcp_nodelay",
                             "1",
                             "num_threads",
                             numThreads.c_str(),
                             "static_file_max_age",
                             "0",  // dev server: always revalidate
                             "extra_mime_types",
                             ".js=text/javascript,.mjs=text/javascript,.glb=model/gltf-binary,"
                             ".gltf=model/gltf+json,.wasm=application/wasm",
                             nullptr};

    mg_callbacks callbacks{};
    ctx_ = mg_start(&callbacks, this, options);
    if (ctx_ == nullptr) {
        throw std::runtime_error("cannot listen on " + listening + " (port in use or address not available)");
    }
    static char gncRoot[] = "/gnc/";
    static char camerasRoot[] = "/cameras/";
    mg_set_request_handler(ctx_, "/gnc$", directoryRedirectHandler, gncRoot);
    mg_set_request_handler(ctx_, "/cameras$", directoryRedirectHandler, camerasRoot);
    truth_.attach(ctx_, "/ws/truth");
    telemetry_.attach(ctx_, "/ws/telemetry");
    if (camera_.ring != nullptr) {
        video_.attach(ctx_, "/ws/camera");
    }
    if (ground_ != nullptr) {
        mg_set_request_handler(ctx_, "/api/v1/", apiHandler, ground_);
    }

    mg_server_port ports[4] = {};
    const int n = mg_get_server_ports(ctx_, 4, ports);
    boundPort_ = n > 0 ? ports[0].port : config_.port;

    stopping_ = false;
    truthBroadcaster_ = std::thread([this] { truthBroadcasterMain(); });
    telemetryBroadcaster_ = std::thread([this] { telemetryBroadcasterMain(); });
    if (camera_.ring != nullptr) {
        cameraBroadcaster_ = std::thread([this] { cameraBroadcasterMain(); });
    }
}

void TruthServer::stop() {
    stopping_ = true;
    if (truthBroadcaster_.joinable()) {
        truthBroadcaster_.join();
    }
    if (telemetryBroadcaster_.joinable()) {
        telemetryBroadcaster_.join();
    }
    if (cameraBroadcaster_.joinable()) {
        cameraBroadcaster_.join();
    }
    if (ctx_ != nullptr) {
        // Wake every sender; civetweb's close handler then joins each one.
        truth_.markAllDead();
        telemetry_.markAllDead();
        video_.markAllDead();
        mg_stop(ctx_);
        ctx_ = nullptr;
    }
}

void TruthServer::truthJoin(std::vector<WsEndpoint::Item>& initial) {
    HelloInfo hello = helloTemplate_;
    hello.runId = haveLatest_ ? latestRunId_ : currentRunId_();  // match the snapshot that follows
    WsEndpoint::Item helloItem;
    helloItem.text = makeHello(hello);
    initial.push_back(std::move(helloItem));
    if (haveLatest_) {
        WsEndpoint::Item snap;
        snap.binary = true;
        snap.size = latest_.size();
        std::copy(latest_.begin(), latest_.end(), snap.data.begin());
        initial.push_back(std::move(snap));
    }
}

void TruthServer::telemetryJoin(std::vector<WsEndpoint::Item>& initial) {
    WsEndpoint::Item helloItem;
    const uint32_t runId = telemetryRunId_ != 0 ? telemetryRunId_ : currentRunId_();
    helloItem.text = makeTelemetryHello(runId, config_.timeScale, ground_ != nullptr ? GroundService::helloFields() : std::string());
    initial.push_back(std::move(helloItem));
    for (const CvtEntry& e : cvt_) {
        if (e.valid) {
            initial.push_back(e.item);
        }
    }
    if (ground_ != nullptr) {
        // Lock order: endpoint mutex (held here), then the ground mutex inside joinJson.
        WsEndpoint::Item state;
        state.text = ground_->joinJson(runId);
        initial.push_back(std::move(state));
    }
}

void TruthServer::cameraJoin(std::vector<WsEndpoint::Item>& initial) {
    HelloInfo hello = helloTemplate_;
    hello.runId = cameraRunId_ != 0 ? cameraRunId_ : currentRunId_();  // match the frames that follow
    // How stale each replayed frame already is: a link may have been dead for a long time. Computed in the
    // same critical section that picks the frames, so the ages belong to exactly those frames.
    ReplayAges ages;
    const Clock::time_point now = Clock::now();
    for (std::size_t i = 0; i < latestScene_.size(); ++i) {
        if (haveScene_[i]) {
            ages[i] = std::chrono::duration<double>(now - latestSceneSent_[i]).count();
        }
    }
    WsEndpoint::Item helloItem;
    helloItem.text = makeCameraHello(hello, camera_.links, camera_.cameras, ages);
    initial.push_back(std::move(helloItem));
    for (std::size_t i = 0; i < latestScene_.size(); ++i) {
        if (haveScene_[i]) {
            initial.push_back(latestScene_[i]);
        }
    }
    if (cameraRunEnded_) {
        WsEndpoint::Item ended;
        ended.text = makeRunEnded(cameraRunId_);
        initial.push_back(std::move(ended));
    }
}

bool TruthServer::acceptRestart() {
    const std::lock_guard<std::mutex> lock(restartMutex_);
    const Clock::time_point now = Clock::now();
    if (haveRestart_ && now - lastRestart_ < kRestartMinInterval) {
        if (now - lastRestartLog_ >= kRestartMinInterval) {
            lastRestartLog_ = now;
            std::fprintf(stderr, "restart request ignored (rate limit: 1 per second)\n");
        }
        return false;
    }
    haveRestart_ = true;
    lastRestart_ = now;
    return true;
}

void TruthServer::enqueueSnapshot(const WireSnapshot& wire, bool essential) {
    static_assert(kSnapshotWireSize <= WsEndpoint::kMaxBinary);
    WsEndpoint::Item item;
    item.binary = true;
    item.essential = essential;
    item.size = wire.size();
    std::copy(wire.begin(), wire.end(), item.data.begin());
    truth_.enqueueAllLocked(item);
}

void TruthServer::truthBroadcasterMain() {
    constexpr auto kHeartbeat = std::chrono::seconds(1);
    constexpr auto kIdleSleep = std::chrono::milliseconds(2);

    vehicle::TruthSnapshot s;
    WireSnapshot wire{};
    Clock::time_point lastHeartbeat = Clock::now();

    while (!stopping_) {
        bool drained = false;
        while (!stopping_ && ring_.tryPop(s)) {
            drained = true;
            encodeSnapshot(s, wire);
            const bool halted = (s.flags & vehicle::kSnapHalted) != 0;
            // run_started, the latest-snapshot update and the snapshot fan-out are one
            // critical section, so a joining client sees a consistent picture.
            const std::lock_guard<std::mutex> lock(truth_.mutex());
            if (s.runId != lastRunId_) {
                lastRunId_ = s.runId;
                WsEndpoint::Item started;
                started.essential = true;
                started.text = makeRunStarted(s.runId);
                truth_.enqueueAllLocked(started);
            }
            latest_ = wire;
            haveLatest_ = true;
            latestHalted_ = halted;
            latestRunId_ = s.runId;
            enqueueSnapshot(wire, halted);
            if (halted) {
                lastHeartbeat = Clock::now();
            }
        }
        if (!drained) {
            std::this_thread::sleep_for(kIdleSleep);
        }

        const Clock::time_point now = Clock::now();
        if (now - lastHeartbeat >= kHeartbeat) {
            const std::lock_guard<std::mutex> lock(truth_.mutex());
            if (latestHalted_) {
                enqueueSnapshot(latest_, false);  // heartbeat: droppable, same step
                lastHeartbeat = now;
            }
        }
    }
}

void TruthServer::cameraBroadcasterMain() {
    constexpr auto kIdleSleep = std::chrono::milliseconds(2);
    static_assert(kSceneFrameWireSize <= WsEndpoint::kMaxBinary);

    SceneItem s;
    WireSceneFrame wire{};

    while (!stopping_) {
        bool drained = false;
        while (!stopping_ && camera_.ring->tryPop(s)) {
            drained = true;
            WsEndpoint::Item item;
            if (s.kind == SceneItem::Kind::Frame) {
                if (s.frame.linkId >= latestScene_.size()) {
                    continue;
                }
                encodeSceneFrame(s.frame, wire);
                item.binary = true;
                item.size = wire.size();
                std::copy(wire.begin(), wire.end(), item.data.begin());
            } else {
                item.essential = true;  // JSON messages are never dropped
                item.text = s.kind == SceneItem::Kind::RunStarted ? makeRunStarted(s.runId) : makeRunEnded(s.runId);
            }
            // The join state update and the fan-out are one critical section, so a
            // joining client sees a consistent picture.
            const std::lock_guard<std::mutex> lock(video_.mutex());
            switch (s.kind) {
                case SceneItem::Kind::RunStarted:
                    cameraRunId_ = s.runId;
                    cameraRunEnded_ = false;
                    haveScene_.fill(false);  // current run only
                    break;
                case SceneItem::Kind::Frame:
                    latestScene_[s.frame.linkId] = item;
                    haveScene_[s.frame.linkId] = true;
                    latestSceneSent_[s.frame.linkId] = Clock::now();
                    break;
                case SceneItem::Kind::RunEnded:
                    cameraRunEnded_ = true;
                    break;
            }
            video_.enqueueAllLocked(item);
        }
        if (!drained) {
            std::this_thread::sleep_for(kIdleSleep);
        }
    }
}

void TruthServer::telemetryBroadcasterMain() {
    constexpr auto kIdleSleep = std::chrono::milliseconds(2);
    static_assert(kMaxGroundFrame <= WsEndpoint::kMaxBinary);

    TelemetryItem t;
    uint32_t lastRunId = 0;
    uint8_t frame[kMaxGroundFrame];

    while (!stopping_) {
        bool drained = false;
        while (!stopping_ && telemetryRing_.tryPop(t)) {
            drained = true;
            if (t.length < kMinCcsdsPacket) {
                continue;
            }
            const uint16_t apid = packetApid(t.bytes);
            WsEndpoint::Item item;
            item.binary = true;
            item.size = encodeGroundFrame(t, frame);
            std::copy(frame, frame + item.size, item.data.begin());

            // run_started, the table update and the fan-out are one critical
            // section, so a joining client sees a consistent picture.
            {
                const std::lock_guard<std::mutex> lock(telemetry_.mutex());
                if (t.runId != lastRunId) {
                    lastRunId = t.runId;
                    telemetryRunId_ = t.runId;
                    for (CvtEntry& e : cvt_) {
                        e.valid = false;  // current run only
                    }
                    WsEndpoint::Item started;
                    started.essential = true;
                    uint64_t seed = 0;
                    started.text = (ground_ != nullptr && ground_->runSeed(t.runId, seed)) ? makeRunStarted(t.runId, seed)
                                                                                          : makeRunStarted(t.runId);
                    telemetry_.enqueueAllLocked(started);
                }
                CvtEntry* slot = nullptr;
                for (CvtEntry& e : cvt_) {
                    if (e.valid && e.apid == apid) {
                        slot = &e;
                        break;
                    }
                    if (!e.valid && slot == nullptr) {
                        slot = &e;
                    }
                }
                if (slot != nullptr) {
                    slot->valid = true;
                    slot->apid = apid;
                    slot->item = item;
                }
                telemetry_.enqueueAllLocked(item);
            }
            if (ground_ != nullptr) {
                ground_->offer(t);  // after the live fan-out; never blocks
            }
        }
        if (!drained) {
            std::this_thread::sleep_for(kIdleSleep);
        }
    }
}

}  // namespace sim::server
