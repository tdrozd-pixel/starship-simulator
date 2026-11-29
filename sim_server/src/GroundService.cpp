#include "sim/server/GroundService.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <ctime>

#include "sim/server/GroundJson.hpp"
#include "sim/server/TelemetryFrame.hpp"
#include "sim/server/ground/History.hpp"
#include "sim/server/ground/PacketDecoder.hpp"

namespace sim::server {
namespace {

namespace fs = std::filesystem;
using Clock = std::chrono::steady_clock;
using namespace ground;

constexpr double kLinkIntervalSim = 0.5;            // [s] sim time between link messages (2 Hz)
constexpr auto kFlushInterval = std::chrono::milliseconds(100);
constexpr double kSilentWallSeconds = 1.5;          // [s] wall time without any packet (PLACEHOLDER)
constexpr auto kSilentLinkInterval = std::chrono::milliseconds(500);
constexpr double kHistoryLatencyMarginSec = 0.5;    // [s] PLACEHOLDER, docs/protocol/ground_service.md
constexpr std::size_t kMaxRunsListed = 100;
constexpr std::size_t kEventsDefaultLimit = 200;
constexpr std::size_t kEventsMaxLimit = 1000;
constexpr char kAlarmPrefix[] = "{\"type\":\"alarm\",";

HttpResponse jsonError(int status, const char* code, const std::string& message) {
    HttpResponse r;
    r.status = status;
    r.body = errorBody(code, message);
    return r;
}

bool parseU64(const std::string& s, std::uint64_t& out) {
    if (s.empty()) {
        return false;
    }
    const bool hex = s.size() > 2 && s[0] == '0' && (s[1] == 'x' || s[1] == 'X');
    char* end = nullptr;
    errno = 0;
    const unsigned long long v = std::strtoull(s.c_str() + (hex ? 2 : 0), &end, hex ? 16 : 10);
    if (errno != 0 || end == s.c_str() || *end != '\0' || s[0] == '-' || s[0] == '+') {
        return false;
    }
    out = v;
    return true;
}

bool parseDouble(const std::string& s, double& out) {
    if (s.empty()) {
        return false;
    }
    char* end = nullptr;
    errno = 0;
    const double v = std::strtod(s.c_str(), &end);
    if (errno != 0 || *end != '\0' || !std::isfinite(v)) {
        return false;
    }
    out = v;
    return true;
}

std::string utcStamp(std::time_t t) {
    std::tm tmv{};
#ifdef _WIN32
    gmtime_s(&tmv, &t);
#else
    gmtime_r(&t, &tmv);
#endif
    char buf[32];
    std::strftime(buf, sizeof buf, "%Y%m%dT%H%M%SZ", &tmv);
    return buf;
}

// "run4_20261125T101500Z.tlmarc" gives run 4 and stamp "20261125T101500Z".
bool parseRunFileName(const std::string& name, std::uint32_t& run, std::string& stamp) {
    const std::string ext = ".tlmarc";
    if (name.size() <= ext.size() || name.compare(name.size() - ext.size(), ext.size(), ext) != 0 ||
        name.compare(0, 3, "run") != 0) {
        return false;
    }
    const std::size_t us = name.find('_');
    if (us == std::string::npos || us <= 3) {
        return false;
    }
    std::uint64_t v = 0;
    if (!parseU64(name.substr(3, us - 3), v) || v > 0xFFFFFFFFULL) {
        return false;
    }
    run = static_cast<std::uint32_t>(v);
    stamp = name.substr(us + 1, name.size() - ext.size() - us - 1);
    return true;
}

std::string stripType(const std::string& msg) {
    if (msg.compare(0, sizeof(kAlarmPrefix) - 1, kAlarmPrefix) == 0) {
        return "{" + msg.substr(sizeof(kAlarmPrefix) - 1);
    }
    return msg;
}

}  // namespace

GroundService::GroundService(GroundConfig config, Publish publish)
    : config_(std::move(config)), publish_(std::move(publish)) {
    for (std::size_t i = 0; i < kParamCount; ++i) {
        if (std::string(kParams[i].path) == "fsw_status.mode") {
            modeParam_ = static_cast<std::uint16_t>(i);
        }
    }
}

GroundService::~GroundService() { stop(); }

void GroundService::start() {
    if (worker_.joinable()) {
        return;
    }
    stop_ = false;
    lastPacketWall_ = Clock::now();
    nextFlush_ = lastPacketWall_ + kFlushInterval;
    nextSilentLink_ = lastPacketWall_;
    worker_ = std::thread([this] { workerMain(); });
}

void GroundService::stop() {
    if (worker_.joinable()) {
        stop_ = true;
        wake_.notify_all();
        worker_.join();
    }
}

void GroundService::beginRun(const RunInfo& info) noexcept {
    const std::lock_guard<std::mutex> lock(infoMutex_);
    infos_[infoCount_ % kInfoSlots] = info;
    ++infoCount_;
}

bool GroundService::runSeed(std::uint32_t runId, std::uint64_t& seed) const {
    const std::lock_guard<std::mutex> lock(infoMutex_);
    const std::size_t n = std::min(infoCount_, kInfoSlots);
    for (std::size_t i = 0; i < n; ++i) {
        if (infos_[i].runId == runId) {
            seed = infos_[i].seed;
            return true;
        }
    }
    return false;
}

void GroundService::offer(const TelemetryItem& item) noexcept {
    if (!ring_.tryPush(item)) {
        droppedOffers_.fetch_add(1, std::memory_order_relaxed);
    }
}

void GroundService::submit(OperatorAction action) {
    Command c;
    c.kind = action.kind == OperatorAction::Kind::Ack ? Command::Kind::Ack : Command::Kind::AckAll;
    c.action = std::move(action);
    {
        const std::lock_guard<std::mutex> lock(commandMutex_);
        if (commands_.size() < 1024) {
            commands_.push_back(std::move(c));
        }
    }
    wake_.notify_all();
}

void GroundService::handleClientMessage(std::string_view text, const void* client) {
    const ClientMessage m = parseGroundClientMessage(text);
    if (m.type == ClientMessage::Type::Unknown) {
        return;
    }
    if (m.type == ClientMessage::Type::Ack && m.malformed) {
        if (reply_) {
            reply_(client, ackRejectedMessage(false, 0, "malformed"));
        }
        return;
    }
    OperatorAction a;
    a.kind = m.type == ClientMessage::Type::Ack ? OperatorAction::Kind::Ack : OperatorAction::Kind::AckAll;
    a.alarmId = m.alarmId;
    a.client = client;
    submit(std::move(a));
}

std::uint32_t GroundService::currentRunId() const {
    const std::lock_guard<std::mutex> lock(mutex_);
    return runId_;
}

fs::path GroundService::currentArchivePath() const {
    const std::lock_guard<std::mutex> lock(mutex_);
    return archivePath_;
}

std::string GroundService::helloFields() { return helloGroundFields(); }

// ---------------------------------------------------------------------------------------------
// Worker

void GroundService::workerMain() {
    TelemetryItem item;
    Outbox out;
    while (!stop_.load()) {
        bool did = false;
        std::deque<Command> cmds;
        {
            const std::lock_guard<std::mutex> lock(commandMutex_);
            cmds.swap(commands_);
        }
        for (const Command& c : cmds) {
            processCommand(c, out);
            flush(out);
            did = true;
        }
        for (int n = 0; n < 256 && ring_.tryPop(item); ++n) {
            processPacket(item, out);
            flush(out);
            processed_.fetch_add(1, std::memory_order_relaxed);
            did = true;
        }
        const Clock::time_point now = Clock::now();
        silentCheck(now, out);
        flush(out);
        if (now >= nextFlush_) {
            nextFlush_ = now + kFlushInterval;
            if (writer_ && writer_->isOpen() && writer_->flush()) {
                committed_.store(writer_->committedBytes());
            }
            if (eventsFile_.is_open()) {
                eventsFile_.flush();
            }
        }
        if (!did) {
            std::unique_lock<std::mutex> lock(wakeMutex_);
            wake_.wait_for(lock, std::chrono::milliseconds(2));
        }
    }
    closeArchive();
}

void GroundService::flush(Outbox& out) {
    if (out.messages.empty() && out.droppable.empty() && out.replies.empty() && out.eventLines.empty()) {
        return;
    }
    if (eventsFile_.is_open()) {
        for (const std::string& line : out.eventLines) {
            eventsFile_.write(line.data(), static_cast<std::streamsize>(line.size()));
            eventsFile_.put('\n');
        }
    }
    if (publish_) {
        for (std::string& m : out.messages) {
            publish_(std::move(m), true);
        }
        for (std::string& m : out.droppable) {
            publish_(std::move(m), false);
        }
    }
    if (reply_) {
        for (auto& r : out.replies) {
            reply_(r.first, std::move(r.second));
        }
    }
    out.clear();
}

void GroundService::openArchive(const RunInfo& info) {
    if (!config_.archive) {
        return;
    }
    std::error_code ec;
    fs::create_directories(config_.archiveDir, ec);
    const std::time_t nowUnix = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
    const fs::path path = config_.archiveDir / ("run" + std::to_string(info.runId) + "_" + utcStamp(nowUnix) + ".tlmarc");
    ArchiveHeader h;
    h.runId = info.runId;
    h.seed = info.seed;
    h.dictionaryVersion = kDictionaryVersion;
    h.dictionaryHash = kDictionaryHash;
    h.timeScale = info.timeScale;
    h.startUnix = static_cast<std::int64_t>(nowUnix);
    h.flags = (info.idealSensors ? kArchiveFlagIdeal : 0U) | (info.landingMode == 1 ? kArchiveFlagCatch : 0U);
    auto w = std::make_unique<ArchiveWriter>();
    std::string err;
    if (!w->open(path, h, &err)) {
        if (!warnedArchive_) {
            warnedArchive_ = true;
            std::fprintf(stderr, "ground: cannot open archive %s (%s); continuing without it\n", path.string().c_str(),
                         err.c_str());
        }
        return;
    }
    fs::path events = path;
    events.replace_extension(".events.jsonl");
    eventsFile_.open(events, std::ios::binary | std::ios::trunc);
    writer_ = std::move(w);
    const std::lock_guard<std::mutex> lock(mutex_);
    archivePath_ = path;
    eventsPath_ = events;
    committed_.store(writer_->committedBytes());
    archiveOpen_ = true;
}

void GroundService::closeArchive() {
    if (writer_) {
        writer_->flush();
        committed_.store(writer_->committedBytes());
        writer_->close();
        writer_.reset();
    }
    if (eventsFile_.is_open()) {
        eventsFile_.flush();
        eventsFile_.close();
    }
    const std::lock_guard<std::mutex> lock(mutex_);
    archiveOpen_ = false;
}

void GroundService::startRun(const TelemetryItem& first) {
    RunInfo info;
    info.runId = first.runId;
    {
        const std::lock_guard<std::mutex> lock(infoMutex_);
        const std::size_t n = std::min(infoCount_, kInfoSlots);
        for (std::size_t i = 0; i < n; ++i) {
            if (infos_[i].runId == first.runId) {
                info = infos_[i];
            }
        }
    }
    closeArchive();
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        runId_ = info.runId;
        run_ = info;
        tracker_.reset();
        limits_.reset();
        alarms_.reset();
        link_.reset();
        renderedSeq_ = 0;
        times_.clear();
        eventRing_.clear();
        packets_ = 0;
        haveMet_ = false;
        groundNow_ = 0.0;
        firstGround_ = 0.0;
        lastGround_ = 0.0;
        mode_ = -1;
        silent_ = false;
        maxId_ = 0;
        archivePath_.clear();
        eventsPath_.clear();
        committed_.store(0);
    }
    nextLinkAt_ = 0.0;
    openArchive(info);
}

void GroundService::processPacket(const TelemetryItem& item, Outbox& out) {
    if (item.runId != runId_) {
        if (item.runId < runId_) {
            return;  // late packet of an older run
        }
        startRun(item);
        const std::lock_guard<std::mutex> lock(mutex_);
        out.messages.push_back(stateJsonLocked(runId_));
    }
    lastPacketWall_ = Clock::now();
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        if (!haveMet_) {
            firstGround_ = item.groundTime;
        }
        haveMet_ = true;
        groundNow_ = std::max(groundNow_, item.groundTime);
        lastGround_ = groundNow_;
        ++packets_;
        if (silent_) {
            silent_ = false;
            alarms_.onLink("link.all", Level::Nominal, item.groundTime);
        }
        PacketView view;
        if (parsePacket(item.bytes, item.length, view) == DecodeError::None) {
            const SeqResult seq = tracker_.observe(view.apid, view.seq);
            link_.onPacket(view.apid, seq, view.onboardTime, item.groundTime);
            if (seq.accepted) {
                if (view.apid == kPackets[0].apid) {
                    const double m = readParam(kParams[modeParam_], view);
                    mode_ = std::isnan(m) ? -1 : static_cast<int>(m);
                }
                LimitEvent evs[64];
                const std::size_t n = limits_.evaluatePacket(view, mode_, evs, 64);
                for (std::size_t i = 0; i < n; ++i) {
                    alarms_.onLimit(evs[i], view.onboardTime);
                }
            }
        }
        if (groundNow_ >= nextLinkAt_) {
            nextLinkAt_ = groundNow_ + kLinkIntervalSim;
            link_.evaluate(groundNow_, alarms_);
            out.droppable.push_back(linkJsonLocked(true, groundNow_));
        }
        collectEventsLocked(out);
    }
    if (writer_ && writer_->isOpen()) {
        writer_->append(item.groundTime, item.bytes, item.length);  // regardless of acceptance
    }
}

void GroundService::processCommand(const Command& cmd, Outbox& out) {
    const std::lock_guard<std::mutex> lock(mutex_);
    switch (cmd.kind) {
        case Command::Kind::Ack: {
            const std::uint32_t id = cmd.action.alarmId;
            if (runId_ == 0) {
                out.replies.emplace_back(cmd.action.client, ackRejectedMessage(true, id, "no_run"));
                return;
            }
            if (!alarms_.acknowledge(id, groundNow_)) {
                const char* reason = (id != 0 && id <= maxId_) ? "not_acknowledgeable" : "unknown_alarm";
                out.replies.emplace_back(cmd.action.client, ackRejectedMessage(true, id, reason));
            }
            break;
        }
        case Command::Kind::AckAll:
            if (runId_ == 0) {
                out.replies.emplace_back(cmd.action.client, ackRejectedMessage(false, 0, "no_run"));
                return;
            }
            alarms_.acknowledgeAll(groundNow_);
            break;
        case Command::Kind::SelfTestRaise:
            if (config_.selfTest && runId_ != 0) {
                alarms_.onLink("selftest.synthetic", Level::Caution, groundNow_);
            }
            break;
        case Command::Kind::SelfTestClear:
            if (config_.selfTest && runId_ != 0) {
                alarms_.onLink("selftest.synthetic", Level::Nominal, groundNow_);
            }
            break;
    }
    collectEventsLocked(out);
}

void GroundService::silentCheck(Clock::time_point wallNow, Outbox& out) {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (runId_ == 0 || !haveMet_) {
        return;
    }
    const double elapsed = std::chrono::duration<double>(wallNow - lastPacketWall_).count();
    if (elapsed < kSilentWallSeconds) {
        return;
    }
    const double now = groundNow_ + elapsed * run_.timeScale;
    if (!silent_) {
        silent_ = true;
        alarms_.onLink("link.all", Level::Warning, now);
        collectEventsLocked(out);
    }
    if (wallNow >= nextSilentLink_) {
        nextSilentLink_ = wallNow + kSilentLinkInterval;
        out.droppable.push_back(linkJsonLocked(true, now));
    }
}

void GroundService::collectEventsLocked(Outbox& out) {
    if (alarms_.eventCount() <= renderedSeq_) {
        return;
    }
    std::vector<AlarmEvent> events;
    alarms_.eventsSince(renderedSeq_, kAlarmEventRing, events);
    for (const AlarmEvent& ev : events) {
        AlarmTimes& tm = times_[ev.id];
        if (ev.level != Level::Nominal) {
            tm.level = ev.level;
        }
        switch (ev.kind) {
            case AlarmEventKind::Raised:
                tm.raisedAt = ev.t;
                tm.ackedAt = 0.0;
                tm.rtnAt = 0.0;
                break;
            case AlarmEventKind::Escalated: tm.ackedAt = 0.0; break;
            case AlarmEventKind::Acknowledged: tm.ackedAt = ev.t; break;
            case AlarmEventKind::Returned:
            case AlarmEventKind::Cleared:
            case AlarmEventKind::Inhibited: tm.rtnAt = ev.t; break;
            case AlarmEventKind::Deescalated: break;
        }
        maxId_ = std::max(maxId_, ev.id);
        AlarmView v;
        v.id = ev.id;
        v.key = std::string(ev.key.view());
        v.level = tm.level;
        v.state = ev.state;
        v.value = ev.value;
        v.param = ev.param;
        v.raisedAt = tm.raisedAt;
        v.ackedAt = tm.ackedAt;
        v.rtnAt = tm.rtnAt;
        std::string msg = alarmMessage(ev.seq, ev.kind, ev.t, v);
        eventRing_.emplace_back(ev.seq, msg);
        if (eventRing_.size() > kAlarmEventRing) {
            eventRing_.pop_front();
        }
        out.eventLines.push_back(msg);
        out.messages.push_back(std::move(msg));
        if (ev.state == AlarmState::Normal) {
            times_.erase(ev.id);
        }
        renderedSeq_ = std::max(renderedSeq_, ev.seq);
    }
}

std::string GroundService::linkJsonLocked(bool withType, double now) const {
    return linkJson(withType, runId_, haveMet_, link_.met(), std::max(groundNow_, now), link_.lossPercent(now), link_,
                    now);
}

std::string GroundService::stateJsonLocked(std::uint32_t runId) const {
    if (runId == runId_) {
        return stateMessage(runId_, haveMet_, link_.met(), groundNow_, alarms_.snapshot(),
                            linkJsonLocked(false, groundNow_), alarms_.eventCount());
    }
    const LinkMonitor fresh;
    return stateMessage(runId, false, 0.0, 0.0, {}, linkJson(false, runId, false, 0.0, 0.0, 0.0, fresh, 0.0), 0);
}

std::string GroundService::joinJson(std::uint32_t expectedRunId) const {
    const std::lock_guard<std::mutex> lock(mutex_);
    return stateJsonLocked(expectedRunId != 0 ? expectedRunId : runId_);
}

// ---------------------------------------------------------------------------------------------
// HTTP

bool GroundService::acquireHttpSlot() noexcept {
    if (httpInFlight_.fetch_add(1) >= kMaxHttp) {
        httpInFlight_.fetch_sub(1);
        return false;
    }
    return true;
}

void GroundService::releaseHttpSlot() noexcept { httpInFlight_.fetch_sub(1); }

HttpResponse GroundService::handleHttp(std::string_view path, std::string_view query) {
    if (!acquireHttpSlot()) {
        return jsonError(503, "busy", "too many concurrent requests; retry with backoff");
    }
    struct Release {
        GroundService* s;
        ~Release() { s->releaseHttpSlot(); }
    } release{this};

    while (path.size() > 1 && path.back() == '/') {
        path.remove_suffix(1);
    }
    if (path == "/api/v1/runs") {
        HttpResponse r;
        r.body = runsJson();
        return r;
    }
    if (path == "/api/v1/history") {
        return handleHistory(query);
    }
    if (path == "/api/v1/alarms") {
        return handleAlarms(query);
    }
    if (config_.selfTest && (path == "/api/v1/selftest/alarm" || path == "/api/v1/selftest/clear")) {
        Command c;
        c.kind = path == "/api/v1/selftest/alarm" ? Command::Kind::SelfTestRaise : Command::Kind::SelfTestClear;
        {
            const std::lock_guard<std::mutex> lock(commandMutex_);
            commands_.push_back(std::move(c));
        }
        wake_.notify_all();
        HttpResponse r;
        r.body = "{\"ok\":true}";
        return r;
    }
    return jsonError(404, "not_found", "no such resource");
}

int GroundService::findRunFile(std::uint32_t run, fs::path& path, std::uint64_t& limit) const {
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        if (run == runId_ && runId_ != 0) {
            if (archivePath_.empty()) {
                return 2;
            }
            path = archivePath_;
            limit = archiveOpen_ ? committed_.load() : kNoLimit;
            return 0;
        }
    }
    std::error_code ec;
    std::string bestStamp;
    bool found = false;
    for (fs::directory_iterator it(config_.archiveDir, ec), end; !ec && it != end; it.increment(ec)) {
        std::uint32_t id = 0;
        std::string stamp;
        if (parseRunFileName(it->path().filename().string(), id, stamp) && id == run && (!found || stamp > bestStamp)) {
            bestStamp = stamp;
            path = it->path();
            found = true;
        }
    }
    limit = kNoLimit;
    return found ? 0 : 1;
}

HttpResponse GroundService::handleHistory(std::string_view query) {
    const auto apidV = queryValues(query, "apid");
    std::uint64_t apid = 0;
    if (apidV.empty() || !parseU64(apidV.front(), apid) || apid > kMaxApid) {
        return jsonError(400, "bad_request", "apid is required (decimal or 0x hex)");
    }
    HistoryQuery q;
    q.apid = static_cast<std::uint16_t>(apid);
    q.latencyMargin = kHistoryLatencyMarginSec;
    if (const auto v = queryValues(query, "from"); !v.empty() && !parseDouble(v.front(), q.fromOnboard)) {
        return jsonError(400, "bad_request", "from must be a finite number");
    }
    if (const auto v = queryValues(query, "to"); !v.empty() && !parseDouble(v.front(), q.toOnboard)) {
        return jsonError(400, "bad_request", "to must be a finite number");
    }
    if (q.fromOnboard > q.toOnboard) {
        return jsonError(400, "bad_request", "from is greater than to");
    }
    if (const auto v = queryValues(query, "points"); !v.empty()) {
        std::uint64_t pts = 0;
        if (!parseU64(v.front(), pts) || pts < 1) {
            return jsonError(400, "bad_request", "points must be a positive integer");
        }
        q.points = static_cast<std::size_t>(std::min<std::uint64_t>(pts, kHistoryMaxPoints));
    }
    std::uint32_t run = currentRunId();
    if (const auto v = queryValues(query, "run"); !v.empty()) {
        std::uint64_t r = 0;
        if (!parseU64(v.front(), r) || r > 0xFFFFFFFFULL) {
            return jsonError(400, "bad_request", "run must be an unsigned integer");
        }
        run = static_cast<std::uint32_t>(r);
    }
    for (const std::string& name : queryValues(query, "rank")) {
        std::int32_t found = -1;
        for (std::size_t i = 0; i < kParamCount; ++i) {
            if (name == kParams[i].path && kParams[i].apid == q.apid) {
                found = static_cast<std::int32_t>(i);
            }
        }
        if (found < 0) {
            return jsonError(400, "bad_request", "unknown rank parameter for this apid: " + name);
        }
        if (q.rank.size() < kHistoryMaxRank) {
            q.rank.push_back(static_cast<std::uint16_t>(found));
        }
    }

    fs::path file;
    std::uint64_t limit = kNoLimit;
    const int where = run == 0 ? 1 : findRunFile(run, file, limit);
    if (where == 1) {
        return jsonError(404, "not_found", "no such run");
    }
    if (where == 2) {
        return jsonError(503, "busy", "archive unavailable for the current run");
    }
    ArchiveReader reader;
    const ArchiveStatus st = reader.open(file, limit);
    if (st == ArchiveStatus::CannotOpen) {
        return jsonError(404, "not_found", "archive file cannot be opened");
    }
    if (st != ArchiveStatus::Ok) {
        return jsonError(503, "busy", "archive unavailable (unreadable header)");
    }
    const HistoryResult res = queryHistory(reader, q);
    HttpResponse r;
    switch (res.status) {
        case HistoryStatus::BadQuery: return jsonError(400, "bad_request", "unknown apid or rank parameter");
        case HistoryStatus::TooLarge:
            return jsonError(413, "too_large", "query would scan more than 250000 records; narrow from/to");
        case HistoryStatus::DictionaryMismatch:
            return jsonError(409, "dictionary_mismatch",
                             "archive dictionary hash " + std::to_string(reader.header().dictionaryHash) +
                                 " does not match server " + std::to_string(kDictionaryHash) + "; ranking refused");
        case HistoryStatus::Ok: break;
    }
    r.contentType = "application/octet-stream";
    r.body.assign(reinterpret_cast<const char*>(res.frames.data()), res.frames.size());
    r.headers.emplace_back("X-Matched", std::to_string(res.matched));
    r.headers.emplace_back("X-Returned", std::to_string(res.returned));
    r.headers.emplace_back("X-Decimated", res.decimated ? "1" : "0");
    return r;
}

HttpResponse GroundService::handleAlarms(std::string_view query) {
    std::uint32_t run = currentRunId();
    if (const auto v = queryValues(query, "run"); !v.empty()) {
        std::uint64_t r = 0;
        if (!parseU64(v.front(), r) || r > 0xFFFFFFFFULL) {
            return jsonError(400, "bad_request", "run must be an unsigned integer");
        }
        run = static_cast<std::uint32_t>(r);
    }
    std::uint64_t since = 0;
    if (const auto v = queryValues(query, "since"); !v.empty() && !parseU64(v.front(), since)) {
        return jsonError(400, "bad_request", "since must be an unsigned integer");
    }
    std::uint64_t limit = kEventsDefaultLimit;
    if (const auto v = queryValues(query, "limit"); !v.empty()) {
        if (!parseU64(v.front(), limit) || limit < 1) {
            return jsonError(400, "bad_request", "limit must be a positive integer");
        }
        limit = std::min<std::uint64_t>(limit, kEventsMaxLimit);
    }
    HttpResponse r;
    r.body = alarmEventsJson(run, since, static_cast<std::uint32_t>(limit));
    if (r.body.empty()) {
        return jsonError(404, "not_found", "no such run");
    }
    return r;
}

std::string GroundService::eventsFromFile(const fs::path& file, std::uint64_t since, std::size_t limit,
                                          std::uint64_t& lastSeq, std::size_t& count) const {
    std::string out;
    std::ifstream in(file, std::ios::binary);
    std::string line;
    const std::string prefix = std::string(kAlarmPrefix) + "\"eventSeq\":";
    while (count < limit && std::getline(in, line)) {
        if (line.empty() || line.back() != '}' || line.compare(0, prefix.size(), prefix) != 0) {
            continue;  // partial last line or foreign content
        }
        std::uint64_t seq = 0;
        if (!parseU64(line.substr(prefix.size(), line.find(',', prefix.size()) - prefix.size()), seq) || seq <= since) {
            continue;
        }
        out += count == 0 ? "" : ",";
        out += stripType(line);
        lastSeq = seq;
        ++count;
    }
    return out;
}

std::string GroundService::alarmEventsJson(std::uint32_t run, std::uint64_t since, std::uint32_t limit) {
    limit = std::clamp<std::uint32_t>(limit, 1U, static_cast<std::uint32_t>(kEventsMaxLimit));
    std::string events;
    std::uint64_t last = since;
    std::size_t count = 0;
    fs::path eventsFile;
    bool needFile = false;
    bool known = false;
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        if (run == runId_ && runId_ != 0) {
            known = true;
            const bool ringCovers = eventRing_.empty() || eventRing_.front().first <= since + 1;
            if (!ringCovers) {
                needFile = true;
                eventsFile = eventsPath_;
            } else {
                for (const auto& e : eventRing_) {
                    if (e.first > since && count < limit) {
                        events += count == 0 ? "" : ",";
                        events += stripType(e.second);
                        last = e.first;
                        ++count;
                    }
                }
            }
        }
    }
    if (!known || needFile) {
        fs::path arc;
        std::uint64_t unused = kNoLimit;
        if (needFile) {
            // keep eventsFile
        } else if (findRunFile(run, arc, unused) == 0) {
            eventsFile = arc;
            eventsFile.replace_extension(".events.jsonl");
            known = true;
        }
        if (!known && !needFile) {
            return {};
        }
        events += eventsFromFile(eventsFile, since, limit, last, count);
        if (needFile && count < limit) {  // top up from the newest events still in memory
            const std::lock_guard<std::mutex> lock(mutex_);
            for (const auto& e : eventRing_) {
                if (e.first > last && count < limit) {
                    events += count == 0 ? "" : ",";
                    events += stripType(e.second);
                    last = e.first;
                    ++count;
                }
            }
        }
    }
    return "{\"runId\":" + std::to_string(run) + ",\"events\":[" + events + "],\"next\":" + std::to_string(last) + "}";
}

GroundService::RunSummary GroundService::summarise(const fs::path& file) {
    std::error_code ec;
    const std::uintmax_t size = fs::file_size(file, ec);
    const std::string key = file.string();
    {
        const std::lock_guard<std::mutex> lock(summaryMutex_);
        const auto it = summaries_.find(key);
        if (it != summaries_.end() && it->second.first == size) {
            return it->second.second;
        }
    }
    RunSummary s;
    ArchiveReader reader;
    if (reader.open(file) == ArchiveStatus::Ok) {
        s.ok = true;
        s.runId = reader.header().runId;
        s.seed = reader.header().seed;
        s.dictionaryHash = reader.header().dictionaryHash;
        s.packets = reader.stats().records;
        s.first = reader.stats().firstGroundTime;
        s.last = reader.stats().lastGroundTime;
    }
    const std::lock_guard<std::mutex> lock(summaryMutex_);
    summaries_[key] = {size, s};
    return s;
}

std::string GroundService::runsJson() {
    std::uint32_t cur = 0;
    RunInfo info;
    fs::path curPath;
    std::uint64_t curPackets = 0;
    double curFirst = 0.0;
    double curLast = 0.0;
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        cur = runId_;
        info = run_;
        curPath = archivePath_;
        curPackets = packets_;
        curFirst = firstGround_;
        curLast = lastGround_;
    }
    std::vector<std::pair<std::string, std::string>> others;  // stamp, json
    if (config_.archive) {
        std::error_code ec;
        for (fs::directory_iterator it(config_.archiveDir, ec), end; !ec && it != end; it.increment(ec)) {
            std::uint32_t id = 0;
            std::string stamp;
            const std::string name = it->path().filename().string();
            if (!parseRunFileName(name, id, stamp) || (!curPath.empty() && it->path().filename() == curPath.filename())) {
                continue;
            }
            const RunSummary s = summarise(it->path());
            if (!s.ok) {
                continue;
            }
            std::string j = "{\"runId\":" + std::to_string(s.runId) + ",\"file\":\"" + jsonEscape(name) +
                            "\",\"seed\":" + std::to_string(s.seed) + ",\"current\":false,\"packets\":" +
                            std::to_string(s.packets) + ",\"firstGroundTime\":" + jsonNumber(s.first) +
                            ",\"lastGroundTime\":" + jsonNumber(s.last) +
                            ",\"dictionaryHash\":" + std::to_string(s.dictionaryHash) + "}";
            others.emplace_back(stamp + "_" + std::to_string(s.runId + 1000000000U), std::move(j));
        }
    }
    std::sort(others.begin(), others.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
    if (others.size() > kMaxRunsListed) {
        others.resize(kMaxRunsListed);
    }
    std::string out = "{\"current\":" + (cur != 0 ? std::to_string(cur) : std::string("null")) + ",\"runs\":[";
    bool first = true;
    if (cur != 0) {
        out += "{\"runId\":" + std::to_string(cur) + ",\"file\":";
        out += curPath.empty() ? std::string("null") : "\"" + jsonEscape(curPath.filename().string()) + "\"";
        out += ",\"seed\":" + std::to_string(info.seed) + ",\"current\":true,\"packets\":" + std::to_string(curPackets) +
               ",\"firstGroundTime\":" + jsonNumber(curFirst) + ",\"lastGroundTime\":" + jsonNumber(curLast) +
               ",\"dictionaryHash\":" + std::to_string(kDictionaryHash) + "}";
        first = false;
    }
    for (const auto& o : others) {
        out += first ? "" : ",";
        out += o.second;
        first = false;
    }
    out += "]}";
    return out;
}

}  // namespace sim::server
