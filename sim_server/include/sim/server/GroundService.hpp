#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "sim/server/GroundTypes.hpp"
#include "sim/server/TelemetryRing.hpp"
#include "sim/server/ground/AlarmManager.hpp"
#include "sim/server/ground/Archive.hpp"
#include "sim/server/ground/LimitChecker.hpp"
#include "sim/server/ground/LinkMonitor.hpp"
#include "sim/server/ground/SequenceTracker.hpp"

namespace sim::server {

struct GroundConfig {
    std::filesystem::path archiveDir = "archive";
    bool archive = true;
    // Test hook, off by default (docs: sim_server/CLAUDE.md). When true, GET /api/v1/selftest/alarm
    // injects a synthetic caution alarm and /api/v1/selftest/clear returns it to normal. Never enable
    // it in a real deployment.
    bool selfTest = false;
};

// Result of an /api/v1 request, produced without any socket so tests can call it directly.
struct HttpResponse {
    int status = 200;
    std::string contentType = "application/json";
    std::string body;
    std::vector<std::pair<std::string, std::string>> headers;  // extra headers (X-Matched ...)
};

#ifdef _MSC_VER
#pragma warning(push)
#pragma warning(disable : 4324)  // padded due to the alignment of the TelemetryRing member
#endif

// The ground service of docs/protocol/ground_service.md: decodes the downlinked packets, tracks link
// health, evaluates limits, keeps the alarm lifecycle, writes the per-run archive and serves history.
//
// Threads: the sim thread calls beginRun (short mutex, no I/O); the telemetry broadcaster calls offer
// (SPSC ring push, never blocks); one ground worker thread owns the packet path and the archive writer;
// civetweb threads call submit, handleClientMessage, joinJson and handleHttp.
//
// Locking: `mutex_` guards the ground state (tracker, limits, alarms, link, counters, event ring). Lock
// order is endpoint mutex then `mutex_`. The worker never holds `mutex_` while it publishes or does file
// I/O, and `publish`/`reply` take the endpoint mutex.
class GroundService {
public:
    using Publish = std::function<void(std::string json, bool essential)>;
    using Reply = std::function<void(const void* client, std::string json)>;  // essential, to one client

    static constexpr std::size_t kMaxHttp = 4;  // concurrent /api/v1 requests
    static constexpr std::size_t kRingCapacity = TelemetryRing::kCapacity;

    explicit GroundService(GroundConfig config, Publish publish = {});
    ~GroundService();
    GroundService(const GroundService&) = delete;
    GroundService& operator=(const GroundService&) = delete;

    // Set before start(): the sinks that reach the telemetry endpoint.
    void setPublish(Publish publish) { publish_ = std::move(publish); }
    void setReply(Reply reply) { reply_ = std::move(reply); }

    void start();
    void stop();  // joins the worker, flushes and closes the archive

    // Sim thread. Records the run; the worker switches to it at the first packet of that run.
    void beginRun(const RunInfo& info) noexcept;
    // Telemetry broadcaster thread. Never blocks; a full ring counts a drop.
    void offer(const TelemetryItem& item) noexcept;
    // Civetweb threads. Queues an acknowledgement for the worker.
    void submit(OperatorAction action);
    // Civetweb thread: parses a client text message (ack, ack_all); anything else is ignored. A malformed
    // ack is answered with ack_rejected at once.
    void handleClientMessage(std::string_view text, const void* client);

    // State message for a joining client. `expectedRunId` is the run the client's hello announced; when the
    // ground state is not on that run yet (worker lag) an empty state of that run is returned. 0 = current.
    std::string joinJson(std::uint32_t expectedRunId = 0) const;
    // Fields to append to the telemetry hello.
    static std::string helloFields();
    // Seed of a run known through beginRun, for run_started.
    bool runSeed(std::uint32_t runId, std::uint64_t& seed) const;

    // HTTP /api/v1 (path is the request URI without the query string).
    HttpResponse handleHttp(std::string_view path, std::string_view query);
    bool acquireHttpSlot() noexcept;  // false when kMaxHttp requests are in flight
    void releaseHttpSlot() noexcept;

    std::string runsJson();
    std::string alarmEventsJson(std::uint32_t run, std::uint64_t since, std::uint32_t limit);

    std::uint64_t droppedOffers() const noexcept { return droppedOffers_.load(); }
    std::uint64_t processedPackets() const noexcept { return processed_.load(); }
    std::uint32_t currentRunId() const;
    // Path of the archive of the current run (empty when archiving is off or no run started).
    std::filesystem::path currentArchivePath() const;

private:
    struct Command {
        enum class Kind : std::uint8_t { Ack, AckAll, SelfTestRaise, SelfTestClear };
        Kind kind = Kind::Ack;
        OperatorAction action;
    };
    struct AlarmTimes {
        double raisedAt = 0.0;
        double ackedAt = 0.0;
        double rtnAt = 0.0;
        ground::Level level = ground::Level::Caution;
    };
    struct RunSummary {
        std::uint32_t runId = 0;
        std::uint64_t seed = 0;
        std::uint64_t packets = 0;
        double first = 0.0;
        double last = 0.0;
        std::uint32_t dictionaryHash = 0;
        bool ok = false;
    };
    struct Outbox {
        std::vector<std::string> messages;      // essential ground messages in order
        std::vector<std::string> eventLines;    // alarm JSON lines for the events file
        std::vector<std::pair<const void*, std::string>> replies;
        std::vector<std::string> droppable;     // link messages
        void clear() {
            messages.clear();
            eventLines.clear();
            replies.clear();
            droppable.clear();
        }
    };

    void workerMain();
    void startRun(const TelemetryItem& first);                   // worker; takes mutex_ briefly
    void processPacket(const TelemetryItem& item, Outbox& out);  // worker; takes mutex_
    void processCommand(const Command& cmd, Outbox& out);
    void silentCheck(std::chrono::steady_clock::time_point wallNow, Outbox& out);
    void flush(Outbox& out);                                     // worker: archive + events file + publishes
    void collectEventsLocked(Outbox& out);                       // renders new alarm events; mutex_ held
    std::string stateJsonLocked(std::uint32_t runId) const;      // mutex_ held
    std::string linkJsonLocked(bool withType, double now) const;  // mutex_ held
    void openArchive(const RunInfo& info);
    void closeArchive();

    HttpResponse handleHistory(std::string_view query);
    HttpResponse handleAlarms(std::string_view query);
    // 0 found, 1 no such run, 2 archive unavailable (current run without an archive).
    int findRunFile(std::uint32_t run, std::filesystem::path& path, std::uint64_t& limit) const;
    RunSummary summarise(const std::filesystem::path& file);
    std::string eventsFromFile(const std::filesystem::path& file, std::uint64_t since, std::size_t limit,
                               std::uint64_t& lastSeq, std::size_t& count) const;

    GroundConfig config_;
    Publish publish_;
    Reply reply_;

    // Run records written by the sim thread (infoMutex_, fixed storage so beginRun allocates nothing).
    mutable std::mutex infoMutex_;
    static constexpr std::size_t kInfoSlots = 8;
    RunInfo infos_[kInfoSlots];
    std::size_t infoCount_ = 0;  // total ever recorded

    TelemetryRing ring_;  // broadcaster -> worker
    std::atomic<std::uint64_t> droppedOffers_{0};
    std::atomic<std::uint64_t> processed_{0};

    std::mutex commandMutex_;
    std::deque<Command> commands_;

    std::thread worker_;
    std::atomic<bool> stop_{false};
    std::mutex wakeMutex_;
    std::condition_variable wake_;

    // Ground state, guarded by mutex_.
    mutable std::mutex mutex_;
    std::uint32_t runId_ = 0;
    RunInfo run_;
    bool haveMet_ = false;  // a packet was received in this run
    double groundNow_ = 0.0;  // [s] latest ground time of a packet
    int mode_ = -1;           // fsw_status.mode of the latest accepted fsw_status packet
    std::uint16_t modeParam_ = 0;
    ground::SequenceTracker tracker_;
    ground::LimitChecker limits_;
    ground::AlarmManager alarms_;
    ground::LinkMonitor link_;
    std::uint64_t renderedSeq_ = 0;  // alarm events already rendered
    std::map<std::uint32_t, AlarmTimes> times_;
    std::deque<std::pair<std::uint64_t, std::string>> eventRing_;  // rendered alarm messages
    std::uint64_t packets_ = 0;      // packets of this run seen by the worker
    double firstGround_ = 0.0;
    double lastGround_ = 0.0;
    bool silent_ = false;            // link.all raised by the wall clock rule
    std::filesystem::path archivePath_;
    std::filesystem::path eventsPath_;
    std::atomic<std::uint64_t> committed_{0};
    bool archiveOpen_ = false;
    std::uint32_t maxId_ = 0;  // largest alarm id issued in this run

    // Worker only.
    std::unique_ptr<ground::ArchiveWriter> writer_;
    std::ofstream eventsFile_;
    double nextLinkAt_ = 0.0;
    std::chrono::steady_clock::time_point lastPacketWall_;
    std::chrono::steady_clock::time_point nextSilentLink_;
    std::chrono::steady_clock::time_point nextFlush_;
    bool warnedArchive_ = false;

    // HTTP.
    std::atomic<std::size_t> httpInFlight_{0};
    mutable std::mutex summaryMutex_;
    std::map<std::string, std::pair<std::uintmax_t, RunSummary>> summaries_;
};

#ifdef _MSC_VER
#pragma warning(pop)
#endif

}  // namespace sim::server
