// GroundService tests: threads, join JSON, acknowledgements, run change, archive, HTTP handlers and the
// run start hook. Packets are synthetic; no test asserts flight performance.

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "TestFramework.hpp"
#include "fsw/Ccsds.hpp"
#include "sim/server/GroundJson.hpp"
#include "sim/server/GroundService.hpp"
#include "sim/server/JsonMessages.hpp"
#include "sim/server/SimRunner.hpp"
#include "sim/server/SnapshotRing.hpp"
#include "sim/server/TelemetryFrame.hpp"
#include "sim/server/ground/Archive.hpp"
#include "sim/server/ground/PacketDecoder.hpp"

namespace {

using namespace sim::server;
namespace gr = sim::server::ground;
namespace ccsds = fsw::ccsds;
namespace fs = std::filesystem;
using std::chrono::steady_clock;

struct TempDir {
    fs::path path;
    TempDir() {
        static int counter = 0;
        const char marker = 0;
        path = fs::temp_directory_path() / ("ground_service_test_" + std::to_string(reinterpret_cast<std::uintptr_t>(&marker)) +
                                            "_" + std::to_string(counter++));
        fs::create_directories(path);
    }
    ~TempDir() {
        std::error_code ec;
        fs::remove_all(path, ec);
    }
    TempDir(const TempDir&) = delete;
    TempDir& operator=(const TempDir&) = delete;
};

struct Capture {
    std::mutex m;
    std::vector<std::string> essential;
    std::vector<std::string> droppable;
    std::vector<std::pair<const void*, std::string>> replies;

    void attach(GroundService& g) {
        g.setPublish([this](std::string json, bool ess) {
            const std::lock_guard<std::mutex> lock(m);
            (ess ? essential : droppable).push_back(std::move(json));
        });
        g.setReply([this](const void* client, std::string json) {
            const std::lock_guard<std::mutex> lock(m);
            replies.emplace_back(client, std::move(json));
        });
    }
    std::vector<std::string> essentialCopy() {
        const std::lock_guard<std::mutex> lock(m);
        return essential;
    }
    std::size_t countEssential(const std::string& needle) {
        std::size_t n = 0;
        for (const std::string& s : essentialCopy()) {
            n += s.find(needle) != std::string::npos ? 1U : 0U;
        }
        return n;
    }
    std::size_t countDroppable(const std::string& needle) {
        const std::lock_guard<std::mutex> lock(m);
        std::size_t n = 0;
        for (const std::string& s : droppable) {
            n += s.find(needle) != std::string::npos ? 1U : 0U;
        }
        return n;
    }
    std::size_t countReplies(const std::string& needle) {
        const std::lock_guard<std::mutex> lock(m);
        std::size_t n = 0;
        for (const auto& r : replies) {
            n += r.second.find(needle) != std::string::npos ? 1U : 0U;
        }
        return n;
    }
    std::string firstEssential(const std::string& needle) {
        for (const std::string& s : essentialCopy()) {
            if (s.find(needle) != std::string::npos) {
                return s;
            }
        }
        return {};
    }
};

template <typename Pred>
bool waitFor(Pred pred, double seconds = 10.0) {
    const auto deadline = steady_clock::now() + std::chrono::duration<double>(seconds);
    while (steady_clock::now() < deadline) {
        if (pred()) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return pred();
}

std::uint16_t paramIndex(const std::string& path) {
    for (std::size_t i = 0; i < gr::kParamCount; ++i) {
        if (path == gr::kParams[i].path) {
            return static_cast<std::uint16_t>(i);
        }
    }
    CHECK(false && "unknown parameter path");
    return 0;
}

TelemetryItem makeItem(std::uint32_t runId, std::uint16_t apid, std::uint16_t seq, double onboard, double ground,
                       const std::function<void(std::uint8_t* user)>& fill = {}) {
    TelemetryItem item;
    item.runId = runId;
    item.groundTime = ground;
    const gr::PacketDef* def = gr::findPacket(apid);
    CHECK(def != nullptr);
    const std::size_t userLen = def != nullptr ? def->userDataLength : 0;
    ccsds::writePrimaryHeader(item.bytes, apid, seq, static_cast<std::uint16_t>(ccsds::kSecondaryHeaderSize + userLen));
    ccsds::writeCucTime(item.bytes + 6, onboard);
    std::memset(item.bytes + ccsds::kHeaderSize, 0, userLen);
    if (fill) {
        fill(item.bytes + ccsds::kHeaderSize);
    }
    item.length = static_cast<std::uint16_t>(ccsds::kHeaderSize + userLen);
    return item;
}

std::uint32_t alarmIdOf(const std::string& msg) {
    const std::string key = "\"alarm\":{\"id\":";
    const std::size_t p = msg.find(key);
    CHECK(p != std::string::npos);
    return p == std::string::npos ? 0U : static_cast<std::uint32_t>(std::strtoul(msg.c_str() + p + key.size(), nullptr, 10));
}

std::vector<fs::path> archivesIn(const fs::path& dir, const std::string& ext = ".tlmarc") {
    std::vector<fs::path> out;
    for (const auto& e : fs::directory_iterator(dir)) {
        const std::string n = e.path().filename().string();
        if (n.size() > ext.size() && n.compare(n.size() - ext.size(), ext.size(), ext) == 0) {
            out.push_back(e.path());
        }
    }
    std::sort(out.begin(), out.end());
    return out;
}

RunInfo runInfo(std::uint32_t id, std::uint64_t seed = 1) {
    RunInfo r;
    r.runId = id;
    r.seed = seed;
    r.landingMode = 1;
    r.timeScale = 1.0;
    return r;
}

// Sends one packet of every APID `rounds` times (sequence counts contiguous), ground time = onboard + 0.05.
std::size_t offerAll(GroundService& g, std::uint32_t run, int rounds, int& seq, double& t) {
    std::size_t n = 0;
    for (int r = 0; r < rounds; ++r) {
        for (const gr::PacketDef& def : gr::kPackets) {
            g.offer(makeItem(run, def.apid, static_cast<std::uint16_t>(seq), t, t + 0.05));
            ++n;
        }
        ++seq;
        t += 0.1;
    }
    return n;
}

}  // namespace

TEST_CASE(ground_service_hello_and_run_started_fields) {
    const std::string hello = makeTelemetryHello(3, 1.0, GroundService::helloFields());
    CHECK(hello.find("\"ground\":1") != std::string::npos);
    CHECK(hello.find("\"dictionaryVersion\":" + std::to_string(gr::kDictionaryVersion)) != std::string::npos);
    CHECK(hello.find("\"dictionaryHash\":" + std::to_string(gr::kDictionaryHash)) != std::string::npos);
    CHECK(hello.find("\"stale\":{\"256\":1,") != std::string::npos);   // 10 Hz: floor of 1 s
    CHECK(hello.find("\"257\":2.5") != std::string::npos);             // 1 Hz: 2.5 periods
    CHECK(hello.find("\"353\":2.5") != std::string::npos);
    CHECK(hello.find("\"305\":1}}") != std::string::npos);    // flap_status, 10 Hz, last in the dictionary
    CHECK(hello.find("\"catch_config\":353") != std::string::npos);
    CHECK(hello.find("\"flap_status\":305") != std::string::npos);
    CHECK(makeTelemetryHello(7, 0.5).find("\"ground\"") == std::string::npos);
    CHECK(makeRunStarted(4, 1) == "{\"type\":\"run_started\",\"runId\":4,\"seed\":1}");
    CHECK(makeRunStarted(4) == "{\"type\":\"run_started\",\"runId\":4}");
}

TEST_CASE(ground_service_join_state_and_archive) {
    TempDir dir;
    GroundConfig cfg;
    cfg.archiveDir = dir.path;
    Capture cap;
    std::size_t sent = 0;
    {
        GroundService g(cfg);
        cap.attach(g);
        g.beginRun(runInfo(1, 7));
        std::uint64_t seed = 0;
        CHECK(g.runSeed(1, seed) && seed == 7);
        CHECK(!g.runSeed(2, seed));
        g.start();
        // Before any packet the join message is an empty state for the announced run.
        CHECK(g.joinJson().find("\"runId\":0") != std::string::npos);
        int seq = 0;
        double t = 1.0;
        sent = offerAll(g, 1, 20, seq, t);
        CHECK(waitFor([&] { return g.processedPackets() >= sent; }));
        const std::string join = g.joinJson(1);
        CHECK(join.find("\"type\":\"state\"") != std::string::npos);
        CHECK(join.find("\"runId\":1") != std::string::npos);
        CHECK(join.find("\"lastEventSeq\":0") != std::string::npos);
        CHECK(join.find("\"alarms\":[]") != std::string::npos);
        CHECK(join.find("\"met\":") != std::string::npos && join.find("\"met\":null") == std::string::npos);
        for (const gr::PacketDef& def : gr::kPackets) {
            const std::string key = "\"" + std::to_string(def.apid) + "\":{\"state\":\"ok\",\"received\":20,\"lost\":0";
            CHECK(join.find(key) != std::string::npos);
        }
        // A join that announces a run the worker has not reached gets an empty state of that run.
        const std::string ahead = g.joinJson(5);
        CHECK(ahead.find("\"runId\":5") != std::string::npos);
        CHECK(ahead.find("\"state\":\"none\"") != std::string::npos);
        CHECK(waitFor([&] { return cap.countEssential("\"type\":\"state\"") >= 1; }));
        CHECK(waitFor([&] { return cap.countDroppable("\"type\":\"link\"") >= 1; }));
        CHECK(g.droppedOffers() == 0);
        const HttpResponse runs = g.handleHttp("/api/v1/runs", "");
        CHECK(runs.status == 200);
        CHECK(runs.body.find("\"current\":1") != std::string::npos);
        CHECK(runs.body.find("\"seed\":7") != std::string::npos);
        CHECK(runs.body.find("\"current\":true") != std::string::npos);
        g.stop();
    }
    const std::vector<fs::path> files = archivesIn(dir.path);
    CHECK(files.size() == 1);
    if (files.size() == 1) {
        CHECK(files[0].filename().string().rfind("run1_", 0) == 0);
        gr::ArchiveReader reader;
        CHECK(reader.open(files[0]) == gr::ArchiveStatus::Ok);
        CHECK(reader.header().runId == 1);
        CHECK(reader.header().seed == 7);
        CHECK(reader.header().dictionaryHash == gr::kDictionaryHash);
        CHECK(reader.header().flags == gr::kArchiveFlagCatch);
        CHECK(reader.stats().records == sent);
        CHECK(!reader.stats().truncatedTail);
        fs::path events = files[0];
        events.replace_extension(".events.jsonl");
        CHECK(fs::exists(events));
        std::ifstream in(files[0], std::ios::binary);
        char magic[8] = {};
        in.read(magic, 8);
        CHECK(std::string(magic, 8) == "STLMARC1");
    }
}

TEST_CASE(ground_service_alarm_ack_and_rejections) {
    TempDir dir;
    GroundConfig cfg;
    cfg.archiveDir = dir.path;
    Capture cap;
    GroundService g(cfg);
    cap.attach(g);
    g.beginRun(runInfo(1));
    g.start();

    // mode 4 (Descent) enables the limit; gnssUpdateAge above 1.0 s is a caution after one sample.
    const std::uint16_t ageParam = paramIndex("navigation.gnssUpdateAge");
    g.offer(makeItem(1, 0x100, 0, 1.0, 1.05, [](std::uint8_t* u) { u[0] = 4; }));
    g.offer(makeItem(1, 0x110, 0, 1.0, 1.05, [&](std::uint8_t* u) { ccsds::writeF32(u + gr::kParams[ageParam].offset, 2.0F); }));
    CHECK(waitFor([&] { return cap.countEssential("\"kind\":\"raised\"") == 1; }));
    const std::string raised = cap.firstEssential("\"kind\":\"raised\"");
    CHECK(raised.find("\"key\":\"navigation.gnssUpdateAge\"") != std::string::npos);
    CHECK(raised.find("\"severity\":\"caution\"") != std::string::npos);
    CHECK(raised.find("\"state\":\"active_unack\"") != std::string::npos);
    CHECK(raised.find("\"eventSeq\":1") != std::string::npos);
    CHECK(raised.find("\"limit\":\"> 1 s\"") != std::string::npos);
    CHECK(raised.find("\"title\":\"Gnss update age\"") != std::string::npos || raised.find("\"title\":\"GNSS update age\"") != std::string::npos);
    CHECK(raised.find("\"ackedAt\":null") != std::string::npos);
    CHECK(raised.find("\"apid\":272") != std::string::npos);
    const std::uint32_t id = alarmIdOf(raised);
    CHECK(id != 0);

    const std::string join = g.joinJson(1);
    CHECK(join.find("\"key\":\"navigation.gnssUpdateAge\"") != std::string::npos);
    CHECK(join.find("\"lastEventSeq\":1") != std::string::npos);

    static int tagA = 0;
    static int tagB = 0;
    // unknown id and malformed ack are rejected, only to the sender
    g.handleClientMessage("{\"type\":\"ack\",\"alarmId\":999}", &tagA);
    g.handleClientMessage("{\"type\":\"ack\"}", &tagB);
    g.handleClientMessage("{\"type\":\"ack\",\"alarmId\":\"x\"}", &tagB);
    g.handleClientMessage("{\"type\":\"nothing\"}", &tagB);
    CHECK(waitFor([&] { return cap.countReplies("unknown_alarm") == 1 && cap.countReplies("malformed") == 2; }));
    {
        const std::lock_guard<std::mutex> lock(cap.m);
        for (const auto& r : cap.replies) {
            if (r.second.find("unknown_alarm") != std::string::npos) {
                CHECK(r.first == &tagA);
                CHECK(r.second.find("\"alarmId\":999") != std::string::npos);
            } else {
                CHECK(r.first == &tagB);
                CHECK(r.second.find("\"alarmId\":null") != std::string::npos);
            }
        }
    }

    OperatorAction a;
    a.kind = OperatorAction::Kind::Ack;
    a.alarmId = id;
    a.client = &tagA;
    g.submit(a);
    CHECK(waitFor([&] { return cap.countEssential("\"kind\":\"acknowledged\"") == 1; }));
    const std::string acked = cap.firstEssential("\"kind\":\"acknowledged\"");
    CHECK(acked.find("\"state\":\"active_ack\"") != std::string::npos);
    CHECK(acked.find("\"ackedAt\":null") == std::string::npos);
    CHECK(acked.find("\"eventSeq\":2") != std::string::npos);

    g.submit(a);  // already acknowledged
    CHECK(waitFor([&] { return cap.countReplies("not_acknowledgeable") == 1; }));

    OperatorAction all;
    all.kind = OperatorAction::Kind::AckAll;
    all.client = &tagA;
    g.submit(all);  // nothing to acknowledge: no rejection, no event
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    CHECK(cap.countReplies("ack_rejected") == 4);  // unknown, 2 malformed, 1 not_acknowledgeable
    // The events file and /alarms carry the same two events, LF only.
    const HttpResponse ev = g.handleHttp("/api/v1/alarms", "since=0&limit=10");
    CHECK(ev.status == 200);
    CHECK(ev.body.find("\"events\":[{\"eventSeq\":1,\"kind\":\"raised\"") != std::string::npos);
    CHECK(ev.body.find("\"type\"") == std::string::npos);
    CHECK(ev.body.find("\"next\":2}") != std::string::npos);
    CHECK(g.handleHttp("/api/v1/alarms", "since=1").body.find("\"next\":2}") != std::string::npos);
    CHECK(g.handleHttp("/api/v1/alarms", "since=2").body.find("\"events\":[],\"next\":2}") != std::string::npos);
    CHECK(g.handleHttp("/api/v1/alarms", "run=9").status == 404);
    CHECK(g.handleHttp("/api/v1/alarms", "limit=0").status == 400);
    g.stop();
    const std::vector<fs::path> logs = archivesIn(dir.path, ".events.jsonl");
    CHECK(logs.size() == 1);
    if (logs.size() == 1) {
        std::ifstream in(logs[0], std::ios::binary);
        std::stringstream ss;
        ss << in.rdbuf();
        const std::string text = ss.str();
        CHECK(text.find('\r') == std::string::npos);
        CHECK(std::count(text.begin(), text.end(), '\n') == 2);
        CHECK(text.find("\"kind\":\"raised\"") != std::string::npos);
        CHECK(text.find("\"kind\":\"acknowledged\"") != std::string::npos);
    }
}

TEST_CASE(ground_service_run_change_resets_and_opens_new_archive) {
    TempDir dir;
    GroundConfig cfg;
    cfg.archiveDir = dir.path;
    Capture cap;
    GroundService g(cfg);
    cap.attach(g);
    g.beginRun(runInfo(1, 11));
    g.beginRun(runInfo(2, 22));
    g.start();
    const std::uint16_t ageParam = paramIndex("navigation.gnssUpdateAge");
    g.offer(makeItem(1, 0x100, 0, 1.0, 1.05, [](std::uint8_t* u) { u[0] = 4; }));
    g.offer(makeItem(1, 0x110, 0, 1.0, 1.05, [&](std::uint8_t* u) { ccsds::writeF32(u + gr::kParams[ageParam].offset, 2.0F); }));
    CHECK(waitFor([&] { return g.currentRunId() == 1 && cap.countEssential("\"kind\":\"raised\"") == 1; }));
    CHECK(g.joinJson().find("\"key\":\"navigation.gnssUpdateAge\"") != std::string::npos);
    const fs::path first = g.currentArchivePath();
    CHECK(!first.empty());

    g.offer(makeItem(2, 0x100, 0, 0.5, 0.55));
    CHECK(waitFor([&] { return g.currentRunId() == 2; }));
    CHECK(waitFor([&] { return cap.countEssential("\"type\":\"state\",\"runId\":2") == 1; }));
    const std::string join = g.joinJson();
    CHECK(join.find("\"runId\":2") != std::string::npos);
    CHECK(join.find("\"alarms\":[]") != std::string::npos);
    CHECK(join.find("\"lastEventSeq\":0") != std::string::npos);
    CHECK(join.find("\"256\":{\"state\":\"ok\",\"received\":1,") != std::string::npos);
    CHECK(join.find("\"272\":{\"state\":\"none\"") != std::string::npos);
    CHECK(g.currentArchivePath() != first);
    // The ack of an alarm of the old run is unknown in the new run.
    g.handleClientMessage("{\"type\":\"ack\",\"alarmId\":1}", nullptr);
    CHECK(waitFor([&] { return cap.countReplies("unknown_alarm") == 1; }));
    // A late packet of the old run is ignored.
    g.offer(makeItem(1, 0x100, 5, 2.0, 2.05));
    g.offer(makeItem(2, 0x100, 1, 0.6, 0.65));
    CHECK(waitFor([&] { return g.processedPackets() == 5; }));
    CHECK(g.joinJson().find("\"256\":{\"state\":\"ok\",\"received\":2,") != std::string::npos);

    const HttpResponse runs = g.handleHttp("/api/v1/runs", "");
    CHECK(runs.body.find("\"current\":2,") != std::string::npos);
    CHECK(runs.body.find("\"seed\":22") != std::string::npos);
    CHECK(runs.body.find("\"seed\":11") != std::string::npos);
    g.stop();
    CHECK(archivesIn(dir.path).size() == 2);
}

namespace {

std::vector<std::pair<double, std::uint16_t>> decodeFrames(const std::string& body) {
    std::vector<std::pair<double, std::uint16_t>> out;  // onboard time, apid
    std::size_t pos = 0;
    while (pos + kGroundHeaderSize <= body.size()) {
        const auto* p = reinterpret_cast<const std::uint8_t*>(body.data()) + pos;
        CHECK(std::memcmp(p, "STLM", 4) == 0);
        const std::size_t len = static_cast<std::size_t>(p[12] | (p[13] << 8));
        CHECK(pos + kGroundHeaderSize + len <= body.size());
        out.emplace_back(gr::packetOnboardTime(p + kGroundHeaderSize), gr::packetApid(p + kGroundHeaderSize));
        pos += kGroundHeaderSize + len;
    }
    CHECK(pos == body.size());
    return out;
}

std::string header(const HttpResponse& r, const std::string& name) {
    for (const auto& h : r.headers) {
        if (h.first == name) {
            return h.second;
        }
    }
    return {};
}

}  // namespace

TEST_CASE(ground_service_history_http) {
    TempDir dir;
    GroundConfig cfg;
    cfg.archiveDir = dir.path;
    GroundService g(cfg);
    g.beginRun(runInfo(1));
    g.start();
    const std::uint16_t tim = paramIndex("fsw_status.timeInMode");
    constexpr int kCount = 400;
    for (int i = 0; i < kCount; ++i) {
        g.offer(makeItem(1, 0x100, static_cast<std::uint16_t>(i), 0.1 * i, 0.1 * i + 0.05, [&](std::uint8_t* u) {
            ccsds::writeF32(u + gr::kParams[tim].offset, i == 200 ? 99.0F : 0.0F);
        }));
    }
    CHECK(waitFor([&] { return g.processedPackets() >= static_cast<std::size_t>(kCount); }));
    // HTTP readers see only committed bytes: the periodic flush publishes them.
    CHECK(waitFor([&] { return header(g.handleHttp("/api/v1/history", "apid=256&points=4000"), "X-Matched") == "400"; }));

    const HttpResponse all = g.handleHttp("/api/v1/history", "apid=0x100&points=4000");
    CHECK(all.status == 200);
    CHECK(all.contentType == "application/octet-stream");
    CHECK(header(all, "X-Returned") == "400");
    CHECK(header(all, "X-Decimated") == "0");
    CHECK(decodeFrames(all.body).size() == 400);

    const HttpResponse dec = g.handleHttp("/api/v1/history", "apid=256&points=50&rank=fsw_status.timeInMode");
    CHECK(dec.status == 200);
    CHECK(header(dec, "X-Matched") == "400");
    CHECK(header(dec, "X-Decimated") == "1");
    const auto frames = decodeFrames(dec.body);
    CHECK(frames.size() <= 50);
    CHECK(std::to_string(frames.size()) == header(dec, "X-Returned"));
    bool monotone = true;
    bool spike = false;
    for (std::size_t i = 0; i < frames.size(); ++i) {
        monotone = monotone && (i == 0 || frames[i].first > frames[i - 1].first);
        spike = spike || (frames[i].first > 19.95 && frames[i].first < 20.05);
    }
    CHECK(monotone);
    CHECK(spike);                         // rank keeps the spike
    CHECK(frames.back().first > 39.85);   // last packet kept

    const HttpResponse win = g.handleHttp("/api/v1/history", "apid=256&from=10&to=11&points=1500");
    CHECK(win.status == 200);
    const auto wf = decodeFrames(win.body);
    CHECK(wf.size() == 11);
    CHECK(!wf.empty() && wf.front().first >= 10.0 - 1e-6 && wf.back().first <= 11.0 + 1e-6);

    CHECK(g.handleHttp("/api/v1/history", "apid=256&points=99999").status == 200);  // clamped, not rejected
    CHECK(g.handleHttp("/api/v1/history", "").status == 400);
    CHECK(g.handleHttp("/api/v1/history", "apid=2047").status == 400);
    CHECK(g.handleHttp("/api/v1/history", "apid=256&from=5&to=1").status == 400);
    CHECK(g.handleHttp("/api/v1/history", "apid=256&points=0").status == 400);
    CHECK(g.handleHttp("/api/v1/history", "apid=256&rank=navigation.altitude").status == 400);
    CHECK(g.handleHttp("/api/v1/history", "apid=256&rank=nope").status == 400);
    CHECK(g.handleHttp("/api/v1/history", "apid=256&run=77").status == 404);
    CHECK(g.handleHttp("/api/v1/unknown", "").status == 404);
    CHECK(g.handleHttp("/api/v1/selftest/alarm", "").status == 404);  // hook is off by default

    // Archive written with another dictionary: rank is refused (409), stride is served.
    {
        gr::ArchiveWriter w;
        gr::ArchiveHeader h;
        h.runId = 50;
        h.seed = 3;
        h.dictionaryVersion = gr::kDictionaryVersion;
        h.dictionaryHash = gr::kDictionaryHash ^ 0x1U;
        CHECK(w.open(dir.path / "run50_20200101T000000Z.tlmarc", h));
        for (int i = 0; i < 100; ++i) {
            const TelemetryItem it = makeItem(50, 0x100, static_cast<std::uint16_t>(i), 0.1 * i, 0.1 * i + 0.05);
            CHECK(w.append(it.groundTime, it.bytes, it.length));
        }
        CHECK(w.flush());
        w.close();
    }
    const HttpResponse mism = g.handleHttp("/api/v1/history", "run=50&apid=256&points=20&rank=fsw_status.timeInMode");
    CHECK(mism.status == 409);
    CHECK(mism.body.find("\"error\":\"dictionary_mismatch\"") != std::string::npos);
    const HttpResponse stride = g.handleHttp("/api/v1/history", "run=50&apid=256&points=20");
    CHECK(stride.status == 200);
    CHECK(header(stride, "X-Returned") == "20");
    const HttpResponse runs = g.handleHttp("/api/v1/runs", "");
    CHECK(runs.body.find("\"runId\":50,\"file\":\"run50_20200101T000000Z.tlmarc\"") != std::string::npos);
    CHECK(runs.body.find("\"packets\":100") != std::string::npos);

    // Concurrency cap: with 4 requests in flight the next one is answered 503 busy at once.
    for (std::size_t i = 0; i < GroundService::kMaxHttp; ++i) {
        CHECK(g.acquireHttpSlot());
    }
    CHECK(!g.acquireHttpSlot());
    const HttpResponse busy = g.handleHttp("/api/v1/runs", "");
    CHECK(busy.status == 503);
    CHECK(busy.body.find("\"error\":\"busy\"") != std::string::npos);
    for (std::size_t i = 0; i < GroundService::kMaxHttp; ++i) {
        g.releaseHttpSlot();
    }
    CHECK(g.handleHttp("/api/v1/runs", "").status == 200);
    g.stop();
}

TEST_CASE(ground_service_no_archive_history_is_unavailable) {
    GroundConfig cfg;
    cfg.archive = false;
    GroundService g(cfg);
    Capture cap;
    cap.attach(g);
    g.beginRun(runInfo(1));
    g.start();
    int seq = 0;
    double t = 1.0;
    const std::size_t n = offerAll(g, 1, 3, seq, t);
    CHECK(waitFor([&] { return g.processedPackets() >= n; }));
    CHECK(g.currentArchivePath().empty());
    CHECK(g.handleHttp("/api/v1/history", "apid=256").status == 503);
    const HttpResponse runs = g.handleHttp("/api/v1/runs", "");
    CHECK(runs.body.find("\"file\":null") != std::string::npos);
    g.stop();
}

TEST_CASE(ground_service_selftest_hook_raises_and_clears) {
    TempDir dir;
    GroundConfig cfg;
    cfg.archiveDir = dir.path;
    cfg.selfTest = true;
    Capture cap;
    GroundService g(cfg);
    cap.attach(g);
    g.beginRun(runInfo(1));
    g.start();
    int seq = 0;
    double t = 1.0;
    const std::size_t n = offerAll(g, 1, 2, seq, t);
    CHECK(waitFor([&] { return g.processedPackets() >= n; }));
    CHECK(g.handleHttp("/api/v1/selftest/alarm", "").status == 200);
    CHECK(waitFor([&] { return cap.countEssential("\"key\":\"selftest.synthetic\"") == 1; }));
    const std::string raised = cap.firstEssential("\"key\":\"selftest.synthetic\"");
    CHECK(raised.find("\"kind\":\"raised\"") != std::string::npos);
    CHECK(raised.find("\"apid\":0") != std::string::npos);
    g.handleClientMessage("{\"type\":\"ack_all\"}", nullptr);
    CHECK(waitFor([&] { return cap.countEssential("\"kind\":\"acknowledged\"") == 1; }));
    CHECK(g.handleHttp("/api/v1/selftest/clear", "").status == 200);
    CHECK(waitFor([&] { return cap.countEssential("\"kind\":\"cleared\"") == 1; }));
    CHECK(g.joinJson().find("\"alarms\":[]") != std::string::npos);
    g.stop();
}

TEST_CASE(ground_service_silent_link_raises_link_all) {
    TempDir dir;
    GroundConfig cfg;
    cfg.archiveDir = dir.path;
    Capture cap;
    GroundService g(cfg);
    cap.attach(g);
    g.beginRun(runInfo(1));
    g.start();
    int seq = 0;
    double t = 1.0;
    const std::size_t n = offerAll(g, 1, 5, seq, t);
    CHECK(waitFor([&] { return g.processedPackets() >= n; }));
    CHECK(cap.countEssential("link.all") == 0);
    // Packet time rule: one APID goes on while the others fall silent, which raises link.<apid> for them.
    g.offer(makeItem(1, 0x110, 99, t + 1.5, t + 1.55));
    CHECK(waitFor([&] { return cap.countEssential("\"key\":\"link.256\"") == 1; }));
    const std::string one = cap.firstEssential("\"key\":\"link.256\"");
    CHECK(one.find("\"severity\":\"caution\"") != std::string::npos);
    CHECK(one.find("\"apid\":256}") != std::string::npos);
    CHECK(one.find("\"value\":null") != std::string::npos);
    CHECK(one.find("\"limit\":\"> 1 s\"") != std::string::npos);
    // No packet for longer than the wall silence threshold: the wall clock rule raises link.all.
    CHECK(waitFor([&] { return cap.countEssential("\"key\":\"link.all\"") == 1; }, 6.0));
    CHECK(cap.firstEssential("\"key\":\"link.all\"").find("\"severity\":\"warning\"") != std::string::npos);
    CHECK(waitFor([&] { return cap.countDroppable("\"state\":\"stale\"") >= 1; }, 3.0));
    // Packets resuming clear it.
    g.offer(makeItem(1, 0x110, 100, 50.0, 50.05));
    CHECK(waitFor([&] { return cap.countEssential("\"key\":\"link.all\"") == 2; }));
    g.stop();
}

namespace {

std::vector<std::vector<std::uint8_t>> firstSecondOfDownlink(bool withHook, int& hookCalls, std::uint64_t& hookSeed) {
    SimRunnerConfig cfg;
    cfg.timeScale = 50.0;
    cfg.autostart = true;
    if (withHook) {
        cfg.onRunStart = [&](const RunInfo& info) {
            ++hookCalls;
            hookSeed = info.seed;
        };
    }
    SnapshotRing ring;
    TelemetryRing tring;
    SimRunner runner(cfg, ring, tring);
    runner.start();
    std::vector<std::vector<std::uint8_t>> bytes;
    bool done = false;
    const auto deadline = steady_clock::now() + std::chrono::seconds(60);
    TelemetryItem t;
    sim::vehicle::TruthSnapshot s;
    while (!done && steady_clock::now() < deadline) {
        while (ring.tryPop(s)) {
        }
        if (tring.tryPop(t)) {
            if (t.groundTime >= 0.9) {
                done = true;
            } else {
                bytes.emplace_back(t.bytes, t.bytes + t.length);
            }
        } else {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
    runner.stop();
    CHECK(done);
    return bytes;
}

}  // namespace

// The run start hook must not change the sim: same seed, identical downlink bytes with and without it.
TEST_CASE(ground_run_start_hook_does_not_change_downlink) {
    int calls = 0;
    std::uint64_t seed = 99;
    int none = 0;
    std::uint64_t unused = 0;
    const auto without = firstSecondOfDownlink(false, none, unused);
    const auto with = firstSecondOfDownlink(true, calls, seed);
    CHECK(calls == 1);
    CHECK(seed == 1);
    CHECK(!without.empty());
    CHECK(without.size() == with.size());
    CHECK(without == with);
}
