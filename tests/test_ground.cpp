// Ground core tests: decoder, sequence, limits, alarms, link, archive, history. Pure C++, no sockets.
// No test asserts flight performance; packets are synthetic.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "TestFramework.hpp"
#include "fsw/Ccsds.hpp"
#include "fsw/TelemetryPackets.hpp"
#include "sim/server/TelemetryFrame.hpp"
#include "sim/server/ground/AlarmManager.hpp"
#include "sim/server/ground/Archive.hpp"
#include "sim/server/ground/History.hpp"
#include "sim/server/ground/LimitChecker.hpp"
#include "sim/server/ground/LinkMonitor.hpp"
#include "sim/server/ground/PacketDecoder.hpp"
#include "sim/server/ground/SequenceTracker.hpp"

namespace {

using namespace sim::server::ground;
namespace ccsds = fsw::ccsds;
namespace tm = fsw::telemetry;
namespace fs = std::filesystem;

constexpr int kPrelaunch = 0;
constexpr int kAscent = 2;
constexpr int kDescent = 4;
constexpr int kCatchHold = 8;

std::uint16_t paramIndex(const std::string& path) {
    for (std::size_t i = 0; i < kParamCount; ++i) {
        if (path == kParams[i].path) {
            return static_cast<std::uint16_t>(i);
        }
    }
    CHECK(false && "unknown parameter path");
    return 0;
}

std::size_t buildPacket(std::uint16_t apid, std::uint16_t seq, double onboard, const std::uint8_t* user,
                        std::size_t userLen, std::uint8_t* out) {
    ccsds::writePrimaryHeader(out, apid, seq, static_cast<std::uint16_t>(ccsds::kSecondaryHeaderSize + userLen));
    ccsds::writeCucTime(out + 6, onboard);
    if (userLen > 0) {
        std::memcpy(out + ccsds::kHeaderSize, user, userLen);
    }
    return ccsds::kHeaderSize + userLen;
}

struct TempDir {
    fs::path path;
    TempDir() {
        static int counter = 0;
        const char marker = 0;
        path = fs::temp_directory_path() / ("ground_test_" + std::to_string(reinterpret_cast<std::uintptr_t>(&marker)) +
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

// Packet bytes of `apid` with zero user data (or `fill`ed) at the given times.
struct SyntheticPacket {
    std::array<std::uint8_t, 256> bytes{};
    std::size_t length = 0;
};

SyntheticPacket makePacket(std::uint16_t apid, std::uint16_t seq, double onboard) {
    SyntheticPacket p;
    const PacketDef* def = findPacket(apid);
    CHECK(def != nullptr);
    std::array<std::uint8_t, 256> user{};
    p.length = buildPacket(apid, seq, onboard, user.data(), def->userDataLength, p.bytes.data());
    return p;
}

void putBeF32(std::uint8_t* p, float v) { ccsds::writeF32(p, v); }

// -------------------------------------------------------------------------------------------
// CRC and decoder

TEST_CASE(ground_crc16_check_value) {
    const char* s = "123456789";
    CHECK(crc16(reinterpret_cast<const std::uint8_t*>(s), 9) == 0x29B1);
}

TEST_CASE(ground_framing_constants_match_ccsds) {
    CHECK(kPrimaryHeaderSize == ccsds::kPrimaryHeaderSize);
    CHECK(kSecondaryHeaderSize == ccsds::kSecondaryHeaderSize);
    CHECK(kPacketHeaderSize == ccsds::kHeaderSize);
    std::uint8_t b[12] = {};
    ccsds::writePrimaryHeader(b, 0x2A5, 0x1234, 7);
    CHECK(packetApid(b) == 0x2A5);
    ccsds::writeCucTime(b + 6, 123.456);
    CHECK_NEAR(packetOnboardTime(b), ccsds::readCucTime(b + 6), 0.0);
}

TEST_CASE(ground_decoder_round_trip_every_packet) {
    struct Case {
        std::uint16_t apid;
        std::size_t userLen;
        void (*encode)(std::uint8_t*);
    };
    const std::array<Case, kPacketCount> cases{{
        {tm::kFswStatusApid, tm::kFswStatusUserDataLength, [](std::uint8_t* u) { tm::encode(tm::FswStatus{}, u); }},
        {tm::kMissionConfigApid, tm::kMissionConfigUserDataLength, [](std::uint8_t* u) { tm::encode(tm::MissionConfig{}, u); }},
        {tm::kNavigationApid, tm::kNavigationUserDataLength, [](std::uint8_t* u) { tm::encode(tm::Navigation{}, u); }},
        {tm::kGuidanceControlApid, tm::kGuidanceControlUserDataLength, [](std::uint8_t* u) { tm::encode(tm::GuidanceControl{}, u); }},
        {tm::kActuatorFeedbackApid, tm::kActuatorFeedbackUserDataLength, [](std::uint8_t* u) { tm::encode(tm::ActuatorFeedback{}, u); }},
        {tm::kEngineStatusApid, tm::kEngineStatusUserDataLength, [](std::uint8_t* u) { tm::encode(tm::EngineStatus{}, u); }},
        {tm::kGnssApid, tm::kGnssUserDataLength, [](std::uint8_t* u) { tm::encode(tm::Gnss{}, u); }},
        {tm::kCatchStatusApid, tm::kCatchStatusUserDataLength, [](std::uint8_t* u) { tm::encode(tm::CatchStatus{}, u); }},
        {tm::kCatchConfigApid, tm::kCatchConfigUserDataLength, [](std::uint8_t* u) { tm::encode(tm::CatchConfig{}, u); }},
        {tm::kFlapStatusApid, tm::kFlapStatusUserDataLength, [](std::uint8_t* u) { tm::encode(tm::FlapStatus{}, u); }},
    }};
    std::uint32_t lcg = 12345U;
    for (const Case& c : cases) {
        const PacketDef* def = findPacket(c.apid);
        CHECK(def != nullptr);
        if (def == nullptr) {
            continue;
        }
        CHECK(def->userDataLength == c.userLen);
        std::array<std::uint8_t, 256> user{};
        c.encode(user.data());
        // Distinct bytes everywhere, with float exponents kept finite so the oracle compares exactly.
        for (std::size_t i = 0; i < c.userLen; ++i) {
            lcg = lcg * 1664525U + 1013904223U;
            user[i] = static_cast<std::uint8_t>(lcg >> 24);
        }
        for (const ParamDef& p : kParams) {
            if (p.apid == c.apid && p.type == ParamType::F32) {
                user[p.offset] = static_cast<std::uint8_t>(user[p.offset] & 0x3FU);  // |x| < 2
            }
            if (p.apid == c.apid && p.type == ParamType::F64) {
                user[p.offset] = static_cast<std::uint8_t>(user[p.offset] & 0x3FU);
            }
        }
        std::array<std::uint8_t, 256> pkt{};
        const std::size_t n = buildPacket(c.apid, 0x2ABC, 12.5, user.data(), c.userLen, pkt.data());
        PacketView view;
        CHECK(parsePacket(pkt.data(), n, view) == DecodeError::None);
        CHECK(view.apid == c.apid);
        CHECK(view.seq == 0x2ABC);
        CHECK(view.seqFlags == 3);
        CHECK_NEAR(view.onboardTime, 12.5, 1e-9);
        CHECK(view.userLength == c.userLen);
        for (std::size_t i = def->firstParam; i < static_cast<std::size_t>(def->firstParam) + def->paramCount; ++i) {
            const ParamDef& p = kParams[i];
            const std::uint8_t* q = user.data() + p.offset;
            double expect = 0.0;
            switch (p.type) {
                case ParamType::U8:
                case ParamType::Enum: expect = q[0]; break;
                case ParamType::Bool: expect = q[0] != 0 ? 1.0 : 0.0; break;
                case ParamType::Bit: expect = ((q[0] >> p.bit) & 1) != 0 ? 1.0 : 0.0; break;
                case ParamType::U16: expect = ccsds::readU16(q); break;
                case ParamType::U32: expect = ccsds::readU32(q); break;
                case ParamType::F32: expect = static_cast<double>(ccsds::readF32(q)); break;
                case ParamType::F64: expect = ccsds::readF64(q); break;
            }
            const double got = readParam(p, view);
            CHECK(got == expect);
            if (got != expect) {
                std::printf("    param %s got %g expected %g\n", p.path, got, expect);
            }
        }
    }
}

TEST_CASE(ground_decoder_known_values) {
    tm::FswStatus s;
    s.mode = 5;
    s.enginesOn = true;
    s.navValid = false;
    s.aligned = true;
    s.gnssFixCount = 513;
    s.cycleCount = 0x01020304U;
    s.propellant = 12345.5F;
    std::array<std::uint8_t, 20> user{};
    tm::encode(s, user.data());
    std::array<std::uint8_t, 64> pkt{};
    const std::size_t n = buildPacket(0x100, 1, 3.0, user.data(), user.size(), pkt.data());
    PacketView v;
    CHECK(parsePacket(pkt.data(), n, v) == DecodeError::None);
    CHECK(readParam(kParams[paramIndex("fsw_status.mode")], v) == 5.0);
    CHECK(readParam(kParams[paramIndex("fsw_status.flags.enginesOn")], v) == 1.0);
    CHECK(readParam(kParams[paramIndex("fsw_status.flags.navValid")], v) == 0.0);
    CHECK(readParam(kParams[paramIndex("fsw_status.flags.aligned")], v) == 1.0);
    CHECK(readParam(kParams[paramIndex("fsw_status.gnssFixCount")], v) == 513.0);
    CHECK(readParam(kParams[paramIndex("fsw_status.cycleCount")], v) == 16909060.0);
    CHECK(readParam(kParams[paramIndex("fsw_status.propellant")], v) == 12345.5);
}

TEST_CASE(ground_decoder_error_cases) {
    const SyntheticPacket good = makePacket(0x100, 5, 1.0);
    PacketView v;
    CHECK(parsePacket(good.bytes.data(), good.length, v) == DecodeError::None);
    CHECK(parsePacket(good.bytes.data(), 0, v) == DecodeError::TooShort);
    CHECK(parsePacket(good.bytes.data(), 11, v) == DecodeError::TooShort);
    CHECK(parsePacket(nullptr, 40, v) == DecodeError::TooShort);

    SyntheticPacket p = good;
    p.bytes[0] = static_cast<std::uint8_t>(p.bytes[0] | 0x20U);  // version 1
    CHECK(parsePacket(p.bytes.data(), p.length, v) == DecodeError::BadVersion);
    p = good;
    p.bytes[0] = static_cast<std::uint8_t>(p.bytes[0] | 0x10U);  // telecommand type
    CHECK(parsePacket(p.bytes.data(), p.length, v) == DecodeError::NotTelemetry);
    p = good;
    p.bytes[0] = static_cast<std::uint8_t>(p.bytes[0] & ~0x08U);  // no secondary header
    CHECK(parsePacket(p.bytes.data(), p.length, v) == DecodeError::NoSecondaryHeader);
    p = good;
    CHECK(parsePacket(p.bytes.data(), p.length - 1, v) == DecodeError::LengthMismatch);
    p.bytes[5] = static_cast<std::uint8_t>(p.bytes[5] + 1U);
    CHECK(parsePacket(p.bytes.data(), p.length, v) == DecodeError::LengthMismatch);

    std::array<std::uint8_t, 64> user{};
    std::array<std::uint8_t, 80> raw{};
    std::size_t n = buildPacket(0x2AA, 0, 0.0, user.data(), 20, raw.data());
    CHECK(parsePacket(raw.data(), n, v) == DecodeError::UnknownApid);
    n = buildPacket(0x100, 0, 0.0, user.data(), 19, raw.data());  // dictionary says 20
    CHECK(parsePacket(raw.data(), n, v) == DecodeError::WrongUserLength);
    n = buildPacket(0x100, 0, 0.0, user.data(), 21, raw.data());
    CHECK(parsePacket(raw.data(), n, v) == DecodeError::WrongUserLength);
}

TEST_CASE(ground_read_param_outside_user_data_is_nan) {
    PacketView v;
    std::array<std::uint8_t, 4> user{};
    v.user = user.data();
    v.userLength = 4;
    CHECK(std::isnan(readParam(kParams[paramIndex("fsw_status.propellant")], v)));
}

// -------------------------------------------------------------------------------------------
// Sequence

TEST_CASE(ground_sequence_rules) {
    SequenceTracker t;
    CHECK(t.observe(0x110, 10).accepted);
    CHECK(t.observe(0x110, 11).lost == 0);
    SeqResult r = t.observe(0x110, 11);  // duplicate
    CHECK(!r.accepted);
    r = t.observe(0x110, 15);  // 12, 13, 14 lost
    CHECK(r.accepted && r.lost == 3);
    r = t.observe(0x110, 10);  // far behind: out of order
    CHECK(!r.accepted);
    CHECK(t.lastSeq(0x110) == 15);
    r = t.observe(0x110, 14);  // one behind: gap = 0x3FFE, out of order
    CHECK(!r.accepted);
    // independent per APID
    CHECK(t.observe(0x120, 9000).accepted);
    CHECK(t.lastSeq(0x120) == 9000);
}

TEST_CASE(ground_sequence_wrap_and_boundary) {
    SequenceTracker t;
    CHECK(t.observe(1, 16383).accepted);
    SeqResult r = t.observe(1, 0);
    CHECK(r.accepted && r.lost == 0);
    r = t.observe(1, 3);
    CHECK(r.accepted && r.lost == 2);
    // gap exactly 0x2000 is a gap, 0x2001 is out of order
    SequenceTracker u;
    u.observe(2, 0);
    r = u.observe(2, 0x2001);  // gap = 0x2000
    CHECK(r.accepted && r.lost == 0x2000);
    SequenceTracker w;
    w.observe(2, 0);
    r = w.observe(2, 0x2002);  // gap = 0x2001
    CHECK(!r.accepted);
}

TEST_CASE(ground_sequence_reset) {
    SequenceTracker t;
    t.observe(5, 100);
    t.reset();
    CHECK(t.lastSeq(5) == -1);
    const SeqResult r = t.observe(5, 3);
    CHECK(r.accepted && r.lost == 0);
    CHECK(!t.observe(4000, 1).accepted);  // APID out of range
}

// -------------------------------------------------------------------------------------------
// Limits

namespace {
struct Feed {
    LimitChecker& lc;
    std::uint16_t param;
    int mode;
    // Feeds `count` samples of `value`; returns the number of events and keeps the last one in `last`.
    int run(double value, int count, LimitEvent* last = nullptr) {
        int events = 0;
        for (int i = 0; i < count; ++i) {
            LimitEvent ev;
            if (lc.evaluate(param, value, mode, ev)) {
                ++events;
                if (last != nullptr) {
                    *last = ev;
                }
            }
        }
        return events;
    }
};
}  // namespace

TEST_CASE(ground_limits_persistence_boundary) {
    LimitChecker lc;
    const std::uint16_t p = paramIndex("navigation.positionSigmaEast");  // yellow hi 0.3, persistence 25
    Feed f{lc, p, kDescent};
    CHECK(f.run(0.5, 24) == 0);
    LimitEvent ev;
    CHECK(f.run(0.5, 1, &ev) == 1);  // the 25th sample
    CHECK(ev.from == Level::Nominal && ev.to == Level::Caution && !ev.inhibited);
    CHECK(ev.param == p);
    CHECK(lc.level(p) == Level::Caution);
    // an interruption restarts the count
    LimitChecker lc2;
    Feed g{lc2, p, kDescent};
    CHECK(g.run(0.5, 24) == 0);
    CHECK(g.run(0.1, 1) == 0);
    CHECK(g.run(0.5, 24) == 0);
    CHECK(g.run(0.5, 1) == 1);
}

TEST_CASE(ground_limits_direct_warning_and_hysteresis) {
    LimitChecker lc;
    const std::uint16_t p = paramIndex("navigation.positionSigmaEast");  // 0.3 / 1.0, hysteresis 0.05
    Feed f{lc, p, kDescent};
    LimitEvent ev;
    CHECK(f.run(1.5, 25, &ev) == 1);
    CHECK(ev.to == Level::Warning && ev.from == Level::Nominal);
    // Back to 0.28: inside the yellow range but within the hysteresis band of 0.3, so only Warning -> Caution
    CHECK(f.run(0.28, 25, &ev) == 1);
    CHECK(ev.from == Level::Warning && ev.to == Level::Caution);
    CHECK(f.run(0.28, 200) == 0);  // stays in the band
    CHECK(f.run(0.2, 24) == 0);    // below 0.25 for n-1 samples
    CHECK(f.run(0.2, 1, &ev) == 1);
    CHECK(ev.to == Level::Nominal);
    CHECK(lc.level(p) == Level::Nominal);
}

TEST_CASE(ground_limits_chatter_around_threshold) {
    LimitChecker lc;
    const std::uint16_t p = paramIndex("gnss.horizontalSigma");  // yellow hi 0.5, hysteresis 0.05, persistence 5
    Feed f{lc, p, kDescent};
    int events = 0;
    for (int i = 0; i < 100; ++i) {
        events += f.run(i % 2 == 0 ? 0.51 : 0.49, 1);  // never 5 consecutive
    }
    CHECK(events == 0);
    CHECK(f.run(0.6, 5) == 1);  // Caution
    for (int i = 0; i < 100; ++i) {
        events += f.run(i % 2 == 0 ? 0.51 : 0.49, 1);  // 0.49 is inside the band: never returns
    }
    CHECK(events == 0);
    CHECK(lc.level(p) == Level::Caution);
}

TEST_CASE(ground_limits_enum_and_bool_states) {
    LimitChecker lc;
    const std::uint16_t st = paramIndex("engine_status.engines[0].state");  // Inhibited (3) is a caution, any mode
    Feed e{lc, st, kPrelaunch};
    LimitEvent ev;
    CHECK(e.run(2.0, 5) == 0);  // Running
    CHECK(e.run(3.0, 1, &ev) == 1);
    CHECK(ev.to == Level::Caution);
    CHECK(e.run(2.0, 1, &ev) == 1);  // persistence 1: back at once, enum states have no hysteresis
    CHECK(ev.to == Level::Nominal);

    const std::uint16_t nav = paramIndex("fsw_status.flags.navValid");  // false is a warning, persistence 10
    Feed b{lc, nav, kDescent};
    CHECK(b.run(1.0, 20) == 0);
    CHECK(b.run(0.0, 9) == 0);
    CHECK(b.run(0.0, 1, &ev) == 1);
    CHECK(ev.to == Level::Warning);
    CHECK(b.run(1.0, 10, &ev) == 1);
    CHECK(ev.to == Level::Nominal);
}

TEST_CASE(ground_limits_ignore_sentinel) {
    LimitChecker lc;
    const std::uint16_t p = paramIndex("navigation.gnssUpdateAge");  // yellow hi 1.0, persistence 1, ignore -1
    Feed f{lc, p, kDescent};
    LimitEvent ev;
    CHECK(f.run(-1.0, 3) == 0);  // sentinel at nominal: nothing
    CHECK(f.run(2.0, 1, &ev) == 1);
    CHECK(ev.to == Level::Caution);
    CHECK(f.run(-1.0, 1, &ev) == 1);  // sentinel while alarmed: inhibited
    CHECK(ev.inhibited && ev.to == Level::Nominal && ev.from == Level::Caution);
    CHECK(lc.inhibited(p));
    CHECK(f.run(-1.0, 5) == 0);
    CHECK(f.run(2.0, 1, &ev) == 1);
    CHECK(ev.to == Level::Caution && !ev.inhibited);
    CHECK(!lc.inhibited(p));
    // NaN is ignored too
    CHECK(f.run(std::nan(""), 1, &ev) == 1);
    CHECK(ev.inhibited);
}

TEST_CASE(ground_limits_mode_gating) {
    LimitChecker lc;
    const std::uint16_t p = paramIndex("navigation.positionSigmaEast");
    Feed f{lc, p, kPrelaunch};
    CHECK(f.run(0.5, 100) == 0);  // not a flight mode
    f.mode = kDescent;
    LimitEvent ev;
    CHECK(f.run(0.5, 25, &ev) == 1);
    CHECK(ev.to == Level::Caution);
    f.mode = kPrelaunch;  // leaves the enabled set
    CHECK(f.run(0.5, 1, &ev) == 1);
    CHECK(ev.inhibited && ev.from == Level::Caution && ev.to == Level::Nominal);
    CHECK(f.run(0.5, 50) == 0);
    f.mode = kDescent;
    CHECK(f.run(0.5, 24) == 0);  // counting restarts
    CHECK(f.run(0.5, 1) == 1);
}

TEST_CASE(ground_limits_separate_yellow_and_red_modes) {
    LimitChecker lc;
    const std::uint16_t p = paramIndex("gnss.fixType");  // Standalone: caution in catch modes; None: warning in flight
    Feed d{lc, p, kDescent};
    CHECK(d.run(1.0, 20) == 0);  // Standalone in Descent: yellow not enabled
    LimitEvent ev;
    CHECK(d.run(0.0, 5, &ev) == 1);
    CHECK(ev.to == Level::Warning);
    CHECK(d.run(2.0, 5, &ev) == 1);
    CHECK(ev.to == Level::Nominal);
    d.mode = kCatchHold;
    CHECK(d.run(1.0, 5, &ev) == 1);
    CHECK(ev.to == Level::Caution);
    CHECK(d.run(0.0, 5, &ev) == 1);
    CHECK(ev.from == Level::Caution && ev.to == Level::Warning);
}

TEST_CASE(ground_limits_escalation_and_deescalation) {
    LimitChecker lc;
    const std::uint16_t p = paramIndex("gnss.horizontalSigma");  // 0.5 / 2.0, hysteresis 0.05, persistence 5
    Feed f{lc, p, kAscent};
    LimitEvent ev;
    CHECK(f.run(1.0, 5, &ev) == 1);
    CHECK(ev.to == Level::Caution);
    CHECK(f.run(3.0, 4) == 0);
    CHECK(f.run(3.0, 1, &ev) == 1);
    CHECK(ev.from == Level::Caution && ev.to == Level::Warning);
    CHECK(f.run(2.0, 20) == 0);  // 2.0 is not inside 2.0 - 0.05
    CHECK(f.run(1.0, 5, &ev) == 1);
    CHECK(ev.from == Level::Warning && ev.to == Level::Caution);
    CHECK(f.run(0.2, 5, &ev) == 1);
    CHECK(ev.to == Level::Nominal);
}

TEST_CASE(ground_limits_one_slot_per_element) {
    LimitChecker lc;
    const std::uint16_t a = paramIndex("actuator_feedback.engines[0].pitch");
    const std::uint16_t b = paramIndex("actuator_feedback.engines[1].pitch");
    CHECK(kParams[a].limitIndex == kParams[b].limitIndex);
    Feed fa{lc, a, kDescent};
    Feed fb{lc, b, kDescent};
    CHECK(fa.run(0.25, 9) == 0);
    CHECK(fb.run(0.25, 9) == 0);
    CHECK(fa.run(0.25, 1) == 1);  // engine 0 reaches 10 samples
    CHECK(lc.level(b) == Level::Nominal);
    CHECK(fb.run(0.25, 1) == 1);
}

TEST_CASE(ground_limits_evaluate_packet) {
    LimitChecker lc;
    std::array<std::uint8_t, 20> user{};
    tm::FswStatus s;
    s.navValid = false;
    s.propellant = 100.0F;  // below both propellant limits
    tm::encode(s, user.data());
    std::array<std::uint8_t, 64> pkt{};
    const std::size_t n = buildPacket(0x100, 0, 0.0, user.data(), user.size(), pkt.data());
    PacketView v;
    CHECK(parsePacket(pkt.data(), n, v) == DecodeError::None);
    std::array<LimitEvent, 16> events{};
    std::size_t total = 0;
    for (int i = 0; i < 10; ++i) {
        total += lc.evaluatePacket(v, kDescent, events.data(), events.size());
    }
    CHECK(total == 2);  // navValid warning and propellant warning at the 10th sample
    CHECK(lc.level(paramIndex("fsw_status.propellant")) == Level::Warning);
    CHECK(lc.level(paramIndex("fsw_status.flags.navValid")) == Level::Warning);
}

// -------------------------------------------------------------------------------------------
// Alarms

TEST_CASE(ground_alarm_lifecycle_acked_then_cleared) {
    AlarmManager am;
    am.onLink("link.1", Level::Caution, 1.0);
    auto snap = am.snapshot();
    CHECK(snap.size() == 1);
    const std::uint32_t id = snap[0].id;
    CHECK(snap[0].state == AlarmState::ActiveUnacked && snap[0].level == Level::Caution);
    CHECK(am.unackedCount() == 1);
    CHECK(am.acknowledge(id, 2.0));
    CHECK(!am.acknowledge(id, 2.5));  // already acknowledged
    snap = am.snapshot();
    CHECK(snap[0].state == AlarmState::ActiveAcked && snap[0].ackedAt == 2.0);
    am.onLink("link.1", Level::Nominal, 3.0);
    CHECK(am.snapshot().empty());  // ActiveAcked -> Normal
    CHECK(!am.acknowledge(id, 4.0));
    std::vector<AlarmEvent> ev;
    am.eventsSince(0, 100, ev);
    CHECK(ev.size() == 3);
    CHECK(ev[0].kind == AlarmEventKind::Raised);
    CHECK(ev[1].kind == AlarmEventKind::Acknowledged);
    CHECK(ev[2].kind == AlarmEventKind::Cleared);
    CHECK(ev[0].seq == 1 && ev[2].seq == 3);
}

TEST_CASE(ground_alarm_returned_unacked_and_retrigger) {
    AlarmManager am;
    am.onLink("k", Level::Warning, 1.0);
    const std::uint32_t id = am.snapshot()[0].id;
    am.onLink("k", Level::Nominal, 2.0);
    auto snap = am.snapshot();
    CHECK(snap.size() == 1 && snap[0].state == AlarmState::ReturnedUnacked && snap[0].rtnAt == 2.0);
    am.onLink("k", Level::Caution, 3.0);  // re-triggered before the ack
    snap = am.snapshot();
    CHECK(snap.size() == 1 && snap[0].id == id && snap[0].state == AlarmState::ActiveUnacked);
    CHECK(snap[0].level == Level::Caution && snap[0].rtnAt == 0.0);
    am.onLink("k", Level::Nominal, 4.0);
    CHECK(am.acknowledge(id, 5.0));  // ReturnedUnacked -> Normal
    CHECK(am.snapshot().empty());
    am.onLink("k", Level::Caution, 6.0);  // from Normal: a new id
    CHECK(am.snapshot()[0].id != id);
}

TEST_CASE(ground_alarm_escalation_and_deescalation) {
    AlarmManager am;
    am.onLink("k", Level::Caution, 1.0);
    const std::uint32_t id = am.snapshot()[0].id;
    CHECK(am.acknowledge(id, 2.0));
    am.onLink("k", Level::Warning, 3.0);  // escalation reverts an acked alarm
    auto snap = am.snapshot();
    CHECK(snap[0].id == id && snap[0].state == AlarmState::ActiveUnacked && snap[0].level == Level::Warning);
    CHECK(am.acknowledge(id, 4.0));
    am.onLink("k", Level::Caution, 5.0);  // de-escalation: no re-alert
    snap = am.snapshot();
    CHECK(snap[0].state == AlarmState::ActiveAcked && snap[0].level == Level::Caution);
    std::vector<AlarmEvent> ev;
    am.eventsSince(0, 100, ev);
    CHECK(ev.back().kind == AlarmEventKind::Deescalated);
    CHECK(ev[2].kind == AlarmEventKind::Escalated);
}

TEST_CASE(ground_alarm_inhibit_and_limit_events) {
    AlarmManager am;
    const std::uint16_t p = paramIndex("navigation.positionSigmaEast");
    LimitEvent le{p, Level::Nominal, Level::Caution, 0.4, false};
    am.onLimit(le, 1.0);
    auto snap = am.snapshot();
    CHECK(snap.size() == 1 && snap[0].key == "navigation.positionSigmaEast" && snap[0].param == p);
    CHECK(snap[0].value == 0.4);
    le = LimitEvent{p, Level::Caution, Level::Nominal, 0.4, true};
    am.onLimit(le, 2.0);
    CHECK(am.snapshot().empty());
    std::vector<AlarmEvent> ev;
    am.eventsSince(0, 100, ev);
    CHECK(ev.back().kind == AlarmEventKind::Inhibited);
    am.onLimit(LimitEvent{p, Level::Nominal, Level::Caution, 0.4, true}, 3.0);  // inhibit of a normal alarm: no event
    ev.clear();
    am.eventsSince(0, 100, ev);
    CHECK(ev.size() == 2);
}

TEST_CASE(ground_alarm_acknowledge_all) {
    AlarmManager am;
    am.onLink("a", Level::Caution, 1.0);
    am.onLink("b", Level::Warning, 1.0);
    am.onLink("c", Level::Caution, 1.0);
    am.onLink("c", Level::Nominal, 2.0);  // returned unacked
    CHECK(am.unackedCount() == 3);
    CHECK(am.acknowledgeAll(3.0) == 3);
    CHECK(am.unackedCount() == 0);
    CHECK(am.activeCount() == 2);  // c is Normal now
    CHECK(am.acknowledgeAll(4.0) == 0);
}

TEST_CASE(ground_alarm_table_bound) {
    AlarmManager am;
    for (std::size_t i = 0; i < kMaxAlarmKeys + 5; ++i) {
        am.onLink("key" + std::to_string(i), Level::Caution, 1.0);
    }
    CHECK(am.activeCount() == kMaxAlarmKeys);
    CHECK(am.droppedKeys() == 5);
    // a Normal entry is recycled for a new key
    am.onLink("key0", Level::Nominal, 2.0);
    am.acknowledgeAll(2.5);
    am.onLink("another", Level::Warning, 3.0);
    CHECK(am.activeCount() == kMaxAlarmKeys);
    CHECK(am.droppedKeys() == 5);
}

TEST_CASE(ground_alarm_event_ring_bound) {
    AlarmManager am;
    for (std::size_t i = 0; i < kAlarmEventRing + 500; ++i) {
        am.onLink("k", (i % 2 == 0) ? Level::Caution : Level::Warning, static_cast<double>(i));
    }
    CHECK(am.eventCount() == kAlarmEventRing + 500);
    std::vector<AlarmEvent> ev;
    am.eventsSince(0, 100000, ev);
    CHECK(ev.size() == kAlarmEventRing);
    CHECK(ev.front().seq == 501 && ev.back().seq == kAlarmEventRing + 500);
    for (std::size_t i = 1; i < ev.size(); ++i) {
        CHECK(ev[i].seq == ev[i - 1].seq + 1);
    }
    ev.clear();
    am.eventsSince(kAlarmEventRing + 495, 100, ev);
    CHECK(ev.size() == 5);
    ev.clear();
    am.eventsSince(0, 7, ev);
    CHECK(ev.size() == 7);
    am.reset();
    CHECK(am.eventCount() == 0 && am.activeCount() == 0);
}

// -------------------------------------------------------------------------------------------
// Link

TEST_CASE(ground_link_stale_thresholds) {
    CHECK_NEAR(staleAfter(0.02), 1.0, 0.0);
    CHECK_NEAR(staleAfter(0.1), 1.0, 0.0);
    CHECK_NEAR(staleAfter(1.0), 2.5, 0.0);
    LinkMonitor lm;
    lm.onPacket(0x110, SeqResult{true, 0}, 1.0, 1.0);
    lm.onPacket(0x101, SeqResult{true, 0}, 1.0, 1.0);
    const ApidLink* fast = lm.find(0x110);
    const ApidLink* slow = lm.find(0x101);
    CHECK(fast != nullptr && slow != nullptr);
    CHECK(lm.state(*lm.find(0x100), 1.0) == LinkState::None);
    CHECK(lm.state(*fast, 2.0) == LinkState::Ok);
    CHECK(lm.state(*fast, 2.01) == LinkState::Stale);
    CHECK(lm.state(*slow, 3.5) == LinkState::Ok);
    CHECK(lm.state(*slow, 3.51) == LinkState::Stale);
    CHECK_NEAR(lm.age(*fast, 4.0), 3.0, 1e-12);
}

TEST_CASE(ground_link_counts_met_and_latency) {
    LinkMonitor lm;
    lm.onPacket(0x110, SeqResult{true, 0}, 10.0, 10.05);
    lm.onPacket(0x110, SeqResult{true, 2}, 10.1, 10.17);
    lm.onPacket(0x110, SeqResult{false, 0}, 99.0, 99.0);  // rejected: ignored entirely
    lm.onPacket(0x140, SeqResult{true, 0}, 9.0, 10.2);
    const ApidLink* l = lm.find(0x110);
    CHECK(l->received == 2 && l->lost == 2);
    CHECK_NEAR(l->latency, 0.07, 1e-12);
    CHECK_NEAR(l->lastOnboardTime, 10.1, 1e-12);
    CHECK_NEAR(lm.met(), 10.1, 1e-12);  // max onboard time over APIDs
    lm.reset();
    CHECK(lm.met() == 0.0 && lm.find(0x110)->received == 0);
}

TEST_CASE(ground_link_loss_window_and_alarms) {
    LinkMonitor lm;
    AlarmManager am;
    for (int i = 0; i < 100; ++i) {
        const std::uint16_t lost = i == 50 ? 3U : 0U;
        lm.onPacket(0x110, SeqResult{true, lost}, 5.0 + i * 0.01, 5.0 + i * 0.01);
    }
    const double pct = lm.lossPercent(6.5);
    CHECK_NEAR(pct, 100.0 * 3.0 / 103.0, 1e-9);
    lm.evaluate(6.5, am);
    CHECK(lm.lossLevel() == Level::Caution);
    auto snap = am.snapshot();
    bool loss = false;
    for (const Alarm& a : snap) {
        loss = loss || (a.key == "link.loss" && a.level == Level::Caution);
    }
    CHECK(loss);
    CHECK_NEAR(lm.lossPercent(14.9), pct, 1e-9);  // still inside the 10 s window
    CHECK(lm.lossPercent(16.5) == 0.0);           // expired
    lm.evaluate(16.5, am);
    CHECK(lm.lossLevel() == Level::Nominal);
    // heavy loss: warning above 10 percent; too few packets are never judged
    LinkMonitor hm;
    for (int i = 0; i < 80; ++i) {
        hm.onPacket(0x110, SeqResult{true, static_cast<std::uint16_t>(i % 4 == 0 ? 1 : 0)}, 20.0 + i * 0.01, 20.0 + i * 0.01);
    }
    CHECK(hm.lossPercent(21.0) > 10.0);
    AlarmManager am2;
    hm.evaluate(21.0, am2);
    CHECK(hm.lossLevel() == Level::Warning);
    LinkMonitor few;
    few.onPacket(0x110, SeqResult{true, 40}, 1.0, 1.0);
    CHECK(few.lossPercent(1.0) == 0.0);
}

TEST_CASE(ground_link_stale_and_all_stale_alarms) {
    LinkMonitor lm;
    AlarmManager am;
    lm.onPacket(0x110, SeqResult{true, 0}, 1.0, 1.0);
    lm.onPacket(0x101, SeqResult{true, 0}, 1.0, 1.0);
    lm.evaluate(2.0, am);
    CHECK(am.activeCount() == 0);
    lm.evaluate(2.5, am);  // 0x110 stale, 0x101 still ok
    auto snap = am.snapshot();
    CHECK(snap.size() == 1 && snap[0].key == "link.272" && snap[0].level == Level::Caution);
    CHECK(!lm.allStale(2.5));
    lm.evaluate(3.6, am);  // both stale
    CHECK(lm.allStale(3.6));
    bool all = false;
    for (const Alarm& a : am.snapshot()) {
        all = all || (a.key == "link.all" && a.level == Level::Warning);
    }
    CHECK(all);
    lm.onPacket(0x110, SeqResult{true, 0}, 3.6, 3.7);
    lm.evaluate(3.7, am);
    for (const Alarm& a : am.snapshot()) {
        CHECK(a.key != "link.all" || a.state == AlarmState::ReturnedUnacked);
        CHECK(a.key != "link.272" || a.state == AlarmState::ReturnedUnacked);
    }
}

// -------------------------------------------------------------------------------------------
// Archive

namespace {

ArchiveHeader testHeader() {
    ArchiveHeader h;
    h.runId = 7;
    h.seed = 0x1122334455667788ULL;
    h.dictionaryVersion = kDictionaryVersion;
    h.dictionaryHash = kDictionaryHash;
    h.timeScale = 2.5;
    h.startUnix = 1700000000;
    h.flags = kArchiveFlagCatch;
    return h;
}

// Writes `count` fsw_status records (46 bytes each) at 10 Hz and returns their packets.
std::vector<SyntheticPacket> writeStatusArchive(const fs::path& path, int count) {
    ArchiveWriter w;
    std::string err;
    CHECK(w.open(path, testHeader(), &err));
    std::vector<SyntheticPacket> pkts;
    for (int i = 0; i < count; ++i) {
        SyntheticPacket p = makePacket(0x100, static_cast<std::uint16_t>(i & 0x3FFF), 0.1 * i);
        p.bytes[20] = static_cast<std::uint8_t>(i);  // distinguish payloads
        CHECK(w.append(0.1 * i + 0.01, p.bytes.data(), p.length));
        pkts.push_back(p);
    }
    CHECK(w.flush());
    w.close();
    return pkts;
}

void flipByte(const fs::path& path, std::uint64_t offset) {
    std::fstream f(path, std::ios::binary | std::ios::in | std::ios::out);
    f.seekg(static_cast<std::streamoff>(offset));
    char c = 0;
    f.read(&c, 1);
    c = static_cast<char>(c ^ 0x40);
    f.seekp(static_cast<std::streamoff>(offset));
    f.write(&c, 1);
}

void pokeByte(const fs::path& path, std::uint64_t offset, std::uint8_t value) {
    std::fstream f(path, std::ios::binary | std::ios::in | std::ios::out);
    f.seekp(static_cast<std::streamoff>(offset));
    const char c = static_cast<char>(value);
    f.write(&c, 1);
}

constexpr std::uint64_t kStatusRecord = kRecordHeaderSize + kPacketHeaderSize + 20;  // 46

}  // namespace

TEST_CASE(ground_archive_round_trip) {
    TempDir dir;
    const fs::path path = dir.path / "run7.tlmarc";
    const auto pkts = writeStatusArchive(path, 1000);
    CHECK(fs::file_size(path) == kArchiveHeaderSize + 1000 * kStatusRecord);

    ArchiveReader r;
    CHECK(r.open(path) == ArchiveStatus::Ok);
    const ArchiveHeader& h = r.header();
    CHECK(h.runId == 7 && h.seed == 0x1122334455667788ULL && h.timeScale == 2.5);
    CHECK(h.dictionaryHash == kDictionaryHash && h.dictionaryVersion == kDictionaryVersion);
    CHECK(h.startUnix == 1700000000 && h.flags == kArchiveFlagCatch);
    CHECK(h.formatVersion == 1 && h.headerSize == 64);
    CHECK(r.stats().records == 1000);
    CHECK(r.stats().skippedBytes == 0 && !r.stats().truncatedTail);
    CHECK_NEAR(r.stats().firstGroundTime, 0.01, 0.0);
    CHECK_NEAR(r.stats().lastGroundTime, 99.9 + 0.01, 1e-9);
    // sparse index: records 0, 256, 512, 768
    CHECK(r.index().size() == 4);
    CHECK(r.index()[1].offset == kArchiveHeaderSize + 256 * kStatusRecord);

    r.seekStart();
    ArchiveRecord rec;
    for (int i = 0; i < 1000; ++i) {
        CHECK(r.next(rec));
        CHECK(rec.length == pkts[static_cast<std::size_t>(i)].length);
        CHECK(std::memcmp(rec.bytes.data(), pkts[static_cast<std::size_t>(i)].bytes.data(), rec.length) == 0);
        CHECK_NEAR(rec.groundTime, 0.1 * i + 0.01, 0.0);
    }
    CHECK(!r.next(rec));

    r.seekTime(60.0);  // index entry at record 512 (ground time 51.21) is the latest at or before
    CHECK(r.next(rec));
    CHECK(rec.offset == r.index()[2].offset);
    CHECK(r.readAt(r.index()[3].offset, rec));
    CHECK(rec.bytes[kPacketHeaderSize + 8] == 0);  // payload byte 20 = i & 0xFF = 768 & 0xFF = 0
    CHECK(rec.bytes[20] == static_cast<std::uint8_t>(768 & 0xFF));
}

TEST_CASE(ground_archive_writer_index_and_rejects) {
    TempDir dir;
    ArchiveWriter w;
    CHECK(!w.append(0.0, nullptr, 0));  // closed
    CHECK(w.open(dir.path / "a.tlmarc", testHeader()));
    CHECK(w.committedBytes() == kArchiveHeaderSize);
    const SyntheticPacket p = makePacket(0x100, 0, 0.0);
    CHECK(!w.append(0.0, p.bytes.data(), 0));
    std::array<std::uint8_t, 300> big{};
    CHECK(!w.append(0.0, big.data(), big.size()));
    for (int i = 0; i < 600; ++i) {
        CHECK(w.append(i, p.bytes.data(), p.length));
    }
    CHECK(w.recordCount() == 600);
    CHECK(w.index().size() == 3);  // 0, 256, 512
    CHECK(w.index()[1].offset == kArchiveHeaderSize + 256 * kStatusRecord);
    CHECK(w.committedBytes() == kArchiveHeaderSize);  // nothing published before flush
    CHECK(w.flush());
    CHECK(w.committedBytes() == kArchiveHeaderSize + 600 * kStatusRecord);
}

TEST_CASE(ground_archive_bit_flip_resync) {
    TempDir dir;
    const fs::path path = dir.path / "flip.tlmarc";
    writeStatusArchive(path, 100);
    flipByte(path, kArchiveHeaderSize + 50 * kStatusRecord + 30);  // payload of record 50
    ArchiveReader r;
    CHECK(r.open(path) == ArchiveStatus::Ok);
    CHECK(r.stats().records == 99);
    CHECK(r.stats().skippedBytes == kStatusRecord);
    CHECK(!r.stats().truncatedTail);
    // damage the sync word of record 20 as well
    flipByte(path, kArchiveHeaderSize + 20 * kStatusRecord);
    ArchiveReader r2;
    CHECK(r2.open(path) == ArchiveStatus::Ok);
    CHECK(r2.stats().records == 98);
    CHECK(r2.stats().skippedBytes == 2 * kStatusRecord);
    // sequential next() resynchronises the same way
    r2.seekStart();
    ArchiveRecord rec;
    int n = 0;
    while (r2.next(rec)) {
        ++n;
    }
    CHECK(n == 98);
    // a flipped length field
    flipByte(path, kArchiveHeaderSize + 70 * kStatusRecord + 2);
    ArchiveReader r3;
    CHECK(r3.open(path) == ArchiveStatus::Ok);
    CHECK(r3.stats().records == 97);
}

TEST_CASE(ground_archive_truncated_tail) {
    TempDir dir;
    const fs::path path = dir.path / "cut.tlmarc";
    writeStatusArchive(path, 100);
    fs::resize_file(path, fs::file_size(path) - 10);
    ArchiveReader r;
    CHECK(r.open(path) == ArchiveStatus::Ok);
    CHECK(r.stats().records == 99);
    CHECK(r.stats().truncatedTail);
    CHECK(r.stats().tailBytes == kStatusRecord - 10);
    CHECK(r.stats().skippedBytes == 0);
    // header only: no records, no tail
    TempDir dir2;
    ArchiveWriter w;
    CHECK(w.open(dir2.path / "empty.tlmarc", testHeader()));
    w.close();
    ArchiveReader e;
    CHECK(e.open(dir2.path / "empty.tlmarc") == ArchiveStatus::Ok);
    CHECK(e.stats().records == 0 && !e.stats().truncatedTail);
}

TEST_CASE(ground_archive_rejects_bad_headers) {
    TempDir dir;
    const fs::path path = dir.path / "h.tlmarc";
    ArchiveReader r;
    CHECK(r.open(dir.path / "missing.tlmarc") == ArchiveStatus::CannotOpen);

    writeStatusArchive(path, 3);
    pokeByte(path, 0, 'X');
    CHECK(r.open(path) == ArchiveStatus::BadMagic);

    writeStatusArchive(path, 3);
    pokeByte(path, 8, 2);  // formatVersion 2
    CHECK(r.open(path) == ArchiveStatus::UnsupportedVersion);

    writeStatusArchive(path, 3);
    pokeByte(path, 10, 32);  // headerSize 32
    CHECK(r.open(path) == ArchiveStatus::BadHeaderSize);

    writeStatusArchive(path, 3);
    fs::resize_file(path, 40);
    CHECK(r.open(path) == ArchiveStatus::TruncatedHeader);
    fs::resize_file(path, 5);
    CHECK(r.open(path) == ArchiveStatus::TruncatedHeader);

    writeStatusArchive(path, 3);
    CHECK(r.open(path) == ArchiveStatus::Ok);
}

TEST_CASE(ground_archive_read_while_append) {
    TempDir dir;
    const fs::path path = dir.path / "live.tlmarc";
    ArchiveWriter w;
    CHECK(w.open(path, testHeader()));
    const SyntheticPacket p = makePacket(0x100, 0, 0.0);
    for (int i = 0; i < 100; ++i) {
        CHECK(w.append(i * 0.1, p.bytes.data(), p.length));
    }
    CHECK(w.flush());
    ArchiveReader r;
    CHECK(r.open(path, w.committedBytes()) == ArchiveStatus::Ok);
    CHECK(r.stats().records == 100 && !r.stats().truncatedTail);
    for (int i = 100; i < 150; ++i) {  // appended, not yet committed
        CHECK(w.append(i * 0.1, p.bytes.data(), p.length));
    }
    r.refresh(w.committedBytes());
    CHECK(r.stats().records == 100 && !r.stats().truncatedTail);
    CHECK(w.flush());
    r.refresh(w.committedBytes());
    CHECK(r.stats().records == 150);
    CHECK_NEAR(r.stats().lastGroundTime, 14.9, 1e-12);
    r.seekStart();
    ArchiveRecord rec;
    int n = 0;
    while (r.next(rec)) {
        ++n;
    }
    CHECK(n == 150);
    // a limit in the middle of a record is reported as a truncated tail
    ArchiveReader cut;
    CHECK(cut.open(path, kArchiveHeaderSize + 3 * kStatusRecord + 7) == ArchiveStatus::Ok);
    CHECK(cut.stats().records == 3 && cut.stats().truncatedTail && cut.stats().tailBytes == 7);
    w.close();
}

// -------------------------------------------------------------------------------------------
// History

namespace {

struct HistoryFixture {
    TempDir dir;
    fs::path path = dir.path / "hist.tlmarc";
    std::uint16_t sigmaEast = paramIndex("navigation.positionSigmaEast");
    // 50 Hz navigation packets for `seconds`, onboard time i/50, ground time + 0.004. A spike in
    // positionSigmaEast at record `spike` (or -1). Also interleaves one fsw_status per second.
    void write(int seconds, int spike) {
        ArchiveWriter w;
        CHECK(w.open(path, testHeader()));
        const int n = seconds * 50;
        for (int i = 0; i < n; ++i) {
            const double t = i * 0.02;
            std::array<std::uint8_t, 116> user{};
            putBeF32(user.data() + 80, i == spike ? 5.0F : 0.1F);
            SyntheticPacket p;
            p.length = buildPacket(0x110, static_cast<std::uint16_t>(i & 0x3FFF), t, user.data(), user.size(), p.bytes.data());
            CHECK(w.append(t + 0.004, p.bytes.data(), p.length));
            if (i % 50 == 0) {
                const SyntheticPacket s = makePacket(0x100, static_cast<std::uint16_t>(i / 50), t);
                CHECK(w.append(t + 0.005, s.bytes.data(), s.length));
            }
        }
        CHECK(w.flush());
    }
};

struct Decoded {
    std::vector<std::uint16_t> seq;
    std::vector<double> onboard;
    std::vector<std::uint16_t> apid;
    bool ok = true;
};

Decoded decodeFrames(const std::vector<std::uint8_t>& frames, std::uint32_t runId) {
    Decoded d;
    std::size_t pos = 0;
    while (pos < frames.size()) {
        if (frames.size() - pos < sim::server::kGroundHeaderSize) {
            d.ok = false;
            break;
        }
        const std::uint16_t len = static_cast<std::uint16_t>(frames[pos + 12] | (frames[pos + 13] << 8));
        const std::size_t size = sim::server::kGroundHeaderSize + len;
        sim::server::TelemetryItem item;
        if (pos + size > frames.size() || !sim::server::decodeGroundFrame(frames.data() + pos, size, item) ||
            item.runId != runId) {
            d.ok = false;
            break;
        }
        PacketView v;
        if (parsePacket(item.bytes, item.length, v) != DecodeError::None) {
            d.ok = false;
            break;
        }
        d.seq.push_back(v.seq);
        d.onboard.push_back(v.onboardTime);
        d.apid.push_back(v.apid);
        pos += size;
    }
    return d;
}

}  // namespace

TEST_CASE(ground_history_points_bound_and_last_kept) {
    HistoryFixture fx;
    fx.write(60, -1);  // 3000 navigation packets
    ArchiveReader r;
    CHECK(r.open(fx.path) == ArchiveStatus::Ok);
    HistoryQuery q;
    q.apid = 0x110;
    q.points = 200;
    HistoryResult res = queryHistory(r, q);
    CHECK(res.status == HistoryStatus::Ok);
    CHECK(res.matched == 3000);
    CHECK(res.decimated);
    CHECK(res.returned <= 200 && res.returned >= 190);
    Decoded d = decodeFrames(res.frames, 7);
    CHECK(d.ok && d.seq.size() == res.returned);
    CHECK(d.seq.back() == 2999);  // last packet kept
    CHECK(d.seq.front() == 0);
    for (std::size_t i = 1; i < d.onboard.size(); ++i) {
        CHECK(d.onboard[i] > d.onboard[i - 1]);
        CHECK(d.apid[i] == 0x110);
    }
    // the same with a rank list
    q.rank = {fx.sigmaEast};
    res = queryHistory(r, q);
    CHECK(res.status == HistoryStatus::Ok && res.decimated && res.returned <= 200);
    d = decodeFrames(res.frames, 7);
    CHECK(d.ok && d.seq.back() == 2999);
    // no decimation when the match fits
    q.rank.clear();
    q.points = 4000;
    res = queryHistory(r, q);
    CHECK(res.returned == 3000 && !res.decimated);
    // points: default for 0, hard cap above 4000
    q.points = 0;  // default 1500
    const std::size_t defaulted = queryHistory(r, q).returned;
    CHECK(defaulted <= kHistoryDefaultPoints && defaulted > 1400);
    q.points = 100000;
    CHECK(queryHistory(r, q).returned == 3000);
    // other APIDs are filtered out
    q.apid = 0x100;
    res = queryHistory(r, q);
    CHECK(res.matched == 60 && res.returned == 60);
}

TEST_CASE(ground_history_hard_max_points) {
    HistoryFixture fx;
    fx.write(100, -1);  // 5000 navigation packets
    ArchiveReader r;
    CHECK(r.open(fx.path) == ArchiveStatus::Ok);
    HistoryQuery q;
    q.apid = 0x110;
    q.points = 1000000;
    const HistoryResult res = queryHistory(r, q);
    CHECK(res.status == HistoryStatus::Ok && res.decimated);
    CHECK(res.returned <= kHistoryMaxPoints && res.returned > 3900);
}

TEST_CASE(ground_history_window_filter) {
    HistoryFixture fx;
    fx.write(40, -1);
    ArchiveReader r;
    CHECK(r.open(fx.path) == ArchiveStatus::Ok);
    HistoryQuery q;
    q.apid = 0x110;
    q.fromOnboard = 10.0;
    q.toOnboard = 20.0;
    q.points = 4000;
    const HistoryResult res = queryHistory(r, q);
    CHECK(res.status == HistoryStatus::Ok);
    CHECK(res.matched == 501);  // onboard 10.00 .. 20.00 at 50 Hz, both ends inclusive
    CHECK(res.returned == 501);
    const Decoded d = decodeFrames(res.frames, 7);
    CHECK(d.ok && d.onboard.size() == 501);
    CHECK(d.onboard.front() >= 10.0 && d.onboard.back() <= 20.0);
    CHECK(d.seq.front() == 500 && d.seq.back() == 1000);
    // empty and inverted windows
    q.fromOnboard = 500.0;
    q.toOnboard = 600.0;
    CHECK(queryHistory(r, q).matched == 0);
    q.fromOnboard = 20.0;
    q.toOnboard = 10.0;
    CHECK(queryHistory(r, q).status == HistoryStatus::BadQuery);
    q.fromOnboard = 0.0;
    q.toOnboard = 10.0;
    q.apid = 0x2AA;
    CHECK(queryHistory(r, q).status == HistoryStatus::BadQuery);
    q.apid = 0x110;
    q.rank = {paramIndex("fsw_status.propellant")};  // another APID's parameter
    CHECK(queryHistory(r, q).status == HistoryStatus::BadQuery);
}

TEST_CASE(ground_history_rank_keeps_spike) {
    HistoryFixture fx;
    const int spike = 12345;
    fx.write(500, spike);  // 25000 packets
    ArchiveReader r;
    CHECK(r.open(fx.path) == ArchiveStatus::Ok);
    HistoryQuery q;
    q.apid = 0x110;
    q.points = 300;
    q.rank = {fx.sigmaEast};
    const HistoryResult res = queryHistory(r, q);
    CHECK(res.status == HistoryStatus::Ok && res.decimated && res.returned <= 300);
    const Decoded d = decodeFrames(res.frames, 7);
    CHECK(d.ok);
    const std::uint16_t want = static_cast<std::uint16_t>(spike & 0x3FFF);
    CHECK(std::find(d.seq.begin(), d.seq.end(), want) != d.seq.end());
    CHECK(d.seq.back() == static_cast<std::uint16_t>(24999 & 0x3FFF));
}

TEST_CASE(ground_history_dictionary_mismatch_refuses_rank) {
    HistoryFixture fx;
    {
        ArchiveWriter w;
        ArchiveHeader h = testHeader();
        h.dictionaryHash = kDictionaryHash ^ 1U;
        CHECK(w.open(fx.path, h));
        const SyntheticPacket p = makePacket(0x110, 0, 1.0);
        CHECK(w.append(1.0, p.bytes.data(), p.length));
        w.close();
    }
    ArchiveReader r;
    CHECK(r.open(fx.path) == ArchiveStatus::Ok);
    HistoryQuery q;
    q.apid = 0x110;
    q.rank = {fx.sigmaEast};
    CHECK(queryHistory(r, q).status == HistoryStatus::DictionaryMismatch);
    q.rank.clear();
    const HistoryResult res = queryHistory(r, q);  // raw stride still works
    CHECK(res.status == HistoryStatus::Ok && res.returned == 1);
}

TEST_CASE(ground_history_scan_cap) {
    TempDir dir;
    const fs::path path = dir.path / "big.tlmarc";
    {
        ArchiveWriter w;
        CHECK(w.open(path, testHeader()));
        const SyntheticPacket p = makePacket(0x100, 0, 0.0);
        for (std::uint64_t i = 0; i < kHistoryScanCap + 10; ++i) {
            CHECK(w.append(static_cast<double>(i) * 0.001, p.bytes.data(), p.length));
        }
        w.close();
    }
    ArchiveReader r;
    CHECK(r.open(path) == ArchiveStatus::Ok);
    CHECK(r.stats().records == kHistoryScanCap + 10);
    HistoryQuery q;
    q.apid = 0x100;
    const HistoryResult res = queryHistory(r, q);
    CHECK(res.status == HistoryStatus::TooLarge);
    CHECK(res.frames.empty());
    // a window that stays under the cap succeeds
    q.fromOnboard = 0.0;
    q.toOnboard = 0.0;
    q.latencyMargin = 1.0;  // ground-time window [-1, 1] holds about 1000 records
    CHECK(queryHistory(r, q).status == HistoryStatus::Ok);
}

}  // namespace
