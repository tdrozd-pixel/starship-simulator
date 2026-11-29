#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "sim/server/ground/LimitChecker.hpp"

namespace sim::server::ground {

// Simplified ISA-18.2 lifecycle (docs/ground_segment_plan.md section 6). Pending (persistence not yet
// met) lives in LimitChecker and is never visible here.
enum class AlarmState : std::uint8_t { Normal, ActiveUnacked, ActiveAcked, ReturnedUnacked };
enum class AlarmEventKind : std::uint8_t { Raised, Escalated, Deescalated, Acknowledged, Returned, Cleared, Inhibited };

inline constexpr std::size_t kMaxAlarmKeys = 120;      // distinct alarm keys held at once
inline constexpr std::size_t kAlarmEventRing = 2000;   // events kept
inline constexpr std::uint16_t kNoParam = 0xFFFFU;     // Alarm::param of a link alarm

// Fixed-size key text so the alarm path never allocates. Keys longer than 55 characters are truncated.
struct AlarmKey {
    std::array<char, 56> text{};
    void set(std::string_view s) noexcept;
    std::string_view view() const noexcept { return std::string_view(text.data()); }
    bool operator==(std::string_view s) const noexcept { return view() == s; }
};

// Snapshot of one alarm (the plan's Alarm, with a std::string key; snapshots allocate).
struct Alarm {
    std::uint32_t id = 0;
    std::string key;
    Level level = Level::Nominal;
    AlarmState state = AlarmState::Normal;
    double value = 0.0;
    double raisedAt = 0.0;  // [s] ground time of the latest activation (same id kept on re-trigger)
    double ackedAt = 0.0;   // [s] 0 until acknowledged
    double rtnAt = 0.0;     // [s] time of return to normal, 0 while active
    std::uint16_t param = kNoParam;
};

struct AlarmEvent {
    std::uint64_t seq = 0;  // 1, 2, 3 ... never reused within a run
    AlarmEventKind kind = AlarmEventKind::Raised;
    double t = 0.0;         // [s] ground time
    std::uint32_t id = 0;
    AlarmKey key;
    Level level = Level::Nominal;
    AlarmState state = AlarmState::Normal;  // state after the event
    double value = 0.0;
    std::uint16_t param = kNoParam;
};

// One alarm per key (a key is a concrete parameter path, or link.<apid>, link.all, link.loss), a
// bounded table (kMaxAlarmKeys) and a bounded event ring (kAlarmEventRing). Single-threaded; the
// owner serialises access. A raised alarm keeps its id until it is Normal again.
class AlarmManager {
public:
    AlarmManager();

    // Feed a LimitChecker event. The key is kParams[param].path.
    void onLimit(const LimitEvent& ev, double t);
    // Feed a link condition. Level::Nominal returns the alarm to normal.
    void onLink(std::string_view key, Level level, double t);

    // Acknowledge by id. ActiveUnacked -> ActiveAcked, ReturnedUnacked -> Normal. False when the id is
    // unknown, Normal or already acknowledged.
    bool acknowledge(std::uint32_t id, double t);
    std::size_t acknowledgeAll(double t);  // returns how many alarms changed

    // Non-normal alarms ordered by id.
    std::vector<Alarm> snapshot() const;

    std::uint64_t eventCount() const noexcept { return nextSeq_ - 1; }  // total events ever, = last seq
    // Copies up to `limit` retained events with seq > since, oldest first.
    void eventsSince(std::uint64_t since, std::size_t limit, std::vector<AlarmEvent>& out) const;
    std::size_t activeCount() const noexcept;    // alarms not Normal
    std::size_t unackedCount() const noexcept;   // ActiveUnacked or ReturnedUnacked
    std::uint64_t droppedKeys() const noexcept { return droppedKeys_; }  // raises lost to a full table

    void reset();  // new run: clear alarms, events and ids

private:
    struct Entry {
        bool used = false;
        std::uint32_t id = 0;
        AlarmKey key;
        Level level = Level::Nominal;
        AlarmState state = AlarmState::Normal;
        double value = 0.0;
        double raisedAt = 0.0;
        double ackedAt = 0.0;
        double rtnAt = 0.0;
        std::uint16_t param = kNoParam;
    };

    void apply(std::string_view key, Level to, double value, std::uint16_t param, bool inhibited, double t);
    Entry* find(std::string_view key) noexcept;
    Entry* allocate(std::string_view key) noexcept;
    void emit(AlarmEventKind kind, const Entry& e, double t) noexcept;

    std::array<Entry, kMaxAlarmKeys> entries_{};
    std::vector<AlarmEvent> ring_;   // reserved to kAlarmEventRing at construction, never grows beyond
    std::size_t ringHead_ = 0;       // next write slot once full
    std::uint64_t nextSeq_ = 1;
    std::uint32_t nextId_ = 1;
    std::uint64_t droppedKeys_ = 0;
};

}  // namespace sim::server::ground
