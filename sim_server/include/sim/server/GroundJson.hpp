#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "sim/server/ground/AlarmManager.hpp"
#include "sim/server/ground/LinkMonitor.hpp"

// JSON encoding of the ground service messages (docs/protocol/ground_service.md). Pure functions, no
// clocks, no sockets. Numbers are finite (a non-finite value becomes null where null is allowed).
namespace sim::server::ground {

inline constexpr int kGroundProtocolVersion = 1;

// An alarm as it is shown on the wire. ackedAt and rtnAt of 0 mean "not yet" and are sent as null.
struct AlarmView {
    std::uint32_t id = 0;
    std::string key;
    Level level = Level::Nominal;
    AlarmState state = AlarmState::Normal;
    double value = 0.0;
    std::uint16_t param = kNoParam;
    double raisedAt = 0.0;
    double ackedAt = 0.0;
    double rtnAt = 0.0;
};

const char* alarmKindName(AlarmEventKind kind) noexcept;
const char* alarmStateName(AlarmState state) noexcept;
const char* severityName(Level level) noexcept;

// Human text of an alarm key: limit alarms from the parameter path, link alarms from the APID.
std::string alarmTitle(std::string_view key, std::uint16_t param);
// Human text of the limit that was violated, for example "> 1.0 s".
std::string alarmLimitText(const AlarmView& alarm);

std::string jsonEscape(std::string_view in);
std::string jsonNumber(double v);  // finite numbers only; non-finite gives "null"

void appendAlarmObject(std::string& out, const AlarmView& alarm);
std::string alarmMessage(std::uint64_t eventSeq, AlarmEventKind kind, double t, const AlarmView& alarm);
// Body of a link message: the object `{...}` without `type` (state.link) or with it (withType).
std::string linkJson(bool withType, std::uint32_t runId, bool haveMet, double met, double groundTime,
                     double lossPercent, const LinkMonitor& link, double now);
std::string stateMessage(std::uint32_t runId, bool haveMet, double met, double groundTime,
                         const std::vector<Alarm>& alarms, const std::string& linkObject,
                         std::uint64_t lastEventSeq);
std::string ackRejectedMessage(bool haveId, std::uint32_t alarmId, const char* reason);
std::string errorBody(const char* code, const std::string& message);

// Extra fields of the telemetry hello: `,"ground":1,"dictionaryVersion":..,"dictionaryHash":..,"stale":{..}`.
std::string helloGroundFields();

// A client to server ground message.
struct ClientMessage {
    enum class Type : std::uint8_t { Unknown, Ack, AckAll };
    Type type = Type::Unknown;
    bool malformed = false;  // Ack without a usable alarmId
    std::uint32_t alarmId = 0;
};
ClientMessage parseGroundClientMessage(std::string_view text);

// Percent-decoded query parameter values in order of appearance; `name` is matched exactly.
std::vector<std::string> queryValues(std::string_view query, std::string_view name);

}  // namespace sim::server::ground
