#include "sim/server/GroundJson.hpp"

#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>

#include "sim/server/ground/PacketDecoder.hpp"

namespace sim::server::ground {
namespace {

void appendNumberOrNull(std::string& out, double v, bool present = true) {
    if (!present) {
        out += "null";
    } else {
        out += jsonNumber(v);
    }
}

std::string wordsOf(std::string_view s) {
    // camelCase and [n] to lower-case words separated by spaces, first letter capital.
    std::string out;
    for (std::size_t i = 0; i < s.size(); ++i) {
        const char c = s[i];
        if (c == '.' || c == '_' || c == '[' || c == ']') {
            if (!out.empty() && out.back() != ' ') {
                out += ' ';
            }
        } else if (std::isupper(static_cast<unsigned char>(c)) != 0) {
            if (!out.empty() && out.back() != ' ') {
                out += ' ';
            }
            out += static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        } else {
            out += c;
        }
    }
    while (!out.empty() && out.back() == ' ') {
        out.pop_back();
    }
    // Acronyms.
    std::string result;
    std::size_t pos = 0;
    while (pos <= out.size()) {
        const std::size_t end = out.find(' ', pos);
        std::string word = out.substr(pos, end == std::string::npos ? std::string::npos : end - pos);
        if (word == "gnss" || word == "rtk") {
            for (char& ch : word) {
                ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
            }
        }
        if (!result.empty()) {
            result += ' ';
        }
        result += word;
        if (end == std::string::npos) {
            break;
        }
        pos = end + 1;
    }
    if (!result.empty() && std::islower(static_cast<unsigned char>(result[0])) != 0) {
        result[0] = static_cast<char>(std::toupper(static_cast<unsigned char>(result[0])));
    }
    return result;
}

bool bounded(double v) { return !std::isnan(v); }

std::string numberText(double v) {
    char buf[32];
    std::snprintf(buf, sizeof buf, "%g", v);
    return buf;
}

std::string withUnit(double v, const char* unit) {
    std::string s = numberText(v);
    if (unit != nullptr && unit[0] != '\0') {
        s += ' ';
        s += unit;
    }
    return s;
}


// The APID of the packet a limit parameter lives in, the APID of a link.<apid> alarm, else 0.
unsigned alarmApid(const AlarmView& a) {
    if (a.param < kParamCount) {
        return kParams[a.param].apid;
    }
    if (a.key.compare(0, 5, "link.") == 0) {
        const auto apid = static_cast<std::uint16_t>(std::strtoul(a.key.c_str() + 5, nullptr, 10));  // 0 for all, loss
        return findPacket(apid) != nullptr ? apid : 0U;
    }
    return 0U;
}

}  // namespace

const char* alarmKindName(AlarmEventKind kind) noexcept {
    switch (kind) {
        case AlarmEventKind::Raised: return "raised";
        case AlarmEventKind::Escalated: return "escalated";
        case AlarmEventKind::Deescalated: return "deescalated";
        case AlarmEventKind::Acknowledged: return "acknowledged";
        case AlarmEventKind::Returned: return "returned";
        case AlarmEventKind::Cleared: return "cleared";
        case AlarmEventKind::Inhibited: return "inhibited";
    }
    return "raised";
}

const char* alarmStateName(AlarmState state) noexcept {
    switch (state) {
        case AlarmState::Normal: return "normal";
        case AlarmState::ActiveUnacked: return "active_unack";
        case AlarmState::ActiveAcked: return "active_ack";
        case AlarmState::ReturnedUnacked: return "rtn_unack";
    }
    return "normal";
}

const char* severityName(Level level) noexcept { return level == Level::Warning ? "warning" : "caution"; }

std::string jsonEscape(std::string_view in) {
    std::string out;
    out.reserve(in.size());
    for (const char c : in) {
        if (c == '"' || c == '\\') {
            out += '\\';
            out += c;
        } else if (static_cast<unsigned char>(c) < 0x20) {
            out += ' ';
        } else {
            out += c;
        }
    }
    return out;
}

std::string jsonNumber(double v) {
    if (!std::isfinite(v)) {
        return "null";
    }
    char buf[40];
    const int n = std::snprintf(buf, sizeof buf, "%.10g", v);
    return n > 0 ? std::string(buf, static_cast<std::size_t>(n)) : std::string("null");
}

std::string alarmTitle(std::string_view key, std::uint16_t param) {
    if (param < kParamCount) {
        const std::string_view path = kParams[param].path;
        const std::size_t dot = path.find('.');
        return wordsOf(dot == std::string_view::npos ? path : path.substr(dot + 1));
    }
    if (key == "link.all") {
        return "All telemetry stale";
    }
    if (key == "link.loss") {
        return "Telemetry packet loss";
    }
    if (key.substr(0, 5) == "link.") {
        const auto apid = static_cast<std::uint16_t>(std::strtoul(std::string(key.substr(5)).c_str(), nullptr, 10));
        const PacketDef* def = findPacket(apid);
        if (def != nullptr) {
            std::string name = wordsOf(def->name);
            return name + " telemetry stale";
        }
    }
    if (key == "selftest.synthetic") {
        return "Self-test alarm";
    }
    return wordsOf(key);
}

std::string alarmLimitText(const AlarmView& a) {
    if (a.param >= kParamCount) {
        if (a.key == "link.all") {
            return "every received APID stale";
        }
        if (a.key == "link.loss") {
            return a.level == Level::Warning ? "> 10 %" : "> 2 %";
        }
        if (a.key.compare(0, 5, "link.") == 0) {
            const auto apid = static_cast<std::uint16_t>(std::strtoul(a.key.c_str() + 5, nullptr, 10));
            const PacketDef* def = findPacket(apid);
            if (def != nullptr) {
                return "> " + numberText(staleAfter(def->periodSec)) + " s";
            }
        }
        return "";
    }
    const ParamDef& p = kParams[a.param];
    if (p.limitIndex < 0) {
        return "";
    }
    const LimitDef& lim = kLimits[static_cast<std::size_t>(p.limitIndex)];
    const std::uint32_t states = a.level == Level::Warning && lim.redStates != 0U ? lim.redStates : lim.yellowStates;
    if (states != 0U) {
        std::string s;
        int count = 0;
        for (unsigned v = 0; v < 32U; ++v) {
            if (((states >> v) & 1U) != 0U) {
                s += count == 0 ? "" : ", ";
                s += (p.type == ParamType::Bool || p.type == ParamType::Bit) ? (v == 0 ? "false" : "true")
                                                                            : std::to_string(v);
                ++count;
            }
        }
        return (count > 1 ? "state in {" : "state = ") + s + (count > 1 ? "}" : "");
    }
    double lo = lim.yellowLo;
    double hi = lim.yellowHi;
    if (a.level == Level::Warning && (bounded(lim.redLo) || bounded(lim.redHi))) {
        lo = lim.redLo;
        hi = lim.redHi;
    }
    const bool useLo = bounded(lo) && (!bounded(hi) || std::fabs(a.value - lo) <= std::fabs(a.value - hi));
    if (useLo) {
        return "< " + withUnit(lo, p.unit);
    }
    if (bounded(hi)) {
        return "> " + withUnit(hi, p.unit);
    }
    return "";
}

void appendAlarmObject(std::string& out, const AlarmView& a) {
    out += "{\"id\":" + std::to_string(a.id);
    out += ",\"key\":\"" + jsonEscape(a.key) + "\"";
    out += ",\"title\":\"" + jsonEscape(alarmTitle(a.key, a.param)) + "\"";
    out += ",\"severity\":\"";
    out += severityName(a.level);
    out += "\",\"state\":\"";
    out += alarmStateName(a.state);
    out += "\",\"value\":";
    if (a.param >= kParamCount) {
        out += "null";
    } else {
        const ParamType t = kParams[a.param].type;
        if (t == ParamType::Bool || t == ParamType::Bit) {
            out += a.value != 0.0 ? "true" : "false";
        } else {
            out += jsonNumber(a.value);
        }
    }
    out += ",\"unit\":\"";
    out += a.param < kParamCount ? jsonEscape(kParams[a.param].unit) : std::string();
    out += "\",\"limit\":\"" + jsonEscape(alarmLimitText(a)) + "\"";
    out += ",\"raisedAt\":" + jsonNumber(a.raisedAt);
    out += ",\"ackedAt\":";
    appendNumberOrNull(out, a.ackedAt, a.ackedAt > 0.0);
    out += ",\"rtnAt\":";
    appendNumberOrNull(out, a.rtnAt, a.rtnAt > 0.0);
    out += ",\"apid\":" + std::to_string(alarmApid(a));
    out += "}";
}

std::string alarmMessage(std::uint64_t eventSeq, AlarmEventKind kind, double t, const AlarmView& alarm) {
    std::string out = "{\"type\":\"alarm\",\"eventSeq\":" + std::to_string(eventSeq);
    out += ",\"kind\":\"";
    out += alarmKindName(kind);
    out += "\",\"t\":" + jsonNumber(t) + ",\"alarm\":";
    appendAlarmObject(out, alarm);
    out += "}";
    return out;
}

std::string linkJson(bool withType, std::uint32_t runId, bool haveMet, double met, double groundTime,
                     double lossPercent, const LinkMonitor& link, double now) {
    std::string out = withType ? "{\"type\":\"link\",\"runId\":" : "{\"runId\":";
    out += std::to_string(runId);
    out += ",\"met\":";
    appendNumberOrNull(out, met, haveMet);
    out += ",\"groundTime\":" + jsonNumber(groundTime);
    out += ",\"lossPercent\":" + jsonNumber(lossPercent);
    out += ",\"apids\":{";
    bool first = true;
    for (const ApidLink& l : link.apids()) {
        if (!first) {
            out += ',';
        }
        first = false;
        const LinkState st = link.state(l, now);
        out += "\"" + std::to_string(l.apid) + "\":{\"state\":\"";
        out += st == LinkState::None ? "none" : (st == LinkState::Ok ? "ok" : "stale");
        out += "\",\"received\":" + std::to_string(l.received);
        out += ",\"lost\":" + std::to_string(l.lost);
        out += ",\"lastSeq\":";
        if (l.lastSeq >= 0) {
            out += std::to_string(l.lastSeq);
        } else {
            out += "null";
        }
        const bool any = st != LinkState::None;
        out += ",\"ageSec\":";
        appendNumberOrNull(out, now - l.lastGroundTime, any);
        out += ",\"onboardTime\":";
        appendNumberOrNull(out, l.lastOnboardTime, any);
        out += ",\"latencyMs\":";
        appendNumberOrNull(out, l.latency * 1000.0, any);
        out += "}";
    }
    out += "}}";
    return out;
}

std::string stateMessage(std::uint32_t runId, bool haveMet, double met, double groundTime,
                         const std::vector<Alarm>& alarms, const std::string& linkObject,
                         std::uint64_t lastEventSeq) {
    std::string out = "{\"type\":\"state\",\"runId\":" + std::to_string(runId) + ",\"met\":";
    appendNumberOrNull(out, met, haveMet);
    out += ",\"groundTime\":" + jsonNumber(groundTime) + ",\"alarms\":[";
    bool first = true;
    for (const Alarm& a : alarms) {
        AlarmView v;
        v.id = a.id;
        v.key = a.key;
        v.level = a.level;
        v.state = a.state;
        v.value = a.value;
        v.param = a.param;
        v.raisedAt = a.raisedAt;
        v.ackedAt = a.ackedAt;
        v.rtnAt = a.rtnAt;
        if (!first) {
            out += ',';
        }
        first = false;
        appendAlarmObject(out, v);
    }
    out += "],\"link\":" + linkObject + ",\"lastEventSeq\":" + std::to_string(lastEventSeq) + "}";
    return out;
}

std::string ackRejectedMessage(bool haveId, std::uint32_t alarmId, const char* reason) {
    return std::string("{\"type\":\"ack_rejected\",\"alarmId\":") + (haveId ? std::to_string(alarmId) : "null") +
           ",\"reason\":\"" + reason + "\"}";
}

std::string errorBody(const char* code, const std::string& message) {
    return std::string("{\"error\":\"") + code + "\",\"message\":\"" + jsonEscape(message) + "\"}";
}

std::string helloGroundFields() {
    std::string out = ",\"ground\":" + std::to_string(kGroundProtocolVersion);
    out += ",\"dictionaryVersion\":" + std::to_string(kDictionaryVersion);
    out += ",\"dictionaryHash\":" + std::to_string(kDictionaryHash);
    out += ",\"stale\":{";
    for (std::size_t i = 0; i < kPacketCount; ++i) {
        if (i > 0) {
            out += ',';
        }
        out += "\"" + std::to_string(kPackets[i].apid) + "\":" + jsonNumber(staleAfter(kPackets[i].periodSec));
    }
    out += "}";
    return out;
}

namespace {

void skipSpace(std::string_view t, std::size_t& i) {
    while (i < t.size() && std::isspace(static_cast<unsigned char>(t[i])) != 0) {
        ++i;
    }
}

bool skipString(std::string_view t, std::size_t& i) {
    ++i;
    while (i < t.size()) {
        if (t[i] == '\\') {
            i += 2;
        } else if (t[i] == '"') {
            ++i;
            return true;
        } else {
            ++i;
        }
    }
    return false;
}

// Skips one value; iterative so deep nesting cannot overflow the stack.
bool skipValue(std::string_view t, std::size_t& i) {
    if (i >= t.size()) {
        return false;
    }
    if (t[i] == '"') {
        return skipString(t, i);
    }
    if (t[i] == '{' || t[i] == '[') {
        std::size_t depth = 0;
        while (i < t.size()) {
            const char c = t[i];
            if (c == '"') {
                if (!skipString(t, i)) {
                    return false;
                }
                continue;
            }
            if (c == '{' || c == '[') {
                ++depth;
            } else if (c == '}' || c == ']') {
                if (--depth == 0) {
                    ++i;
                    return true;
                }
            }
            ++i;
        }
        return false;
    }
    while (i < t.size() && t[i] != ',' && t[i] != '}' && t[i] != ']') {
        ++i;
    }
    return true;
}

}  // namespace

ClientMessage parseGroundClientMessage(std::string_view text) {
    ClientMessage msg;
    std::size_t i = 0;
    skipSpace(text, i);
    if (i >= text.size() || text[i] != '{') {
        return msg;
    }
    ++i;
    bool haveType = false;
    std::string type;
    bool haveId = false;
    bool idOk = false;
    std::uint32_t id = 0;
    while (true) {
        skipSpace(text, i);
        if (i >= text.size() || text[i] != '"') {
            break;  // end of object or malformed
        }
        const std::size_t keyStart = i + 1;
        if (!skipString(text, i)) {
            return ClientMessage{};
        }
        const std::string_view key = text.substr(keyStart, i - 1 - keyStart);
        skipSpace(text, i);
        if (i >= text.size() || text[i] != ':') {
            return ClientMessage{};
        }
        ++i;
        skipSpace(text, i);
        const std::size_t valueStart = i;
        if (!skipValue(text, i)) {
            return ClientMessage{};
        }
        std::string_view value = text.substr(valueStart, i - valueStart);
        if (key == "type") {
            if (value.size() >= 2 && value.front() == '"' && value.back() == '"') {
                type = std::string(value.substr(1, value.size() - 2));
                haveType = true;
            }
        } else if (key == "alarmId") {
            haveId = true;
            while (!value.empty() && std::isspace(static_cast<unsigned char>(value.back())) != 0) {
                value.remove_suffix(1);
            }
            bool digits = !value.empty() && value.size() <= 10;
            std::uint64_t v = 0;
            for (const char c : value) {
                if (c < '0' || c > '9') {
                    digits = false;
                    break;
                }
                v = v * 10U + static_cast<std::uint64_t>(c - '0');
            }
            if (digits && v <= 0xFFFFFFFFULL) {
                idOk = true;
                id = static_cast<std::uint32_t>(v);
            }
        }
        skipSpace(text, i);
        if (i < text.size() && text[i] == ',') {
            ++i;
            continue;
        }
        break;
    }
    if (!haveType) {
        return msg;
    }
    if (type == "ack") {
        msg.type = ClientMessage::Type::Ack;
        msg.malformed = !(haveId && idOk);
        msg.alarmId = idOk ? id : 0U;
    } else if (type == "ack_all") {
        msg.type = ClientMessage::Type::AckAll;
    }
    return msg;
}

std::vector<std::string> queryValues(std::string_view query, std::string_view name) {
    std::vector<std::string> out;
    std::size_t pos = 0;
    while (pos <= query.size()) {
        const std::size_t amp = query.find('&', pos);
        const std::string_view pair = query.substr(pos, amp == std::string_view::npos ? std::string_view::npos : amp - pos);
        const std::size_t eq = pair.find('=');
        const std::string_view k = pair.substr(0, eq);
        auto decode = [](std::string_view s) {
            std::string r;
            for (std::size_t i = 0; i < s.size(); ++i) {
                if (s[i] == '+') {
                    r += ' ';
                } else if (s[i] == '%' && i + 2 < s.size() && std::isxdigit(static_cast<unsigned char>(s[i + 1])) != 0 &&
                           std::isxdigit(static_cast<unsigned char>(s[i + 2])) != 0) {
                    r += static_cast<char>(std::strtol(std::string(s.substr(i + 1, 2)).c_str(), nullptr, 16));
                    i += 2;
                } else {
                    r += s[i];
                }
            }
            return r;
        };
        if (decode(k) == name && eq != std::string_view::npos) {
            out.push_back(decode(pair.substr(eq + 1)));
        }
        if (amp == std::string_view::npos) {
            break;
        }
        pos = amp + 1;
    }
    return out;
}

}  // namespace sim::server::ground
