#include "sim/server/ground/LimitChecker.hpp"

#include <algorithm>
#include <cmath>

namespace sim::server::ground {
namespace {

bool bounded(double v) noexcept { return !std::isnan(v); }

bool modeEnabled(std::uint32_t mask, int mode) noexcept {
    if (mode < 0 || mode > 31) {
        return mask == kAllModes;
    }
    return ((mask >> static_cast<unsigned>(mode)) & 1U) != 0U;
}

// True when `value` is outside [lo, hi] (a bound that is NaN does not exist). `shrink` moves both
// existing bounds inward.
bool outside(double value, double lo, double hi, double shrink) noexcept {
    return (bounded(lo) && value < lo + shrink) || (bounded(hi) && value > hi - shrink);
}

bool stateHit(std::uint32_t states, double value) noexcept {
    if (states == 0U || value < 0.0 || value > 31.0) {
        return false;
    }
    const auto v = static_cast<unsigned>(value);
    return ((states >> v) & 1U) != 0U;
}

// Level of `value`. With `held` at or above a level, that level's ranges are shrunk by the
// hysteresis (a value must come well inside to leave the level).
Level levelOf(const LimitDef& lim, double value, int mode, Level held) noexcept {
    const double hyst = lim.hysteresis;
    const bool redOn = modeEnabled(lim.redModeMask, mode);
    const bool yellowOn = modeEnabled(lim.yellowModeMask, mode);
    if (redOn) {
        const double shrink = held == Level::Warning ? hyst : 0.0;
        if (outside(value, lim.redLo, lim.redHi, shrink) || stateHit(lim.redStates, value)) {
            return Level::Warning;
        }
    }
    if (yellowOn) {
        const double shrink = held >= Level::Caution ? hyst : 0.0;
        if (outside(value, lim.yellowLo, lim.yellowHi, shrink) || stateHit(lim.yellowStates, value)) {
            return Level::Caution;
        }
    }
    return Level::Nominal;
}

}  // namespace

void LimitChecker::reset() noexcept { slots_.fill(Slot{}); }

bool LimitChecker::evaluate(std::uint16_t param, double value, int mode, LimitEvent& out) noexcept {
    if (param >= kParamCount) {
        return false;
    }
    const std::int16_t limitIndex = kParams[param].limitIndex;
    if (limitIndex < 0) {
        return false;
    }
    const LimitDef& lim = kLimits[static_cast<std::size_t>(limitIndex)];
    Slot& s = slots_[param];

    bool ignored = std::isnan(value);
    for (const double sentinel : lim.ignore) {
        ignored = ignored || (bounded(sentinel) && value == sentinel);
    }
    if (ignored || !modeEnabled(lim.modeMask, mode)) {
        const Level from = s.level;
        s = Slot{};
        s.inhibited = true;
        if (from == Level::Nominal) {
            return false;
        }
        out = LimitEvent{param, from, Level::Nominal, value, true};
        return true;
    }
    s.inhibited = false;

    const std::uint16_t need = std::max<std::uint16_t>(lim.persistence, 1U);
    const Level raw = levelOf(lim, value, mode, Level::Nominal);
    s.cautionCount = raw >= Level::Caution ? static_cast<std::uint16_t>(std::min<int>(s.cautionCount + 1, 0xFFFF)) : 0U;
    s.warningCount = raw >= Level::Warning ? static_cast<std::uint16_t>(std::min<int>(s.warningCount + 1, 0xFFFF)) : 0U;

    Level next = s.level;
    if (s.level < Level::Warning && s.warningCount >= need) {
        next = Level::Warning;
    } else if (s.level < Level::Caution && s.cautionCount >= need) {
        next = Level::Caution;
    }
    if (next == s.level && s.level != Level::Nominal) {
        const Level held = levelOf(lim, value, mode, s.level);
        if (held < s.level) {
            s.clearCount = static_cast<std::uint16_t>(std::min<int>(s.clearCount + 1, 0xFFFF));
            if (s.clearCount >= need) {
                next = held;
            }
        } else {
            s.clearCount = 0;
        }
    }
    if (next == s.level) {
        return false;
    }
    out = LimitEvent{param, s.level, next, value, false};
    s.level = next;
    s.cautionCount = 0;
    s.warningCount = 0;
    s.clearCount = 0;
    return true;
}

std::size_t LimitChecker::evaluatePacket(const PacketView& view, int mode, LimitEvent* out,
                                         std::size_t cap) noexcept {
    const PacketDef* def = findPacket(view.apid);
    if (def == nullptr) {
        return 0;
    }
    std::size_t produced = 0;
    for (std::size_t i = 0; i < def->paramCount; ++i) {
        const auto index = static_cast<std::uint16_t>(def->firstParam + i);
        if (kParams[index].limitIndex < 0) {
            continue;
        }
        LimitEvent ev;
        if (evaluate(index, readParam(kParams[index], view), mode, ev) && produced < cap) {
            out[produced++] = ev;
        }
    }
    return produced;
}

}  // namespace sim::server::ground
