#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "sim/server/ground/PacketDecoder.hpp"

namespace sim::server::ground {

// Severity of a limit violation. Caution is the dictionary "yellow", Warning the "red" (D6).
enum class Level : std::uint8_t { Nominal, Caution, Warning };

// A change of a parameter's confirmed level, or its inhibition.
struct LimitEvent {
    std::uint16_t param = 0;  // index into kParams
    Level from = Level::Nominal;
    Level to = Level::Nominal;
    double value = 0.0;
    bool inhibited = false;   // true: the alarm was dropped because the mode left the enabled set or
                              // the value is an ignored sentinel (to is then Nominal)
};

// Per-parameter limit monitoring with one state slot per concrete parameter element (the 19 shared
// LimitDefs apply to every array element, each with its own persistence counters).
//
// Rules, per sample of the parameter's packet:
//  - NaN, an `ignore` sentinel, or a mode outside the limit's mode set inhibits: any non-nominal level
//    is dropped (event with inhibited = true) and counters restart when the inhibition ends.
//  - The raw level is Warning when the red range or red state is violated and the mode is in
//    redModeMask, else Caution when the yellow range or state is violated and the mode is in
//    yellowModeMask, else Nominal.
//  - Escalation needs `persistence` consecutive samples at or beyond the target level.
//  - De-escalation or return needs `persistence` consecutive samples whose level, computed with the
//    violated ranges shrunk by `hysteresis`, is below the current level (the new level is that one).
//  - A state limit sets bit v of yellowStates/redStates for enum value v (booleans: bit 0 false, bit 1 true).
class LimitChecker {
public:
    LimitChecker() noexcept { reset(); }

    // `mode` is the flight software mode enum value (fsw_status.mode); a negative value or one above
    // 31 matches only limits enabled in every mode. Returns true when `out` was filled.
    bool evaluate(std::uint16_t param, double value, int mode, LimitEvent& out) noexcept;

    // Evaluates every limited parameter of a validated packet. Writes at most `cap` events to `out`
    // and returns how many were produced. Update `mode` from fsw_status before evaluating its packet.
    std::size_t evaluatePacket(const PacketView& view, int mode, LimitEvent* out, std::size_t cap) noexcept;

    Level level(std::uint16_t param) const noexcept { return param < kParamCount ? slots_[param].level : Level::Nominal; }
    bool inhibited(std::uint16_t param) const noexcept { return param < kParamCount && slots_[param].inhibited; }

    void reset() noexcept;

private:
    struct Slot {
        Level level = Level::Nominal;
        bool inhibited = false;
        std::uint16_t cautionCount = 0;  // consecutive samples with raw level >= Caution
        std::uint16_t warningCount = 0;  // consecutive samples with raw level >= Warning
        std::uint16_t clearCount = 0;    // consecutive samples below the current level (with hysteresis)
    };
    std::array<Slot, kParamCount> slots_{};
};

}  // namespace sim::server::ground
