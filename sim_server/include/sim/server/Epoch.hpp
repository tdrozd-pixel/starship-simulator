#pragma once

#include <optional>
#include <string>
#include <string_view>

namespace sim::server {

// Launch epoch: the UTC instant of sim time zero. Metadata only until the Earth rotates in the sim
// (build order item 2); nothing in the flight or the physics reads it.
//
// PLACEHOLDER default: 2026-11-26T12:30:00Z, about the start of civil twilight (sun 6 degrees below the
// horizon) at Starbase Pad 2 (about 25.997 N, 97.156 W) on that date. Rough derivation: local solar noon about
// 18:16 UTC, day length about 10 h 40 min, sunrise about 12:56 UTC, civil dawn about 12:30 UTC.
// TODO(phase 10, item 6): re-derive with the ephemeris module when the renderer lands.
inline constexpr const char* kDefaultEpochUtc = "2026-11-26T12:30:00Z";

struct Epoch {
    std::string utc;      // normalized "YYYY-MM-DDThh:mm:ss[.f...]Z"
    double jd = 0.0;      // [days] UTC Julian Date (days since noon 4713 BC); leap seconds ignored
};

// Strict parse of "YYYY-MM-DDThh:mm:ss[.f]Z" (1 to 9 fractional digits, uppercase T and Z, years 1972..2100,
// calendar-valid dates, seconds 0..59). Pure arithmetic: no time zone or locale functions. Returns nullopt
// on any deviation. UTC is treated as a uniform time scale (leap seconds ignored).
std::optional<Epoch> parseEpoch(std::string_view text);

// Same, but throws std::invalid_argument with a descriptive message.
Epoch parseEpochOrThrow(std::string_view text);

}  // namespace sim::server
