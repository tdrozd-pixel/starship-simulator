#include "sim/server/Epoch.hpp"

#include <cstdint>
#include <stdexcept>

namespace sim::server {
namespace {

constexpr int kMinYear = 1972;
constexpr int kMaxYear = 2100;

bool isLeap(int y) { return (y % 4 == 0 && y % 100 != 0) || y % 400 == 0; }

int daysInMonth(int y, int m) {
    constexpr int kDays[12] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
    return (m == 2 && isLeap(y)) ? 29 : kDays[m - 1];
}

// Days since 1970-01-01 of a proleptic Gregorian date (Howard Hinnant's days_from_civil).
std::int64_t daysFromCivil(int y, int m, int d) {
    y -= m <= 2 ? 1 : 0;
    const std::int64_t era = (y >= 0 ? y : y - 399) / 400;
    const std::int64_t yoe = y - era * 400;                                   // [0, 399]
    const std::int64_t doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;  // [0, 365]
    const std::int64_t doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;           // [0, 146096]
    return era * 146097 + doe - 719468;
}

// Reads exactly `n` ASCII digits at text[pos]; advances pos. Returns -1 on a non digit.
int digits(std::string_view text, std::size_t& pos, std::size_t n) {
    if (pos + n > text.size()) {
        return -1;
    }
    int v = 0;
    for (std::size_t k = 0; k < n; ++k) {
        const char c = text[pos + k];
        if (c < '0' || c > '9') {
            return -1;
        }
        v = v * 10 + (c - '0');
    }
    pos += n;
    return v;
}

bool expect(std::string_view text, std::size_t& pos, char c) {
    if (pos < text.size() && text[pos] == c) {
        ++pos;
        return true;
    }
    return false;
}

}  // namespace

std::optional<Epoch> parseEpoch(std::string_view text) {
    std::size_t pos = 0;
    const int year = digits(text, pos, 4);
    if (year < 0 || !expect(text, pos, '-')) return std::nullopt;
    const int month = digits(text, pos, 2);
    if (month < 0 || !expect(text, pos, '-')) return std::nullopt;
    const int day = digits(text, pos, 2);
    if (day < 0 || !expect(text, pos, 'T')) return std::nullopt;
    const int hour = digits(text, pos, 2);
    if (hour < 0 || !expect(text, pos, ':')) return std::nullopt;
    const int minute = digits(text, pos, 2);
    if (minute < 0 || !expect(text, pos, ':')) return std::nullopt;
    const int second = digits(text, pos, 2);
    if (second < 0) return std::nullopt;

    double fraction = 0.0;  // [s]
    if (expect(text, pos, '.')) {
        const std::size_t start = pos;
        double scale = 0.1;
        while (pos < text.size() && text[pos] >= '0' && text[pos] <= '9') {
            fraction += (text[pos] - '0') * scale;
            scale *= 0.1;
            ++pos;
        }
        if (pos == start || pos - start > 9) return std::nullopt;
    }
    if (!expect(text, pos, 'Z') || pos != text.size()) return std::nullopt;

    if (year < kMinYear || year > kMaxYear || month < 1 || month > 12 || day < 1 || day > daysInMonth(year, month) ||
        hour > 23 || minute > 59 || second > 59) {
        return std::nullopt;
    }

    const double days = static_cast<double>(daysFromCivil(year, month, day));  // [d] since 1970-01-01
    const double secondsOfDay = hour * 3600.0 + minute * 60.0 + second + fraction;  // [s]
    Epoch e;
    e.utc = std::string(text);
    e.jd = 2440587.5 + days + secondsOfDay / 86400.0;  // [d] JD of 1970-01-01T00:00:00Z is 2440587.5
    return e;
}

Epoch parseEpochOrThrow(std::string_view text) {
    if (auto e = parseEpoch(text)) {
        return *e;
    }
    throw std::invalid_argument("--epoch must be ISO 8601 UTC like 2026-11-26T12:30:00Z (years 1972..2100), got \"" +
                                std::string(text) + "\"");
}

}  // namespace sim::server
