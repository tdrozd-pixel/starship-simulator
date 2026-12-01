#include "sim/server/VideoOutageArg.hpp"

#include <cctype>
#include <cmath>
#include <cstdlib>

namespace sim::server {
namespace {

// The whole string must be one finite number.
std::optional<double> parseSeconds(const std::string& text) {
    if (text.empty() || std::isspace(static_cast<unsigned char>(text.front())) != 0) {
        return std::nullopt;
    }
    char* end = nullptr;
    const double value = std::strtod(text.c_str(), &end);
    if (end != text.c_str() + text.size() || !std::isfinite(value)) {
        return std::nullopt;
    }
    return value;
}

}  // namespace

std::optional<VideoOutageArg> parseVideoOutage(const std::string& text) {
    const std::size_t first = text.find(':');
    if (first == std::string::npos) {
        return std::nullopt;
    }
    const std::size_t second = text.find(':', first + 1);
    if (second == std::string::npos) {
        return std::nullopt;
    }
    const std::string link = text.substr(0, first);
    const std::optional<double> start = parseSeconds(text.substr(first + 1, second - first - 1));
    const std::optional<double> duration = parseSeconds(text.substr(second + 1));
    if (!start || !duration || *start < 0.0 || !(*duration > 0.0)) {
        return std::nullopt;
    }
    const vehicle::VideoLinkSpecs links = vehicle::defaultVideoLinks();
    for (int i = 0; i < vehicle::kVideoLinkCount; ++i) {
        if (link == links[static_cast<std::size_t>(i)].name) {
            return VideoOutageArg{i, {*start, *duration}};
        }
    }
    return std::nullopt;
}

}  // namespace sim::server
