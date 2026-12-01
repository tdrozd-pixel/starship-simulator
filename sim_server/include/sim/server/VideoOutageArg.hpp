#pragma once

#include <optional>
#include <string>

#include "sim/vehicle/CameraParams.hpp"

namespace sim::server {

struct VideoOutageArg {
    int linkId = 0;
    vehicle::VideoOutage outage;
};

// Parses the value of --video-outage: "<vehicle|ground>:<startSeconds>:<durationSeconds>", with a
// finite start >= 0 and a finite duration > 0 (sim time). Empty on anything else.
std::optional<VideoOutageArg> parseVideoOutage(const std::string& text);

}  // namespace sim::server
