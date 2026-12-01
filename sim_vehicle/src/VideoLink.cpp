#include "sim/vehicle/VideoLink.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace sim::vehicle {
namespace {

// Absorbs the rounding of step * dt against sums of latencies and outage times [s].
constexpr double kTimeTolerance = 1e-9;

}  // namespace

VideoLinkModel::VideoLinkModel(std::string name, double rateHz, int linkId, const VideoLinkSpec& spec,
                               const HopperDynamics& truth, const TowerModel* tower, SceneFrameSink* sink,
                               uint64_t seed)
    : Model(std::move(name), rateHz),
      linkId_(linkId),
      spec_(spec),
      truth_(truth),
      tower_(tower),
      sink_(sink),
      rng_(seed) {
    const double ratio = rateHz / kVideoFrameRateHz;
    if (!(ratio >= 1.0) || std::abs(ratio - std::round(ratio)) > 1e-9) {
        throw std::invalid_argument("VideoLinkModel: the model rate must be a multiple of the frame rate");
    }
    captureDivisor_ = static_cast<uint64_t>(std::llround(ratio));
    if (linkId < 0 || linkId >= kVideoLinkCount) {
        throw std::invalid_argument("VideoLinkModel: unknown link id");
    }
    if (!(spec.latency >= 0.0) || !(spec.jitter >= 0.0) || !(spec.lossProbability >= 0.0) ||
        !(spec.lossProbability <= 1.0) || spec.outageCount < 0 || spec.outageCount > kMaxVideoOutages) {
        throw std::invalid_argument("VideoLinkModel: bad link parameters");
    }
}

void VideoLinkModel::update(const StepContext& ctx) {
    if (updates_++ % captureDivisor_ == 0) {
        capture(ctx.t);
    }
    while (count_ > 0 && ring_[head_].deliveryTime <= ctx.t + kTimeTolerance) {
        SceneFrame& frame = ring_[head_].frame;
        frame.receiveTime = ctx.t;
        if (sink_ != nullptr) {
            sink_->deliverFrame(frame);
        }
        ++delivered_;
        head_ = (head_ + 1) % kInFlightCapacity;
        --count_;
    }
}

void VideoLinkModel::capture(double t) {
    const uint32_t seq = nextSeq_++;
    ++captured_;
    // Always two draws per captured frame, so an outage does not shift the later losses or jitter.
    const bool dropped = rng_.uniform() < spec_.lossProbability;
    const double jitter = (2.0 * rng_.uniform() - 1.0) * spec_.jitter;
    if (dropped || inOutage(t)) {
        ++lost_;
        return;
    }
    if (count_ >= kInFlightCapacity) {
        ++lost_;
        ++overflowed_;
        return;
    }
    InFlight& slot = ring_[(head_ + count_) % kInFlightCapacity];
    fill(slot.frame, t);
    slot.frame.frameSeq = seq;
    // Never earlier than the previous frame: the link keeps order.
    slot.deliveryTime = std::max(lastDelivery_, t + spec_.latency + jitter);
    lastDelivery_ = slot.deliveryTime;
    ++count_;
}

bool VideoLinkModel::inOutage(double t) const {
    for (int i = 0; i < spec_.outageCount; ++i) {
        const VideoOutage& o = spec_.outages[static_cast<std::size_t>(i)];
        if (t >= o.start - kTimeTolerance && t < o.start + o.duration - kTimeTolerance) {
            return true;
        }
    }
    return false;
}

void VideoLinkModel::fill(SceneFrame& frame, double t) const {
    frame = SceneFrame{};
    frame.linkId = static_cast<uint8_t>(linkId_);
    frame.captureTime = t;
    frame.cameraOkMask = kCameraAllOkMask;
    const HopperState& x = truth_.state();
    // The stream's reference point is the vehicle base, not the CG.
    const Eigen::Vector3d base = truth_.basePosition();
    for (int i = 0; i < 3; ++i) {
        frame.position[i] = base[i];
    }
    frame.attitude[0] = x.attitude.w();
    frame.attitude[1] = x.attitude.x();
    frame.attitude[2] = x.attitude.y();
    frame.attitude[3] = x.attitude.z();
    for (int i = 0; i < kEngineCount; ++i) {
        frame.engineThrottle[i] = x.throttle[i];
        if (truth_.engineRunning(i)) {
            frame.engineRunMask = static_cast<uint8_t>(frame.engineRunMask | (1u << i));
        }
    }
    for (int i = 0; i < kSeaLevelEngineCount; ++i) {
        frame.gimbalPitch[i] = x.gimbal(0, i);
        frame.gimbalYaw[i] = x.gimbal(1, i);
    }
    for (int i = 0; i < aero::kFlapCount; ++i) {
        frame.flapAngle[i] = x.flapAngle[i];
    }
    if (truth_.touchdown().occurred) {
        frame.flags |= kSceneTouchdown;
    }
    if (tower_ != nullptr) {
        frame.armAngle[0] = tower_->armAngle(0);
        frame.armAngle[1] = tower_->armAngle(1);
        if (tower_->result() == CatchResult::Caught) {
            frame.flags |= kSceneCaught;
        } else if (tower_->result() != CatchResult::None) {
            frame.flags |= kSceneCrashed;
        }
    }
}

}  // namespace sim::vehicle
