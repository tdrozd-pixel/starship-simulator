#include "sim/server/ground/LinkMonitor.hpp"

#include <cmath>
#include <string>

namespace sim::server::ground {

LinkMonitor::LinkMonitor() {
    for (std::size_t i = 0; i < kPacketCount; ++i) {
        links_[i].apid = kPackets[i].apid;
        links_[i].period = kPackets[i].periodSec;
        const std::string key = "link." + std::to_string(kPackets[i].apid);
        keys_[i].set(key);
    }
    keys_[kPacketCount].set("link.all");
    keys_[kPacketCount + 1].set("link.loss");
    reported_.fill(Level::Nominal);
}

void LinkMonitor::reset() noexcept {
    for (ApidLink& l : links_) {
        const std::uint16_t apid = l.apid;
        const double period = l.period;
        l = ApidLink{};
        l.apid = apid;
        l.period = period;
    }
    buckets_.fill(Bucket{});
    reported_.fill(Level::Nominal);
    met_ = 0.0;
    lossLevel_ = Level::Nominal;
}

const ApidLink* LinkMonitor::find(std::uint16_t apid) const noexcept {
    for (const ApidLink& l : links_) {
        if (l.apid == apid) {
            return &l;
        }
    }
    return nullptr;
}

void LinkMonitor::onPacket(std::uint16_t apid, const SeqResult& seq, double onboardTime,
                           double groundTime) noexcept {
    if (!seq.accepted) {
        return;
    }
    for (ApidLink& l : links_) {
        if (l.apid != apid) {
            continue;
        }
        l.received += 1U;
        l.lost += seq.lost;
        l.lastGroundTime = groundTime;
        l.lastOnboardTime = onboardTime;
        l.latency = groundTime - onboardTime;
        if (onboardTime > met_) {
            met_ = onboardTime;
        }
        const auto sec = static_cast<std::int64_t>(std::floor(groundTime));
        Bucket& b = buckets_[static_cast<std::size_t>(((sec % kLossWindowSeconds) + kLossWindowSeconds) %
                                                      kLossWindowSeconds)];
        if (b.second != sec) {
            b = Bucket{};
            b.second = sec;
        }
        b.received += 1U;
        b.lost += seq.lost;
        return;
    }
}

LinkState LinkMonitor::state(const ApidLink& link, double now) const noexcept {
    if (link.received == 0U) {
        return LinkState::None;
    }
    return age(link, now) > staleAfter(link.period) ? LinkState::Stale : LinkState::Ok;
}

double LinkMonitor::lossPercent(double now) const noexcept {
    const auto cur = static_cast<std::int64_t>(std::floor(now));
    std::uint64_t rx = 0;
    std::uint64_t lost = 0;
    for (const Bucket& b : buckets_) {
        if (b.second >= 0 && b.second <= cur && b.second > cur - kLossWindowSeconds) {
            rx += b.received;
            lost += b.lost;
        }
    }
    const std::uint64_t total = rx + lost;
    if (total < kLossMinPackets) {
        return 0.0;
    }
    return 100.0 * static_cast<double>(lost) / static_cast<double>(total);
}

bool LinkMonitor::allStale(double now) const noexcept {
    bool any = false;
    for (const ApidLink& l : links_) {
        const LinkState s = state(l, now);
        if (s == LinkState::Ok) {
            return false;
        }
        any = any || s == LinkState::Stale;
    }
    return any;
}

void LinkMonitor::evaluate(double now, AlarmManager& alarms) {
    const double pct = lossPercent(now);
    Level loss = lossLevel_;
    if (pct > kLossWarningPercent) {
        loss = Level::Warning;
    } else if (pct > kLossCautionPercent && loss < Level::Caution) {
        loss = Level::Caution;
    }
    if (loss == Level::Warning && pct <= kLossWarningPercent - kLossHysteresisPercent) {
        loss = pct > kLossCautionPercent ? Level::Caution : Level::Nominal;
    }
    if (loss == Level::Caution && pct <= kLossCautionPercent - kLossHysteresisPercent) {
        loss = Level::Nominal;
    }
    lossLevel_ = loss;

    std::array<Level, kKeys> want{};
    for (std::size_t i = 0; i < kPacketCount; ++i) {
        want[i] = state(links_[i], now) == LinkState::Stale ? Level::Caution : Level::Nominal;
    }
    want[kPacketCount] = allStale(now) ? Level::Warning : Level::Nominal;
    want[kPacketCount + 1] = loss;
    for (std::size_t i = 0; i < kKeys; ++i) {
        if (want[i] != reported_[i]) {
            reported_[i] = want[i];
            alarms.onLink(keys_[i].view(), want[i], now);
        }
    }
}

}  // namespace sim::server::ground
