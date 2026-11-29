#include "sim/server/ground/AlarmManager.hpp"

#include <algorithm>

namespace sim::server::ground {

void AlarmKey::set(std::string_view s) noexcept {
    const std::size_t n = std::min(s.size(), text.size() - 1);
    std::copy_n(s.data(), n, text.begin());
    text[n] = '\0';
    for (std::size_t i = n + 1; i < text.size(); ++i) {
        text[i] = '\0';
    }
}

AlarmManager::AlarmManager() { ring_.reserve(kAlarmEventRing); }

void AlarmManager::reset() {
    entries_.fill(Entry{});
    ring_.clear();
    ringHead_ = 0;
    nextSeq_ = 1;
    nextId_ = 1;
    droppedKeys_ = 0;
}

AlarmManager::Entry* AlarmManager::find(std::string_view key) noexcept {
    for (Entry& e : entries_) {
        if (e.used && e.key == key) {
            return &e;
        }
    }
    return nullptr;
}

AlarmManager::Entry* AlarmManager::allocate(std::string_view key) noexcept {
    Entry* slot = nullptr;
    for (Entry& e : entries_) {
        if (!e.used) {
            slot = &e;
            break;
        }
        if (slot == nullptr && e.state == AlarmState::Normal) {
            slot = &e;  // recyclable, keep looking for a never-used one
        }
    }
    if (slot == nullptr) {
        return nullptr;
    }
    *slot = Entry{};
    slot->used = true;
    slot->key.set(key);
    return slot;
}

void AlarmManager::emit(AlarmEventKind kind, const Entry& e, double t) noexcept {
    AlarmEvent ev;
    ev.seq = nextSeq_++;
    ev.kind = kind;
    ev.t = t;
    ev.id = e.id;
    ev.key = e.key;
    ev.level = e.level;
    ev.state = e.state;
    ev.value = e.value;
    ev.param = e.param;
    if (ring_.size() < kAlarmEventRing) {
        ring_.push_back(ev);  // within the reserved capacity: no allocation
    } else {
        ring_[ringHead_] = ev;
        ringHead_ = (ringHead_ + 1) % kAlarmEventRing;
    }
}

void AlarmManager::onLimit(const LimitEvent& ev, double t) {
    if (ev.param >= kParamCount) {
        return;
    }
    apply(kParams[ev.param].path, ev.to, ev.value, ev.param, ev.inhibited, t);
}

void AlarmManager::onLink(std::string_view key, Level level, double t) {
    apply(key, level, 0.0, kNoParam, false, t);
}

void AlarmManager::apply(std::string_view key, Level to, double value, std::uint16_t param, bool inhibited,
                         double t) {
    Entry* e = find(key);
    const bool active = e != nullptr && e->state != AlarmState::Normal;
    if (inhibited) {
        if (active) {
            e->value = value;
            e->level = Level::Nominal;
            e->state = AlarmState::Normal;
            e->rtnAt = t;
            emit(AlarmEventKind::Inhibited, *e, t);
        }
        return;
    }
    if (to == Level::Nominal) {
        if (!active) {
            return;
        }
        e->value = value;
        e->rtnAt = t;
        if (e->state == AlarmState::ActiveAcked) {
            e->state = AlarmState::Normal;
            emit(AlarmEventKind::Cleared, *e, t);
            e->level = Level::Nominal;
        } else if (e->state == AlarmState::ActiveUnacked) {
            e->state = AlarmState::ReturnedUnacked;
            emit(AlarmEventKind::Returned, *e, t);
        }
        return;
    }
    if (!active) {
        if (e == nullptr) {
            e = allocate(key);
            if (e == nullptr) {
                ++droppedKeys_;
                return;
            }
        }
        e->id = nextId_++;
        e->level = to;
        e->state = AlarmState::ActiveUnacked;
        e->value = value;
        e->param = param;
        e->raisedAt = t;
        e->ackedAt = 0.0;
        e->rtnAt = 0.0;
        emit(AlarmEventKind::Raised, *e, t);
        return;
    }
    e->value = value;
    if (e->state == AlarmState::ReturnedUnacked) {  // re-triggered before the operator acknowledged
        e->level = to;
        e->state = AlarmState::ActiveUnacked;
        e->raisedAt = t;
        e->rtnAt = 0.0;
        emit(AlarmEventKind::Raised, *e, t);
        return;
    }
    if (to > e->level) {
        e->level = to;
        e->state = AlarmState::ActiveUnacked;  // escalation of an acknowledged alarm re-alerts
        e->ackedAt = 0.0;
        emit(AlarmEventKind::Escalated, *e, t);
    } else if (to < e->level) {
        e->level = to;  // de-escalation: no re-alert, state unchanged
        emit(AlarmEventKind::Deescalated, *e, t);
    }
}

bool AlarmManager::acknowledge(std::uint32_t id, double t) {
    for (Entry& e : entries_) {
        if (!e.used || e.id != id) {
            continue;
        }
        if (e.state == AlarmState::ActiveUnacked) {
            e.state = AlarmState::ActiveAcked;
            e.ackedAt = t;
            emit(AlarmEventKind::Acknowledged, e, t);
            return true;
        }
        if (e.state == AlarmState::ReturnedUnacked) {
            e.state = AlarmState::Normal;
            e.ackedAt = t;
            emit(AlarmEventKind::Acknowledged, e, t);
            e.level = Level::Nominal;
            return true;
        }
        return false;
    }
    return false;
}

std::size_t AlarmManager::acknowledgeAll(double t) {
    std::size_t n = 0;
    for (Entry& e : entries_) {
        if (e.used && e.id != 0 &&
            (e.state == AlarmState::ActiveUnacked || e.state == AlarmState::ReturnedUnacked)) {
            n += acknowledge(e.id, t) ? 1U : 0U;
        }
    }
    return n;
}

std::vector<Alarm> AlarmManager::snapshot() const {
    std::vector<Alarm> out;
    for (const Entry& e : entries_) {
        if (!e.used || e.state == AlarmState::Normal) {
            continue;
        }
        Alarm a;
        a.id = e.id;
        a.key = std::string(e.key.view());
        a.level = e.level;
        a.state = e.state;
        a.value = e.value;
        a.raisedAt = e.raisedAt;
        a.ackedAt = e.ackedAt;
        a.rtnAt = e.rtnAt;
        a.param = e.param;
        out.push_back(std::move(a));
    }
    std::sort(out.begin(), out.end(), [](const Alarm& a, const Alarm& b) { return a.id < b.id; });
    return out;
}

void AlarmManager::eventsSince(std::uint64_t since, std::size_t limit, std::vector<AlarmEvent>& out) const {
    const std::size_t n = ring_.size();
    // oldest slot: index 0 until the ring wraps, then the next write slot
    const std::size_t start = n < kAlarmEventRing ? 0 : ringHead_;
    for (std::size_t i = 0; i < n && out.size() < limit; ++i) {
        const AlarmEvent& ev = ring_[(start + i) % n];
        if (ev.seq > since) {
            out.push_back(ev);
        }
    }
}

std::size_t AlarmManager::activeCount() const noexcept {
    std::size_t n = 0;
    for (const Entry& e : entries_) {
        n += (e.used && e.state != AlarmState::Normal) ? 1U : 0U;
    }
    return n;
}

std::size_t AlarmManager::unackedCount() const noexcept {
    std::size_t n = 0;
    for (const Entry& e : entries_) {
        n += (e.used && (e.state == AlarmState::ActiveUnacked || e.state == AlarmState::ReturnedUnacked)) ? 1U : 0U;
    }
    return n;
}

}  // namespace sim::server::ground
