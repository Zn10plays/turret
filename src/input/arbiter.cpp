#include "turret/input/arbiter.h"

#include <cmath>

namespace turret {

Arbiter::Arbiter(std::vector<SourceId> priority, double lost_source_disarm_s)
    : lost_timeout_(std::chrono::duration_cast<Clock::duration>(
          std::chrono::duration<double>(lost_source_disarm_s))) {
    for (SourceId id : priority) {
        Source s;
        s.id = id;
        sources_.push_back(s);
    }
}

const Arbiter::Source* Arbiter::Blocker(size_t index, Clock::time_point now) const {
    for (size_t i = 0; i < index; ++i) {
        const Source& s = sources_[i];
        if (s.has_moved && now - s.last_moved < kPriorityHold) return &s;
    }
    return nullptr;
}

void Arbiter::Activate(SourceId id, Decision* d) {
    if (active_ == id) return;
    if (active_ != SourceId::None) d->brake = true;  // do not finish the other one's Goto
    active_ = id;
}

Arbiter::Decision Arbiter::Step(Clock::time_point now, const std::vector<SourceInput>& inputs,
                                const std::vector<MotionCommand>& commands, bool armed) {
    Decision d;

    for (const MotionCommand& c : commands) {
        if (c.type != MotionCommand::Type::Disarm) continue;
        d.disarm = true;
        d.disarm_reason = std::string("requested by ") + ToString(c.source);
        break;
    }
    if (d.disarm) armed = false;
    if (!armed) active_ = SourceId::None;

    for (size_t i = 0; i < sources_.size(); ++i) {
        Source& s = sources_[i];
        const SourceInput in = i < inputs.size() ? inputs[i] : SourceInput{};
        s.yaw = std::isfinite(in.yaw_vel) ? in.yaw_vel : 0.0;
        s.pitch = std::isfinite(in.pitch_vel) ? in.pitch_vel : 0.0;
        if (!in.connected) {
            s.yaw = s.pitch = 0;
            s.neutral_seen = false;
        } else if (!s.moving()) {
            s.neutral_seen = true;
        } else if (!s.neutral_seen) {
            s.yaw = s.pitch = 0;
        }
        s.connected = in.connected;
        if (s.moving()) { s.has_moved = true; s.last_moved = now; }
        if (!s.connected && s.id == active_) {
            active_ = SourceId::None;
            d.brake = true;
        }
    }

    if (armed) {
        for (size_t i = 0; i < sources_.size(); ++i) {
            if (!sources_[i].moving()) continue;
            if (!Blocker(i, now)) Activate(sources_[i].id, &d);
            break;  // everything below is blocked by this one
        }
    }

    for (const MotionCommand& c : commands) {
        if (d.disarm) break;
        const bool is_arm = c.type == MotionCommand::Type::Arm;
        if (!is_arm && !armed) continue;  // dropped, never remembered
        size_t i = 0;
        while (i < sources_.size() && sources_[i].id != c.source) ++i;
        if (i == sources_.size() || !sources_[i].connected) {
            if (is_arm) d.arm_refused = std::string(ToString(c.source)) + " is not connected";
            continue;
        }
        if (const Source* b = Blocker(i, now)) {
            if (is_arm) d.arm_refused = std::string(ToString(b->id)) + " is being moved";
            continue;
        }
        if (is_arm && !armed) {
            armed = true;
            for (Source& s : sources_) {
                if (s.moving()) s.neutral_seen = false;
                s.yaw = s.pitch = 0;
            }
        }
        Activate(c.source, &d);
        d.commands.push_back(c);
    }

    for (const Source& s : sources_) {
        if (s.id == active_) { d.yaw_vel = s.yaw; d.pitch_vel = s.pitch; }
    }
    d.active = active_;

    if (!armed || active_ != SourceId::None) {
        unattended_ = false;
    } else {
        if (!unattended_) { unattended_ = true; unattended_since_ = now; }
        if (now - unattended_since_ >= lost_timeout_) {
            d.disarm = true;
            d.disarm_reason = "nobody in control";
            unattended_ = false;
        }
    }
    return d;
}

}  // namespace turret
