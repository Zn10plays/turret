#include "turret/input/arbiter.h"

#include <algorithm>
#include <cmath>

namespace turret {
namespace {

using Kind = SourceInput::Kind;

bool IsPerson(SourceId id) { return id == SourceId::Ps4 || id == SourceId::Web; }

// Only what its kind uses, and nothing that isn't a number.
SourceInput Cleaned(const SourceInput& in) {
    const auto finite = [](double x) { return std::isfinite(x) ? x : 0.0; };
    SourceInput out;
    out.connected = in.connected;
    if (in.kind == Kind::Aim && !(std::isfinite(in.yaw) && std::isfinite(in.pitch))) return out;
    out.kind = in.kind;
    if (in.kind != Kind::Velocity) { out.yaw = finite(in.yaw); out.pitch = finite(in.pitch); }
    if (in.kind != Kind::Nudge) { out.yaw_vel = finite(in.yaw_vel); out.pitch_vel = finite(in.pitch_vel); }
    return out;
}

}  // namespace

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

SourceId Arbiter::ConnectedPerson() const {
    for (const Source& s : sources_) if (s.connected && IsPerson(s.id)) return s.id;
    return SourceId::None;
}

// `armed`: before this cycle's Arm, so that a trigger held then doesn't count.
void Arbiter::ReadTriggers(const std::vector<SourceInput>& inputs, bool armed, Decision* d) {
    for (size_t i = 0; i < sources_.size(); ++i) {
        Source& s = sources_[i];
        if (!s.connected || !armed || !IsPerson(s.id)) { s.released_seen = false; continue; }
        const double value = inputs[i].trigger;
        if (value <= 0) s.released_seen = true;
        if (d->trigger > 0 || !s.released_seen || !std::isfinite(value) || value <= 0) continue;
        d->trigger = std::min(value, 1.0);
        d->trigger_source = s.id;
    }
}

void Arbiter::CheckTracker(Clock::time_point now, const std::vector<SourceInput>& inputs, bool armed,
                           Decision* d) {
    for (size_t i = 0; i < sources_.size(); ++i) {
        Source& s = sources_[i];
        if (s.id != SourceId::Tracker) continue;
        const bool wants = i < inputs.size() && inputs[i].connected && inputs[i].moving();
        if (!wants) { s.told = false; continue; }
        if (s.told || (armed && s.id == active_)) continue;
        // Selecting a target right after letting go of the stick only has to
        // wait for the pause to pass.
        const Source* b = Blocker(i, now);
        if (armed && s.input.moving() && b && !b->input.moving()) continue;
        s.told = true;
        s.neutral_seen = false;
        d->tracker_overridden = true;
    }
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

    bool person = false;
    for (size_t i = 0; i < sources_.size() && i < inputs.size(); ++i) {
        person = person || (inputs[i].connected && IsPerson(sources_[i].id));
    }
    const auto here = [&](SourceId id) {
        for (size_t i = 0; i < sources_.size() && i < inputs.size(); ++i) if (sources_[i].id == id) return inputs[i].connected;
        return false;
    };
    bool active_lost = false;
    for (size_t i = 0; i < sources_.size(); ++i) {
        Source& s = sources_[i];
        const SourceInput in = i < inputs.size() ? inputs[i] : SourceInput{};
        s.input = Cleaned(in);
        s.connected = in.connected;
        if (s.id == SourceId::Tracker) {
            if (in.connected) steered_for_ = in.person;
            s.connected = in.connected && (in.person == SourceId::None ? person : here(in.person));
        }
        if (!s.connected) {
            s.input = {};
            s.neutral_seen = false;
        } else if (!in.moving()) {  // nonsense is not a sign of rest either
            s.neutral_seen = true;
        } else if (!s.neutral_seen) {
            s.input = {};
        }
        if (s.input.moving()) { s.has_moved = true; s.last_moved = now; }
        if (!s.connected && s.id == active_) active_lost = true;
    }
    if (active_lost) {
        d.brake = true;
        // A tracker that is gone leaves the gimbal to its person. If it is the
        // person who is gone, nobody is in control: someone else's controller may
        // just be lying there.
        active_ = active_ != SourceId::Tracker         ? SourceId::None
                  : steered_for_ == SourceId::None     ? ConnectedPerson()
                  : here(steered_for_)                 ? steered_for_
                                                       : SourceId::None;
    }

    ReadTriggers(inputs, armed, &d);

    if (armed) {
        for (size_t i = 0; i < sources_.size(); ++i) {
            if (!sources_[i].input.moving()) continue;
            if (!Blocker(i, now)) Activate(sources_[i].id, &d);
            break;  // everything below is blocked by this one
        }
    }

    for (const MotionCommand& c : commands) {
        if (d.disarm) break;
        const bool is_arm = c.type == MotionCommand::Type::Arm;
        if (!is_arm && !armed) continue;  // dropped, never remembered
        if (is_arm && !IsPerson(c.source)) {
            d.arm_refused = std::string("not possible for ") + ToString(c.source);
            continue;
        }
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
                if (s.input.moving()) s.neutral_seen = false;
                s.input = {};
            }
        }
        Activate(c.source, &d);
        d.commands.push_back(c);
    }

    CheckTracker(now, inputs, armed, &d);

    for (const Source& s : sources_) {
        if (s.id != active_) continue;
        d.kind = s.input.kind;
        d.yaw = s.input.yaw;
        d.pitch = s.input.pitch;
        d.yaw_vel = s.input.yaw_vel;
        d.pitch_vel = s.input.pitch_vel;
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
    if (d.disarm) {
        d.trigger = 0;
        d.trigger_source = SourceId::None;
    }
    return d;
}

}  // namespace turret
