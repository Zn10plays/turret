#pragma once
// Anything that can move the gimbal: PS4, web, tracker. To add one,
// implement this and register it in apps/turretd.cpp. The Arbiter picks which
// source is active; the gimbal applies speed caps and limits regardless.

#include <chrono>

#include "turret/core/state.h"

namespace turret {

// All angles in rev, gimbal frame.
struct SourceInput {
    // Velocity: like a stick. Nudge: move the aim point by (yaw, pitch) since
    // the last Read(), like a mouse. Aim: point at (yaw, pitch), which itself
    // moves at (yaw_vel, pitch_vel); to be renewed every cycle.
    enum class Kind { Velocity, Nudge, Aim };

    bool connected = false;  // still alive (device present / operator's page responding)
    Kind kind = Kind::Velocity;
    double yaw = 0, pitch = 0;           // Nudge: difference; Aim: position
    double yaw_vel = 0, pitch_vel = 0;   // rev/s, already shaped
    double trigger = 0;      // 0 = released .. 1 = pressed. A tracker's is ignored.
    // Tracker: the person it works for. It counts only while they are connected.
    SourceId person = SourceId::None;

    bool moving() const {
        return kind == Kind::Aim || yaw_vel != 0.0 || pitch_vel != 0.0 ||
               (kind == Kind::Nudge && (yaw != 0.0 || pitch != 0.0));
    }
};

class ControlSource {
public:
    using Clock = std::chrono::steady_clock;
    virtual ~ControlSource() = default;
    virtual SourceId id() const = 0;
    // Called by the motion thread every cycle: must be quick and never block.
    // Stale input must come back as zero velocity.
    // It is read once per cycle, so a Nudge can be handed over and forgotten.
    virtual SourceInput Read(Clock::time_point now) = 0;
    // It was steering, or wanted to, and may not: another source has taken over
    // or is moving, the gimbal is not armed, or the last person has left.
    // Called by the motion thread: quick, no blocking.
    virtual void Overridden() {}
};

}  // namespace turret
