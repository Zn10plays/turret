#pragma once
// Anything that can move the gimbal: PS4, web, later a tracker. To add one,
// implement this and register it in apps/turretd.cpp. The Arbiter picks which
// source is active; the gimbal applies speed caps and limits regardless.

#include <chrono>

#include "turret/core/state.h"

namespace turret {

struct SourceInput {
    bool connected = false;  // still alive (device present / operator's page responding)
    double yaw_vel = 0;      // rev/s, gimbal frame, already shaped
    double pitch_vel = 0;
    bool moving() const { return yaw_vel != 0.0 || pitch_vel != 0.0; }
};

class ControlSource {
public:
    using Clock = std::chrono::steady_clock;
    virtual ~ControlSource() = default;
    virtual SourceId id() const = 0;
    // Called by the motion thread every cycle: must be quick and never block.
    // Stale input must come back as zero velocity.
    virtual SourceInput Read(Clock::time_point now) = 0;
};

}  // namespace turret
