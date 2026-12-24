#pragma once
// Decides which control source moves the gimbal. Pure logic: no threads, no
// clock of its own, no gimbal. The motion thread calls Step() every cycle.
//
//   * One source is active at a time. A source becomes active by moving, or
//     with an accepted Arm / Home / Goto.
//   * Sources have a priority (order of registration, PS4 first). A lower one
//     is ignored while a higher one is moving or was within kPriorityHold.
//   * The active source disconnects -> stop at once, nobody is active. Armed
//     with nobody active for `lost_source_disarm_s` -> disarm.
//   * A stick must be seen at zero once after its source (re)connects and
//     after arming before it counts. So neither a reconnect nor Arm with a
//     controller lying on its stick starts a movement.
//   * Disarm works from anyone, always, and voids everything queued with it.

#include <chrono>
#include <string>
#include <vector>

#include "turret/core/commands.h"
#include "turret/input/control_source.h"

namespace turret {

class Arbiter {
public:
    using Clock = std::chrono::steady_clock;
    static constexpr std::chrono::milliseconds kPriorityHold{500};

    struct Decision {
        // To be applied in this order:
        bool disarm = false;
        std::string disarm_reason;             // for the log
        bool brake = false;                    // drop an unfinished Goto
        std::vector<MotionCommand> commands;   // accepted Arm / Home / Goto, in order
        double yaw_vel = 0, pitch_vel = 0;     // rev/s

        SourceId active = SourceId::None;
        std::string arm_refused;               // why an Arm was not accepted
    };

    // `priority`: every source that may control the gimbal, highest first.
    Arbiter(std::vector<SourceId> priority, double lost_source_disarm_s);

    // `inputs` in the same order as `priority`. `armed`: the gimbal's state now.
    Decision Step(Clock::time_point now, const std::vector<SourceInput>& inputs,
                  const std::vector<MotionCommand>& commands, bool armed);

private:
    struct Source {
        SourceId id;
        bool connected = false;
        bool neutral_seen = false;
        bool has_moved = false;
        Clock::time_point last_moved{};
        double yaw = 0, pitch = 0;   // this cycle, zero unless it counts
        bool moving() const { return yaw != 0.0 || pitch != 0.0; }
    };
    // Higher-priority source that currently blocks sources_[index], or null.
    const Source* Blocker(size_t index, Clock::time_point now) const;
    void Activate(SourceId id, Decision* d);

    std::vector<Source> sources_;
    Clock::duration lost_timeout_;
    SourceId active_ = SourceId::None;
    bool unattended_ = false;                  // armed with nobody active
    Clock::time_point unattended_since_{};
};

}  // namespace turret
