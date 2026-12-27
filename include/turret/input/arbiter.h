#pragma once
// Decides which control source moves the gimbal, and which one fires. Pure
// logic: no threads, no clock of its own, no gimbal. The motion thread calls
// Step() every cycle.
//
//   * One source is active at a time. A source becomes active by moving (stick,
//     mouse or a tracker's target), or with an accepted Arm / Home / Goto.
//   * Sources have a priority (order of registration, PS4 first). A lower one
//     is ignored while a higher one is moving or was within kPriorityHold.
//   * The active source disconnects -> stop at once, nobody is active. Armed
//     with nobody active for `lost_source_disarm_s` -> disarm.
//   * A stick must be seen at zero once after its source (re)connects and
//     after arming before it counts. So neither a reconnect nor Arm with a
//     controller lying on its stick starts a movement.
//   * Disarm works from anyone, always, and voids everything queued with it.
//
// The tracker is no person, so more applies to it:
//   * It only counts as connected while a person's source is.
//   * It cannot arm.
//   * Overridden by a higher source, by a disarm or by the last person leaving,
//     it must be seen not moving before it counts again.
//
// The trigger is separate from the steering: a person may fire while the tracker
// or another person aims. It counts only while armed, and per source only after
// it was seen released since arming and since connecting. A tracker has none.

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
        bool brake = false;                    // drop an unfinished Goto / Aim
        std::vector<MotionCommand> commands;   // accepted Arm / Home / Goto, in order
        // What the active source wants; all finite. The fields its kind doesn't
        // use are 0. An Aim that is missing here has ended.
        SourceInput::Kind kind = SourceInput::Kind::Velocity;
        double yaw = 0, pitch = 0;             // rev
        double yaw_vel = 0, pitch_vel = 0;     // rev/s

        SourceId active = SourceId::None;
        // The tracker wants to move but doesn't count any more. Once each time:
        // tell it with ControlSource::Overridden().
        bool tracker_overridden = false;
        std::string arm_refused;               // why an Arm was not accepted

        double trigger = 0;                    // 0..1
        SourceId trigger_source = SourceId::None;   // None if the trigger is 0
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
        SourceInput input;             // this cycle, not moving unless it counts
        bool released_seen = false;    // the trigger, since armed and connected
        bool told = false;             // tracker_overridden was set for this movement
    };
    // Higher-priority source that currently blocks sources_[index], or null.
    const Source* Blocker(size_t index, Clock::time_point now) const;
    void Activate(SourceId id, Decision* d);
    // The person to fall back to, or None.
    SourceId ConnectedPerson() const;
    void ReadTriggers(const std::vector<SourceInput>& inputs, bool armed, Decision* d);
    void CheckTracker(Clock::time_point now, const std::vector<SourceInput>& inputs, bool armed, Decision* d);

    std::vector<Source> sources_;
    Clock::duration lost_timeout_;
    SourceId active_ = SourceId::None;
    SourceId steered_for_ = SourceId::None;   // the tracker's person
    bool unattended_ = false;                  // armed with nobody active
    Clock::time_point unattended_since_{};
};

}  // namespace turret
