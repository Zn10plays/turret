#pragma once
// One-shot motion requests from any source (PS4, web, tracker) to the motion
// thread. Continuous jogging does NOT go through here, see ControlSource.
// Processed in order; Disarm is always honoured whoever sends it.

#include <mutex>
#include <vector>

#include "turret/core/state.h"

namespace turret {

struct MotionCommand {
    // ConfirmPosition: the operator checked that the readings are right.
    enum class Type { Arm, Disarm, Home, Goto, ConfirmPosition };
    Type type = Type::Disarm;
    SourceId source = SourceId::None;
    double yaw_rev = 0, pitch_rev = 0;  // Goto: clamped to the limits;
                                        // ConfirmPosition: the readings seen
};

class MotionCommandQueue {
public:
    void Push(const MotionCommand& c) { std::lock_guard<std::mutex> l(m_); q_.push_back(c); }
    std::vector<MotionCommand> Drain() {
        std::lock_guard<std::mutex> l(m_);
        std::vector<MotionCommand> out;
        out.swap(q_);
        return out;
    }

private:
    std::mutex m_;
    std::vector<MotionCommand> q_;
};

}  // namespace turret
