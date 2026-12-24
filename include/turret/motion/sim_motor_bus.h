#pragma once
// Simulated moteus controllers: follows position/velocity commands with the
// given speed and acceleration limits, honours the watchdog, and lets tests
// inject faults. Used by config/dev.yaml and the unit tests.
//
// Time comes from `dt_s` per Cycle() when set (tests, deterministic) or from
// the wall clock when dt_s is 0.

#include <chrono>
#include <map>
#include <mutex>

#include "turret/motion/motor_bus.h"

namespace turret {

class SimMotorBus : public MotorBus {
public:
    explicit SimMotorBus(double dt_s = 0.0) : dt_(dt_s) {}

    void Cycle(const std::vector<MotorCommand>& commands, std::vector<MotorReply>* replies) override;

    // Test hooks (thread-safe).
    void SetPosition(int id, double rev);
    void SetSilent(int id, bool silent);     // stops replying
    void InjectFault(int id, int fault);     // cleared by a Stop, like moteus
    void FailNextCycle();                    // the next Cycle() throws
    void Advance(double seconds);            // time passes with no commands
    MotorReply Get(int id);
    MotorCommand LastCommand(int id);

private:
    struct Motor { MotorReply r; MotorCommand cmd; double since_cmd = 0; bool silent = false; };
    void Step(Motor& m, double dt);

    double dt_;
    std::mutex m_;
    std::map<int, Motor> motors_;
    bool fail_next_ = false;
    std::chrono::steady_clock::time_point last_{};
};

}  // namespace turret
