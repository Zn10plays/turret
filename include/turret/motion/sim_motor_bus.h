#pragma once
// Simulated moteus controllers: follows position, velocity and position plus
// velocity commands along the same trajectories as moteus's firmware, honours
// the watchdog, and lets tests inject faults. The axis itself follows without
// any lag. Used by config/dev.yaml and the unit tests.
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
    // Held by hand or a cable. Like moteus without max_position_slip, the
    // controller steers on meanwhile and the axis lunges after it once free.
    void SetBlocked(int id, bool blocked);
    // Controller restart: stopped, and the position is only known modulo
    // `modulo` (1/8 rev behind an 8:1 reducer).
    void Restart(int id, double modulo);
    MotorReply Get(int id);
    MotorCommand LastCommand(int id);

private:
    struct Motor { MotorReply r; MotorCommand cmd; double since_cmd = 0; bool silent = false, blocked = false, restarted = false;
                   double control = 0, control_velocity = 0;    // what it steers to
                   double target = 0; bool done = false; };     // moves on at cmd.velocity
    void Step(Motor& m, double dt);
    static void Steer(Motor& m, double h);

    double dt_;
    std::mutex m_;
    std::map<int, Motor> motors_;
    bool fail_next_ = false;
    std::chrono::steady_clock::time_point last_{};
};

}  // namespace turret
