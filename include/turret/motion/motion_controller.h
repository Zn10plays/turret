#pragma once
// The motors as a service: owns the bus, the Gimbal and the control thread, and
// keeps going whatever is plugged in.
//
//   Unavailable  no bus or a motor is silent; reopened every retry_s
//        |  both motors answer
//        v
//      Safe  <-------- Disarm ---------+
//        | Arm (a command, always)     |
//        v                             |
//      Armed --- trip ---> Fault ------+   Fault --- Arm ---> Armed
//
//   Any state -> Unavailable when the bus fails or a motor goes silent.
//   Any state but Armed -> OnLoan and back, see Loanable.
//
// It never arms by itself: commands that arrive while they cannot be carried
// out are dropped, not remembered. A refused Arm leaves the state as it is and
// puts the reason in MotionStatus::fault until the next Arm or Disarm. It is
// also refused while MotionStatus::confirm_position is set, see position_guard.h.
//
// Sources, queue and state store must outlive the controller. The sources'
// order is their priority (PS4 first).

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "turret/core/commands.h"
#include "turret/core/config.h"
#include "turret/core/loanable.h"
#include "turret/core/pose_history.h"
#include "turret/core/state.h"
#include "turret/input/arbiter.h"
#include "turret/input/control_source.h"
#include "turret/motion/gimbal.h"
#include "turret/motion/motor_bus.h"
#include "turret/motion/position_guard.h"
#include "turret/trigger/trigger_output.h"

namespace turret {

// Optional, and must outlive the controller too.
struct MotionOutputs {
    TriggerOutput* trigger = nullptr;   // set every cycle; 0 unless armed and pressed
    PoseHistory* poses = nullptr;     // gets every reading of the motors
};

class MotionController : public Loanable {
public:
    using Clock = std::chrono::steady_clock;
    // Opens the bus, or throws std::exception with a readable reason. Runs on
    // the control thread.
    using BusFactory = std::function<std::unique_ptr<MotorBus>()>;

    MotionController(const MotionConfig& config, BusFactory open_bus, StateStore& state,
                     MotionCommandQueue& commands, std::vector<ControlSource*> sources,
                     MotionOutputs outputs = {});
    ~MotionController() override;  // Stop()

    void Start();
    // Disarms, sends stop frames, closes the bus, ends the thread.
    void Stop();

    // Loanable. Return after the bus is really closed / the reopen was tried.
    std::string loan_name() const override { return "motors"; }
    bool Release(const std::string& borrower, std::string* why) override;
    void Reclaim() override;

    // One control cycle. The thread calls this at control_rate_hz; tests call
    // it with a made-up clock instead of Start(). Returns false if the cycle
    // opened or closed the bus, so its duration says nothing about timing.
    bool Step(Clock::time_point now);

private:
    struct LoanRequest {
        std::string borrower;    // empty = reclaim
        bool cancelled = false;
        bool taken = false, done = false, ok = false;
        std::string why;
    };

    void Loop();
    void RunLoanRequest(const std::shared_ptr<LoanRequest>& r);
    bool ServeLoans(Clock::time_point now);
    void TryOpen(Clock::time_point now);
    void CloseBus();
    void GoUnavailable(const std::string& why);
    void ConfirmPosition(const MotionCommand& c);
    void Control(Clock::time_point now);
    void SetTrigger(double value, SourceId source);
    void Publish(Clock::time_point now, bool force);
    void CountCycle(Clock::time_point start, Clock::time_point end);

    const MotionConfig config_;
    const BusFactory open_bus_;
    StateStore& store_;
    MotionCommandQueue& commands_;
    const std::vector<ControlSource*> sources_;
    const MotionOutputs outputs_;

    // Everything below up to the mutex belongs to the control thread.
    std::unique_ptr<MotorBus> bus_;
    std::unique_ptr<Gimbal> gimbal_;   // after bus_: destroyed first, sends stop
    Arbiter arbiter_;
    std::vector<SourceInput> inputs_;
    PositionGuard guard_;
    MotionStatus status_;
    MotionStatus published_;
    Clock::time_point next_open_{}, next_publish_{}, last_step_{};
    Clock::time_point step_began_{};   // by the real clock, also in tests
    Clock::time_point last_update_{};  // epoch = none since the bus was opened
    double trigger_ = 0;               // 0 = released
    std::string logged_reason_;        // last Unavailable reason in the log
    std::string interrupted_;          // why we went from Armed to Unavailable

    // Loop statistics, over whole seconds.
    Clock::time_point window_start_{};
    int window_cycles_ = 0;
    double window_worst_ms_ = 0;

    std::atomic<bool> stepped_{false}; // Step() was called at least once

    std::mutex m_;                     // guards the rest
    std::condition_variable cv_;
    std::deque<std::shared_ptr<LoanRequest>> loans_;
    bool running_ = false, stop_ = false;
    std::thread thread_;
};

}  // namespace turret
