#include "turret/motion/sim_motor_bus.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace turret {

void SimMotorBus::Step(Motor& m, double dt) {
    MotorReply& r = m.r;
    m.since_cmd += dt;
    if (r.mode == motor_mode::kPosition && m.cmd.watchdog_s > 0 && m.since_cmd > m.cmd.watchdog_s) {
        r.mode = motor_mode::kPositionTimeout;
    }
    if (r.mode != motor_mode::kPosition) {
        r.velocity = 0;
        return;
    }
    const MotorCommand& c = m.cmd;
    // Small fixed sub-steps keep the trapezoid stable at any call rate.
    for (double left = dt; left > 1e-9;) {
        const double h = std::min(left, 0.001);
        left -= h;
        double want = c.velocity;
        if (!std::isnan(c.position)) {
            const double err = c.position - r.position;
            want = std::copysign(std::min(std::sqrt(2 * c.accel_limit * std::abs(err)), std::abs(err) / h), err);
        }
        want = std::clamp(want, -c.velocity_limit, c.velocity_limit);
        r.velocity += std::clamp(want - r.velocity, -c.accel_limit * h, c.accel_limit * h);
        r.position += r.velocity * h;
    }
}

void SimMotorBus::Cycle(const std::vector<MotorCommand>& commands, std::vector<MotorReply>* replies) {
    std::lock_guard<std::mutex> l(m_);
    if (fail_next_) { fail_next_ = false; throw std::runtime_error("simulated bus failure"); }
    double dt = dt_;
    if (dt <= 0) {
        const auto now = std::chrono::steady_clock::now();
        dt = last_.time_since_epoch().count() ? std::chrono::duration<double>(now - last_).count() : 0.0;
        dt = std::min(dt, 1.0);
        last_ = now;
    }
    for (auto& [id, m] : motors_) Step(m, dt);
    replies->clear();
    for (const auto& c : commands) {
        Motor& m = motors_[c.id];
        m.r.id = c.id;
        m.r.voltage = 24.0;
        m.r.temperature = 30.0;
        if (m.silent) continue;
        m.cmd = c;
        m.since_cmd = 0;
        if (c.kind == MotorCommand::Kind::Stop) {
            m.r.mode = motor_mode::kStopped;
            m.r.fault = 0;
            m.r.velocity = 0;
        } else if (m.r.mode == motor_mode::kStopped) {
            m.r.mode = motor_mode::kPosition;  // fault/timeout latch until a Stop
        }
        replies->push_back(m.r);
    }
}

void SimMotorBus::SetPosition(int id, double rev) { std::lock_guard<std::mutex> l(m_); motors_[id].r.position = rev; }
void SimMotorBus::SetSilent(int id, bool s) { std::lock_guard<std::mutex> l(m_); motors_[id].silent = s; }
void SimMotorBus::InjectFault(int id, int fault) {
    std::lock_guard<std::mutex> l(m_);
    motors_[id].r.mode = motor_mode::kFault;
    motors_[id].r.fault = fault;
}
void SimMotorBus::FailNextCycle() { std::lock_guard<std::mutex> l(m_); fail_next_ = true; }
void SimMotorBus::Advance(double s) { std::lock_guard<std::mutex> l(m_); for (auto& [id, m] : motors_) Step(m, s); }
MotorReply SimMotorBus::Get(int id) { std::lock_guard<std::mutex> l(m_); return motors_[id].r; }
MotorCommand SimMotorBus::LastCommand(int id) { std::lock_guard<std::mutex> l(m_); return motors_[id].cmd; }

}  // namespace turret
