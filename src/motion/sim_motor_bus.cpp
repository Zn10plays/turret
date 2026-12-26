#include "turret/motion/sim_motor_bus.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace turret {

namespace {
// How fast an axis catches up once it comes free, rev/s.
constexpr double kLungeSpeed = 6.0;
// Step of moteus's control loop at its slowest setting (15 kHz).
constexpr double kControlPeriod = 1.0 / 15000;

// The acceleration moteus picks to reach a target that is `dx` away and moves
// at `vf`. Like CalculateAcceleration() in moteus fw/bldc_servo_position.h.
double Acceleration(double a, double limit, double v0, double vf, double dx, double h) {
    if (std::abs(v0) > limit) return std::copysign(a, -v0);
    const double v = v0 - vf;  // as seen from the target
    if (v * dx < 0 || dx == 0) return std::copysign(a, -v);
    const double left = std::abs(dx), speed = std::abs(v);
    const double brake = std::min(a, speed * speed / (2 * left));
    if (left <= speed * speed / (2 * a)) return std::copysign(brake, -v);
    const double next = speed + a * h;
    if (left - (speed + next) / 2 * h < next * next / (2 * a)) return std::copysign(brake, -v);
    return std::abs(v0) < limit ? std::copysign(a, dx) : 0.0;
}
}  // namespace

// One period of moteus's trajectory (UpdateCommand() in the same file).
void SimMotorBus::Steer(Motor& m, double h) {
    const MotorCommand& c = m.cmd;
    const double vf = std::clamp(c.velocity, -c.velocity_limit, c.velocity_limit);
    const double v0 = m.control_velocity;
    double& v = m.control_velocity;
    bool ramping = false;
    if (m.done) {
        v = vf;
    } else if (std::isnan(m.target)) {
        const double dv = c.accel_limit * h;
        m.done = std::abs(vf - v0) <= dv;
        v = m.done ? vf : v0 + std::copysign(dv, vf - v0);
        ramping = !m.done;
    } else {
        const double dx = m.target - m.control;
        const double a = Acceleration(c.accel_limit, c.velocity_limit, v0, vf, dx, h);
        v += a * h;
        ramping = a != 0;
        const auto between = [](double x, double p, double q) { return std::min(p, q) <= x && x <= std::max(p, q); };
        if (c.velocity_limit > std::min(std::abs(v0), std::abs(v)) &&
            c.velocity_limit < std::max(std::abs(v0), std::abs(v))) {
            v = std::copysign(c.velocity_limit, v);
            ramping = false;
        }
        // Arrived: from here on it runs at vf until the next command, whatever
        // became of the target.
        const double off = std::abs(v - vf);
        if ((between(vf, v0, v) || off < c.accel_limit * 0.5 * h) &&
            std::abs(dx) <= std::max(off, std::abs(vf)) * 10 * h) {
            m.done = true;
            m.target = std::numeric_limits<double>::quiet_NaN();
            v = vf;
            ramping = false;
        }
    }
    m.control += (ramping ? (v0 + v) / 2 : v) * h;
    if (!std::isnan(m.target)) m.target += vf * h;
}

void SimMotorBus::Step(Motor& m, double dt) {
    MotorReply& r = m.r;
    m.since_cmd += dt;
    if (r.mode == motor_mode::kPosition && m.cmd.watchdog_s > 0 && m.since_cmd > m.cmd.watchdog_s) {
        r.mode = motor_mode::kPositionTimeout;
    }
    if (r.mode != motor_mode::kPosition) {
        r.velocity = 0;
        m.control = r.position;
        m.control_velocity = 0;
        return;
    }
    const int steps = std::max(1, static_cast<int>(std::ceil(dt / kControlPeriod)));
    const double h = dt / steps;
    if (h <= 0) return;
    for (int i = 0; i < steps; ++i) {
        const double before = m.control;
        Steer(m, h);
        if (m.blocked) {
            r.velocity = 0;
        } else if (std::abs(before - r.position) > 1e-6) {
            r.velocity = std::clamp((m.control - r.position) / h, -kLungeSpeed, kLungeSpeed);
            r.position += r.velocity * h;
        } else {
            r.velocity = m.control_velocity;
            r.position = m.control;
        }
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
        m.target = c.position;
        m.done = false;
        m.since_cmd = 0;
        if (c.kind == MotorCommand::Kind::Stop) {
            m.r.mode = motor_mode::kStopped;
            m.r.fault = 0;
            m.r.velocity = 0;
        } else if (m.r.mode == motor_mode::kStopped) {
            m.r.mode = motor_mode::kPosition;  // fault/timeout latch until a Stop
        }
        replies->push_back(m.r);
        if (m.restarted) replies->back().mode = motor_mode::kStopped;  // not started yet
        m.restarted = false;
    }
}

void SimMotorBus::SetPosition(int id, double rev) { std::lock_guard<std::mutex> l(m_); motors_[id].r.position = motors_[id].control = rev; }
void SimMotorBus::SetBlocked(int id, bool b) { std::lock_guard<std::mutex> l(m_); motors_[id].blocked = b; }
void SimMotorBus::Restart(int id, double modulo) {
    std::lock_guard<std::mutex> l(m_);
    Motor& m = motors_[id];
    m.restarted = true;
    m.r.mode = motor_mode::kStopped;
    m.r.fault = 0;
    m.r.velocity = m.control_velocity = 0;
    m.control = m.r.position = std::remainder(m.r.position, modulo);
}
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
