// Gimbal implementation. Read docs/reference.md first; the header explains the
// public contract, this file the mechanics.

#include "turret/motion/gimbal.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <thread>

#include "turret/core/log.h"

namespace turret {

namespace {
// Lost replies tolerated before tripping (cycles; 20 @ 200 Hz = 100 ms).
constexpr int kMaxMissedReplies = 20;
// Goto counts as finished within this distance, rev.
constexpr double kGotoTolerance = 0.002;
// Soft-limit braking assumes only this fraction of accel_limit is available,
// leaving headroom for loop latency.
constexpr double kBrakeAccelFraction = 0.8;
// ... and that the axis travels this many cycles further at its present speed
// before a new command takes effect.
constexpr double kBrakeLatencyCycles = 2.0;
// Replies after Arm() in which a motor may still say "stopped". Later it means
// that the controller restarted.
constexpr int kArmingReplies = 5;
// A reading may differ this much from the previous one plus what the axis can
// travel. Well below 1/8 rev, the smallest step the yaw position can be off by
// after its controller restarts.
constexpr double kMaxJumpRev = 0.06;
// Measured speed that trips, if it lasts: noise and small overshoots do not.
constexpr double kOverspeedFactor = 1.5, kOverspeedOffset = 0.2;
constexpr int kOverspeedReplies = 3;

bool IsFaultMode(int mode) {
    return mode == motor_mode::kFault || mode == motor_mode::kPositionTimeout;
}
}  // namespace

const char* ToString(ControlMode mode) {
    switch (mode) {
        case ControlMode::Hold: return "hold";
        case ControlMode::Velocity: return "vel";
        case ControlMode::Goto: return "goto";
    }
    return "?";
}

Gimbal::Gimbal(const GimbalConfig& config, MotorBus& bus) : config_(config), bus_(bus) {
    for (AxisConfig* a : {&config_.yaw, &config_.pitch}) {
        a->min_rev = std::clamp(a->min_rev, -kHardTravelLimitRev, kHardTravelLimitRev);
        a->max_rev = std::clamp(a->max_rev, -kHardTravelLimitRev, kHardTravelLimitRev);
        a->goto_speed = std::min(a->goto_speed, a->max_speed);
    }
    yaw_.config = config_.yaw;
    pitch_.config = config_.pitch;
}

Gimbal::~Gimbal() {
    armed_ = false;
    try {
        CycleStop();
    } catch (...) {
    }
}

void Gimbal::CycleStop() {
    MotorCommand y, p;
    y.id = yaw_.config.motor_id;
    y.bus = yaw_.config.can_bus;
    p.id = pitch_.config.motor_id;
    p.bus = pitch_.config.can_bus;
    Cycle({y, p});
}

// Send commands, wait for replies, turn them into AxisState (gimbal frame).
void Gimbal::Cycle(const std::vector<MotorCommand>& commands) {
    replies_.clear();
    yaw_.state.online = false;
    pitch_.state.online = false;
    bus_.Cycle(commands, &replies_);
    for (const auto& r : replies_) {
        Axis* axis = nullptr;
        if (r.id == yaw_.config.motor_id) axis = &yaw_;
        else if (r.id == pitch_.config.motor_id) axis = &pitch_;
        if (!axis) continue;

        const double dir = axis->config.direction;
        AxisState& s = axis->state;
        s.online = true;
        s.mode = r.mode;
        s.fault = r.fault;
        s.position = dir * r.position;
        s.velocity = dir * r.velocity;
        s.torque = dir * r.torque;
        s.temperature = r.temperature;
        s.voltage = r.voltage;
    }
}

// ---------------------------------------------------------------------
// Lifecycle
// ---------------------------------------------------------------------

bool Gimbal::Initialize(int attempts) {
    // Stop frames clear latched faults and give us positions.
    for (int attempt = 0; attempt < attempts; ++attempt) {
        if (attempt > 0) std::this_thread::sleep_for(std::chrono::milliseconds(50));
        CycleStop();
        if (yaw_.state.online && pitch_.state.online) break;
    }

    fault_message_.clear();
    for (Axis* a : {&yaw_, &pitch_}) {
        if (a->state.online) continue;
        if (!fault_message_.empty()) fault_message_ += "; ";
        fault_message_ += a->config.name + " motor (id " + std::to_string(a->config.motor_id) +
                          ") not responding on CAN bus " + std::to_string(a->config.can_bus);
    }
    if (!fault_message_.empty()) return false;
    for (Axis* a : {&yaw_, &pitch_}) {
        a->state.target = a->state.position;
        a->missed_replies = 0;
        a->last_position = a->state.position;
        a->seconds_since_reply = 0.0;
        LOG_INFO("gimbal") << a->config.name << " id " << a->config.motor_id << " bus "
                           << a->config.can_bus << " at " << a->state.position << " rev, limits ["
                           << a->config.min_rev << ", " << a->config.max_rev << "]";
    }
    return true;
}

void Gimbal::Arm() {
    if (armed_) return;  // re-latching Hold here would jerk a moving axis
    for (Axis* a : {&yaw_, &pitch_}) {
        const AxisState& s = a->state;
        if (!s.online) { fault_message_ = a->config.name + " offline, cannot arm"; return; }
        if (!std::isfinite(s.position) || s.position < a->config.min_rev - config_.trip_margin_rev ||
            s.position > a->config.max_rev + config_.trip_margin_rev) {
            fault_message_ = a->config.name + " outside travel limits (at " +
                             std::to_string(s.position) + " rev), cannot arm";
            return;
        }
    }
    for (Axis* a : {&yaw_, &pitch_}) {
        a->requested_velocity = 0.0;
        EnterHold(*a);  // start from where we are: no jump on arm
        a->model_position = a->state.position;
        a->model_velocity = 0.0;
        a->replies_since_arm = 0;
        a->overspeed_replies = 0;
    }
    fault_message_.clear();
    armed_ = true;
}

void Gimbal::Disarm() { armed_ = false; }

// Only records the trip: Update() sends the stop frames, so nothing that fails
// on the bus can get in the way of being disarmed.
void Gimbal::Trip(const std::string& why) {
    if (!armed_) return;
    fault_message_ = why;
    armed_ = false;
    tripped_ = true;
}

bool Gimbal::responding() const {
    return yaw_.missed_replies <= kMaxMissedReplies && pitch_.missed_replies <= kMaxMissedReplies;
}

bool Gimbal::healthy() const {
    return responding() && !IsFaultMode(yaw_.state.mode) && !IsFaultMode(pitch_.state.mode);
}

// ---------------------------------------------------------------------
// Commands
// ---------------------------------------------------------------------

void Gimbal::SetVelocity(double yaw_rev_s, double pitch_rev_s) {
    // A NaN here would reach moteus as "no velocity target": treat it as stop.
    yaw_.requested_velocity = std::isfinite(yaw_rev_s) ? yaw_rev_s : 0.0;
    pitch_.requested_velocity = std::isfinite(pitch_rev_s) ? pitch_rev_s : 0.0;
}

void Gimbal::SetTarget(double yaw_rev, double pitch_rev) {
    if (!std::isfinite(yaw_rev) || !std::isfinite(pitch_rev)) return;
    yaw_.state.target = std::clamp(yaw_rev, yaw_.config.min_rev, yaw_.config.max_rev);
    pitch_.state.target = std::clamp(pitch_rev, pitch_.config.min_rev, pitch_.config.max_rev);
    yaw_.state.control = ControlMode::Goto;
    pitch_.state.control = ControlMode::Goto;
}

void Gimbal::Brake() {
    for (Axis* a : {&yaw_, &pitch_}) {
        a->requested_velocity = 0.0;
        // Velocity mode at zero decelerates, then latches Hold by itself.
        if (a->state.control == ControlMode::Goto) a->state.control = ControlMode::Velocity;
    }
}

// ---------------------------------------------------------------------
// Per-axis control logic
// ---------------------------------------------------------------------

void Gimbal::EnterHold(Axis& axis) {
    AxisState& s = axis.state;
    s.control = ControlMode::Hold;
    s.target = std::clamp(s.position, axis.config.min_rev, axis.config.max_rev);
    s.command_velocity = 0.0;
}

// Cap |v| so the axis can always brake to a stop (at accel_limit) before
// reaching the travel limit it is heading toward: v_max = sqrt(2 * a * d).
double Gimbal::SoftLimit(const Axis& axis, double v) const {
    const AxisConfig& c = axis.config;
    // While replies are missing the axis keeps moving: assume it did as told,
    // or it could be well past the braking point before the trip.
    const double pos = axis.state.position +
                       axis.state.command_velocity * axis.missed_replies / config_.control_rate_hz;
    const double a = c.accel_limit * kBrakeAccelFraction;
    const double latency = kBrakeLatencyCycles / config_.control_rate_hz;
    const double now = axis.state.velocity, told = axis.state.command_velocity;

    if (v > 0.0) {
        const double d = c.max_rev - config_.soft_limit_margin_rev - pos -
                         std::max({now, told, 0.0}) * latency;
        v = d <= 0.0 ? 0.0 : std::min(v, std::sqrt(2.0 * a * d));
    } else if (v < 0.0) {
        const double d = pos - (c.min_rev + config_.soft_limit_margin_rev) -
                         std::max({-now, -told, 0.0}) * latency;
        v = d <= 0.0 ? 0.0 : std::max(v, -std::sqrt(2.0 * a * d));
    }
    return v;
}

// Mode transitions:
//   any  -> Velocity   when the (capped, soft-limited) velocity is non-zero
//   Velocity -> Hold   when the command is 0 and the axis has slowed down
//   Goto -> Hold       when the target is reached
void Gimbal::StepAxis(Axis& axis) {
    AxisState& s = axis.state;
    const double cap = axis.config.max_speed;
    const double v = SoftLimit(axis, std::clamp(axis.requested_velocity, -cap, cap));

    if (v != 0.0) {
        s.control = ControlMode::Velocity;
        s.command_velocity = v;
        return;
    }
    // Pushing against a limit still cancels a Goto that leads away from it.
    if (axis.requested_velocity != 0.0 && s.control == ControlMode::Goto) {
        s.control = ControlMode::Velocity;
    }

    switch (s.control) {
        case ControlMode::Velocity:
            s.command_velocity = 0.0;  // decelerate (moteus ramps at accel_limit)
            if (s.online && std::abs(s.velocity) < config_.hold_entry_speed) EnterHold(axis);
            break;
        case ControlMode::Goto:
            s.command_velocity = 0.0;
            if (std::abs(s.position - s.target) < kGotoTolerance &&
                std::abs(s.velocity) < config_.hold_entry_speed) {
                s.control = ControlMode::Hold;  // keep the exact target as hold point
            }
            break;
        case ControlMode::Hold:
            break;
    }
}

MotorCommand Gimbal::MakeCommand(const Axis& axis) const {
    const AxisConfig& c = axis.config;
    const AxisState& s = axis.state;

    MotorCommand cmd;
    cmd.id = c.motor_id;
    cmd.bus = c.can_bus;
    cmd.kind = MotorCommand::Kind::Position;
    cmd.accel_limit = c.accel_limit;
    cmd.max_torque = c.max_torque;
    cmd.watchdog_s = config_.watchdog_timeout_s;

    switch (s.control) {
        case ControlMode::Velocity:
            // Pure velocity mode: no position target.
            cmd.position = std::numeric_limits<double>::quiet_NaN();
            cmd.velocity = c.direction * s.command_velocity;
            cmd.velocity_limit = c.max_speed;
            break;
        case ControlMode::Hold:
            cmd.position = c.direction * s.target;
            cmd.velocity = 0.0;
            cmd.velocity_limit = c.max_speed;
            break;
        case ControlMode::Goto:
            cmd.position = c.direction * s.target;
            cmd.velocity = 0.0;
            cmd.velocity_limit = c.goto_speed;
            break;
    }
    return cmd;
}

// Follows what moteus does with the command it has had for the last `dt`: ramp
// at accel_limit to the commanded velocity, or along a trapezoid to the target.
void Gimbal::AdvanceModel(Axis& axis, double dt) const {
    const AxisConfig& c = axis.config;
    const AxisState& s = axis.state;
    double& x = axis.model_position;
    double& v = axis.model_velocity;
    const double cap = s.control == ControlMode::Goto ? c.goto_speed : c.max_speed;
    const int steps = std::clamp(static_cast<int>(std::ceil(dt / 0.001)), 1, 1000);
    const double h = dt / steps;
    for (int i = 0; i < steps; ++i) {
        double want = s.command_velocity;
        if (s.control != ControlMode::Velocity) {
            const double left = s.target - x;
            const double speed = std::min({std::sqrt(2.0 * c.accel_limit * std::abs(left)),
                                           std::abs(left) / h, cap});
            want = std::copysign(speed, left);
        }
        v += std::clamp(want - v, -c.accel_limit * h, c.accel_limit * h);
        x += v * h;
    }
}

// Armed or not: is this reading possible, given the previous one?
void Gimbal::CheckReading(Axis& axis) {
    const AxisState& s = axis.state;
    if (!s.online) return;
    std::string why;
    // Disarmed, someone may be turning the axis: a quick turn during lost
    // replies is then reported too, which only costs a confirmation.
    const double travel = armed_ ? 1.5 * axis.config.max_speed * axis.seconds_since_reply : 0.0;
    const double moved = s.position - axis.last_position;
    if (std::abs(moved) > kMaxJumpRev + travel) {
        why = axis.config.name + " position jumped by " + std::to_string(moved) + " rev";
    } else if (armed_ && axis.replies_since_arm >= kArmingReplies && s.mode == motor_mode::kStopped) {
        why = axis.config.name + " motor controller restarted";
    }
    if (armed_ && axis.replies_since_arm < kArmingReplies) ++axis.replies_since_arm;
    if (std::isfinite(s.position)) axis.last_position = s.position;
    axis.seconds_since_reply = 0.0;
    if (why.empty()) return;
    position_lost_ = why;
    Trip(why);
}

std::string Gimbal::TakePositionLost() {
    std::string why;
    why.swap(position_lost_);
    return why;
}

void Gimbal::CheckSafety(Axis& axis) {
    const AxisState& s = axis.state;
    const AxisConfig& c = axis.config;

    if (!s.online) return;  // handled by missed-reply counting in Update()
    if (IsFaultMode(s.mode)) {
        Trip(c.name + " moteus fault code " + std::to_string(s.fault) + " (mode " +
             std::to_string(static_cast<int>(s.mode)) + ")");
        return;
    }
    if (!std::isfinite(s.position) || !std::isfinite(s.velocity)) {
        Trip(c.name + " reported an invalid position");
        return;
    }
    if (s.position < c.min_rev - config_.trip_margin_rev ||
        s.position > c.max_rev + config_.trip_margin_rev) {
        Trip(c.name + " exceeded travel limit (pos " + std::to_string(s.position) + " rev)");
        return;
    }
    const double slip = std::abs(axis.model_position - s.position);
    if (slip > config_.max_slip_rev) {
        Trip(c.name + " is not following (off by " + std::to_string(slip) + " rev); is it blocked?");
        return;
    }
    const bool fast = std::abs(s.velocity) > kOverspeedFactor * c.max_speed + kOverspeedOffset;
    axis.overspeed_replies = fast ? axis.overspeed_replies + 1 : 0;
    if (axis.overspeed_replies > kOverspeedReplies) {
        Trip(c.name + " too fast (" + std::to_string(s.velocity) + " rev/s)");
    }
}

// ---------------------------------------------------------------------
// Control cycle
// ---------------------------------------------------------------------

void Gimbal::Update(double dt_s) {
    const double dt = dt_s > 0.0 ? dt_s : 1.0 / config_.control_rate_hz;
    try {
        for (Axis* a : {&yaw_, &pitch_}) {
            a->seconds_since_reply += dt;
            if (armed_) AdvanceModel(*a, dt);
        }
        if (armed_) {
            StepAxis(yaw_);
            StepAxis(pitch_);
            Cycle({MakeCommand(yaw_), MakeCommand(pitch_)});
        } else {
            // Keep querying so telemetry stays live; motors stay stopped.
            CycleStop();
            for (Axis* a : {&yaw_, &pitch_}) {
                a->state.control = ControlMode::Hold;
                a->state.command_velocity = 0.0;
            }
        }
        for (Axis* a : {&yaw_, &pitch_}) {
            a->missed_replies = a->state.online ? 0 : a->missed_replies + 1;
        }

        for (Axis* a : {&yaw_, &pitch_}) {
            if (a->missed_replies > kMaxMissedReplies) Trip(a->config.name + " motor stopped replying");
            CheckReading(*a);
            CheckSafety(*a);
        }
        if (tripped_) {
            tripped_ = false;
            CycleStop();  // now, not one period later
        }
    } catch (...) {
        armed_ = false;
        throw;
    }
}

}  // namespace turret
