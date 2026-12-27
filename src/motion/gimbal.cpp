// Gimbal implementation. Read docs/reference.md first; the header explains the
// public contract, this file the mechanics.

#include "turret/motion/gimbal.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <thread>
#include <utility>

#include "turret/core/log.h"

namespace turret {

namespace {
// Lost replies tolerated before tripping (cycles; 20 @ 200 Hz = 100 ms).
constexpr int kMaxMissedReplies = 20;
// Goto and Aim count as finished within this distance, rev.
constexpr double kGotoTolerance = 0.002;
// An aiming axis may always creep, or it would stop short of an aim point close
// to a limit. It still ends at the aim point.
constexpr double kAimCreep = 0.005;
// An aim point may move at this share of max_speed. With none left to catch up
// or turn back, moteus runs on instead.
constexpr double kAimShare = 0.9;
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
// travel, but never by more than half the smallest step the position can be off
// by after the controller restarts (1/gear_ratio).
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
        case ControlMode::Aim: return "aim";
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
        a->nudge = 0.0;
        a->aim_renewed = false;
        EnterHold(*a);  // start from where we are: no jump on arm
        a->model_position = a->model_at_reply = a->state.position;
        a->model_velocity = 0.0;
        a->sent = {a->state.target, 0.0, a->config.max_speed};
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
    for (Axis* a : {&yaw_, &pitch_}) {
        a->state.control = ControlMode::Goto;
        a->nudge = 0.0;
        a->aim_renewed = false;
    }
}

void Gimbal::NudgeAim(double dyaw_rev, double dpitch_rev) {
    if (!armed_ || !std::isfinite(dyaw_rev) || !std::isfinite(dpitch_rev)) return;
    yaw_.nudge += dyaw_rev;
    pitch_.nudge += dpitch_rev;
    for (Axis* a : {&yaw_, &pitch_}) {
        if (a->nudge != 0.0) a->requested_velocity = 0.0;
    }
}

void Gimbal::SetAim(double yaw_rev, double pitch_rev, double yaw_vel, double pitch_vel) {
    if (!armed_ || !std::isfinite(yaw_rev) || !std::isfinite(pitch_rev)) return;
    yaw_.aim_position = yaw_rev;
    pitch_.aim_position = pitch_rev;
    yaw_.aim_velocity = std::isfinite(yaw_vel) ? yaw_vel : 0.0;
    pitch_.aim_velocity = std::isfinite(pitch_vel) ? pitch_vel : 0.0;
    for (Axis* a : {&yaw_, &pitch_}) {
        a->requested_velocity = 0.0;
        a->nudge = 0.0;
        a->aim_renewed = true;
    }
}

void Gimbal::Brake() {
    for (Axis* a : {&yaw_, &pitch_}) {
        a->requested_velocity = 0.0;
        a->nudge = 0.0;
        a->aim_renewed = false;
        // Velocity mode at zero decelerates, then latches Hold by itself.
        if (a->state.control == ControlMode::Goto || a->state.control == ControlMode::Aim) {
            a->state.control = ControlMode::Velocity;
            a->state.command_velocity = 0.0;
        }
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
    // An aiming axis catches up with its aim point, so the velocity sent along
    // is not the speed it was told to have; the model is.
    const bool aim = axis.state.control == ControlMode::Aim;
    const double now = axis.state.velocity;
    const double told = aim ? axis.model_velocity : axis.state.command_velocity;
    // While replies are missing the axis keeps moving: assume it did as told,
    // or it could be well past the braking point before the trip.
    const double unseen = axis.missed_replies == 0 ? 0.0
                          : aim ? axis.model_position - axis.model_at_reply
                                : told * axis.missed_replies / config_.control_rate_hz;
    const double pos = axis.state.position + unseen;
    const double a = c.accel_limit * kBrakeAccelFraction;
    const double latency = kBrakeLatencyCycles / config_.control_rate_hz;
    // A velocity is carried on with if this program stalls; an aiming axis stops
    // at its aim point by itself.
    const auto most = [&](double room) { return aim ? std::sqrt(2.0 * a * room) : RunOnSpeed(axis, room); };

    if (v > 0.0) {
        const double d = c.max_rev - config_.soft_limit_margin_rev - pos -
                         std::max({now, told, 0.0}) * latency;
        v = d <= 0.0 ? 0.0 : std::min(v, most(d));
    } else if (v < 0.0) {
        const double d = pos - (c.min_rev + config_.soft_limit_margin_rev) -
                         std::max({-now, -told, 0.0}) * latency;
        v = d <= 0.0 ? 0.0 : std::max(v, -most(d));
    }
    return v;
}

// The mouse moved. The aim point may run ahead of where moteus is steering the
// axis by aim_max_lead_rev, so that it stops soon after the mouse, but never has
// to be closer than the axis can stop. Measured against the model, not the axis:
// a blocked axis must still get far enough behind to trip.
void Gimbal::ApplyNudge(Axis& axis, double nudge) {
    const AxisConfig& c = axis.config;
    AxisState& s = axis.state;
    const double at = axis.model_position, v = axis.model_velocity;
    const double rest = at + v * std::abs(v) / (2.0 * c.accel_limit);
    const bool has_target = s.control == ControlMode::Hold ||
                            (s.control == ControlMode::Aim && !axis.aim_streamed);
    const double from = has_target ? s.target : rest;

    double to = std::clamp(from + nudge, std::min(at - config_.aim_max_lead_rev, rest),
                           std::max(at + config_.aim_max_lead_rev, rest));
    // Inside the soft limit margin already (Goto and the stick can end there):
    // no further out, but not pushed back in either.
    const double low = c.min_rev + config_.soft_limit_margin_rev;
    const double high = c.max_rev - config_.soft_limit_margin_rev;
    to = std::clamp(to, std::min(low, from), std::max(high, from));
    s.target = std::clamp(to, c.min_rev, c.max_rev);
    s.command_velocity = 0.0;
    s.control = ControlMode::Aim;
    axis.aim_streamed = false;
}

// The speed from which the axis stops within `room` even if this program goes
// quiet: moteus carries on with its last command until the watchdog ends it, and
// brakes only then. v * t + v^2 / 2a = room.
double Gimbal::RunOnSpeed(const Axis& axis, double room) const {
    const double a = axis.config.accel_limit * kBrakeAccelFraction;
    const double t = config_.watchdog_timeout_s;
    return a * (std::sqrt(t * t + 2.0 * std::max(room, 0.0) / a) - t);
}

// moteus moves toward the aim point at up to aim_speed_limit and arrives there
// at command_velocity. Both must leave room to stop before the travel limit.
void Gimbal::LimitAim(Axis& axis) {
    const AxisConfig& c = axis.config;
    AxisState& s = axis.state;
    double low = c.min_rev + config_.soft_limit_margin_rev;
    double high = c.max_rev - config_.soft_limit_margin_rev;
    if (low > high) low = high = 0.5 * (c.min_rev + c.max_rev);  // tiny range
    if (axis.aim_streamed) {
        const double inside = std::clamp(s.target, low, high);
        const double most = std::min(kAimShare * c.max_speed,
                                     RunOnSpeed(axis, s.command_velocity > 0.0 ? high - inside : inside - low));
        // Outside: wait at the edge until the target is back.
        s.command_velocity = inside != s.target ? 0.0
            : std::clamp(s.command_velocity, -most, most);
        s.target = inside;
    }

    const double at = axis.model_position;
    const bool up = s.target >= at;
    double most = std::abs(SoftLimit(axis, up ? c.max_speed : -c.max_speed));
    // A nudged aim point stands still, so moteus stops there by itself. One that
    // moves would be overrun.
    if (axis.aim_streamed) {
        most = std::min(most, RunOnSpeed(axis, up ? high - std::max(at, s.position)
                                                  : std::min(at, s.position) - low));
    }
    axis.aim_speed_limit = std::max(most, std::min(kAimCreep, c.max_speed));
}

// Mode transitions:
//   any  -> Velocity   when the (capped, soft-limited) velocity is non-zero
//   any  -> Aim        when the aim point was nudged or renewed
//   Velocity -> Hold   when the command is 0 and the axis has slowed down
//   Goto -> Hold       when the target is reached
//   Aim  -> Hold       the same, if it came from a mouse
//   Aim  -> Velocity   when a streamed target was not renewed
void Gimbal::StepAxis(Axis& axis) {
    AxisState& s = axis.state;
    const double cap = axis.config.max_speed;
    const double v = SoftLimit(axis, std::clamp(axis.requested_velocity, -cap, cap));
    const double nudge = std::exchange(axis.nudge, 0.0);
    const bool renewed = std::exchange(axis.aim_renewed, false);

    if (v != 0.0) {
        s.control = ControlMode::Velocity;
        s.command_velocity = v;
        return;
    }
    const bool arrived = s.online && std::abs(s.position - s.target) < kGotoTolerance &&
                         std::abs(s.velocity) < config_.hold_entry_speed;
    if (axis.requested_velocity != 0.0) {
        // Pushing against a limit still cancels a Goto that leads away from it.
        if (s.control != ControlMode::Hold) s.control = ControlMode::Velocity;
    } else if (renewed) {
        s.control = ControlMode::Aim;
        axis.aim_streamed = true;
        s.target = axis.aim_position;
        s.command_velocity = axis.aim_velocity;
    } else if (nudge != 0.0) {
        ApplyNudge(axis, nudge);
    } else if (s.control == ControlMode::Aim && axis.aim_streamed && !arrived) {
        s.control = ControlMode::Velocity;
    }

    switch (s.control) {
        case ControlMode::Velocity:
            s.command_velocity = 0.0;  // decelerate (moteus ramps at accel_limit)
            if (s.online && std::abs(s.velocity) < config_.hold_entry_speed) EnterHold(axis);
            break;
        case ControlMode::Aim:
            if (arrived && !renewed && nudge == 0.0) {
                s.control = ControlMode::Hold;
                s.command_velocity = 0.0;
                break;
            }
            LimitAim(axis);
            break;
        case ControlMode::Goto:
            s.command_velocity = 0.0;
            if (arrived) s.control = ControlMode::Hold;  // keep the exact target as hold point
            break;
        case ControlMode::Hold:
            break;
    }
}

MotorCommand Gimbal::MakeCommand(Axis& axis) const {
    const AxisConfig& c = axis.config;
    const AxisState& s = axis.state;

    switch (s.control) {
        case ControlMode::Velocity:
            // Pure velocity mode: no position target.
            axis.sent = {std::numeric_limits<double>::quiet_NaN(), s.command_velocity, c.max_speed};
            break;
        case ControlMode::Hold:
            axis.sent = {s.target, 0.0, c.max_speed};
            break;
        case ControlMode::Goto:
            axis.sent = {s.target, 0.0, c.goto_speed};
            break;
        case ControlMode::Aim:
            axis.sent = {s.target, s.command_velocity, axis.aim_speed_limit};
            break;
    }

    MotorCommand cmd;
    cmd.id = c.motor_id;
    cmd.bus = c.can_bus;
    cmd.kind = MotorCommand::Kind::Position;
    cmd.position = c.direction * axis.sent.position;
    cmd.velocity = c.direction * axis.sent.velocity;
    cmd.velocity_limit = axis.sent.velocity_limit;
    cmd.accel_limit = c.accel_limit;
    cmd.max_torque = c.max_torque;
    cmd.watchdog_s = config_.watchdog_timeout_s;
    return cmd;
}

// Follows what moteus does with the command it has had for the last `dt`: ramp
// at accel_limit to the commanded velocity, or along a trapezoid to the target,
// which itself moves on at the commanded velocity.
void Gimbal::AdvanceModel(Axis& axis, double dt) const {
    const double accel = axis.config.accel_limit;
    double& x = axis.model_position;
    double& v = axis.model_velocity;
    double target = axis.sent.position;
    const double cap = axis.sent.velocity_limit;
    const double velocity = std::clamp(axis.sent.velocity, -cap, cap);
    const int steps = std::clamp(static_cast<int>(std::ceil(dt / 0.001)), 1, 1000);
    const double h = dt / steps;
    for (int i = 0; i < steps; ++i) {
        double want = velocity;
        if (!std::isnan(target)) {
            const double left = target - x;
            const double closing = std::min(std::sqrt(2.0 * accel * std::abs(left)), std::abs(left) / h);
            want = std::clamp(velocity + std::copysign(closing, left), -cap, cap);
            target += velocity * h;
        }
        v += std::clamp(want - v, -accel * h, accel * h);
        x += v * h;
    }
}

// Armed or not: is this reading possible, given the previous one?
void Gimbal::CheckReading(Axis& axis, std::string* lost) {
    const AxisState& s = axis.state;
    if (!s.online) return;
    std::string why;
    // Disarmed, someone may be turning the axis: a quick turn during lost
    // replies is then reported too, which only costs a confirmation.
    const double travel = armed_ ? 1.5 * axis.config.max_speed * axis.seconds_since_reply : 0.0;
    const double moved = s.position - axis.last_position;
    if (std::abs(moved) > std::min(kMaxJumpRev, 0.5 / axis.config.gear_ratio) + travel) {
        why = axis.config.name + " position jumped by " + std::to_string(moved) + " rev";
    } else if (armed_ && axis.replies_since_arm >= kArmingReplies && s.mode == motor_mode::kStopped) {
        why = axis.config.name + " motor controller restarted";
    }
    if (armed_ && axis.replies_since_arm < kArmingReplies) ++axis.replies_since_arm;
    if (std::isfinite(s.position)) axis.last_position = s.position;
    axis.seconds_since_reply = 0.0;
    axis.model_at_reply = axis.model_position;
    if (why.empty()) return;
    *lost = why;
    Trip(why);
}

PositionLost Gimbal::TakePositionLost() { return std::exchange(position_lost_, {}); }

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
            CheckReading(*a, a == &yaw_ ? &position_lost_.yaw : &position_lost_.pitch);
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
