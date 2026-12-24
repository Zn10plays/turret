// Gimbal implementation. Read docs/gimbal.md first; the header explains the
// public contract, this file the mechanics.

#include "gimbal.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <thread>

#include "constants.h"

namespace moteus = mjbots::moteus;

namespace turret {

namespace {
// Lost replies tolerated before tripping (cycles; 20 @ 200 Hz = 100 ms).
constexpr int kMaxMissedReplies = 20;
// Goto counts as finished within this distance, rev.
constexpr double kGotoTolerance = 0.002;
// Soft-limit braking assumes only this fraction of accel_limit is available,
// leaving headroom for loop latency.
constexpr double kBrakeAccelFraction = 0.8;

bool IsFaultMode(moteus::Mode mode) {
    return mode == moteus::Mode::kFault || mode == moteus::Mode::kPositionTimeout;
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

GimbalConfig GimbalConfig::FromConstants() {
    namespace G = Constants::Gimbal;
    GimbalConfig c;
    c.relative_to_startup = G::LIMITS_RELATIVE_TO_STARTUP;
    c.trip_margin_rev = G::LIMIT_TRIP_MARGIN_REV;
    c.soft_limit_margin_rev = G::SOFT_LIMIT_MARGIN_REV;
    c.hold_entry_speed = G::HOLD_ENTRY_SPEED_REV_S;
    c.watchdog_timeout_s = G::WATCHDOG_TIMEOUT_S;


    c.yaw.name = "yaw";
    c.yaw.motor_id = G::YAW_MOTOR_ID;
    c.yaw.can_bus = G::YAW_CAN_BUS;
    c.yaw.direction = G::YAW_DIRECTION;
    c.yaw.min_rev = G::YAW_MIN_REV;
    c.yaw.max_rev = G::YAW_MAX_REV;
    c.yaw.max_speed = G::YAW_MAX_SPEED_REV_S;
    c.yaw.accel_limit = G::YAW_ACCEL_LIMIT_REV_S2;
    c.yaw.goto_speed = G::YAW_GOTO_SPEED_REV_S;
    c.yaw.max_torque = G::MAX_TORQUE_NM;

    c.pitch.name = "pitch";
    c.pitch.motor_id = G::PITCH_MOTOR_ID;
    c.pitch.can_bus = G::PITCH_CAN_BUS;
    c.pitch.direction = G::PITCH_DIRECTION;
    c.pitch.min_rev = G::PITCH_MIN_REV;
    c.pitch.max_rev = G::PITCH_MAX_REV;
    c.pitch.max_speed = G::PITCH_MAX_SPEED_REV_S;
    c.pitch.accel_limit = G::PITCH_ACCEL_LIMIT_REV_S2;
    c.pitch.goto_speed = G::PITCH_GOTO_SPEED_REV_S;
    c.pitch.max_torque = G::MAX_TORQUE_NM;
    return c;
}

// ---------------------------------------------------------------------
// Construction / transport
// ---------------------------------------------------------------------

Gimbal::Gimbal(const GimbalConfig& config) : config_(config) {
    using Transport = mjbots::pi3hat::Pi3HatMoteusTransport;
    Transport::Options toptions;
    // Tell the pi3hat which CAN-FD port each controller ID lives on.
    toptions.servo_map[config_.yaw.motor_id] = config_.yaw.can_bus;
    toptions.servo_map[config_.pitch.motor_id] = config_.pitch.can_bus;
    transport_ = std::make_shared<Transport>(toptions);

    // Fields we send in position-mode frames (everything else is ignored).
    auto make_controller = [this](const AxisConfig& a) {
        moteus::Controller::Options options;
        options.id = a.motor_id;
        options.transport = transport_;
        options.position_format.position = moteus::kFloat;
        options.position_format.velocity = moteus::kFloat;
        options.position_format.velocity_limit = moteus::kFloat;
        options.position_format.accel_limit = moteus::kFloat;
        options.position_format.maximum_torque = moteus::kFloat;
        options.position_format.watchdog_timeout = moteus::kFloat;
        return std::make_unique<moteus::Controller>(options);
    };

    yaw_.config = config_.yaw;
    pitch_.config = config_.pitch;
    yaw_.controller = make_controller(config_.yaw);
    pitch_.controller = make_controller(config_.pitch);
}

Gimbal::~Gimbal() {
    armed_ = false;
    try {
        Cycle({yaw_.controller->MakeStop(), pitch_.controller->MakeStop()});
    } catch (...) {
    }
}

// Send frames, wait for replies, decode them into AxisState (gimbal frame).
void Gimbal::Cycle(const std::vector<moteus::CanFdFrame>& commands) {
    replies_.clear();
    moteus::BlockingCallback cbk;
    transport_->Cycle(commands.data(), commands.size(), &replies_,
                      nullptr, nullptr, nullptr, cbk.callback());
    cbk.Wait();

    yaw_.state.online = false;
    pitch_.state.online = false;
    for (const auto& frame : replies_) {
        Axis* axis = nullptr;
        if (frame.source == yaw_.config.motor_id) axis = &yaw_;
        else if (frame.source == pitch_.config.motor_id) axis = &pitch_;
        if (!axis) continue;

        const auto r = moteus::Query::Parse(frame.data, frame.size);
        const double dir = axis->config.direction;
        AxisState& s = axis->state;
        s.online = true;
        s.mode = r.mode;
        s.fault = r.fault;
        s.position = dir * (r.position - axis->zero_offset);
        s.velocity = dir * r.velocity;
        s.torque = dir * r.torque;
        s.temperature = r.temperature;
        s.voltage = r.voltage;
    }
}

// ---------------------------------------------------------------------
// Lifecycle
// ---------------------------------------------------------------------

bool Gimbal::Initialize() {
    // Stop frames clear latched faults and give us positions.
    for (int attempt = 0; attempt < 10; ++attempt) {
        Cycle({yaw_.controller->MakeStop(), pitch_.controller->MakeStop()});
        if (yaw_.state.online && pitch_.state.online) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    for (Axis* a : {&yaw_, &pitch_}) {
        if (!a->state.online) {
            std::cerr << "[Gimbal] " << a->config.name << " motor (id " << a->config.motor_id
                      << ") not responding on CAN bus " << a->config.can_bus << "\n";
            return false;
        }
    }

    for (Axis* a : {&yaw_, &pitch_}) {
        // zero_offset is still 0 here, so position = direction * raw.
        const double raw = a->config.direction * a->state.position;
        if (config_.relative_to_startup) {
            a->zero_offset = raw;
            a->state.position = 0.0;
        }
        a->state.target = a->state.position;
        std::cout << "[Gimbal] " << a->config.name << " id " << a->config.motor_id
                  << " bus " << a->config.can_bus << " raw pos " << raw << " rev, limits [" << a->config.min_rev << ", "
                  << a->config.max_rev << "]"
                  << (config_.relative_to_startup ? " relative to start-up" : " absolute")
                  << "\n";
    }
    return true;
}

void Gimbal::Arm() {
    for (Axis* a : {&yaw_, &pitch_}) {
        const AxisState& s = a->state;
        if (!s.online) { Trip(a->config.name + " offline, cannot arm"); return; }
        if (s.position < a->config.min_rev - config_.trip_margin_rev ||
            s.position > a->config.max_rev + config_.trip_margin_rev) {
            Trip(a->config.name + " outside travel limits, cannot arm");
            return;
        }
    }
    for (Axis* a : {&yaw_, &pitch_}) {
        a->requested_velocity = 0.0;
        EnterHold(*a);  // start from where we are: no jump on arm
    }
    fault_message_.clear();
    armed_ = true;
}

void Gimbal::Disarm() { armed_ = false; }

void Gimbal::Trip(const std::string& why) {
    if (armed_ || fault_message_.empty()) fault_message_ = why;
    armed_ = false;
    Cycle({yaw_.controller->MakeStop(), pitch_.controller->MakeStop()});
}

// ---------------------------------------------------------------------
// Commands
// ---------------------------------------------------------------------

void Gimbal::SetVelocity(double yaw_rev_s, double pitch_rev_s) {
    yaw_.requested_velocity = yaw_rev_s;
    pitch_.requested_velocity = pitch_rev_s;
}

void Gimbal::SetTarget(double yaw_rev, double pitch_rev) {
    yaw_.state.target = std::clamp(yaw_rev, yaw_.config.min_rev, yaw_.config.max_rev);
    pitch_.state.target = std::clamp(pitch_rev, pitch_.config.min_rev, pitch_.config.max_rev);
    yaw_.state.control = ControlMode::Goto;
    pitch_.state.control = ControlMode::Goto;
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
    const double pos = axis.state.position;
    const double a = c.accel_limit * kBrakeAccelFraction;

    if (v > 0.0) {
        const double d = c.max_rev - config_.soft_limit_margin_rev - pos;
        v = d <= 0.0 ? 0.0 : std::min(v, std::sqrt(2.0 * a * d));
    } else if (v < 0.0) {
        const double d = pos - (c.min_rev + config_.soft_limit_margin_rev);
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

    switch (s.control) {
        case ControlMode::Velocity:
            s.command_velocity = 0.0;  // decelerate (moteus ramps at accel_limit)
            if (std::abs(s.velocity) < config_.hold_entry_speed) EnterHold(axis);
            break;
        case ControlMode::Goto:
            if (std::abs(s.position - s.target) < kGotoTolerance &&
                std::abs(s.velocity) < config_.hold_entry_speed) {
                s.control = ControlMode::Hold;  // keep the exact target as hold point
            }
            break;
        case ControlMode::Hold:
            break;
    }
}

moteus::CanFdFrame Gimbal::MakeCommand(const Axis& axis) {
    const AxisConfig& c = axis.config;
    const AxisState& s = axis.state;

    moteus::PositionMode::Command cmd;
    cmd.accel_limit = c.accel_limit;
    cmd.maximum_torque = c.max_torque;
    cmd.watchdog_timeout = config_.watchdog_timeout_s;

    switch (s.control) {
        case ControlMode::Velocity:
            // Pure velocity mode: no position target.
            cmd.position = std::numeric_limits<double>::quiet_NaN();
            cmd.velocity = c.direction * s.command_velocity;
            cmd.velocity_limit = c.max_speed;
            break;
        case ControlMode::Hold:
            cmd.position = axis.ToMotor(s.target);
            cmd.velocity = 0.0;
            cmd.velocity_limit = c.max_speed;
            break;
        case ControlMode::Goto:
            cmd.position = axis.ToMotor(s.target);
            cmd.velocity = 0.0;
            cmd.velocity_limit = c.goto_speed;
            break;
    }
    return axis.controller->MakePosition(cmd);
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
    if (s.position < c.min_rev - config_.trip_margin_rev ||
        s.position > c.max_rev + config_.trip_margin_rev) {
        Trip(c.name + " exceeded travel limit (pos " + std::to_string(s.position) + " rev)");
    }
}

// ---------------------------------------------------------------------
// Control cycle
// ---------------------------------------------------------------------

void Gimbal::Update() {
    if (armed_) {
        StepAxis(yaw_);
        StepAxis(pitch_);
        Cycle({MakeCommand(yaw_), MakeCommand(pitch_)});
    } else {
        // Keep querying so telemetry stays live; motors stay stopped.
        Cycle({yaw_.controller->MakeStop(), pitch_.controller->MakeStop()});
        for (Axis* a : {&yaw_, &pitch_}) {
            a->state.control = ControlMode::Hold;
            a->state.command_velocity = 0.0;
        }
    }

    for (Axis* a : {&yaw_, &pitch_}) {
        a->missed_replies = a->state.online ? 0 : a->missed_replies + 1;
    }
    if (!armed_) return;

    if (yaw_.missed_replies > kMaxMissedReplies) { Trip("yaw motor stopped replying"); return; }
    if (pitch_.missed_replies > kMaxMissedReplies) { Trip("pitch motor stopped replying"); return; }

    CheckSafety(yaw_);
    if (armed_) CheckSafety(pitch_);
}

}  // namespace turret
