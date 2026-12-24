#include "turret/motion/moteus_frames.h"

#include <stdexcept>
#include <string>

#include "moteus_protocol.h"

namespace moteus = mjbots::moteus;

namespace turret {

// Same bytes as moteus::Controller::MakeStop / MakePosition with default query
// (tests/test_moteus_frames.cpp compares them), without a Controller around.
MoteusFrame EncodeMoteusCommand(const MotorCommand& c) {
    if (c.id < 1 || c.id > 126) throw std::runtime_error("invalid motor id " + std::to_string(c.id));
    if (c.bus < 1 || c.bus > 5) throw std::runtime_error("invalid CAN bus " + std::to_string(c.bus));

    MoteusFrame f;
    f.bus = c.bus;
    f.reply_required = true;
    f.arbitration_id = 0x8000u | static_cast<uint32_t>(c.id);  // source 0 (us), reply wanted

    moteus::WriteCanData write(f.data, &f.size);
    if (c.kind == MotorCommand::Kind::Stop) {
        moteus::StopMode::Make(&write, {}, {});
    } else {
        moteus::PositionMode::Command cmd;
        cmd.position = c.position;
        cmd.velocity = c.velocity;
        cmd.velocity_limit = c.velocity_limit;
        cmd.accel_limit = c.accel_limit;
        cmd.maximum_torque = c.max_torque;
        cmd.watchdog_timeout = c.watchdog_s;
        moteus::PositionMode::Format fmt;
        fmt.position = moteus::kFloat;
        fmt.velocity = moteus::kFloat;
        fmt.velocity_limit = moteus::kFloat;
        fmt.accel_limit = moteus::kFloat;
        fmt.maximum_torque = moteus::kFloat;
        fmt.watchdog_timeout = moteus::kFloat;
        moteus::PositionMode::Make(&write, cmd, fmt);
    }
    f.expected_reply_size = moteus::Query::Make(&write, moteus::Query::Format());
    return f;
}

bool DecodeMoteusReply(const MoteusFrame& f, const MotorCommand& c, MotorReply* reply) {
    const uint32_t from_motor = static_cast<uint32_t>(c.id) << 8;  // destination 0, no prefix
    if (f.arbitration_id != from_motor || f.bus != c.bus || f.size == 0) return false;
    const auto r = moteus::Query::Parse(f.data, f.size);
    reply->id = c.id;
    reply->mode = static_cast<int>(r.mode);
    reply->fault = r.fault;
    reply->position = r.position;
    reply->velocity = r.velocity;
    reply->torque = r.torque;
    reply->temperature = r.temperature;
    reply->voltage = r.voltage;
    return true;
}

}  // namespace turret
