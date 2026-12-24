#pragma once
// MotorCommand / MotorReply <-> moteus CAN-FD frames. Pure functions, so they
// can be tested without a pi3hat. Only built with TURRET_WITH_MOTEUS.

#include <cstdint>

#include "turret/motion/motor_bus.h"

namespace turret {

struct MoteusFrame {
    uint32_t arbitration_id = 0;
    int bus = 0;                      // pi3hat port, 1-5
    uint8_t data[64] = {};
    uint8_t size = 0;
    bool reply_required = false;
    uint8_t expected_reply_size = 0;  // the pi3hat derives its wait time from this
};

// Every frame also queries mode, position, velocity, torque, voltage,
// temperature and fault. Throws std::runtime_error for an impossible id / bus.
MoteusFrame EncodeMoteusCommand(const MotorCommand& command);

// True (and *reply filled) if `frame` is the answer to `command`: from that
// motor, to us, on that motor's bus.
bool DecodeMoteusReply(const MoteusFrame& frame, const MotorCommand& command, MotorReply* reply);

}  // namespace turret
