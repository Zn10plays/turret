#pragma once
// The gimbal's view of the motors. MoteusBus is the real one, SimMotorBus the
// simulated one. Raw motor frame: revolutions and rev/s of the gimbal output
// as moteus reports them, no direction or offset applied.

#include <memory>
#include <string>
#include <vector>

namespace turret {

struct MotorCommand {
    enum class Kind { Stop, Position };
    int id = 0;
    int bus = 1;
    Kind kind = Kind::Stop;
    // Kind::Position (moteus position mode). position = NaN -> pure velocity.
    double position = 0, velocity = 0;
    double velocity_limit = 0, accel_limit = 0, max_torque = 0;
    double watchdog_s = 0.1;
};

// Raw moteus mode numbers we care about.
namespace motor_mode {
inline constexpr int kStopped = 0, kFault = 1, kPosition = 10, kPositionTimeout = 11;
}

struct MotorReply {
    int id = 0;
    int mode = 0, fault = 0;
    double position = 0, velocity = 0, torque = 0, temperature = 0, voltage = 0;
};

class MotorBus {
public:
    virtual ~MotorBus() = default;
    // Send every command and collect whatever replies arrive (a silent motor
    // is simply missing). Throws std::runtime_error if the bus itself fails;
    // the bus must then be destroyed and reopened.
    virtual void Cycle(const std::vector<MotorCommand>& commands,
                       std::vector<MotorReply>* replies) = 0;
};

// Open the bus for a motion.driver value: "moteus" or "sim". Throws
// std::runtime_error with a readable reason if it cannot ("none", unknown
// driver, built without moteus, no pi3hat, hat in use, ...).
std::unique_ptr<MotorBus> OpenMotorBus(const std::string& driver);

}  // namespace turret
