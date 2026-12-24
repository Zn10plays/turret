#pragma once
// Two-axis (yaw / pitch) gimbal on mjbots moteus r4.11 controllers, talking
// over pi3hat CAN-FD ports (each axis can be on its own port). See docs/gimbal.md for the full description.
//
// Usage (one thread owns the Gimbal; it is not thread-safe):
//
//   turret::Gimbal gimbal(turret::GimbalConfig::FromConstants());
//   gimbal.Initialize();             // find motors, set zero reference
//   gimbal.Arm();                    // motors start holding position
//   loop at CONTROL_RATE_HZ:
//       gimbal.SetVelocity(yaw, pitch);   // rev/s, or SetTarget()/Home()
//       gimbal.Update();                  // talks to the motors
//   gimbal.Disarm();
//
// Units and frame: revolutions and rev/s of the gimbal output, positive =
// yaw right / pitch up (AxisConfig::direction maps that onto the motor). With
// relative_to_startup the pose at Initialize() is 0.
//
// Per axis, the gimbal is always in one of three control modes:
//   Hold      position held at a latched point (stick released)
//   Velocity  moteus velocity mode, ramped by accel_limit (stick moving)
//   Goto      moteus position mode toward a target (Home / SetTarget)
// Velocity commands always win over an unfinished Goto.
//
// Safety, regardless of who is commanding:
//   * velocity is capped to max_speed and slowed near the travel limits so
//     the axis can always stop before min_rev/max_rev (soft limits);
//   * targets are clamped to the travel limits;
//   * measured position past a limit + trip_margin, a moteus fault, or lost
//     CAN replies -> both motors stopped and the gimbal disarmed (a "trip");
//   * every command carries a watchdog timeout so moteus stops by itself if
//     this program dies.

#include <memory>
#include <string>
#include <vector>

#include "moteus.h"
#include "pi3hat_moteus_transport.h"

namespace turret {

struct AxisConfig {
    std::string name;
    int motor_id = 1;
    int can_bus = 1;                // pi3hat CAN-FD port the controller is on
    double direction = 1.0;         // +1 / -1: gimbal frame -> motor frame
    double min_rev = -0.5;          // travel limits, gimbal frame
    double max_rev = 0.5;
    double max_speed = 0.3;         // rev/s, cap on any velocity command
    double accel_limit = 1.0;       // rev/s^2, moteus ramp + soft-limit braking
    double goto_speed = 0.15;       // rev/s for SetTarget()/Home()
    double max_torque = 1.0;        // Nm
};

struct GimbalConfig {
    AxisConfig yaw;
    AxisConfig pitch;
    bool relative_to_startup = true;
    double trip_margin_rev = 0.03;
    double soft_limit_margin_rev = 0.01;
    double hold_entry_speed = 0.02;  // rev/s, below this a stopped axis latches Hold
    double watchdog_timeout_s = 0.1;

    // Build from include/constants.h.
    static GimbalConfig FromConstants();
};

enum class ControlMode { Hold, Velocity, Goto };
const char* ToString(ControlMode mode);

struct AxisState {
    bool online = false;            // got a reply in the last Update()
    mjbots::moteus::Mode mode = mjbots::moteus::Mode::kStopped;  // moteus' own mode
    int fault = 0;
    double position = 0.0;          // gimbal frame, rev
    double velocity = 0.0;          // gimbal frame, rev/s (measured)
    double torque = 0.0;            // Nm
    double temperature = 0.0;       // C
    double voltage = 0.0;           // V

    ControlMode control = ControlMode::Hold;
    double command_velocity = 0.0;  // what was sent after caps / soft limits
    double target = 0.0;            // Hold point or Goto target
};

class Gimbal {
public:
    // Opens the pi3hat. Throws std::runtime_error if the hat is unavailable.
    explicit Gimbal(const GimbalConfig& config);
    ~Gimbal();  // stops both motors

    // Stops both motors, queries them and sets the zero reference.
    // Returns false if either motor does not answer.
    bool Initialize();

    // Arm: start holding the current position. Refused (and fault_message()
    // set) if a motor is offline or outside its limits.
    void Arm();
    // Disarm: motors stopped (free to move by hand).
    void Disarm();
    bool armed() const { return armed_; }

    // Commands. They take effect on the next Update().
    // Velocity in rev/s, gimbal frame. 0 -> decelerate, then hold.
    void SetVelocity(double yaw_rev_s, double pitch_rev_s);
    // Absolute position, gimbal frame, clamped to the travel limits.
    void SetTarget(double yaw_rev, double pitch_rev);
    void Home() { SetTarget(0.0, 0.0); }

    // One control cycle: send commands (or stop frames when disarmed), read
    // replies, run safety checks. Call at a steady rate; it also feeds the
    // moteus watchdog.
    void Update();

    const AxisState& yaw() const { return yaw_.state; }
    const AxisState& pitch() const { return pitch_.state; }
    const GimbalConfig& config() const { return config_; }
    // Reason for the last trip or refused Arm(); empty if none.
    const std::string& fault_message() const { return fault_message_; }

private:
    struct Axis {
        AxisConfig config;
        std::unique_ptr<mjbots::moteus::Controller> controller;
        double zero_offset = 0.0;       // raw motor rev at gimbal 0
        double requested_velocity = 0.0;
        int missed_replies = 0;
        AxisState state;

        double ToMotor(double gimbal_rev) const { return config.direction * gimbal_rev + zero_offset; }
    };

    void StepAxis(Axis& axis);
    double SoftLimit(const Axis& axis, double velocity) const;
    mjbots::moteus::CanFdFrame MakeCommand(const Axis& axis);
    void Cycle(const std::vector<mjbots::moteus::CanFdFrame>& commands);
    void CheckSafety(Axis& axis);
    void Trip(const std::string& why);
    void EnterHold(Axis& axis);

    GimbalConfig config_;
    std::shared_ptr<mjbots::pi3hat::Pi3HatMoteusTransport> transport_;
    Axis yaw_;
    Axis pitch_;
    bool armed_ = false;
    std::string fault_message_;
    std::vector<mjbots::moteus::CanFdFrame> replies_;
};

}  // namespace turret
