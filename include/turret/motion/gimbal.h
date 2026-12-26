#pragma once
// Two-axis (yaw / pitch) gimbal logic: modes, soft limits and safety trips on
// top of a MotorBus. See docs/reference.md.
//
// Usage (one thread owns the Gimbal; it is not thread-safe):
//
//   turret::Gimbal gimbal(config, bus);
//   gimbal.Initialize();             // find motors
//   gimbal.Arm();                    // motors start holding position
//   loop at a steady rate:
//       gimbal.SetVelocity(yaw, pitch);   // rev/s, or SetTarget()/Home(),
//                                         // NudgeAim(), SetAim()
//       gimbal.Update();                  // talks to the motors
//   gimbal.Disarm();
//
// Initialize() and Update() pass on the bus's exception if the bus fails; the
// gimbal is then disarmed and must be rebuilt on a fresh bus. No other method
// touches the bus.
//
// Units and frame: revolutions and rev/s of the gimbal output, positive =
// yaw right / pitch up (AxisConfig::direction maps that onto the motor).
// Positions are absolute (0 = moteus zero), so limits do not move when the
// service restarts.
//
// Per axis, the gimbal is always in one of four control modes:
//   Hold      position held at a latched point (stick released)
//   Velocity  moteus velocity mode, ramped by accel_limit (stick moving)
//   Goto      moteus position mode toward a target (Home / SetTarget)
//   Aim       the same toward a target that moves (NudgeAim / SetAim), at up
//             to max_speed
// Velocity commands always win over an unfinished Goto or Aim, and Brake()
// cancels both.
//
// Safety, regardless of who is commanding:
//   * velocity is capped to max_speed and slowed near the travel limits so
//     the axis can always stop before min_rev/max_rev (soft limits);
//   * targets are clamped to the travel limits. An aim point also keeps the
//     soft limit margin, and slows down before it like the axis does;
//   * measured position past a limit + trip_margin, a moteus fault, or lost
//     CAN replies -> both motors stopped and the gimbal disarmed (a "trip");
//   * the axis not where moteus is steering it (blocked), or much too fast,
//     also trips: moteus would otherwise wind up and lunge when it comes free;
//   * a motor that restarted by itself, or whose position jumped, trips and is
//     reported by TakePositionLost(): it may no longer know where it is;
//   * every command carries a watchdog timeout so moteus stops by itself if
//     this program dies.

#include <memory>
#include <string>
#include <vector>

#include "turret/motion/motor_bus.h"

namespace turret {

// No configuration can widen travel beyond this (test bed constraint).
inline constexpr double kHardTravelLimitRev = 0.5;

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
    // Motor turns per turn of the axis. After a power cycle the position is only
    // known up to a multiple of 1/gear_ratio rev.
    double gear_ratio = 8.0;
    // The axis is always near zero when its controller powers up, so a reading
    // within half such a step of zero can be trusted then.
    bool starts_near_zero = false;
};

struct GimbalConfig {
    AxisConfig yaw;
    AxisConfig pitch;
    double trip_margin_rev = 0.03;
    double soft_limit_margin_rev = 0.01;
    double max_slip_rev = 0.1;       // measured vs. intended position, trips beyond
    // How far a mouse may pull the aim point ahead of where the axis is being
    // steered to. An axis that can't stop within this may go as far as it needs.
    double aim_max_lead_rev = 0.08;
    double hold_entry_speed = 0.02;  // rev/s, below this a stopped axis latches Hold
    double watchdog_timeout_s = 0.1;
    double control_rate_hz = 200.0;
};

enum class ControlMode { Hold, Velocity, Goto, Aim };
const char* ToString(ControlMode mode);

struct AxisState {
    bool online = false;            // got a reply in the last Update()
    int mode = motor_mode::kStopped;  // raw moteus mode
    int fault = 0;
    double position = 0.0;          // gimbal frame, rev
    double velocity = 0.0;          // gimbal frame, rev/s (measured)
    double torque = 0.0;            // Nm
    double temperature = 0.0;       // C
    double voltage = 0.0;           // V

    ControlMode control = ControlMode::Hold;
    double command_velocity = 0.0;  // what was sent after caps / soft limits
    double target = 0.0;            // Hold point, Goto target or aim point
};

// Why the readings of an axis can no longer be trusted; empty if they can.
struct PositionLost {
    std::string yaw, pitch;
    bool empty() const { return yaw.empty() && pitch.empty(); }
};

class Gimbal {
public:
    // `bus` must outlive the Gimbal. Travel limits are clamped to
    // kHardTravelLimitRev here as well as in the config loader.
    Gimbal(const GimbalConfig& config, MotorBus& bus);
    ~Gimbal();  // stops both motors

    // Stops both motors and queries them, 50 ms between attempts.
    // Returns false (see fault_message()) if either motor does not answer.
    bool Initialize(int attempts = 10);

    // Arm: start holding the current position. Refused (and fault_message()
    // set) if a motor is offline or outside its limits. No effect when armed.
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
    // Move the aim point by this much, like a mouse. Starts from the present
    // target, or from where the axis would come to rest if it is moving. An
    // axis with a difference of 0 carries on with what it does.
    void NudgeAim(double dyaw_rev, double dpitch_rev);
    // Point at a target that is at (yaw, pitch) and moves at (yaw_vel,
    // pitch_vel). To be renewed before every Update(): without, both axes
    // decelerate and hold. Both are ignored while disarmed.
    void SetAim(double yaw_rev, double pitch_rev, double yaw_vel, double pitch_vel);
    // Drop any velocity or unfinished Goto / Aim: decelerate, then hold.
    void Brake();

    // One control cycle: send commands (or stop frames when disarmed), read
    // replies, run safety checks. Call at a steady rate; it also feeds the
    // moteus watchdog. `dt_s`: measured time since the last call; 0 = exactly
    // one period of control_rate_hz.
    void Update(double dt_s = 0.0);

    // Why position readings can no longer be trusted, once; else empty.
    PositionLost TakePositionLost();

    const AxisState& yaw() const { return yaw_.state; }
    const AxisState& pitch() const { return pitch_.state; }
    const GimbalConfig& config() const { return config_; }
    // Both motors replied recently (armed or not).
    bool responding() const;
    // responding(), and neither motor reports a fault.
    bool healthy() const;
    // Reason for the last trip or refused Arm(); empty if none.
    const std::string& fault_message() const { return fault_message_; }

private:
    // The last command, gimbal frame. position NaN: velocity only.
    struct Sent { double position = 0, velocity = 0, velocity_limit = 0; };

    struct Axis {
        AxisConfig config;
        double requested_velocity = 0.0;
        // Asked for since the last Update().
        double nudge = 0.0;
        bool aim_renewed = false;
        double aim_position = 0.0, aim_velocity = 0.0;

        bool aim_streamed = false;     // Aim comes from SetAim(), not NudgeAim()
        double aim_speed_limit = 0.0;
        Sent sent;
        int missed_replies = 0;
        AxisState state;
        double last_position = 0.0;    // from the last reply
        double seconds_since_reply = 0.0;
        // Where moteus is steering to right now ("control position"): it ramps
        // along whether or not the axis follows.
        double model_position = 0.0, model_velocity = 0.0;
        double model_at_reply = 0.0;   // model_position at the last reply
        int replies_since_arm = 0;
        int overspeed_replies = 0;
    };

    void StepAxis(Axis& axis);
    void ApplyNudge(Axis& axis, double nudge);
    void LimitAim(Axis& axis);
    double SoftLimit(const Axis& axis, double velocity) const;
    double RunOnSpeed(const Axis& axis, double room) const;
    MotorCommand MakeCommand(Axis& axis) const;
    void Cycle(const std::vector<MotorCommand>& commands);
    void CycleStop();
    void AdvanceModel(Axis& axis, double dt) const;
    void CheckReading(Axis& axis, std::string* lost);
    void CheckSafety(Axis& axis);
    void Trip(const std::string& why);
    void EnterHold(Axis& axis);

    GimbalConfig config_;
    MotorBus& bus_;
    Axis yaw_;
    Axis pitch_;
    bool armed_ = false;
    bool tripped_ = false;  // stop frames still to be sent for this trip
    std::string fault_message_;
    PositionLost position_lost_;
    std::vector<MotorReply> replies_;
};

}  // namespace turret
