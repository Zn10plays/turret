#pragma once
// Shared state: each module publishes its own part, anyone may read a copy.
// This and the command types (commands.h) are the only coupling between
// modules. Plain data only: no pointers, no hardware types.

#include <chrono>
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

namespace turret {

// Unavailable: motors/pi3hat not reachable, retrying in the background.
// Safe: motors stopped. Fault: tripped, see `fault`; Arm() re-arms if possible.
// OnLoan: hardware lent to another process (turretctl borrow).
enum class MotionState { Unavailable, Safe, Armed, Fault, OnLoan };
const char* ToString(MotionState s);

enum class SourceId { None, Ps4, Web, Tracker };
const char* ToString(SourceId s);

struct AxisStatus {
    bool online = false;
    double position = 0, velocity = 0, torque = 0;   // rev, rev/s, Nm
    double temperature = 0, voltage = 0;             // C, V
    double command_velocity = 0, target = 0;         // rev/s, rev
    double min_rev = -0.5, max_rev = 0.5;
    std::string control = "hold";                    // hold / vel / goto / aim
    int motor_mode = 0, motor_fault = 0;             // raw moteus values
};

// The launcher's trigger motor.
struct TriggerStatus {
    std::string driver = "none"; // sysfs / sim / none
    bool available = false;      // the output can be driven
    std::string error;           // why not
    double value = 0;            // how far the trigger is pressed, 0..1
    double duty = 0;             // what the PWM output is set to
    SourceId source = SourceId::None;   // who presses it
};

struct MotionStatus {
    MotionState state = MotionState::Unavailable;
    std::string fault;           // why Unavailable / Fault; in Safe: a refused arm or
                                 // why it was disarmed. May be set in any state.
    std::string loaned_to;       // when OnLoan
    std::string confirm_position;  // non-empty: why the position must be confirmed
                                 // before the gimbal can be armed
    bool simulated = false;
    AxisStatus yaw, pitch;
    TriggerStatus trigger;
    SourceId active_source = SourceId::None;
    double loop_hz = 0;          // measured
    double loop_worst_ms = 0;    // longest cycle in the last second
    uint64_t overruns = 0;
};

struct Ps4Status {
    bool enabled = false;
    bool connected = false;
    std::string device;
};

enum class CameraState { Absent, Idle, Streaming, Error };
const char* ToString(CameraState s);

struct RoiStatus { int width = 0, height = 0, offset_x = 0, offset_y = 0; };

struct CameraStatus {
    std::string name;            // "left" / "right"
    CameraState state = CameraState::Absent;
    std::string error;
    std::string model, serial;
    int sensor_width = 0, sensor_height = 0;
    RoiStatus roi;
    double exposure_us = 0, gain_db = 0;
    bool auto_exposure = false;
    bool upside_down = false;    // mounted so; pictures and positions are turned upright
    double fps = 0, max_fps = 0, frame_rate_limit = 0;   // limit 0 = max
    uint64_t frames = 0, dropped = 0;
};

struct VisionStatus {
    bool enabled = false;        // camera support on in the config
    bool simulated = false;
    bool want_streaming = false; // the on/off switch
    std::string loaned_to;       // non-empty while lent out
    std::string mode = "none";   // none / mono / stereo
    std::string sync = "none";   // none / cable / software / not-synced
    double pair_hz = 0, skew_ms = 0;
    std::string preset;          // last preset applied; empty after manual edits
    std::vector<std::string> presets;
    std::vector<CameraStatus> cameras;   // always left then right
    std::string last_snapshot;   // file name
};

// Off: no target. Acquire: just selected. Track: following. Coast: target lost
// for a moment, moving on as predicted. Reacquire: searching a wider area.
enum class TrackState { Off, Acquire, Track, Coast, Reacquire };
const char* ToString(TrackState s);

struct TrackStatus {
    bool enabled = false;        // tracking on in the config
    TrackState state = TrackState::Off;
    bool steering = false;       // moves the gimbal; false: only watches
    std::string message;         // why the last target was refused or dropped
    std::string camera;          // "left" / "right"
    double x = 0, y = 0;         // target centre, full sensor pixels
    double width = 0, height = 0;
    double confidence = 0;       // 0..1
    double yaw = 0, pitch = 0;   // direction of the target, rev, gimbal frame
    double fps = 0;              // frames processed per second
    double latency_ms = 0;       // from exposure to result
};

// How one camera sees the world, for drawing on the picture.
struct CameraGeometry {
    std::string camera;          // "left" / "right"
    std::string source = "guess";  // guess / lens / board (checkerboard) / motion
    double fx = 0, fy = 0;       // focal length, full sensor pixels
    double crosshair_x = 0, crosshair_y = 0;   // where the launcher points
    bool mount_known = false;    // tilt of the camera on the head was measured
    double error_px = 0;         // of the calibration; 0 = unknown
};

struct CalibrationStatus {
    std::vector<CameraGeometry> cameras;   // always left then right
    std::string running;         // camera being calibrated by moving; else empty
    int samples = 0;
    double yaw_range = 0, pitch_range = 0;   // covered so far, rev
    std::string message;         // what to do next, or the last result
};

struct SystemState {
    MotionStatus motion;
    Ps4Status ps4;
    VisionStatus vision;
    TrackStatus track;
    CalibrationStatus calibration;
};

class StateStore {
public:
    void SetMotion(MotionStatus s) { std::lock_guard<std::mutex> l(m_); s_.motion = std::move(s); motion_at_ = std::chrono::steady_clock::now(); }
    void SetPs4(Ps4Status s) { std::lock_guard<std::mutex> l(m_); s_.ps4 = std::move(s); }
    void SetVision(VisionStatus s) { std::lock_guard<std::mutex> l(m_); s_.vision = std::move(s); }
    void SetTrack(TrackStatus s) { std::lock_guard<std::mutex> l(m_); s_.track = std::move(s); }
    void SetCalibration(CalibrationStatus s) { std::lock_guard<std::mutex> l(m_); s_.calibration = std::move(s); }
    SystemState Get() const { std::lock_guard<std::mutex> l(m_); return s_; }
    // Time since the motion thread last reported: is it still running?
    std::chrono::steady_clock::duration MotionAge() const {
        std::lock_guard<std::mutex> l(m_);
        return std::chrono::steady_clock::now() - motion_at_;
    }

private:
    mutable std::mutex m_;
    SystemState s_;
    std::chrono::steady_clock::time_point motion_at_ = std::chrono::steady_clock::now();
};

}  // namespace turret
