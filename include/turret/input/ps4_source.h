#pragma once
// PS4 controller via evdev. Plug it in or out at any time; its own thread looks
// for it, reads it and reports it.
//
//   Left stick Y   pitch         Cross            arm
//   Right stick X  yaw           Circle, Options  disarm
//   L1 (hold)      fine mode     Triangle         home
//   Square         on_toggle_cameras
//   D-pad          on_nudge_roi (kRoiStep pixels)
//   R1             on_snapshot
//   R2             the launcher's trigger, the further the faster
//   L2 (half way)  on_toggle_track
//
// The other buttons do nothing.

#include <linux/input.h>

#include <atomic>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <string>
#include <thread>

#include "turret/core/commands.h"
#include "turret/core/state.h"
#include "turret/input/control_source.h"
#include "turret/input/teleop.h"

namespace turret {

// Controller state from evdev events. No device needed: feed it input_events.
class Ps4Pad {
public:
    enum class Button { Cross, Circle, Square, Triangle, L1, R1, L2, Options, Up, Down, Left, Right, Count };

    // Raw stick range -> -1..1. No deadzone here, teleop.h does that.
    struct Calibration {
        int min = 0, max = 255;
        double Normalize(int raw) const;
        double Pressed(int raw) const;  // L2, R2: 0 = released .. 1 = all the way
    };

    // What the device reports as its state right now, for Sync().
    struct Snapshot {
        int left_y = 128, right_x = 128, hat_x = 0, hat_y = 0, l2 = 0, r2 = 0;
        bool cross = false, circle = false, square = false, triangle = false;
        bool l1 = false, r1 = false, options = false;
    };

    void OnPress(std::function<void(Button)> cb) { on_press_ = std::move(cb); }
    void SetCalibration(Calibration left_y, Calibration right_x, Calibration r2, Calibration l2) {
        left_y_ = left_y; right_x_ = right_x; r2_ = r2; l2_ = l2;
    }

    // Returns true if the kernel dropped events and the state must be re-read
    // from the device (Sync). Until then events are ignored.
    bool HandleEvent(const input_event& e);
    // Take over the device's state. Buttons found pressed do not count as a new
    // press, except disarm: that one must never get lost.
    void Sync(const Snapshot& s);
    void Reset();  // everything released and centred, no callbacks

    double yaw() const { return yaw_; }      // -1..1, right
    double pitch() const { return pitch_; }  // -1..1, up
    // R2, 0..1. Counts only once it was seen released since Reset(): plugging in
    // a controller with R2 held must not start the motor.
    double trigger() const { return trigger_ready_ ? trigger_ : 0; }
    bool down(Button b) const { return down_[static_cast<int>(b)]; }

private:
    void Set(Button b, bool down, bool notify);
    void SetR2(int raw);
    void SetL2(int raw, bool notify);

    std::function<void(Button)> on_press_;
    Calibration left_y_, right_x_, r2_, l2_;
    double yaw_ = 0, pitch_ = 0, trigger_ = 0;
    bool trigger_ready_ = false;
    bool down_[static_cast<int>(Button::Count)] = {};
    bool dropped_ = false;
};

// Called on the controller thread: hand the work over and return at once.
struct Ps4Callbacks {
    std::function<void()> on_toggle_cameras;
    std::function<void(int dx, int dy)> on_nudge_roi;
    std::function<void()> on_snapshot;
    std::function<void()> on_toggle_track;  // lock on, or drop the target
};

class Ps4Source : public ControlSource {
public:
    static constexpr int kRoiStep = 32;
    // Returns an open, non-blocking evdev descriptor (and the device's name), or
    // -1 if there is no controller. Tests put a pipe here.
    using Finder = std::function<int(std::string* name)>;
    // The same for the motion sensors that belong to an open controller. They
    // report all the time, so their silence means that the link is gone. The
    // buttons and sticks only report changes.
    using SensorFinder = std::function<int(int gamepad_fd)>;

    Ps4Source(const TeleopConfig& teleop, MotionCommandQueue& commands, StateStore& state,
              Ps4Callbacks callbacks = {});
    ~Ps4Source() override;  // Stop()

    // Before Start().
    void SetFinder(Finder finder, std::chrono::milliseconds rescan);
    void SetSensorFinder(SensorFinder finder) { sensor_finder_ = std::move(finder); }
    void Start();
    void Stop();

    SourceId id() const override { return SourceId::Ps4; }
    SourceInput Read(Clock::time_point now) override;

private:
    void Loop();
    void ReadDevice(int fd, const std::string& name);  // until it disappears or Stop()
    void SyncFrom(int fd);
    void PublishInput(bool connected, bool fresh = true);  // not fresh: as if let go
    void PublishStatus(bool connected, const std::string& device);
    void Pressed(Ps4Pad::Button b);
    bool WaitStopped(std::chrono::milliseconds t);

    const TeleopConfig teleop_;
    MotionCommandQueue& commands_;
    StateStore& store_;
    const Ps4Callbacks callbacks_;
    Finder finder_;
    SensorFinder sensor_finder_;
    std::chrono::milliseconds rescan_{1000};
    Ps4Pad pad_;  // controller thread only
    bool late_ = false;  // so is this: what arrives now was pressed before a gap in the link

    std::mutex input_m_;  // Read() takes this: hold it only to copy
    SourceInput input_;
    Clock::time_point alive_{};

    std::mutex stop_m_;
    std::condition_variable stop_cv_;
    std::atomic<bool> stop_{false};
    std::thread thread_;
};

// The gamepad node of a PS4 controller, judged by name and by what it can do
// (its touchpad and motion sensors are separate nodes).
bool IsPs4Gamepad(const std::string& name, bool has_abs_x, bool has_abs_rx, bool has_btn_south);

}  // namespace turret
