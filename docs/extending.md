# Extending the turret

Read [architecture.md](architecture.md) first, mainly the thread rules.

## Add a tracker (follow the moon)

A tracker is a `ControlSource` fed by camera frames. It runs next to the sticks,
and limits, speed caps and disarm apply to it like to any other source.

```cpp
class MoonTracker : public ControlSource {
public:
    explicit MoonTracker(camera::CameraManager& cams)
        : sub_(cams.Subscribe("tracker", [this](const camera::FrameSet& f) { OnFrame(f); })) {}

    SourceId id() const override { return SourceId::Tracker; }

    // Motion thread, 200 times a second: only read what OnFrame() left behind.
    SourceInput Read(Clock::time_point now) override {
        std::lock_guard<std::mutex> l(m_);
        SourceInput in;
        in.connected = enabled_;
        if (enabled_ && now - seen_ < std::chrono::milliseconds(200)) {
            in.yaw_vel = 0.5 * ex_;      // rev/s
            in.pitch_vel = -0.5 * ey_;
        }
        return in;
    }

private:
    // Own thread, newest frame only, so it may be slow.
    void OnFrame(const camera::FrameSet& f);   // finds the moon, sets ex_, ey_, seen_

    std::mutex m_;
    bool enabled_ = false;
    double ex_ = 0, ey_ = 0;
    Clock::time_point seen_{};
    std::unique_ptr<camera::Subscription> sub_;   // last: stops before the rest goes
};
```
Then in `apps/turretd.cpp`, create it after `cameras` and add it to the end of
`sources`. Output zero for one cycle after arming, and always when the target is
lost or old. `stream::FrameToMat(frame)` gives an OpenCV image without copying;
clone it to keep it. To switch it on from the page, add a message to the web
server (below).

## Add a motor driver

Implement `MotorBus` (`motion/motor_bus.h`), add it to `OpenMotorBus()` in
`src/motion/motor_bus.cpp` and to the allowed `motion.driver` values in
`src/core/config.cpp`. Throw `std::runtime_error` when the bus fails; the
controller reopens it. It must not start threads that can throw.

## Add a camera type

Implement `Camera` (`camera/camera.h`) and a `CameraDriver`
(`camera/camera_driver.h`) that lists and creates them, then add it to
`MakeCameraDriver()` and to the allowed `cameras.driver` values. `SimCamera` is the
shortest complete example. Stereo, presets, video and snapshots then work as is.

## Add a controller button

Buttons are handled in `src/input/ps4_source.cpp`. Something for the motors is
pushed to the command queue; anything else is a callback in `Ps4Callbacks`, set in
`apps/turretd.cpp`. Callbacks must return at once.

## Add a message or a value to the page

1. Describe it in [api.md](api.md).
2. Value: add it to the module's struct in `core/state.h`, publish it, and
   serialise it in `StateJson()` (`src/web/messages.cpp`).
3. Message: parse it in `ParseMessage()`, handle it in `src/web/server.cpp`.
   Anything that may take time goes to a worker, not the io thread.
4. Page: `web/js/`, and the fake server in `web/js/demo.js` so that `?demo` still
   works.

## Add a setting

A field with its default in `core/config.h`, one line with its range in
`src/core/config.cpp`, one row in [configuration.md](configuration.md).

## Add a test

`tests/test_<name>.cpp` plus a `turret_test(...)` line in `tests/CMakeLists.txt`.
`SimMotorBus` and `SimWorld` can inject faults, silence and unplugged cameras.
Whole-program behaviour goes in `tests/system_test.py`.
