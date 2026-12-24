# Extending the turret

Each recipe below lists the files to touch and a minimal example. Read
[architecture.md](architecture.md) first for the threading rule: **only the
main loop calls `Gimbal` and `StereoRig`.**

## Add or change a controller binding

The bindings live in `main.cpp`, under "Controller bindings". Buttons expose
`pressed` / `unpressed` callbacks and axes expose `changed`. All of them run on
the controller thread.

If the action touches the gimbal or the cameras, set a flag in the callback and
act on it in the loop:

```cpp
// 1. near the other request flags
std::atomic<bool> req_look_up{false};

// 2. binding (controller thread)
controller.r1.pressed([&] { req_look_up = true; });

// 3. in the loop, before gimbal->Update()
if (req_look_up.exchange(false)) gimbal->SetTarget(gimbal->yaw().position, 0.25);
```

If the action touches nothing shared, such as a GPIO, you can do it directly in
the callback. If it should depend on the armed state, do it in the loop
instead, which is how L2 drives the main camera: the loop reads
`controller.l2.value` each cycle and sends 0 while disarmed.

Available inputs on `PS4Controller`:

- face buttons: `cross`, `circle`, `square`, `triangle`
- shoulders: `l1`, `r1`; analog triggers `l2` / `r2` (0–1)
- stick clicks: `l3`, `r3`
- `share`, `options`, `ps`
- D-pad: `dpad_up/down/left/right`
- sticks: `left_stick_x/y`, `right_stick_x/y` (−1 to 1, up is positive)

## Change how manual control feels

Edit `Constants::Teleop`. To use a different stick or axis, change the two
`StickToVelocity(...)` lines in the main loop. The shaping maths is in
`include/teleop.h`. [gimbal.md](gimbal.md) has a tuning table.

## Add automatic control (for example, moon tracking)

The gimbal takes velocities and targets from any source and still applies the
speed cap, soft limits and trips. A typical pattern:

1. Run detection in the stereo callback, or better, on a worker thread fed by
   it. Publish the result through an atomic or a mutex-protected struct:

   ```cpp
   struct TrackResult { std::atomic<bool> valid{false}; std::atomic<float> ex{0}, ey{0}; };
   TrackResult track;   // ex/ey = target offset from image centre, -1..1

   auto on_stereo = [&](const turret::camera::StereoFrame& p) {
       auto [found, ex, ey] = FindMoon(p.left);     // your code
       track.ex = ex; track.ey = ey; track.valid = found;
   };
   ```

2. In the main loop, mix it with the sticks. Here the stick overrides the
   tracker:

   ```cpp
   bool manual = yaw_vel != 0.0 || pitch_vel != 0.0;
   if (tracking_enabled && !manual && track.valid) {
       yaw_vel = kTrackGain * track.ex;            // rev/s
       pitch_vel = -kTrackGain * track.ey;
   }
   gimbal->SetVelocity(yaw_vel, pitch_vel);
   ```

3. Bind a button to toggle `tracking_enabled`, using the flag pattern above.

For a larger controller, put it in its own `include/tracker.h` /
`src/tracker.cpp`, add the `.cpp` to `add_executable(turret ...)` in
`CMakeLists.txt`, and keep its output as a velocity in rev/s.

## Add a new camera type (for example, the mini camera)

1. Create `include/camera/mini_camera.h` and `src/camera/mini_camera.cpp` with
   a class that implements `turret::camera::Camera`. The essentials:
   - `Open`, `Close`, `IsOpen`, `Configure`, `config`;
   - `Start(callback)` / `Stop` / `IsGrabbing`: run your own grab thread, fill
     a `Frame` and call the callback. Set `Frame::owner` to whatever keeps the
     pixel memory alive (for example a `std::shared_ptr<std::vector<uint8_t>>`);
   - `SetRoiOffset`, `SetExposure`, `SoftwareTrigger`: return `false` if the
     camera cannot do it;
   - `info`, `ResultingFrameRate`, `SensorWidth`, `SensorHeight`.

   Store the callback in the protected `callback_` member so that the default
   `SetRoi()` can restart streaming.
2. Add the `.cpp` to `add_library(turret_camera ...)` in `CMakeLists.txt`.
   If it needs a vendor SDK, copy the optional-pylon pattern: detect it,
   `target_compile_definitions(... TURRET_HAVE_X)`, and build a stub otherwise.
3. Use it on its own, or in a rig:
   `StereoRig(std::make_unique<MiniCamera>(...), std::make_unique<MiniCamera>(...), cfg)`.

`StereoRig` only uses the interface, so it does not need any changes.

## Use a camera feature that has no API

Add it to `CameraConfig::extra_params` (`{"FeatureName", "value"}`). At
runtime, call `BaslerCamera::SetParameter(name, value)` /
`GetParameter(name)`. Any GenICam feature from the camera's documentation
works.

## Add a gimbal axis parameter or safety check

- Add a constant in `Constants::Gimbal` and a field in `AxisConfig` or
  `GimbalConfig` (`gimbal.h`), and copy one into the other in
  `GimbalConfig::FromConstants()`.
- Motion behaviour goes in `Gimbal::StepAxis` (mode logic) or
  `Gimbal::SoftLimit`. The command sent to moteus is built in
  `Gimbal::MakeCommand`.
- New trip conditions go in `Gimbal::CheckSafety` and call `Trip("reason")`.
- To read more telemetry, the moteus reply is decoded in `Gimbal::Cycle`.
  Extend `AxisState` and copy the field there. The default query already
  includes mode, position, velocity, torque, voltage, temperature and fault.

## Add a new tool or test program

Put the source in `tools/`, then:

```cmake
add_executable(my_tool tools/my_tool.cpp src/gimbal.cpp)
target_include_directories(my_tool PRIVATE include)
target_link_libraries(my_tool moteus::cpp pi3hat::pi3hat Threads::Threads)
```

`camera_probe.cpp` is a small, complete example of a tool built on the camera
library.
