# Turret gimbal: developer docs

This is a two-axis camera gimbal (yaw and pitch) driven by two mjbots moteus r4.11
controllers. You fly it with a PS4 controller. It carries a PWM-triggered main
camera and a Basler stereo pair.

Start with the page that matches what you want to do:

| I want to… | Read |
|---|---|
| Understand how the pieces fit together | [architecture.md](architecture.md) |
| Change how the gimbal moves, feels or is limited | [gimbal.md](gimbal.md) |
| Work with the Basler cameras, ROI, frame rate or stereo sync | [cameras.md](cameras.md) |
| Add a feature (new button, auto-tracking, new camera type…) | [extending.md](extending.md) |

## Quick start

```bash
cd build && cmake .. && make -j3
sudo ./turret              # root needed for pi3hat + pigpio; pigpiod must not be running
sudo ./turret --no-cameras # skip the Basler cameras
# browser view while turret runs: http://<pi-address>:8080/
./camera_probe --help      # camera bring-up and benchmarking
./camera_view              # camera + browser view only (no motors, no sudo)
```

| Control | Action |
|---|---|
| Left stick up/down | pitch |
| Right stick left/right | yaw |
| L1 (hold) | fine mode (20 % speed) |
| Cross | arm (motors start holding position) |
| Circle | disarm (motors released) |
| Triangle | go home (0, 0) |
| L2 | main camera PWM (only while armed) |
| Square | start/stop Basler camera stream |
| D-pad | move camera ROI |
| R1 | snapshot (full-res PNG in `snapshots/`) |
| Options | quit |

The program starts **disarmed**. The motors stop on any of these: controller
disconnect, Ctrl-C, a moteus fault, lost CAN replies, or the gimbal going past
its travel limit.

## Where things are

```
include/constants.h      every tunable: wiring, limits, speeds, teleop feel, camera defaults
include/gimbal.h         Gimbal class (motor control + safety)       src/gimbal.cpp
include/teleop.h         stick -> velocity shaping (deadzone, expo, gain, cap)
include/ps4_controller.h PS4 controller (evdev), buttons/axes with callbacks
include/main_camera.h    PWM main camera                             src/main_camera.cpp
include/camera/          Camera interface, BaslerCamera, StereoRig, Vision   src/camera/
scripts/install_pylon.sh pylon SDK + USB setup
src/main.cpp             wiring + the control loop
include/stream/          browser view (web_view.h), snapshots, Frame<->OpenCV   src/stream/
tools/camera_probe.cpp   camera listing / fps measurement / ROI sweep
tools/camera_view.cpp    camera + browser view without the gimbal
```

Almost every behaviour change starts in `include/constants.h`.
