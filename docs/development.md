# Development

**Contents:** [Architecture](#architecture) · [Work with the real hardware](#work-with-the-real-hardware) ·
[Install, update, remove](#install-update-remove) · [Add something](#add-something) · [Tests](#tests)

## Architecture

```mermaid
flowchart TB
    ps4[Ps4Source] --> arb[Arbiter]
    web[WebSource] --> arb
    trk[Tracker] --> arb
    subgraph mc [MotionController, 200 Hz, real-time]
        arb --> gim[Gimbal<br/>limits, trips]
        arb --> trg[TriggerOutput]
    end
    gim --> bus[MotorBus<br/>moteus or simulated]
    gim --> pose[(PoseHistory)]
    cams[CameraManager] --> hub[FrameHub]
    hub --> trk
    hub --> vid[Video, snapshots]
    pose --> trk
    cal[CalibrationService] -- CameraModel --> trk
    trk -- observations --> cal
    vid --> srv[web::Server]
    srv --> web
    store[(StateStore)] --> srv
```

`apps/turretd.cpp` only connects these. Modules publish their state to the `StateStore`,
and talk to each other only through these small interfaces in `include/turret/`:

| Interface | For |
|---|---|
| `core/state.h` `StateStore` | each module publishes its part, anyone reads a copy |
| `core/commands.h` `MotionCommandQueue` | arm, disarm, home, goto |
| `core/pose_history.h` `PoseHistory` | where the turret pointed at any recent moment |
| `core/loanable.h` `Loanable` | hardware that can be lent to another program |
| `input/control_source.h` `ControlSource` | anything that can aim: sticks, mouse, tracker |
| `trigger/trigger_output.h` `TriggerOutput` | the trigger motor |
| `camera/camera_service.h` `CameraService`, `VideoFeed` | what others may ask of the cameras |
| `calib/camera_model.h` `CameraModel` | pixels to directions and back |
| `track/tracker_control.h`, `calib/calibration_control.h` | what the page may ask of them |

### Threads

| Thread | Owner | Notes |
|---|---|---|
| motion | `MotionController` | the only one that touches `Gimbal` and the motors; real-time priority; must never block |
| PS4 | `Ps4Source` | callbacks must return at once |
| camera worker | `CameraManager` | every camera open, start and stop, however slow |
| grab | one per camera | hands frames to the `FrameHub` |
| subscribers | one each | newest frame only, so a slow one can't delay capture |
| web io | `web::Server` | sockets and control messages; never blocks |
| web workers | `web::Server` | files, cameras, network, video |
| loans, network, log | `core` | |

Rules: publish to the `StateStore` or push a command instead of calling another
module's objects, and don't add anything that can wait to the motion thread.

### Who is in control

One source at a time. A higher-priority source (PS4, then browser, then tracker)
takes over by moving, and keeps the others out until 0.5 s after it stops. If the
active source vanishes, the gimbal brakes and holds, then disarms after
`lost_source_disarm_s`. After connecting or arming, a source must be at rest once
before it counts, so a stick that is already held can't cause a jump.

In the browser, one client holds control. Its jog messages expire after 300 ms.

The tracker is the lowest. It works for the person who locked on: when their page or
controller is gone, it stops, even if someone else is connected. It never arms, never fires,
and doesn't resume by itself after a person took over.

A PS4 controller only reports changes, so a lost link looks like a stick held still.
`Ps4Source` therefore also reads the controller's motion sensors, which report all the time:
300 ms without them counts as disconnected.

## Work with the real hardware

The installed service runs from `/opt/turret`, so building never touches it.

With the real hardware, borrow it from the running service:
```
turretctl borrow cameras -- build/apps/camera_probe
sudo turretctl borrow motors -- ./my_motor_test
sudo turretctl borrow all -- build/apps/turretd --config my.yaml
```
- The page stays up and shows "on loan". The hardware goes back when the command
  ends, also after Ctrl-C or a crash. It always comes back disarmed.
- It is refused while armed. The exit code is the command's own; 125 means it
  was not lent.
- If the service stops or restarts, your command is stopped.
- Put `sudo` in front of `turretctl`, not inside the command.
- Avoid `kill -9` on turretctl when the command is a script: the script dies, but
  programs it started may live on and fight the service for the motors.

A second `turretd` with the same loan socket refuses to start, so `my.yaml` needs
its own `service.loan_socket` and `web.port`.

With no service installed or running:

```bash
sudo build/apps/turretd --config config/turret.yaml
```

## Install, update, remove

| Where | What |
|---|---|
| `/opt/turret/bin`, `/opt/turret/web` | program and page of the current version |
| `/opt/turret/releases` | the current and the previous version |
| `/etc/turret/turret.yaml` | your config; upgrades never change it |
| `/var/lib/turret` | presets, which camera is upside down, calibration, snapshots, last position |
| `/run/turret` | loan socket, manual hotspot choice (cleared at reboot) |

```
scripts/dev_build.sh
sudo turretctl deploy            # --dry-run shows the steps
sudo turretctl rollback
```
`deploy` runs the tests, checks your config with the new version, installs,
restarts, and goes back by itself if the new version isn't healthy within 20 s.
It refuses while the motors are armed or lent out. If the service runs but its
page is dead, it can't tell and needs `--force`.

After changing anything in `deploy/`, or getting a version that did, run `sudo deploy/install.sh` instead.

`sudo deploy/uninstall.sh` removes everything but your config and data; `--purge` removes
those too. It leaves the settings made by `setup-pi.sh`. To try the hotspot, log in over the cable and run
`sudo deploy/test-hotspot.sh 5`: a separate timer returns to Wi-Fi after 5 minutes, even
if the login dies. If there is too little disk space: `sudo journalctl --vacuum-size=100M`.

## Add something

**A control source** (another controller, another tracker): implement `ControlSource` and add
it to `sources` in `apps/turretd.cpp`, in order of priority. `Read()` is called 200 times a
second by the motion thread and must never wait. Limits, speed caps and STOP apply to it
like to any other.

**Something that uses the pictures:**

```cpp
auto sub = cameras.Subscribe("name", [](const camera::FrameSet& f) {
    // own thread, newest frame only, so it may be slow
    cv::Mat image = stream::FrameToMat(f.right);   // no copy; clone it to keep it
}, /*max_fps=*/30);
```

**A motor driver:** implement `MotorBus` (`motion/motor_bus.h`), add it to `OpenMotorBus()` in
`src/motion/motor_bus.cpp` and to the allowed `motion.driver` values in
`src/core/config.cpp`. Throw `std::runtime_error` when the bus fails; the
controller reopens it. It must not start threads that can throw.

**A camera type:** implement `Camera` (`camera/camera.h`) and a `CameraDriver`
(`camera/camera_driver.h`) that lists and creates them, then add it to
`MakeCameraDriver()` and to the allowed `cameras.driver` values. `SimCamera` is the
shortest complete example. Stereo, presets, video and snapshots then work as is.

**A controller button:** buttons are handled in `src/input/ps4_source.cpp`. Something for the motors is
pushed to the command queue; anything else is a callback in `Ps4Callbacks`, set in
`apps/turretd.cpp`. Callbacks must return at once.

**A message or a value on the page:**

1. Describe it in [api.md](api.md).
2. Value: add it to the module's struct in `core/state.h`, publish it, and
   serialise it in `StateJson()` (`src/web/messages.cpp`).
3. Message: parse it in `ParseMessage()`, handle it in `src/web/server.cpp`.
   Anything that may take time goes to a worker, not the io thread.
4. Page: `web/js/`, and the fake server in `web/js/demo.js` so that `?demo` still
   works.

**A setting:** a field with its default in `core/config.h`, one line with its range in
`src/core/config.cpp`, one row in [reference.md](reference.md#all-settings).

## Tests

`tests/test_<name>.cpp` plus a `turret_test(...)` line in `tests/CMakeLists.txt`.
`SimMotorBus` and `SimWorld` can inject faults, silence and unplugged cameras.
Whole-program behaviour goes in `tests/system_test.py`.

```bash
scripts/dev_build.sh                 # build everything, run all tests
scripts/dev_build.sh test_gimbal     # one target
tests/system_test.py build/apps/turretd build/apps/turretctl stop   # one whole-program scenario
```

moteus and pi3hat are pinned to exact commits in `src/motion/CMakeLists.txt`; the first
build downloads them. The page can be opened with `?demo` to work on it without a server.
