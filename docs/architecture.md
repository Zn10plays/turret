# Architecture

## Components

```
                 ┌─────────────────────────────────────────────┐
  PS4 (BT) ────► │ PS4Controller        (own thread, evdev)    │
                 │  buttons -> callbacks set request flags     │
                 │  sticks  -> atomic values                   │
                 └───────────────┬─────────────────────────────┘
                                 │ polled every cycle
                 ┌───────────────▼─────────────────────────────┐
                 │ main loop (main.cpp, 200 Hz)                │
                 │  1. handle request flags (arm, home, ...)   │
                 │  2. sticks -> velocity      (teleop.h)      │
                 │  3. gimbal.SetVelocity(); gimbal.Update()   │
                 │  4. status line (10 Hz)                     │
                 └──────┬──────────────────────┬───────────────┘
                        │                      │
          ┌─────────────▼──────────┐   ┌───────▼──────────────────┐
          │ Gimbal                 │   │ Vision (optional)        │
          │  modes, soft limits,   │   │  StereoRig (2 cameras)   │
          │  safety trips          │   │  or 1 Camera (mono)      │
          │  pi3hat CAN-FD 1 + 2   │   │  grab thread(s)->callback│
          └──────┬─────────┬───────┘   └──────────────────────────┘
                 │         │
          moteus id 2  moteus id 1            MainCamera: pigpio PWM on GPIO13
           CAN bus 2    CAN bus 1             set by the loop from L2, armed only
             (yaw)       (pitch)
```

## Threads and ownership

| Thread | Runs | Touches |
|---|---|---|
| main | the control loop | **owns** `Gimbal` and `Vision`, so it is the only caller of them |
| controller | `PS4Controller::loop` | writes atomic stick/button values and runs callbacks |
| camera grab ×2 | `BaslerCamera::GrabLoop` | delivers frames to `StereoRig::OnFrame` |
| web view | `WebView` accept + encode + one per browser | gets throttled frame copies through `Publish()` (called from the frame hooks); status JSON set by the main loop |
| snapshot writer | `SnapshotWriter::Worker` | writes PNGs queued by the frame hooks |
| pi3hat SPI | inside the moteus transport | talks to the hat. You never call it directly |

Rules that keep this safe:

- **`Gimbal` is not thread-safe.** Only the main loop calls it. Controller
  callbacks never touch the gimbal. They set `std::atomic<bool>` request flags
  (`req_arm`, `req_home`, …), and the loop acts on those flags at the start of
  the next cycle.
- Stick values are `std::atomic<float>`, so the loop can read them at any time.
- `MainCamera` is driven only by the main loop: each cycle it follows L2 while
  armed, and is 0 while disarmed. So disarming or a safety trip turns it off.
- Stereo callbacks run on a camera thread. Keep them short, or hand the frames
  off to your own worker thread (see [cameras.md](cameras.md)).

## The control cycle

Every 5 ms (`Constants::Gimbal::CONTROL_RATE_HZ`):

1. The loop converts sticks to velocities in rev/s: `StickToVelocity` in
   `teleop.h`.
2. `Gimbal::SetVelocity` stores them.
3. `Gimbal::Update`:
   - picks each axis's mode (Hold / Velocity / Goto) and applies the speed
     cap and soft limits,
   - builds one moteus position-mode frame per axis and sends both in a single
     pi3hat cycle, then waits for the replies,
   - decodes the replies into `AxisState` and runs the safety checks.

Because every frame carries a 0.1 s watchdog timeout, moteus stops on its own
if this loop stalls or the program dies.

## Start-up and shutdown

Start-up order in `main()`:

1. pigpio. Its signal handler is disabled so that we handle Ctrl-C ourselves.
2. Main camera.
3. Controller. The program exits if no controller is found.
4. Gimbal: open the pi3hat, then `Initialize()`. This finds both motors and
   records the start-up pose as zero.
5. Basler cameras (`Vision::Open`). Stereo if both cameras are found, mono if
   one is, skipped if none are found or pylon is missing.
6. Bind the controller callbacks and start the controller thread.

Shutdown (Options, Ctrl-C or controller disconnect) runs the same path every
time:

1. Disarm the gimbal and send final stop frames.
2. Turn the main camera PWM off.
3. Stop the controller and close the cameras.
4. `gpioTerminate()`.

## Build structure

- `turret_camera` is a static library holding the camera interface, Basler and
  stereo code. It depends only on threads, plus pylon if pylon is found.
- `turret` is the executable. It links `turret_camera` with moteus, pi3hat and
  pigpio.
- `camera_probe` is the camera tool. It links only `turret_camera`.

CMake looks for pylon itself (`find_package(pylon)`, falling back to the
`pylon-config` script). If it finds pylon, `TURRET_HAVE_PYLON` is defined for
`basler_camera.cpp`. Otherwise that file compiles to a stub that fails cleanly.
moteus and pi3hat are downloaded by `FetchContent`.
