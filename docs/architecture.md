# Architecture

```
 PS4 ──► Ps4Source ─┐ velocities        ┌─► MotorBus ─► moteus (pi3hat) or simulator
 page ─► WebSource ─┼─► Arbiter ─► Gimbal
 (tracker) ─────────┘   └── MotionController, 200 Hz ──┘
   │                          ▲
   └── MotionCommandQueue ────┘   arm, disarm, home, goto

 cameras ─► CameraManager ─► FrameHub ─► video, snapshots, (tracker)
                 ▲
 page ─► web::Server ── reads StateStore, which every module publishes to
```

`apps/turretd.cpp` only connects these. Modules know nothing of each other
apart from:

- **`StateStore`** (`core/state.h`): each module publishes its own part, anyone
  can read a copy.
- **`MotionCommandQueue`** (`core/commands.h`): one-shot requests to the motors.
- **`ControlSource`** (`input/control_source.h`): anything that can move the gimbal.
- **`CameraService`, `VideoFeed`** (`camera/camera_service.h`): what others may ask
  of the cameras.
- **`Loanable`** (`core/loanable.h`): hardware that can be lent to another program.

## On and off

| State | Meaning | Leaves it |
|---|---|---|
| `unavailable` | pi3hat or a motor doesn't answer; retried every 2 s | by itself |
| `safe` | motors found, not powered | Arm |
| `armed` | holding or moving | Disarm, a trip, nobody in control for 5 s |
| `fault` | tripped; the reason is shown | Arm, or Disarm |
| `on_loan` | lent to another program | when that program ends |

- It always starts disarmed and never arms by itself. Commands that can't be
  carried out are dropped, not remembered.
- Arm is refused until the position is confirmed, whenever it may have changed
  unnoticed (`motion/position_guard.h`, [gimbal.md](gimbal.md#is-the-position-right)).
- Disarm is accepted from anyone. Everything else needs a connected source.

## Who is in control

One source at a time. A higher-priority source (PS4, then browser, then tracker)
takes over by moving, and keeps the others out until 0.5 s after it stops. If the
active source vanishes, the gimbal brakes and holds, then disarms after
`lost_source_disarm_s`. After connecting or arming, a source must be at rest once
before it counts, so a stick that is already held can't cause a jump.

In the browser, one client holds control. Its jog messages expire after 300 ms.

## Threads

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

## What stops the motors

In order, each covering for the one before: the stick returns to zero or its
messages stop; soft limits brake before the end of travel; a trip on a fault, lost
replies (100 ms), a position past the limit, a blocked or runaway axis, or a motor
controller that restarted; the moteus watchdog, 100 ms after
the last command, if the program or the Pi dies; systemd restarts a hung service,
which comes back disarmed.
