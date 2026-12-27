# Handoff

For whoever continues this project. The [README](README.md) explains what the turret is
and how to use it. This page says what the README doesn't: what has really been tested,
why things are the way they are, and what to do next.

*State of 26 December 2026, code at commit `06b6646`. Update this page when something in
it changes.*

**Contents:** [In short](#in-short) · [First hour](#your-first-hour) ·
[What works](#what-works-and-how-we-know) · [What to do next](#what-to-do-next) ·
[Known problems](#known-problems) · [Decisions](#decisions-and-why) ·
[Open questions](#open-questions-for-the-owner) · [The Pi](#the-pi-as-it-is-now)

## In short

- One program, `turretd`, runs the motors, camera, trigger and web page. It is on
  `master`, builds, and passes all 294 tests.
- **Most of it has only run in simulation.** On the real turret, an earlier version
  streamed the camera and was armed and disarmed with the PS4 controller. Mouse aiming,
  the trigger motor, calibration and tracking are newer than that.
- An independent review of motors, trigger and tracking together (26 December) found seven
  problems. Six are fixed and the seventh, overshooting a travel limit, is much smaller now. Each has a
  test in simulation. None of this has been checked on the real turret.
- The next big step is a careful first run on the real hardware.

> [!WARNING]
> Before you arm the real turret, do the [first power-up checks](docs/hardware.md#first-power-up),
> with nothing loaded in the launcher and a hand on the motor power switch.

## Your first hour

1. Read the [README](README.md) up to *Usage*, then *How it works*.
2. Run it without hardware. This is safe on any machine with the
   [build tools and pylon](README.md#setup):

   ```bash
   scripts/dev_build.sh                          # build, run all tests
   build/apps/turretd --config config/dev.yaml   # open http://<address>:8081
   ```

3. Arm it, and lock on to one of the simulated balloons with the right mouse button.
4. Read [Architecture](docs/development.md#architecture). `apps/turretd.cpp` connects all
   the parts, so it is the best file to start with.

## What works, and how we know

| Part | On `master` | Tested in simulation | Tested on the turret |
|---|---|---|---|
| Motors, limits, safety stops | yes | yes | armed and disarmed; the limits and stops not checked one by one |
| PS4 controller | yes | yes | arming yes; trigger (L2) and lock-on (R2) no |
| Camera and live video | yes | yes | yes, one camera |
| Web page | yes | yes, only in Firefox | the earlier version yes, this one no |
| Mouse aiming | yes | yes | **no** |
| Trigger motor | yes | yes, with a fake PWM output | **no** |
| Lens calibration with a checkerboard | yes | yes, with generated pictures | **no** |
| Calibration by moving | yes | each part, not yet together with the real tracker | **no** |
| Tracking | yes | yes, about 2 pixels off on average on a drifting balloon | **no** |
| Start at boot, hotspot, borrowing the hardware | yes | yes, with fakes | **no**, never installed |
| Two cameras | yes | yes | **no**, only one is fitted |

## What to do next

In this order.

### 1. First run on the hardware

1. Run `deploy/setup-pi.sh --check`. The last check found the trigger's PWM output, the
   camera's USB rule and the processor speed setting missing. Then run it with `sudo` and
   reboot if it says so.
2. **Measure the trigger connector before you plug in the motor driver.** DIR (GPIO12, physical
   pin 32) must be low, and PWM (GPIO13, physical pin 33) must be off until you press the trigger.
   Which pin is DIR comes from the pi3hat manual and the order of the pins, not from a
   measurement. Older code drove GPIO2 instead.
3. Do the [first power-up checks](docs/hardware.md#first-power-up). They include setting
   `servo.max_position_slip` in both motor controllers.
4. **Check that a lost PS4 controller stops everything.** With the launcher empty, connect the
   controller and look at the log: it must not say `no motion sensors found`. Then hold L2 and carry the
   controller out of range. The motor must stop within about half a second. Before this was fixed, it
   would have run on for up to about 20 seconds.
5. Try aiming at low speed, then the trigger with an empty launcher. Does the motor start at
   40 %? If not, raise `trigger.min_duty`.
6. Calibrate: checkerboard, then by moving, then the crosshair
   ([how](README.md#aim-and-calibration)).
7. Check the camera's time stamps: lock on to a fixed object **while disarmed** and turn the
   turret by hand. `track.yaw` and `track.pitch` in the [status](docs/api.md) should stay nearly still. If they
   swing along, the pictures are dated wrongly (`src/camera/basler_camera.cpp`).
8. Track a balloon. If the turret trails behind it, raise `track.latency_ms`. If it runs ahead, lower it.

### 2. Install it as a service

`sudo deploy/install.sh`, then check a reboot, unplugging the camera, losing the
controller, and [borrowing the hardware](docs/development.md#work-with-the-real-hardware).
Test the hotspot last and over a network cable, because it takes the Pi off the Wi-Fi.

### Later

- **Continuous yaw.** The yaw axis is built to turn without end, but cables on the test bed
  limit it to ±0.5 turn. To lift that, change `kHardTravelLimitRev` in
  `include/turret/motion/gimbal.h`, the limits in the settings, the position check after
  switching on (`PositionGuard`), and the scales on the page.
- **A second camera.** The code supports it, with or without a sync cable
  ([Two cameras](docs/hardware.md#two-cameras)).

## Known problems

| Problem | What it means |
|---|---|
| When stick, mouse and tracking alternate quickly near a limit while the program stalls or motor replies are lost, the simulated axis reached 0.522 turn | past the 0.5 limit, short of the switch-off at 0.53. Each of them alone stayed within 0.496 |
| If yaw is turned by exactly 45° (or a multiple) while its power is off, the program can't notice | its limits are then off by the same angle, and the cables may be pulled. Look at the turret before arming ([why](docs/hardware.md#is-the-position-right)) |
| The page doesn't know the lens distortion or tilt | what it draws is slightly off near the edges of the picture |
| Firing without a live picture is allowed | see [open questions](#open-questions-for-the-owner) |
| When a target is lost, the search can find a similar object and **turn to it by itself**, up to 2 s later | it never fires, but someone may still be holding the trigger. A smaller search area helps, but finds lost targets less often |
| The page repeats "trigger pressed" every 100 ms. With the browser running on the busy Pi there were gaps of up to 256 ms | the trigger goes off after 300 ms. Use a browser on another computer |
| Some motion, camera and installer tests failed when the Pi was very busy, and passed when repeated | the cause wasn't investigated. Repeat a failed test alone before you search for a bug |
| The page was never opened in Chrome, Safari or on a real phone | the layout or mouse capture may differ |
| How far a real axis lags behind the mouse is unknown | "is not following" may switch the motors off too early. See [Tuning](docs/hardware.md#tuning-the-movement) |

## Decisions, and why

Please don't undo these without knowing the reason.

| Decision | Reason |
|---|---|
| Only a person can fire. The tracker has no way to reach the trigger | safety, on purpose in the structure of the code |
| ±0.5 turn is fixed in the code, and settings can only make it smaller | cables on the test bed |
| No password on the page | the owner's choice, for quick access. In return, the turret never uses the shared WhiteSky Wi-Fi |
| Nothing arms by itself, also not after a restart | safety |
| Pitch trusts its position when switched on, yaw asks when in doubt | the motor encoder sits before the gears, so the position repeats every 1/10 turn (pitch) or 1/8 turn (yaw). Pitch is assumed to be near zero at the start |
| No saved zero position | the owner doesn't want one for now |
| The trigger uses the Pi's hardware PWM through the kernel, in a small process of its own | that process switches the motor off 0.1 s after the last command, even if `turretd` crashes |
| Pictures aren't corrected for lens distortion, only the target's position is | much less work for the Pi at high frame rates |
| Tracking works with directions in the room, not pixels | the turret's own movement would look like the target moving |
| The wiring is yaw = ID 2 on JC1, pitch = ID 1 on JC3 | matches the real turret. Early documents had it differently |
| Commits go straight to `master`, without pull requests, and are pushed when a part is finished | the owner's choice |

## Open questions for the owner

1. Should the web page refuse to fire without a live picture? Suggestion: yes for the page, no
   for the PS4 controller, whose user stands next to the turret.
2. How far is the camera from the yaw and pitch axes? This matters for near targets and for the
   calibration by moving.
3. After a lost target is found again, should the trigger have to be released before it can fire?
   Suggestion: yes, because it may be a different object.
4. Is there a photo of the turret for the README?

## The Pi as it is now

- The code is in `~/Desktop/turret`. The service **isn't installed**, so `turretd` is started by
  hand with `sudo build/apps/turretd --config config/turret.yaml`. Before you rebuild there,
  check whether someone is using it: `pgrep -a turretd`.
- The SD card is small (29 GB) and 78 % full. A build folder needs about 180 MB.
  Snapshots stop when less than 300 MB is free.
- Building with several jobs at once can slow the Pi enough to make tests fail.
  `scripts/dev_build.sh` allows only one build at a time.
- The branches named `rework*` are old and already on `master`.
- `CLAUDE.md` is empty because the owner cleared it.
- Much of the code was written with AI agents (Claude Code) and tested as described above. Read
  the safety-critical parts with that in mind.
