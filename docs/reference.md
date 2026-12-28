# Reference

**Contents:** [All settings](#all-settings) · [Units](#units) · [From stick to motor](#from-stick-to-motor) ·
[From mouse to motor](#from-mouse-to-motor) · [Control modes](#control-modes) ·
[Limits and safety](#limits-and-safety) · [Calibration file](#calibration-file)

## All settings

One YAML file: `/etc/turret/turret.yaml` for the installed service, `config/dev.yaml`
for development. Every setting is optional. Unknown names and values out of range are
errors. Relative paths are relative to the file. Speeds are in turns per second (rev/s),
positions in turns (rev).

| Key | Default | Meaning |
|---|---|---|
| `service.name` | turret | shown on the page |
| `service.loan_socket` | none | for `turretctl borrow`; also stops a second instance |
| `service.state_dir` | none | presets, which camera is upside down (`cameras.yaml`), calibration, last position |
| `service.network_control` | false | hotspot switch on the page |
| `motion.driver` | moteus | `moteus`, `sim`, `none` |
| `motion.yaw.*`, `motion.pitch.*` | see file | `motor_id`, `can_bus`, `direction`, `min_rev`, `max_rev`, `max_speed`, `accel_limit`, `goto_speed`, `max_torque`, `gear_ratio` (motor turns per turn of the axis), `starts_near_zero` (trust the position after power-up) |
| `motion.teleop.*` | see file | stick feel: `gain`, `max`, `deadzone`, `expo` per axis, `fine_scale` |
| `motion.control_rate_hz` | 200 | |
| `motion.watchdog_s` | 0.1 | moteus stops after this long without a command |
| `motion.trip_margin_rev` | 0.03 | how far past a limit trips |
| `motion.soft_limit_margin_rev` | 0.01 | kept clear of each limit |
| `motion.max_slip_rev` | 0.1 | trips when an axis is this far from where it is being steered |
| `motion.check_position` | true | confirm the position before arming when it may have changed; needed without an output encoder |
| `motion.aim_max_lead_rev` | 0.08 | how far the mouse may pull the aim point ahead of the turret |
| `motion.hold_entry_speed` | 0.02 | below this a stopped axis holds its position |
| `motion.lost_source_disarm_s` | 5 | |
| `motion.retry_s` | 2 | while the motors are unavailable |
| `trigger.driver` | none | `sysfs` (the Pi's hardware PWM), `sim`, `none` |
| `trigger.pwm_gpio`, `dir_gpio` | 13, 12 | `dir_gpio` is held low; -1 = none |
| `trigger.frequency_hz` | 15000 | |
| `trigger.min_duty`, `max_duty` | 0.40, 0.55 | trigger just pressed, and pressed all the way |
| `track.enabled` | true | |
| `track.max_fps` | 120 | pictures looked at per second, at most |
| `track.latency_ms` | 12 | how far ahead to aim, on top of the measured delay |
| `track.max_speed` | 0.5 | faster targets are dropped |
| `track.coast_ms`, `reacquire_ms` | 250, 2000 | target out of sight: carry on this long, then search this long |
| `input.ps4_enabled` | true | |
| `input.web_jog_timeout_ms` | 300 | |
| `cameras.driver` | basler | `basler`, `sim`, `none` |
| `cameras.autostart` | true | |
| `cameras.left_serial`, `right_serial` | empty | empty = any unclaimed camera |
| `cameras.pixel_format` | Mono8 | |
| `cameras.sync` | auto | `auto`, `cable`, `software`, `free` |
| `cameras.presets`, `default_preset` | full, fast | `name`, `width`, `height` (0 = full), `exposure_us`, `gain_db`, `frame_rate_hz` |
| `cameras.sim_count` | 1 | simulated cameras |
| `cameras.hotplug_poll_s` | 2 | |
| `cameras.lens_mm` | 0 | focal length printed on the lens; used until the camera is calibrated, 0 = unknown |
| `cameras.pixel_um` | 5.5 | size of a pixel on the sensor |
| `cameras.view_fps`, `view_max_width`, `jpeg_quality` | 60, 1024, 70 | browser video only; fewer pictures or a lower quality for a slow Wi-Fi |
| `cameras.snapshot_dir`, `snapshot_min_free_mb` | snapshots, 300 | |
| `web.enabled`, `bind`, `port`, `root` | true, 0.0.0.0, 8080, web | |

Travel can be made smaller here but never larger: ±0.5 rev is fixed in the code
(`kHardTravelLimitRev` in `include/turret/motion/gimbal.h`).

## Units

- Positions are in **revolutions** of the gimbal output. Velocities are in rev/s.
- Positive means yaw right and pitch up. `direction` (1 or -1) maps that onto
  each motor's own direction.
- Positions are **absolute**: 0 is the moteus zero, and Home goes there. Limits
  don't move when the service restarts.

## From stick to motor

```
stick ──► deadzone ──► expo ──► × gain ──► × fine scale ──► teleop cap      (teleop.h)
                                                                   │
                                                         Gimbal::SetVelocity
                                                                   │
          speed cap (max_speed) ──► soft limit ──► mode logic ──► moteus   (gimbal.cpp)
```

1. **Deadzone** (`deadzone`): stick values below this count as zero. Above it,
   the range is rescaled to start at 0, so motion begins smoothly and never
   jumps.
2. **Expo** (`expo`, 0–1): blends a linear and a cubic response. 0 is linear.
   At 0.5, half stick gives about 28 % of full speed, which makes small
   corrections easy.
3. **Gain** (`gain`): the velocity at full stick.
4. **Fine scale** (`fine_scale`): a multiplier applied while L1 or Fine is on.
5. **Teleop cap** (`max`): the limit on manual
   speed.
6. **Gimbal speed cap** (`max_speed`): a hard cap on velocity from any
   source, including future auto-tracking.
7. **Soft limit**: see below.
8. **moteus** ramps toward the commanded velocity at `accel_limit`.
   **This ramp is what makes motion smooth.** Lower it for softer starts and
   stops, raise it for snappier response.

Only the left stick's Y axis drives pitch, and only the right stick's X axis
drives yaw. The unused stick axes are ignored, so diagonal drift on one stick
never moves the other axis.

## From mouse to motor

The mouse moves an **aim point**, and the turret follows it. One pixel on the screen moves
it by the angle that this pixel covers in the picture, so at an aim speed of 1 the picture
moves exactly with the hand. The default is 2: the same movement turns the turret twice as
far. The *Aim speed* slider (key 2) sets it from 0.25 to 4, for each browser. The page shows the view from the aim point: it knows where the
turret looked when each picture was taken, and shifts the picture by the difference, for every
image of the screen. The delay of the video is therefore not felt when aiming, only when
something in the picture moves. The aim point can run ahead of the turret by `aim_max_lead_rev` at most, so the
turret stops soon after the mouse does. It moves at up to `max_speed`, and the aim point
stops at the soft limit, about 0.49 rev. The other limits and trips are the same as for the
sticks.

The tracker does the same with a target that moves. Near the end of travel the turret
lags behind it on purpose, so that it can still stop in time if the commands end.

## Control modes

Each axis is always in one of these:

| Mode | When | What is sent to moteus |
|---|---|---|
| **Velocity** | the commanded velocity is not zero | `position = NaN`, `velocity = v`, `accel_limit`. This is pure velocity control |
| **Hold** | after the stick is released and the axis has slowed below `hold_entry_speed`, and right after Arm | `position = latched point`, `velocity = 0` |
| **Goto** | after `Home()` / `SetTarget()` | `position = target`, with `velocity_limit = goto_speed` |
| **Aim** | mouse or tracker | `position = aim point` and the speed it moves at, renewed every cycle |

How the modes change:

- Any mode switches to Velocity as soon as a non-zero velocity is commanded.
  Moving a stick therefore cancels a Home move.
- When the stick is released in Velocity mode, the axis keeps commanding
  velocity 0 while moteus ramps down. Once it is slow enough, the current
  position is latched and held. Hold stops the pitch axis from sagging under
  gravity, which pure zero-velocity control would allow.
- Goto switches to Hold when the axis is within 0.002 rev of the target and
  nearly stopped.

## Limits and safety

Three layers, from gentle to drastic:

1. **Soft limit.** Velocity toward a limit is capped at `sqrt(2·a·d)`: the fastest speed
   from which the axis can still brake to a stop in time. `d` is the distance left, minus
   `soft_limit_margin_rev` and two cycles of travel, and `a` is 80 % of the accel limit.
   With a stick the cap is a bit lower, so that the axis also stops in time if the program
   stalls for 0.1 s. The gimbal slows down smoothly and stops just short of the limit, about
   0.49 rev for a 0.5 rev limit. Moving away from the limit is never restricted.
2. **Clamping.** Hold points and Goto targets are clamped to
   `[min_rev, max_rev]`.
3. **Trip.** This stops both motors and disarms the gimbal. It happens if:
   - a position is measured past a limit by more than `trip_margin_rev`;
   - moteus reports a fault or a position timeout;
   - a motor misses more than 20 consecutive replies (100 ms);
   - the axis is more than `max_slip_rev` away from where moteus is steering it,
     for example because it is blocked. In velocity mode moteus steers on
     regardless, and the axis lunges after it when it comes free. This keeps the
     lunge to `max_slip_rev` plus the braking distance;
   - it moves much faster than `max_speed` (1.5 times + 0.2 rev/s) for more than
     3 cycles;
   - a motor controller restarted, or the position jumped. The position must then
     be confirmed, see [hardware.md](hardware.md#is-the-position-right).

   The reason is printed and kept in the state. Arm again to
   continue. Arm is refused if a motor is offline or sitting outside its limits.

Outside the program, every command also carries `watchdog_s`, and
`max_torque` limits torque.

## Calibration file

One file per camera, `/var/lib/turret/calibration/<serial>.yaml`. It is written by the
page and by `turret_calibrate`, and can be written by hand from any other tool's result.
Changes are used at once. Every part may be missing; a part with a mistake is left out and
reported in the log.

```yaml
serial: "21720592"
upside_down: true                       # mounted so; left out if not
sensor: {width: 2048, height: 1088}
lens:                                   # pixels of the full sensor
  fx: 1455                              # only fx is needed
  fy: 1455
  cx: 1023.5
  cy: 543.5
  distortion: [-0.12, 0.08, 0, 0, 0]    # k1 k2 p1 p2 k3, as in OpenCV and Kalibr (radtan)
  source: board
mount: {yaw: 0, pitch: 0, roll: 0.8}    # tilt of the camera on the head, degrees
crosshair: {x: 1040, y: 512}            # where the launcher points
```

All positions are those in the picture after turning it upright. When *Mounted upside down*
is switched on the page, the service converts the file.

Delete the file after changing the lens. Until then the log warns when it doesn't fit
`cameras.lens_mm`. The service rewrites the file when something is saved, so your own
comments in it get lost.
