# Gimbal control

Code: `src/motion/gimbal.cpp` (modes, limits, trips), `src/motion/motion_controller.cpp`
(on/off, the control loop), `include/turret/input/teleop.h` (stick feel).
Settings: `motion` in the config file, see [configuration.md](configuration.md).

## Units and frame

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

## Control modes (per axis)

| Mode | When | What is sent to moteus |
|---|---|---|
| **Velocity** | the commanded velocity is not zero | `position = NaN`, `velocity = v`, `accel_limit`. This is pure velocity control |
| **Hold** | after the stick is released and the axis has slowed below `hold_entry_speed`, and right after Arm | `position = latched point`, `velocity = 0` |
| **Goto** | after `Home()` / `SetTarget()` | `position = target`, with `velocity_limit = goto_speed` |

How the modes change:

- Any mode switches to Velocity as soon as a non-zero velocity is commanded.
  Moving a stick therefore cancels a Home move.
- When the stick is released in Velocity mode, the axis keeps commanding
  velocity 0 while moteus ramps down. Once it is slow enough, the current
  position is latched and held. Hold stops the pitch axis from sagging under
  gravity, which pure zero-velocity control would allow.
- Goto switches to Hold when the axis is within 0.002 rev of the target and
  nearly stopped.

## Travel limits and safety

Three layers, from gentle to drastic:

1. **Soft limit.** Velocity toward a limit is capped at `sqrt(2·a·d)`, where
   `d` is the distance left (minus `soft_limit_margin_rev`) and `a` is 80 % of
   the accel limit. This is the fastest speed from which the axis can still
   brake to a stop in time. In practice the gimbal slows down smoothly and
   stops just short of the limit, about 0.49 rev for a 0.5 rev limit. Moving
   away from the limit is never restricted.
2. **Clamping.** Hold points and Goto targets are clamped to
   `[min_rev, max_rev]`.
3. **Trip.** This stops both motors and disarms the gimbal. It happens if:
   - a position is measured past a limit by more than `trip_margin_rev`;
   - moteus reports a fault or a position timeout;
   - a motor misses more than 20 consecutive replies (100 ms).

   The reason is printed and kept in the state. Arm again to
   continue. Arm is refused if a motor is offline or sitting outside its limits.

Outside the program, every command also carries `watchdog_s`, and
`max_torque` limits torque.

## Tuning guide

| Symptom | Change |
|---|---|
| Starts or stops are jerky | lower that axis's `accel_limit` |
| Feels sluggish or laggy | raise that axis's `accel_limit` |
| Axis jerky or stuttery at low speed (stiction / cogging) | raise its speed and accel limits; very slow motion on a geared motor tends to stick-slip |
| Too fast at full stick | lower `gain` and/or `max` |
| Hard to make small corrections | raise `expo` (towards 1), or use L1 |
| Moves when the stick is untouched | raise `deadzone` |
| Drifts after releasing the stick before holding | lower `hold_entry_speed` slightly |
| Buzzes or oscillates while holding | moteus servo gains (`servo.pid_position.*` on the controller via `moteus_tool`), not this code |
| Axis moves the wrong way | flip `direction` |
| Wrong motor answers to an axis | swap `motor_id` (and `can_bus`) |
| `not responding on CAN bus N` at start-up | check the controller's ID and which pi3hat port (JC1–JC5 = bus 1–5) it is plugged into; set `can_bus` to match |

## First power-up

Do this after installing, after changing wiring, and once after a power cycle.
Keep a hand on the motor power switch.

1. **Motors off, just look.** The page should say `safe`. Turn each axis by hand:
   the right one should change, and grow for right and up. If a motor is missing,
   the page names it with its ID and bus.
2. **Compare the position across a power cycle.** Note yaw and pitch, switch motor
   power off and on without moving anything, and compare. Yaw has an 8:1 reducer,
   so its absolute position may come back different by a multiple of 1/8 rev. If it
   does, **do not arm**: the limits would be in the wrong place. The motor needs an
   output encoder reference first.
3. Check that 0 is where Home should go, and that +-0.5 rev is clear on both sides.
4. Arm, with Fine on. Move each axis a little and check the direction.
5. Press STOP while moving. Then close the browser while moving, and switch the
   controller off while moving: it should brake, hold, and disarm after 5 s.
6. Drive slowly toward each limit: it should slow down and stop at about 0.49.

## The PWM header

Nothing drives GPIO13 (PWM) and the DIR pin any more. Before connecting anything:
the old code set GPIO2 (physical pin 3) low as DIR, while its comment said
physical pin 32, which is GPIO12. Measure which one it is. GPIO2 has a pull-up on
the Pi, so it is **high** until software changes it, although DIR must always be
low.
