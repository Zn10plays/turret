# Gimbal control

Code: `include/gimbal.h`, `src/gimbal.cpp`, `include/teleop.h`.
Tunables: `Constants::Gimbal` and `Constants::Teleop` in `include/constants.h`.

## Units and frame

- Positions are in **revolutions** of the gimbal output. Velocities are in
  rev/s.
- Positive means yaw right and pitch up. `YAW_DIRECTION` / `PITCH_DIRECTION`
  (±1) map that onto each motor's own direction.
- With `LIMITS_RELATIVE_TO_STARTUP = true` (the default), the pose at power-up
  becomes 0 and the limits are measured from there. Set it to `false` to use
  the raw moteus position instead.

## From stick to motor

```
stick ──► deadzone ──► expo ──► × gain ──► × fine scale ──► teleop cap      (teleop.h)
                                                                   │
                                                         Gimbal::SetVelocity
                                                                   │
          speed cap (*_MAX_SPEED_REV_S) ──► soft limit ──► mode logic ──► moteus   (gimbal.cpp)
```

1. **Deadzone** (`DEADZONE`): stick values below this count as zero. Above it,
   the range is rescaled to start at 0, so motion begins smoothly and never
   jumps.
2. **Expo** (`EXPO`, 0–1): blends a linear and a cubic response. 0 is linear.
   At 0.5, half stick gives about 28 % of full speed, which makes small
   corrections easy.
3. **Gain** (`YAW_GAIN_REV_S`, `PITCH_GAIN_REV_S`): the velocity at full stick.
4. **Fine scale** (`FINE_SCALE`): a multiplier applied while L1 is held.
5. **Teleop cap** (`YAW_MAX_REV_S`, `PITCH_MAX_REV_S`): the limit on manual
   speed.
6. **Gimbal speed cap** (`YAW_/PITCH_MAX_SPEED_REV_S`): a hard cap on velocity from any
   source, including future auto-tracking.
7. **Soft limit**: see below.
8. **moteus** ramps toward the commanded velocity at `YAW_/PITCH_ACCEL_LIMIT_REV_S2`.
   **This ramp is what makes motion smooth.** Lower it for softer starts and
   stops, raise it for snappier response.

Only the left stick's Y axis drives pitch, and only the right stick's X axis
drives yaw. The unused stick axes are ignored, so diagonal drift on one stick
never moves the other axis.

## Control modes (per axis)

| Mode | When | What is sent to moteus |
|---|---|---|
| **Velocity** | the commanded velocity is not zero | `position = NaN`, `velocity = v`, `accel_limit`. This is pure velocity control |
| **Hold** | after the stick is released and the axis has slowed below `HOLD_ENTRY_SPEED_REV_S`, and right after Arm | `position = latched point`, `velocity = 0` |
| **Goto** | after `Home()` / `SetTarget()` | `position = target`, with `velocity_limit = *_GOTO_SPEED_REV_S` |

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
   `d` is the distance left (minus `SOFT_LIMIT_MARGIN_REV`) and `a` is 80 % of
   the accel limit. This is the fastest speed from which the axis can still
   brake to a stop in time. In practice the gimbal slows down smoothly and
   stops just short of the limit, about 0.49 rev for a 0.5 rev limit. Moving
   away from the limit is never restricted.
2. **Clamping.** Hold points and Goto targets are clamped to
   `[MIN_REV, MAX_REV]`.
3. **Trip.** This stops both motors and disarms the gimbal. It happens if:
   - a position is measured past a limit by more than `LIMIT_TRIP_MARGIN_REV`;
   - moteus reports a fault or a position timeout;
   - a motor misses more than 20 consecutive replies (100 ms).

   The reason is printed and kept in `Gimbal::fault_message()`. Press Cross to
   re-arm. Arm is refused if a motor is offline or sitting outside its limits.

Outside the program, every command also carries `WATCHDOG_TIMEOUT_S`, and
`MAX_TORQUE_NM` limits torque.

## Tuning guide

| Symptom | Change |
|---|---|
| Starts or stops are jerky | lower that axis's `*_ACCEL_LIMIT_REV_S2` |
| Feels sluggish or laggy | raise that axis's `*_ACCEL_LIMIT_REV_S2` |
| Axis jerky or stuttery at low speed (stiction / cogging) | raise its speed and accel limits; very slow motion on a geared motor tends to stick-slip |
| Too fast at full stick | lower `*_GAIN_REV_S` and/or `*_MAX_REV_S` |
| Hard to make small corrections | raise `EXPO` (towards 1), or use L1 |
| Moves when the stick is untouched | raise `DEADZONE` |
| Drifts after releasing the stick before holding | lower `HOLD_ENTRY_SPEED_REV_S` slightly |
| Buzzes or oscillates while holding | moteus servo gains (`servo.pid_position.*` on the controller via `moteus_tool`), not this code |
| Axis moves the wrong way | flip `YAW_DIRECTION` / `PITCH_DIRECTION` |
| Wrong motor answers to an axis | swap `YAW_MOTOR_ID` / `PITCH_MOTOR_ID` (and their `*_CAN_BUS`) |
| `not responding on CAN bus N` at start-up | check the controller's ID and which pi3hat port (JC1–JC5 = bus 1–5) it is plugged into; set `*_CAN_BUS` to match |

## First power-up checklist

1. Run `sudo ./turret --no-stereo` and check that both motors report a raw
   position at start-up.
2. Press Cross. The status line should show `ARMED` and `hold/pos` for both
   axes.
3. Nudge the right stick a little: yaw should move, and to the right for
   stick-right. Nudge the left stick: pitch should move up for stick-up. Fix
   the IDs and directions if not.
4. Drive slowly toward each limit and confirm the axis slows and stops near
   ±0.49 rev.

## Commanding the gimbal from code

The gimbal does not care where commands come from. For example, a tracker could
replace or blend with the sticks in the main loop:

```cpp
// in the main loop, instead of / in addition to the stick velocities
double yaw_vel = kp * pixel_error_x;          // rev/s
double pitch_vel = kp * pixel_error_y;
gimbal->SetVelocity(yaw_vel, pitch_vel);      // still capped + soft-limited
gimbal->Update();

gimbal->SetTarget(0.1, -0.05);                // or move to an absolute pose
```

Read the state back with `gimbal->yaw()` / `gimbal->pitch()`, which return an
`AxisState` holding position, velocity, torque, mode, command velocity and so
on. See [extending.md](extending.md) for a full recipe.
