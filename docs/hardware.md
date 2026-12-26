# Hardware

Bringing up the turret, and looking after its motors, trigger and cameras. For what
plugs in where, see [Hardware in the README](../README.md#hardware).

**Contents:** [First power-up](#first-power-up) · [Is the position right?](#is-the-position-right) ·
[Tuning the movement](#tuning-the-movement) · [Trigger](#trigger) · [Cameras](#cameras)

## First power-up

Do this after installing, after changing wiring, and once after a power cycle.
Keep a hand on the motor power switch.

1. **Motors off, just look.** The page should say `safe`. Turn each axis by hand:
   the right one should change, and grow for right and up. If a motor is missing,
   the page names it with its ID and bus.
2. **Compare the position across a power cycle.** The page asks to check the
   position: look at the axes, and confirm only if it is right. Then turn yaw to
   about 0.3 turn, switch motor power off and on without moving anything, and
   compare. If yaw reads differently, the page must ask again. **If it reads
   wrong and the page does not ask, do not arm.**
3. Set a limit in the controllers as well, with the service stopped: moteus's
   `servo.max_position_slip` is unlimited by default. 0.05 on both keeps a blocked
   axis from winding up even if this program misses it. Set it with
   `moteus_tool --console` and save it with `conf write`.
4. Check that 0 is where Home should go, and that +-0.5 rev is clear on both sides.
5. Arm, and hold Shift (L1) to go slowly. Move each axis a little and check the
   direction.
6. Press STOP while moving. Then close the browser while moving, and switch the
   controller off while moving: it should brake, hold, and disarm after 5 s.
7. Hold yaw still by hand and push the stick a little: it should trip with
   `is not following`, and not move after you let go. Let go only once it has
   tripped: before that it may jump by up to 0.1 rev (36°).
8. Drive slowly toward each limit: it should slow down and stop at about 0.49.
9. Check the trigger with the launcher **empty**: nothing while disarmed, a slow motor
   at a light press of L2, faster when pressed all the way, off when you let go, on
   STOP, and when you switch the controller off.

## Is the position right?

A motor controller only knows the angle of the motor itself. After power was off, the
position is therefore only known up to a fixed step, which depends on the gearing:

| Axis | Gearing | Step | After power-up |
|---|---|---|---|
| Pitch | 10:1 | 0.1 turn (36°) | trusted, because it always starts near its zero |
| Yaw | 8:1 | 0.125 turn (45°) | compared with the last known position |

If a reading can't be trusted, the travel limits would be off by the same step. So the
turret refuses to arm until someone looks at it and confirms the position on the page:

- the first time, or when the last position isn't known because the program ended
  without stopping properly or an axis was moving;
- when the motors come back more than 0.02 turn from the last reading;
- after a motor controller restarted by itself, for either axis;
- when pitch reads differently after its power was off while the program kept running.

A normal restart of the service needs nothing. A doubt stays until someone confirms, also
across restarts.

**If the reading is wrong, don't confirm.** Turn the axis to its centre by hand, switch
motor power off and on, check that it reads about 0, then confirm. This works if the
axis's zero is at its centre.

**It can't notice** yaw being turned by exactly 45° (or a multiple) while the power was
off, or pitch being far from its zero when the power comes on.

## Tuning the movement

Settings are under `motion` in the config file, see [reference.md](reference.md#all-settings).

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
| Trips with `is not following` although nothing blocks it | the axis lags: lower `accel_limit`, or raise `max_torque` or `max_slip_rev` |
| Wrong motor answers to an axis | swap `motor_id` (and `can_bus`) |
| `not responding on CAN bus N` at start-up | check the controller's ID and which pi3hat port (JC1–JC5 = bus 1–5) it is plugged into; set `can_bus` to match |

## Trigger

The motor driver hangs on the pi3hat's UT connector (the pi3hat manual calls the pins
TX and RX).

| Pin | Pi | |
|---|---|---|
| PWM | GPIO13, physical pin 33 | 15 kHz. 0 % released, 40 % at the start of the press, 55 % all the way |
| DIR | GPIO12, physical pin 32 | held low all the time |

The Pi's own PWM hardware makes the signal; `sudo deploy/setup-pi.sh` switches it on
once. It works only while the turret is armed and a person presses the trigger,
and only after the trigger was let go once since arming. It goes off by itself 0.1 s
after the program stops asking for it, or dies.

**Before connecting the motor driver,** measure against Ground with a multimeter:

| | Pin 33 (PWM) | Pin 32 (DIR) |
|---|---|---|
| released | 0 V | 0 V |
| light press of L2 | about 1.3 V | 0 V |
| pressed all the way | about 1.8 V | 0 V |

Don't use the Pi's headphone jack: it may use the same PWM hardware.

## Cameras

| Role | Model | Serial | |
|---|---|---|---|
| right | acA2000-165um, mono, 2048×1088, 5.5 µm pixels, 8 mm lens | 21720592 | on the moving head |
| left | not fitted yet | | set `cameras.left_serial` once known |

The service runs whatever is plugged in and follows changes while running: no camera,
one, or a stereo pair. A camera that fails is tried again after 2 s, then ever longer, up
to 60 s. Roles go by serial number, so replugging doesn't swap sides.

### Getting the highest frame rate

What limits it, most important first:

1. **Height of the picture.** The sensor is read row by row. A smaller width helps much
   less.
2. **Exposure.** 2 ms allows at most about 500 frames/s.
3. **USB.** About 350 MB/s, shared by both cameras. The full picture at full speed is
   already at this limit, so expect lost frames there.

| Size | Exposure | Camera's maximum | Measured |
|---|---|---|---|
| 2048×1088 (full) | 1 ms | 168.9 | 167.3 |
| 1024×544 | 2 ms | 333.6 | |
| 640×480 | 1 ms | 376.8 | 374.1 |
| 512×272 and smaller | 2 ms | 484.3 | |

Measured on this Pi 4 with the software before the rework.

```bash
turretctl borrow cameras -- build/apps/camera_probe              # list cameras
turretctl borrow cameras -- build/apps/camera_probe --sweep      # rate at each size
turretctl borrow cameras -- build/apps/camera_probe --roi 640x480 --exposure 1000 --seconds 5
```

(Without the service running, leave out `turretctl borrow cameras --`.)

### Two cameras

| `cameras.sync` | How | Wiring |
|---|---|---|
| `auto` (default) | tries the cable; without pairs after 2 s both run freely and the page says "not synced" | optional |
| `cable` | the left camera triggers the right one | left Line2 to right Line1, common ground. Check the pinout: opto-isolated lines may need a pull-up |
| `software` | the Pi triggers both | none; as exact as the Pi's timing |
| `free` | paired by arrival time | none; not for moving scenes |
