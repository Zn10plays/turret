# Turret

A two-axis turret you aim like in a video game: move the mouse and it follows,
click to fire a toy launcher, or lock on to a target and let it track. It runs on a
Raspberry Pi 4 and is controlled from a web page, a PS4 controller, or both.

![The page, locked on to a balloon](docs/images/page-tracking.png)

*The page in demo mode, locked on to a target.*

> [!NOTE]
> **Not yet tried on the real turret** (December 2026): mouse aiming, firing, calibration
> and tracking have only been tested in simulation. Before the first real use, do the
> [first power-up checks](docs/hardware.md#first-power-up).
> Taking over the project? Start with the [handoff page](HANDOFF.md).

| | |
|---|---|
| **Moves** | yaw and pitch, ±0.5 turn each, two moteus motors at 200 Hz |
| **Sees** | black-and-white Basler camera with an 8 mm lens, up to 377 frames/s at 640×480 |
| **Tracks** | balloons and other objects that stand out from the background |
| **Fires** | only when a person presses the trigger; tracking never does |
| **Starts** | at boot, with the motors off, whatever is or isn't plugged in |

**Contents:**
[Try it](#try-it-without-hardware) ·
[Hardware](#hardware) ·
[Setup](#setup) ·
[Connection](#connection) ·
[Usage](#usage) ·
[Aim and calibration](#aim-and-calibration) ·
[How it works](#how-it-works) ·
[Settings](#settings) ·
[Troubleshooting](#troubleshooting) ·
[Development](#development)

> [!WARNING]
> The web page has **no password**. Anyone on the same network can arm, move and
> fire the turret. Keep people clear of it and a hand near the motor power switch.

## Try it without hardware

Simulated motors, camera and targets. Needs no root and touches no hardware. The first
build takes a few minutes.

```bash
scripts/dev_build.sh                          # build and test
build/apps/turretd --config config/dev.yaml   # then open http://<pi-address>:8081
```

## Hardware

![What plugs in where](docs/images/wiring.svg)

| Part | Details |
|---|---|
| Computer | Raspberry Pi 4 (4 GB), Ubuntu 24.04, mjbots pi3hat |
| Yaw motor | moteus r4.11, **ID 2 on JC1**, 8:1 gearing |
| Pitch motor | moteus r4.11, **ID 1 on JC3**, 10:1 gearing |
| Camera | Basler acA2000-165um, serial 21720592, 8 mm lens, in a **blue** USB port. It sits on the moving head |
| Trigger | motor driver on the pi3hat's **UT** connector |
| Controller | PS4, Bluetooth |

The UT connector, from top to bottom with the Ethernet port at the top:

* Ground
* PWM (GPIO13, physical pin 33)
* DIR (GPIO12, physical pin 32) **ALWAYS NEEDS TO BE LOW**

controller mac (DO NOT DELETE)
> A4:53:85:D9:9F:D0

Travel is limited to ±0.5 turn because cables run to the test bed. No setting can
widen it.

## Setup

Do this once, on the Pi.

**1. Get the code and the tools**

```bash
sudo apt install git g++ cmake catch2 libyaml-cpp-dev libboost1.83-dev \
                 libopencv-dev libgpiod-dev network-manager iw dnsmasq-base
git clone git@github.com:Zn10plays/turret.git
cd turret
```

**2. Install the camera software.** Download *pylon Camera Software Suite, Linux
ARM 64 bit* from [Basler](https://www.baslerweb.com/en/downloads/software/) in a
browser (it asks you to accept a licence), then:

```bash
sudo scripts/install_pylon.sh ~/Downloads/<downloaded file>
```

**3. Prepare the Pi.** This switches on the PWM output for the trigger, keeps the
camera awake and the processor at full speed. It backs up every file it changes.

```bash
deploy/setup-pi.sh --check       # what is missing? changes nothing
sudo deploy/setup-pi.sh          # says at the end whether to reboot
```

**4. Build and test**

```bash
scripts/dev_build.sh
```

**5. Install the service**, so that it starts at boot:

```bash
deploy/install.sh --dry-run      # shows every step, changes nothing
sudo deploy/install.sh           # prints the address and the hotspot password
```

**6. Do the [first power-up checks](docs/hardware.md#first-power-up)** before arming
for the first time.

To run it once without installing it:

```bash
sudo build/apps/turretd --config config/turret.yaml    # Ctrl-C stops it
```

## Connection

| You have | Open |
|---|---|
| The same Wi-Fi as the Pi | `http://pi.local:8080` |
| A network cable to the Pi | `http://192.168.50.2:8080` |
| No Wi-Fi at all | join the Wi-Fi `turret`, then `http://10.42.0.1:8080` |

The Pi opens its own Wi-Fi, `turret`, when it finds no known network for about 45
seconds. Show its password with `sudo turretctl hotspot password`.

```mermaid
flowchart LR
    boot([Pi starts]) --> known{Known Wi-Fi<br/>within 45 s?}
    known -- yes --> wifi[Use that Wi-Fi]
    known -- no --> hot[Open hotspot<br/><b>turret</b>]
    wifi -- lost --> known
    hot -- "unused for 10 min" --> known
    cable[Network cable] -.- always[Works all the time]
```

Networks listed in `/etc/turret/blocked-wifi` (WhiteSky) are treated as if they
weren't there.

**PS4 controller.** Pair it once: hold **Share** and **PS** until the light flashes,
then run

```bash
bluetoothctl
scan on                      # wait until A4:53:85:D9:9F:D0 appears
pair A4:53:85:D9:9F:D0
trust A4:53:85:D9:9F:D0      # reconnects by itself from now on
```

After that, pressing **PS** connects it.

## Usage

1. Open the page. The frame of the picture shows the state.
2. Hold **E** for a second to arm. The motors now hold their position, and the page
   takes the mouse: there is no cursor any more. If it doesn't, click on the picture.
3. Move the mouse to turn the turret, as in a shooter. The crosshair stays in the middle.
4. Press the left button to lock on to a target, and hold the right one to fire.
5. Press **Space** to stop. It always works.

![The camera panel](docs/images/page-camera.png)

*Camera, Aim, System and Keys open next to the picture, with the keys 1, 2, 3 and ?.*

| | Mouse and keyboard | PS4 | Phone |
|---|---|---|---|
| **Stop** | **Space**, or the STOP button | **Circle** or **Options** | **STOP** button |
| Arm | hold E | Cross | hold the Arm button |
| Aim | mouse, or WASD and arrows | right stick = yaw, left stick = pitch | drag on the picture |
| Aim slowly | hold Shift | hold L1 | |
| Lock on, let go | left button or T | L2 | Lock button |
| Fire | right button | R2, further = faster | Fire button |
| Back to centre | H | Triangle | |
| Zoom | mouse wheel | | |
| Release the mouse | Esc. Once more is STOP | | |
| Camera on, off | Camera view | Square | Camera view |
| Snapshot | Camera view | R1 | Camera view |

**The view turns before the turret does.** The page shifts the picture at once when you
move the mouse, and the turret follows a moment later. While it is still turning, a small
yellow ring shows where the launcher points right now. The view can get ahead of the
turret by about 30 degrees at most.

**Aiming feels too slow or too fast?** Open *Aim* (key 2) and move the *Aim speed* slider. It
starts at 2×, and this browser remembers it. Hold Shift to aim slowly.

**The picture is upside down?** Open *Camera* (key 1) and switch *Mounted upside down* on. It
is saved, for left and right separately. Switch it before you calibrate; a calibration that is already
there is converted.

### What it does when

```mermaid
stateDiagram-v2
    direction LR
    [*] --> Unavailable
    Unavailable --> Safe: motors answer
    Safe --> Armed: Arm
    Armed --> Safe: Stop, or nobody<br/>in control for 5 s
    Armed --> Fault: something is wrong
    Fault --> Armed: Arm
    Fault --> Safe: Stop
```

| State | Motors | Trigger |
|---|---|---|
| Unavailable | not reachable, tried again every 2 s | off |
| Safe | off, can be turned by hand | off |
| **Armed** | hold or move | works |
| Fault | off, the page says why | off |

- **Who is in control:** one at a time. A PS4 stick takes over from the browser, and
  either takes over from the tracker.
- **If you lose the connection,** the trigger goes off within about 0.4 s, the turret brakes,
  holds, and switches its motors off after 5 seconds.

### Everyday commands

```bash
turretctl status                 # motors, cameras, network, addresses
turretctl logs -f                # follow the log
sudo turretctl restart           # after changing a setting
sudo turretctl stop              # until the next boot or start
sudo turretctl hotspot on        # and off
sudo turretctl deploy            # install a new build, with a way back
sudo turretctl rollback          # the version before
```

## Aim and calibration

![What the camera sees with the 8 mm lens](docs/images/field-of-view.svg)

Use **full** to find a target and **fast** to follow it.

**What does the turret need to know about the camera?** It works from the start,
because it sees its own aiming error in the picture and keeps correcting it. Each
step makes it more exact, mainly for fast targets and away from the centre:

| | What it is | Needed? | How to get it |
|---|---|---|---|
| Focal length | how many degrees one pixel is | the 8 mm in the settings is a good start | already set |
| Distortion | how the lens bends the picture at the edges | recommended | checkerboard |
| Tilt | how the camera sits on the head | recommended | calibration by moving |
| Crosshair | where the launcher really hits | yes, to hit | set it on the page |
| Offset | distance between camera and launcher | no | covered by the crosshair, at the distance it was set for |

**Set the crosshair.** Fire at a wall at the distance you usually shoot from, open *Aim*
on the page, and move the crosshair to where it hit. It is exact at that distance. With the
launcher 10 cm beside the camera, a shot at twice or at nearly no distance lands up to 10 cm off.

**Calibrate the lens with a checkerboard** (about 15 minutes, once per lens):

1. `build/apps/turret_calibrate --print board.svg`, print it at 100 %, stick it to
   something flat and measure one square.
2. Switch to the **full** preset and take 10 to 20 snapshots. Move the board all over the
   picture, also into the corners, and tilt it in some of them.
3. Give it the snapshots, with the size of your square in mm:

```bash
sudo build/apps/turret_calibrate --board 9x6 --square 25 --serial 21720592 \
    --out /var/lib/turret/calibration /var/lib/turret/snapshots/*.png
```

It shows the error of each picture. The running service uses the result at once.

**Calibrate the tilt by moving** (a few minutes, no tools). In *Aim*, start the
calibration, click on a still object that stands out, and move the turret slowly by hand.
The page tells you which way until it has enough. Without a checkerboard calibration this
also measures the lens, a little less exactly. The object should be **10 m away or more**:
nearer, the distance between the camera and the axes falsifies the lens (about 3 % at 3 m).

## How it works

Everything runs in one program, `turretd`.

```mermaid
flowchart LR
    person[Web page or<br/>PS4 controller] -- aim --> arb{Who is<br/>in control?}
    cam[Camera] --> track[Tracker] -- aim --> arb
    arb --> lim[Limits and<br/>safety checks] --> mot[Yaw and pitch<br/>motors]
    person -- trigger --> gate{Armed?} --> fire[Trigger motor]
```

The trigger has a path of its own that starts at a person, so the tracker can't fire.

### Tracking

```mermaid
flowchart LR
    img[New image] --> find[Find the target<br/>near where it<br/>should be]
    find --> ang[Pixel to angle,<br/>lens corrected]
    pose[Where the turret<br/>pointed at that<br/>moment] --> ang
    ang --> filt[Direction in the room,<br/>smoothed and<br/>predicted ahead]
    filt --> aim[Aim there,<br/>200 times a second]
    filt -. where to look next .-> find
```

Because it works with directions in the room instead of pixels, the turret's own
movement doesn't look like the target moving.

```mermaid
stateDiagram-v2
    direction LR
    [*] --> Acquire: lock on
    Acquire --> Track: found
    Track --> Coast: out of sight
    Coast --> Track: seen again
    Coast --> Search: after 0.25 s
    Search --> Track: found
    Search --> [*]: after 2 s
```

- **Coast:** carries on along the predicted path.
- **Search:** holds still and looks in a wider area.

**To lock on,** click on the target or just beside it. The turret must already be armed,
otherwise the tracker only watches until you click again. It also only watches when the
crosshair is outside the picture, or when it points more than about 80° up or down.
Moving the turret by hand ends the tracking movement.

> [!WARNING]
> If the target disappears, for example because a balloon popped, the search can find a
> **similar object nearby and turn to it by itself**. Let go of the trigger as soon as you
> lose the target.

### What stops it

Each layer works even if the one before it fails:

1. You let go: the turret brakes and holds.
2. It slows down by itself before the end of its travel.
3. It switches off on any problem: a blocked or runaway axis, a motor fault, a lost
   motor, a position beyond the limit.
4. The motors stop by themselves 0.1 s after the last command, and the trigger output
   after 0.1 s too, even if the program crashes.

### Camera speed

![Camera frame rate by picture size](docs/images/frame-rate.svg)

Received on this Pi: 167 frames/s with the full picture and 374 at 640×480. The
exposure limits it too: 2 ms allows at most about 500 frames/s.

## Settings

`/etc/turret/turret.yaml` for the installed service, `config/turret.yaml` in the
code. A typo is reported and never ignored.

| Setting | Now | What it does |
|---|---|---|
| `motion.yaw.max_speed`, `motion.pitch.max_speed` | 1.0, 0.7 | top speed in turns per second |
| `motion.yaw.accel_limit`, `motion.pitch.accel_limit` | 4.0, 2.5 | lower = softer, higher = snappier |
| `motion.yaw.min_rev`, `max_rev` | -0.5, 0.5 | travel, can only be made smaller |
| `trigger.min_duty`, `max_duty` | 0.40, 0.55 | motor power at a light and a full press |
| `cameras.lens_mm` | 8 | focal length printed on the lens |
| `cameras.presets` | full, fast | picture sizes offered on the page |
| `web.port` | 8080 | |

```bash
turretctl check-config           # is the file valid?
sudo turretctl restart           # use it
```

All settings: [docs/reference.md](docs/reference.md#all-settings).

## Troubleshooting

Start with `turretctl status` and `turretctl logs`.

| Problem | Try |
|---|---|
| The page doesn't open | `turretctl status` lists the addresses. `sudo ufw status` should allow port 8080 |
| It can't create `/run/turret` | `turretd` needs `sudo` with the real hardware |
| A motor doesn't answer | the page names its ID and bus. Check its power and that yaw is on JC1 and pitch on JC3 |
| It asks to confirm the position | look at the turret: confirm only if the readings are right ([why](docs/hardware.md#is-the-position-right)) |
| "is not following" | something blocks the axis, or it is too weak for `accel_limit` |
| The trigger does nothing | it must be armed. The page says if the output isn't ready; then `deploy/setup-pi.sh --check` shows what is missing |
| No camera | use a blue USB port. `build/apps/camera_probe` lists what it finds |
| Slow video or lost frames | use the **fast** preset. `cat /sys/bus/usb/devices/2-*/speed` should say 5000 |
| Tracking loses the target | choose something that stands out more, use the **fast** preset, or shorten the exposure |
| The hotspot doesn't appear | wait 45 s, then `journalctl -u turret-hotspot` |
| "another instance is already running" | the service has the hardware: `sudo turretctl stop`, or [borrow it](docs/development.md#work-with-the-real-hardware) |

## Development

```bash
scripts/dev_build.sh                 # build everything and run all tests
scripts/dev_build.sh test_gimbal     # one part
```

No test touches the hardware. Building never disturbs the running service.

| Folder | |
|---|---|
| `apps/` | `turretd` (the service), `turretctl` (its commands), camera tools |
| `src/`, `include/turret/` | the code, one folder per module: `motion` `input` `trigger` `track` `calib` `camera` `stream` `web` `core` |
| `web/` | the page |
| `config/` | `turret.yaml` (real hardware), `dev.yaml` (simulated) |
| `deploy/`, `scripts/` | installer, services, hotspot, setup and build scripts |
| `tests/` | |

| Read more | |
|---|---|
| [HANDOFF.md](HANDOFF.md) | taking over the project: what is tested, what comes next, known problems |
| [docs/hardware.md](docs/hardware.md) | first power-up, motors, tuning, cameras |
| [docs/reference.md](docs/reference.md) | every setting, how motion and limits work in detail |
| [docs/development.md](docs/development.md) | architecture, adding features, updating the service |
| [docs/api.md](docs/api.md) | controlling the turret from another program |
