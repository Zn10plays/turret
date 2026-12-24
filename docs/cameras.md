# Cameras

There are three cameras on the gimbal:

| Camera | Code | Status |
|---|---|---|
| Main camera | `MainCamera` (`include/main_camera.h`): PWM on GPIO13 via pigpio, driven by L2 while armed | working |
| Basler stereo pair | `Vision` → `StereoRig` / `BaslerCamera` (`include/camera/`) | right camera (acA2000-165um, s/n 21720592) connected; left not yet |
| Mini camera | — | not implemented yet; see [extending.md](extending.md) |

## Main camera

The main camera takes a PWM value of 0–1, which is mapped to a duty cycle
between `Constants::Trigger::MIN_DUTY` and `MAX_DUTY` at `DEFAULT_FREQ_HZ`. A
value of 0 switches the output off. The DIR pin on the UT header must always be
LOW, and `MainCamera::Initialize()` makes sure of that.

## Viewing and snapshots

**Browser view.** While `turret` is running, open `http://<pi-address>:8080/`
from any machine on the same network. On this Pi that is
`http://192.168.1.164:8080/` (Wi-Fi) or `http://192.168.50.2:8080/` (Ethernet).
The page shows:

- a live view of each connected camera, with a caption giving the camera
  name, frame number and image size;
- a status line: armed/safe, yaw and pitch, camera mode and frame rate, and the
  last snapshot;
- a **Snapshot** button.

The view is a JPEG stream at `VIEW_MAX_FPS` (15 fps), scaled to at most
`VIEW_MAX_WIDTH` (1024 px). The camera keeps running at full rate for
processing. The stream only does work while a page is open, and it never
holds camera buffers.

To view the camera **without** the gimbal, controller or `sudo`, run
`./build/camera_view` (options: `--roi 640x480 --exposure 1000 --port 8081`).
This is useful for focusing and setting exposure. Only one program can use
the camera at a time, so stop `turret` first.

**Snapshots.** Press **R1** on the controller or the page's **Snapshot**
button. The next full-resolution frame is saved untouched as a PNG in
`snapshots/` in the project folder (`Constants::Stream::SNAPSHOT_DIR`). In
stereo mode, both images of one synced pair are saved with the same
timestamp. Files are named
`YYYYmmdd-HHMMSS-mmm_<camera>_f<frame number>.png`. Mono8 is saved as 8-bit
grey, Mono10/12 as 16-bit, and Bayer as the raw colour pattern. Saving
happens on a background thread, so it never stalls the camera or the
control loop. The camera must be streaming: it starts automatically
(`AUTOSTART_CAMERA`), and Square toggles it.

| Address | What |
|---|---|
| `/` | the page |
| `/stream/<camera>` | MJPEG stream (e.g. `/stream/right`), usable in VLC or other tools |
| `/frame/<camera>` | latest single JPEG |
| `/api/status` | JSON status |
| `/api/snapshot` | request a snapshot |

Code: `include/stream/web_view.h` (server), `include/stream/snapshot_writer.h`,
and `include/stream/frame_convert.h` (Frame ↔ OpenCV). The page has **no
password**, so anyone on the network can view it and take snapshots. Run with
`--no-web` to turn it off.

## The `Camera` interface

`include/camera/camera.h` defines a vendor-neutral interface. Anything that
implements it can be used on its own or inside a `StereoRig`.

```cpp
cam.Open();                    // find and open the device
cam.Configure(config);         // apply a CameraConfig (not while grabbing)
cam.Start([](const Frame& f) { /* runs on the grab thread */ });
cam.SetRoiOffset(x, y);        // live: move the ROI while streaming
cam.SetExposure(us);           // live
cam.SetRoi({w, h, -1, -1});    // size change: stops, reconfigures, restarts
cam.Stop(); cam.Close();
```

### `Frame`

A frame carries `data`, `size`, `width`, `height`, `stride`, the ROI offset,
`pixel_format`, the camera's own timestamp, a frame number, the host arrival
time and the camera name.

**Frames are zero-copy.** `data` points straight into the driver's buffer, and
that buffer is returned to the pool only after every copy of the `Frame` has
been released. Copying a `Frame` is cheap because it shares that buffer, but
holding onto many frames starves the driver (`buffer_count`, default 16). If
you need the pixels for longer, copy them out.

### `CameraConfig` (main fields)

| Field | Meaning |
|---|---|
| `serial` / `device_index` | which camera to open; the serial wins if it is set |
| `pixel_format` | GenICam name, e.g. `Mono8`, `Mono12p`, `BayerRG8` |
| `roi` | `{width, height, offset_x, offset_y}`. A size of 0 means full sensor; an offset below 0 centres the ROI |
| `binning_h/v` | applied before the ROI, so the ROI is in binned pixels |
| `exposure_us`, `gain_db`, `auto_exposure` | exposure and gain. A negative gain leaves the gain unchanged |
| `frame_rate_hz` | 0 or less means as fast as possible |
| `trigger` | `FreeRun`, `Software` or `Hardware` (on `trigger_line`) |
| `strobe_line` | drive this output line with ExposureActive, so this camera can act as a sync master |
| `latest_image_only` | drop old frames instead of queueing them (lowest latency) |
| `max_throughput` | lift the USB3 bandwidth limit |
| `extra_params` | any other GenICam feature as name/value strings, applied last |

`extra_params` lets you use any camera feature without changing code, for
example `{"SensorReadoutMode", "Fast"}` or `{"BslImmediateTriggerMode", "On"}`.
From the command line, use `camera_probe --set Name=Value`.

## Getting maximum frame rate

On most sensors, frame rate is limited by:

1. **ROI height.** Read-out time scales with the number of rows. Cutting the
   height gives the biggest gain. Cutting the width helps much less, and only
   if bandwidth is the bottleneck.
2. **Exposure.** The frame period can never be shorter than the exposure. With
   a 2 ms exposure, the ceiling is about 500 fps.
3. **Link bandwidth.** USB3 tops out at about 350 MB/s, and GigE at about
   110 MB/s. Use 8-bit formats, binning, or a smaller ROI.
4. **Sensor mode.** Some models have `SensorReadoutMode=Fast`.

`BaslerCamera::Configure` sets the frame rate as high as possible (unless you
give `frame_rate_hz`) and lifts the throughput limit. It then logs what the
camera reports as its maximum (`ResultingFrameRate`). To see what you actually
get:

```bash
./camera_probe                                  # list cameras
./camera_probe --index 0 --sweep                # max fps for ROI sizes from full down to 1/16
./camera_probe --index 0 --roi 320x240 --exposure 500 --seconds 5   # measured fps
```

**Moving the ROI while streaming** (`SetRoiOffset` / `StereoRig::MoveRoi`)
keeps the high frame rate of a small ROI while following a target across the
sensor. The D-pad does this in `turret`.

## Stereo (`StereoRig`)

`StereoRig` owns two `Camera`s. It gives both the same pixel format, ROI and
binning, sets up synchronisation, and pairs the left and right frames. Each
pair is passed to your callback as a `StereoFrame`.

| `StereoSync` | Setup | Wiring |
|---|---|---|
| `MasterSlave` (default) | left free-runs and outputs ExposureActive on `master_output_line` (Line2); right is triggered on `slave_input_line` (Line1) | left Line2 → right Line1, plus a common ground. Check your model's I/O pinout: opto-isolated lines may need a pull-up |
| `External` | both cameras are triggered on `external_input_line` | an external pulse source to both cameras |
| `Software` | the rig triggers both cameras from the host, at `software_trigger_hz` (0 means as fast as pairs complete) | none. Sync is only as good as host timing (sub-ms) |
| `FreeRun` | no sync. Frames are paired by arrival time | none. For bring-up only |

Pairing matches frames by host arrival time, within a tolerance that defaults
to under half a frame period. Unmatched frames are counted in
`stats().dropped_left/right`. If you see drops, check the sync wiring or lower
the frame rate.

```cpp
auto rig = StereoRig::CreateBasler(config);
rig->Open();
rig->Start([](const StereoFrame& p) {
    // p.left, p.right, p.skew_ms. Runs on a camera thread: keep it fast.
});
rig->MoveRoi(x, y);   // both cameras, live
```

In `turret`, the stereo callback is the `on_stereo` lambda in `main.cpp`. That
is where stereo processing plugs in.

## Hardware

| Role | Model | Serial | Notes |
|---|---|---|---|
| right | acA2000-165um (ace USB3, mono, CMV2000) | 21720592 | 2048×1088, up to 165 fps at full frame |
| left | not connected yet | — | set `Constants::Stereo::LEFT_SERIAL` once known |

**Measured on this Pi 4** (pylon 26.11.2, `usbfs_memory_mb=1000`, one camera):

| ROI | Exposure | Max fps (camera) | Measured fps | Dropped |
|---|---|---|---|---|
| 2048×1088 (full) | 1 ms | 168.9 | 167.3 | 0 |
| 1024×544 | 2 ms | 333.6 | — | — |
| 640×480 | 1 ms | 376.8 | 374.1 | 0 |
| 512×272 and smaller | 2 ms | 484.3 | — | — |

At 2 ms exposure, the rate tops out at about 484 fps for any ROI under
roughly 512×272, because the exposure itself becomes the limit. Use a
shorter exposure to go faster.

A single camera at full frame (about 370 MB/s) works on the Pi 4. With two
cameras, the Pi 4's USB3 bandwidth is shared, so expect to need a smaller ROI
or binning to keep both at high rates.

Plug the camera into a **blue USB3 port**. Check that it linked at 5 Gbps:
`cat /sys/bus/usb/devices/2-*/speed` should print `5000`.

## One camera or two: `Vision`

The stereo pair is being brought up one camera at a time. `Vision`
(`include/camera/vision.h`) is what `turret` uses. At start-up it checks
which cameras are connected:

| Connected | Mode | What runs |
|---|---|---|
| left + right | `stereo` | `StereoRig`, with synced pairs → `on_stereo` callback |
| one of them | `mono-right` / `mono-left` | that camera alone, free-running → `on_mono` callback |
| none, or built without pylon | — | cameras disabled; the gimbal still works |

Each role is chosen by serial from `Constants::Stereo`. A role with an empty
serial takes any camera that the other role hasn't claimed. Right now
`RIGHT_SERIAL = "21720592"` and `LEFT_SERIAL = ""`, so plugging in the second
camera switches the app to stereo with no code change. Set `LEFT_SERIAL`
afterwards to pin it down. The status line shows the mode, whether streaming
is on, and the frame or pair rate. Square starts and stops streaming. The
D-pad moves the ROI.

Both processing hooks (`on_stereo`, `on_mono`) are in `main.cpp`.

## Installing pylon

Basler's site needs a browser: the download sits behind a licence page.

1. On the Pi, or on any computer followed by `scp` to the Pi, download
   **pylon … Camera Software Suite Linux ARM 64 bit** from
   https://www.baslerweb.com/en/downloads/software/. Filter by pylon / Linux
   ARM. Either the Debian bundle or the plain `.tar.gz` works.
2. Install it:
   ```bash
   sudo ./scripts/install_pylon.sh ~/Downloads/<downloaded file>
   ```
   This installs pylon to `/opt/pylon` and adds the udev rule, so the camera
   works without root. It also raises the kernel's USB buffer memory
   (`usbfs_memory_mb`) from 16 to 1000 MB, both immediately and on every boot
   via `/boot/firmware/cmdline.txt`; a backup of that file is kept. The
   script is safe to run again.
3. Reboot once (for the boot setting), then rebuild and test:
   ```bash
   cd build && cmake .. && make -j3      # look for "Basler pylon support: ON"
   ./camera_probe                        # should list the acA2000-165um
   ./camera_probe --serial 21720592 --sweep
   ./camera_probe --serial 21720592 --roi 640x480 --exposure 1000 --seconds 5
   ```

For GigE cameras (if any are added later), enable jumbo frames on the NIC and
set `gige_packet_size`.

