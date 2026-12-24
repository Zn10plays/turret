# Cameras

The service runs whatever is plugged in, and follows changes while running:

| Connected | Mode |
|---|---|
| nothing | none; the gimbal works normally |
| one camera | mono |
| two cameras | stereo pairs |

- Roles go by serial number (`cameras.left_serial`, `right_serial`). A role without
  one takes any unclaimed camera and remembers it, so replugging doesn't swap sides.
- A camera that fails is retried after 2 s, then ever longer, up to 60 s. It must
  deliver images on its own before it joins the other one, so it can't keep
  interrupting it. The page shows the error.
- Only USB cameras are looked for: searching for GigE cameras blocks for about
  250 ms each time. `camera_probe` finds both.

Code: `CameraManager` (`include/turret/camera/camera_manager.h`).

## Using them

Everything is on the page: on/off, presets, exposure, gain, frame rate limit, ROI,
snapshots. Size and frame rate always apply to both cameras; ROI position, exposure
and gain can differ. Presets in the config file can't be changed from the page;
others are kept in `service.state_dir`.

The page's video is a scaled JPEG stream (15 fps) that costs nothing while nobody
watches. Snapshots are the next full-resolution frame, or synchronised pair, as
lossless PNG, and are refused when the disk is nearly full.

Only one program can use a camera at a time. To run `camera_probe` next to the
service: `turretctl borrow cameras -- build/apps/camera_probe --sweep`.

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
build/apps/camera_probe                                  # list cameras
build/apps/camera_probe --index 0 --sweep                # max fps for ROI sizes from full down to 1/16
build/apps/camera_probe --index 0 --roi 320x240 --exposure 500 --seconds 5   # measured fps
```

**Moving the ROI while streaming** (`SetRoiOffset` / `StereoRig::MoveRoi`)
keeps the high frame rate of a small ROI while following a target across the
sensor. The page's ROI editor and the D-pad do this.

## Stereo sync

| `cameras.sync` | Setup | Wiring |
|---|---|---|
| `auto` (default) | tries the cable; without pairs after 2 s both run freely, and the page says "not synced" | optional |
| `cable` | left outputs ExposureActive on Line2 and triggers right on Line1 | left Line2 → right Line1, common ground; check the pinout, opto-isolated lines may need a pull-up |
| `software` | the Pi triggers both | none; as exact as the Pi's timing |
| `free` | no sync, frames paired by arrival | none; not for moving scenes |

Frames are paired by arrival time, within half a frame period. Unpaired frames
count as dropped.

## Processing frames

```cpp
auto sub = cameras.Subscribe("name", [](const camera::FrameSet& f) {
    // own thread; f.left / f.right, f.is_pair()
}, /*max_fps=*/0);
```
Each subscriber only gets the newest frame, so a slow one skips frames and never
delays capture. See [extending.md](extending.md#add-a-tracker-follow-the-moon).

## The `Camera` interface

`include/turret/camera/camera.h` defines a vendor-neutral interface. Anything that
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

## Hardware

| Role | Model | Serial | Notes |
|---|---|---|---|
| right | acA2000-165um (ace USB3, mono, CMV2000) | 21720592 | 2048×1088, up to 165 fps at full frame |
| left | not connected yet | — | set `cameras.left_serial` once known |

**Measured on this Pi 4** with the old software (pylon 26.11.2, `usbfs_memory_mb=1000`, one camera):

| ROI | Exposure | Max fps (camera) | Measured fps |
|---|---|---|---|
| 2048×1088 (full) | 1 ms | 168.9 | 167.3 |
| 1024×544 | 2 ms | 333.6 | — |
| 640×480 | 1 ms | 376.8 | 374.1 |
| 512×272 and smaller | 2 ms | 484.3 | — |

The old software also reported 0 dropped frames, but it counted received images, so it
could not have noticed a gap. The new code uses the camera's own frame number; measure
again with `camera_probe` or the page.

At 2 ms exposure, the rate tops out at about 484 fps for any ROI under
roughly 512×272, because the exposure itself becomes the limit. Use a
shorter exposure to go faster.

A single camera at full frame (about 370 MB/s) works on the Pi 4. With two
cameras, the Pi 4's USB3 bandwidth is shared, so expect to need a smaller ROI
or binning to keep both at high rates.

Plug the camera into a **blue USB3 port**. Check that it linked at 5 Gbps:
`cat /sys/bus/usb/devices/2-*/speed` should print `5000`.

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
   scripts/dev_build.sh
   build/apps/camera_probe               # should list the acA2000-165um
   build/apps/camera_probe --serial 21720592 --sweep
   build/apps/camera_probe --serial 21720592 --roi 640x480 --exposure 1000 --seconds 5
   ```

For GigE cameras (if any are added later), enable jumbo frames on the NIC and
set `gige_packet_size`.

