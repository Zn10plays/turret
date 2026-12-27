# Web API

A query string is ignored, except `viewer` on `/stream`.

One port serves the page, the JSON API, video and a WebSocket. There is **no
password**. Requests whose `Origin` header does not match the `Host` header are
rejected with 403 (HTTP and WebSocket), and `Host` must be an IP address,
`localhost`, or a bare / `.local` name, so other web sites cannot drive the
turret through your browser. Requests without `Origin` (curl) are allowed.

## HTTP

| Method, path | What |
|---|---|
| `GET /` and static files | the page, from `web.root` |
| `GET /api/state` | the same object as the WebSocket `state` message |
| `GET /stream/<left\|right>` | MJPEG (`multipart/x-mixed-replace`); with `?viewer=<id>` it replaces an older stream of that id and camera |
| `GET /frame/<left\|right>` | newest single JPEG (503 if none within 2 s) |
| `GET /api/snapshots` | `[{"name","bytes","unix_ms"}]`, newest first, max 200 |
| `GET /snapshots/<name>` | one PNG |
| `POST /api/stop` | disarm; for scripts and as a fallback for the STOP button |

Errors have the body `{"ok":false,"error":"..."}`. One address may have 4 video
streams open (8 in total); more get 503. The page may not use inline scripts.

Each picture of `/stream` carries a header that tells what belongs to it, one line of JSON:

```
X-Frame: {"t":81234567.8,"roi":[704,304,640,480],"pose":[0.0123,-0.004],"box":[1010.0,540.5,42.0,60.0]}
```

`t`: exposure, on the clock of `state.t`. `roi`: x, y, width, height on the sensor.
`pose`: yaw and pitch of the gimbal at that moment, rev; missing if the motors are not
available. `box`: centre x, y, width and height of the tracked target; missing without one.
A page should draw with these and not with the last `state`, which is of another moment.

## WebSocket `/ws`

Text frames, one JSON object each.

### Server → browser

`hello`, once: `{"type":"hello","client":7,"service":"turret","version":"..."}`

`state`, 20 times a second:
```json
{"type":"state","t":81234567.8,
 "motion":{"state":"safe","fault":"","loaned_to":"",
   "confirm_position":"","simulated":false,
   "source":"none","loop_hz":200.0,"loop_worst_ms":1.2,"overruns":0,
   "yaw":{"online":true,"position":0.01,"velocity":0,"torque":0,"temperature":30,
          "voltage":24,"command_velocity":0,"target":0,"min":-0.5,"max":0.5,
          "control":"hold","motor_mode":0,"motor_fault":0},
   "pitch":{},
   "trigger":{"driver":"sysfs","available":true,"error":"","value":0,"duty":0,"source":"none"}},
 "ps4":{"enabled":true,"connected":false,"device":""},
 "vision":{"enabled":true,"simulated":false,"streaming":true,"loaned_to":"",
   "mode":"mono","sync":"none","pair_hz":0,"skew_ms":0,
   "preset":"fast","presets":["full","fast"],"last_snapshot":"",
   "cameras":[{"name":"left","state":"absent","error":"","model":"","serial":"",
     "sensor_width":0,"sensor_height":0,"roi":{"width":0,"height":0,"x":0,"y":0},
     "exposure_us":0,"gain_db":0,"auto_exposure":false,"upside_down":false,"fps":0,"max_fps":0,
     "frame_rate_limit":0,"frames":0,"dropped":0}]},
 "track":{"enabled":true,"state":"off","steering":false,"message":"","camera":"right",
   "x":0,"y":0,"width":0,"height":0,"confidence":0,"yaw":0,"pitch":0,"fps":0,"latency_ms":0},
 "calibration":{"cameras":[{"camera":"right","source":"guess","fx":2182,"fy":2182,
     "crosshair_x":1023.5,"crosshair_y":543.5,"mount_known":false,"error_px":0}],
   "running":"","samples":0,"yaw_range":0,"pitch_range":0,"message":""},
 "control":{"holder":0,"yours":false},
 "network":{"available":false,"mode":"offline","ssid":"","signal":0,
   "addresses":[{"interface":"eth0","ip":"192.168.50.2"}]}}
```
- `t`: when it was made, ms of the server's clock (runs evenly, starts anywhere)
- `motion.state`: `unavailable`, `safe`, `armed`, `fault`, `on_loan`
- `motion.confirm_position`: not empty = why the position must be confirmed before
  the gimbal can be armed
- `motion.source`: `none`, `ps4`, `web`, `tracker`
- `vision.mode`: `none`, `mono`, `stereo`; `vision.sync`: `none`, `cable`,
  `software`, `not-synced`; camera `state`: `absent`, `idle`, `streaming`, `error`;
  `upside_down`: mounted so. Pictures and all positions are already turned upright
- axis `control`: `hold`, `vel`, `goto`, `aim`; in `aim`, `target` is the aim point,
  which runs a little ahead of `position`
- `motion.trigger`: `value` 0..1 as pressed, `duty` as sent to the motor, `source`
  who presses it (`none`, `ps4`, `web`)
- `track.state`: `off`, `acquire`, `track`, `coast` (target lost for a moment, moving
  on as predicted), `reacquire` (searching). `steering` false = only watching.
  `x y width height` are full sensor pixels, `yaw pitch` the target's direction in rev
- `calibration.cameras`: `source` is `guess`, `lens`, `board` or `motion`; `fx fy
  crosshair_x crosshair_y` in full sensor pixels, whatever the ROI. `running`: the
  camera being calibrated by motion
- `control.holder` is the client id holding browser control (0 = nobody)

`log`, new lines (the last 200 on connect):
`{"type":"log","entries":[{"seq":1,"unix_ms":0,"level":"info","module":"gimbal","text":"..."}]}`

`result`, for each message that carried an `id`: `{"type":"result","id":3,"ok":false,"error":"..."}`

### Browser → server

Any message may carry a numeric `id` to get a `result`. `ok` means accepted, not
finished. Camera and network results can arrive after later control results.

Any message may also carry `t`, the time it was sent in ms, by any clock that runs evenly.
What starts or moves something (`acquire`, `arm`, `home`, `goto`, `confirm_position`, `jog`,
`aim`, `trigger`, `track`) is then refused if it was held up on the way for more than 300 ms.
Send it: without it, an `arm` stuck in a bad network can undo a later stop.

| Message | Needs control | Notes |
|---|---|---|
| `{"type":"disarm"}` | no | always accepted |
| `{"type":"ping"}` | no | keeps the connection and control alive; send every 500 ms. A client that has pinged or steered and is then silent for 2 s is disconnected |
| `{"type":"acquire","force":false}` | no | take control; `force` takes it from another browser |
| `{"type":"release"}` | no | give control up |
| `{"type":"jog","yaw":0.2,"pitch":0,"fine":false}` | yes | stick values -1..1, sent at 20 Hz while moving; the axis stops if none arrive for 300 ms |
| `{"type":"aim","yaw":0.001,"pitch":0}` | yes | mouse movement: shifts the aim point by this many rev (right / up positive), at most 60 times a second. The gimbal follows; the aim point can only run ahead of it by `motion.aim_max_lead_rev` |
| `{"type":"trigger","value":1}` | yes | 0..1; repeat every 100 ms while pressed, off after 300 ms without. Only acts while armed, and only after it was seen at 0 since arming |
| `{"type":"track","camera":"right","x":900,"y":500,"steer":true,"taken":81234501.2}` | yes | follow what is at this point (full sensor pixels). `taken`, optional: the `t` of the picture it was chosen in, as the gimbal may have turned since. Moving the gimbal by hand ends the steering |
| `{"type":"track_stop"}` | no | |
| `{"type":"crosshair","camera":"right","x":1023.5,"y":543.5}` | yes | where the launcher points; saved |
| `{"type":"calibrate","action":"start","camera":"right"}` | yes | calibration by motion: `start`, then `track` a fixed object, move the gimbal around, then `finish` (or `cancel`) |
| `{"type":"arm"}` | yes | |
| `{"type":"home"}` | yes | |
| `{"type":"goto","yaw":0.1,"pitch":0}` | yes | revolutions |
| `{"type":"confirm_position","yaw":0.1,"pitch":0}` | yes | the operator checked that these readings are right; ignored if the axes are elsewhere by now |
| `{"type":"stream","on":true}` | no | cameras on/off |
| `{"type":"camera","camera":"right","settings":{...}}` | no | any of `width height offset_x offset_y exposure_us gain_db frame_rate_hz auto_exposure upside_down`; `camera` "" = all. `upside_down` is saved for the next start and not part of presets |
| `{"type":"preset","name":"fast"}` | no | |
| `{"type":"preset_save","name":"x"}` / `preset_delete` | no | |
| `{"type":"snapshot"}` | no | |
| `{"type":"hotspot","on":true}` | no | switches the Pi's Wi-Fi; may drop this connection |

Nothing but a person ever presses the trigger: the tracker only aims.

A PS4 stick takes over from the browser at any time. Closing the page gives
control up; the gimbal then brakes, holds, and disarms after
`motion.lost_source_disarm_s`.
