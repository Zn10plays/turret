# Turret: developer docs

| I want to… | Read |
|---|---|
| Understand how the pieces fit together | [architecture.md](architecture.md) |
| Install, update, borrow hardware, use the hotspot | [deployment.md](deployment.md) |
| Change a setting | [configuration.md](configuration.md) |
| Change how the gimbal moves, or bring it up | [gimbal.md](gimbal.md) |
| Work with the cameras, ROI, frame rate or stereo | [cameras.md](cameras.md) |
| Add a tracker, a camera type, a button | [extending.md](extending.md) |
| Talk to the server from another program | [api.md](api.md) |

## Build and test

```bash
scripts/dev_build.sh                 # build everything, run all tests
scripts/dev_build.sh test_gimbal     # one target; tests are run too
tests/system_test.py build/apps/turretd build/apps/turretctl stop   # one whole-system scenario
```
No test touches hardware. moteus and pi3hat are pinned to exact commits in
`src/motion/CMakeLists.txt`; the first build downloads them.

## Where things are

```
apps/       turretd (the service), turretctl (command line), camera_probe
include/turret/<module>/   src/<module>/
  core/     config, shared state, commands, logging, loans, network
  motion/   Gimbal (limits, trips), MotionController (on/off), motor drivers
  input/    PS4, browser, and the Arbiter that picks who is in control
  camera/   CameraManager, Basler and simulated cameras, stereo
  stream/   video encoding, snapshots
  web/      HTTP and WebSocket server
web/        the page (plain HTML/CSS/JS; open it with ?demo to try it alone)
config/     turret.yaml (real), dev.yaml (simulated)
deploy/     systemd units, hotspot, installer
tests/      unit tests, and system_test.py for the whole program
```
