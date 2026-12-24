controller mac (DO NOT DELETE)
> A4:53:85:D9:9F:D0

the UT header on the pi is mapped to (from top to bottom, where top is twords the ethernet port)
* Ground
* PWM
* DIR (ALWAYS NEED TO BE LOW) 


# Turret

A two-axis camera gimbal (yaw and pitch) with Basler cameras, run by one
service, `turretd`. You drive it from a web page, a PS4 controller, or both.
Nothing has to be plugged in for it to start, and the motors stay off until
somebody arms them.

**Try it without hardware** (simulated motors and camera, no root):
```bash
scripts/dev_build.sh
build/apps/turretd --config config/dev.yaml     # http://<pi-address>:8081
```

**Install it on the turret** (starts at boot): [docs/deployment.md](docs/deployment.md).
Before the first arming, do the [first power-up checks](docs/gimbal.md#first-power-up).

| | Web page | PS4 |
|---|---|---|
| Stop the motors | STOP, Space, Esc | Circle or Options |
| Arm | hold the Arm button | Cross |
| Move | on-screen sticks, arrows/WASD | left stick = pitch, right stick = yaw |
| Slow | Fine switch | hold L1 |
| Go to 0, 0 | Home | Triangle |
| Cameras on/off | switch | Square |
| Move the ROI | drag it | D-pad |
| Snapshot | button | R1 |

The PWM output on the UT header is not driven by this software: nothing is
connected to it. See [docs/gimbal.md](docs/gimbal.md#the-pwm-header) before
connecting anything.

All documentation: [docs/README.md](docs/README.md)
