controller mac (DO NOT DELETE)
> A4:53:85:D9:9F:D0

the UT header on the pi is mapped to (from top to bottom, where top is twords the ethernet port)
* Ground
* PWM
* DIR (ALWAYS NEED TO BE LOW) 


# Gimbal software

Developer docs: **[docs/README.md](docs/README.md)**. They cover architecture,
gimbal control and tuning, cameras, and how to extend the code.

```bash
cd build && cmake .. && make -j3
sudo ./turret            # pi3hat + pigpio need root; pigpiod must NOT be running
```

Controls: left stick up/down = pitch, right stick left/right = yaw, L1 = fine,
Cross = arm, Circle = disarm, Triangle = home, L2 = main camera (armed only), Square = Basler
camera on/off, D-pad = move camera ROI, R1 = snapshot, Options = quit.

Browser view while running: `http://<pi-address>:8080/`
(e.g. http://192.168.1.164:8080/). Snapshots go to `snapshots/`.

Basler cameras need pylon: see [docs/cameras.md](docs/cameras.md#installing-pylon)
(`sudo ./scripts/install_pylon.sh <download>`).
