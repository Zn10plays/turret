# Running it on the Pi

The service runs an installed copy in `/opt/turret`. Building in your checkout
never touches it.

| Where | What |
|---|---|
| `/opt/turret/bin`, `/opt/turret/web` | program and page of the current version |
| `/opt/turret/releases` | the current and the previous version |
| `/etc/turret/turret.yaml` | your config; upgrades never change it |
| `/var/lib/turret` | presets, snapshots, last gimbal position |
| `/run/turret` | loan socket, manual hotspot choice (cleared at reboot) |

## Install

```
scripts/dev_build.sh
deploy/install.sh --dry-run
sudo deploy/install.sh
```
It installs two services that start at boot, creates the hotspot, opens the
firewall for the web page, and prints the addresses and hotspot password. It
asks before it starts the turret. **The motors stay off until someone arms
them**, but there is no password on the page: anyone on the same network can.
So the Pi never uses the shared networks listed in `/etc/turret/blocked-wifi`
(WhiteSky-PublicWiFi and WhiteSky-Union): it does not join them, leaves them if
somebody else connects it, and starts the hotspot as if there were no Wi-Fi.
Add any other shared network there, one name per line.

`sudo deploy/uninstall.sh` removes it again, and keeps the config and data
unless you add `--purge`.

## Update and roll back

```
scripts/dev_build.sh
sudo turretctl deploy            # --dry-run shows the steps
sudo turretctl rollback
```
`deploy` runs the tests, checks your config with the new version, installs,
restarts, and goes back by itself if the new version isn't healthy within 20 s.
It refuses while the motors are armed or lent out. If the service runs but its
page is dead, it can't tell and needs `--force`.

After changing anything in `deploy/`, run `sudo deploy/install.sh` instead.

## Develop next to the service

Simulated motors and cameras on port 8081, no root, no hardware touched:
```
build/apps/turretd --config config/dev.yaml
```

With the real hardware and no service installed or running (root, because the
pi3hat driver needs it):
```
sudo build/apps/turretd --config config/turret.yaml
```

With the real hardware, borrow it from the running service:
```
turretctl borrow cameras -- build/apps/camera_probe
sudo turretctl borrow motors -- ./my_motor_test
sudo turretctl borrow all -- build/apps/turretd --config my.yaml
```
- The page stays up and shows "on loan". The hardware goes back when the command
  ends, also after Ctrl-C or a crash. It always comes back disarmed.
- It is refused while armed. The exit code is the command's own; 125 means it
  was not lent.
- If the service stops or restarts, your command is stopped.
- Put `sudo` in front of `turretctl`, not inside the command.
- Avoid `kill -9` on turretctl when the command is a script: the script dies, but
  programs it started may live on and fight the service for the motors.

A second `turretd` with the same loan socket refuses to start, so `my.yaml` needs
its own `service.loan_socket` and `web.port`.

## Without Wi-Fi

| Situation | What happens |
|---|---|
| No known Wi-Fi for 45 s | Hotspot `turret` starts: `http://10.42.0.1:8080` |
| Only blocked networks in range | Same as no known Wi-Fi |
| Hotspot unused for 10 min | It goes off for up to 45 s to look for known Wi-Fi |
| `sudo turretctl hotspot on`, or the button on the page | Hotspot until `off` or a reboot |
| Wi-Fi connected, even without internet | Nothing |

`sudo turretctl hotspot password` shows the password. The Pi has one radio, so it
is on Wi-Fi or on the hotspot, never both, and the hotspot has no internet. The
cable (`http://192.168.50.2:8080`) works at all times.

Try it once, logged in over the cable:
```
sudo deploy/test-hotspot.sh 5
```
A separate timer returns to Wi-Fi after 5 minutes, even if the login dies.

## Troubleshooting

| Problem | Try |
|---|---|
| What is going on? | `turretctl status`, `turretctl logs -f` |
| Page doesn't open | `turretctl status` lists the addresses; `sudo ufw status` should allow the port |
| Service keeps restarting | `turretctl logs`; often the config: `turretctl check-config` |
| "another instance is already running" | A second `turretd` uses the same loan socket |
| "no access to loan.sock" | Use `sudo` |
| Hotspot doesn't appear | `journalctl -u turret-hotspot`; is Wi-Fi switched off (`nmcli radio`)? |
| Joined, but no address | `sudo ufw status` should allow port 67 on wlan0 |
| Not enough disk space | `df -h /`, `sudo journalctl --vacuum-size=100M` |
