#!/usr/bin/env bash
# Remove the turret service. Your config (/etc/turret) and data
# (/var/lib/turret) stay unless --purge is given.
#   deploy/uninstall.sh --dry-run
#   sudo deploy/uninstall.sh [--purge]
set -euo pipefail
export LC_ALL=C
root="" dry=0 purge=0
while (( $# )); do
    case $1 in
        --dry-run) dry=1 ;;
        --purge) purge=1 ;;
        --root) root=${2:?--root needs a folder}; shift ;;
        -h|--help) sed -n '2,5p' "$0"; exit 0 ;;
        *) echo "unknown option $1 (see --help)" >&2; exit 2 ;;
    esac
    shift
done
if (( EUID != 0 && dry == 0 )) && [[ -z $root ]]; then
    echo "uninstall.sh: run with sudo (or try --dry-run)" >&2
    exit 1
fi
run() { if (( dry )); then echo "    would run: $*"; else "$@"; fi; }
sys() { if [[ -n $root ]]; then echo "    skipped with --root: $*"; else run "$@"; fi; }

port=$(sed -n '/^web:/,/^[^ #]/ s/^ *port: *\([0-9]\+\).*/\1/p' "$root/etc/turret/turret.yaml" 2>/dev/null | head -n 1) || true
port=${port:-8080}

echo "==> Stopping the services"
for unit in turret-hotspot.service turret.service; do
    [[ -e $root/etc/systemd/system/$unit ]] || continue
    sys systemctl disable --now "$unit"
    run rm -f "$root/etc/systemd/system/$unit"
done
sys systemctl daemon-reload

echo "==> Removing the hotspot (known Wi-Fi reconnects by itself)"
if [[ -z $root ]] && nmcli -t -f connection.id connection show id turret-hotspot >/dev/null 2>&1; then
    run nmcli connection delete id turret-hotspot
fi
run rm -f "$root/etc/NetworkManager/system-connections/turret-hotspot.nmconnection" \
          "$root/etc/turret/hotspot-password"

if [[ -z $root ]] && command -v ufw >/dev/null; then
    echo "==> Removing the firewall rules"
    run ufw delete allow "$port/tcp" || true
    run ufw delete allow in on wlan0 to any port 67 proto udp || true
    run ufw delete allow in on wlan0 from 10.42.0.0/24 to any port 53 || true
fi

echo "==> Removing the program"
run rm -rf "$root/opt/turret" "$root/run/turret"
[[ -L $root/usr/local/bin/turretctl ]] && run rm -f "$root/usr/local/bin/turretctl"
echo "Wi-Fi networks listed in /etc/turret/blocked-wifi are still not joined by"
echo "themselves. To undo: nmcli connection modify <name> connection.autoconnect yes"
echo "What setup-pi.sh changed stays: the PWM lines in /boot/firmware/config.txt,"
echo "/etc/udev/rules.d/70-turret-usb.rules and /etc/tmpfiles.d/turret.conf"
if (( purge )); then
    run rm -rf "$root/etc/turret" "$root/var/lib/turret"
else
    echo "Kept: $root/etc/turret and $root/var/lib/turret (--purge removes them)"
fi
