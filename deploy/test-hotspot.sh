#!/usr/bin/env bash
# Try the hotspot for a few minutes, then always return to the current Wi-Fi.
# Run it while logged in over the WIRED link (ssh to 192.168.50.2):
#
#   sudo deploy/test-hotspot.sh [minutes]     default 5, 1-60
#   deploy/test-hotspot.sh --dry-run
#
# The way back is a separate systemd timer that is set BEFORE switching, so it
# works even if this script or your login dies. A reboot also ends the hotspot.
# The Pi has no internet meanwhile. Back earlier: sudo turretctl hotspot off
set -euo pipefail
export LC_ALL=C
minutes=5 dry=0
for a in "$@"; do
    case $a in
        --dry-run) dry=1 ;;
        -h|--help) sed -n '2,11p' "$0"; exit 0 ;;
        *) minutes=$a ;;
    esac
done
die() { echo "test-hotspot.sh: $*" >&2; exit 1; }
[[ $minutes =~ ^[0-9]{1,2}$ ]] && (( 10#$minutes >= 1 && 10#$minutes <= 60 )) || die "minutes must be 1-60"
minutes=$(( 10#$minutes ))
(( EUID == 0 || dry )) || die "run with sudo"

profile=turret-hotspot
timer=turret-hotspot-test-return
choice=/run/turret/network-choice

nmcli -t -f connection.id connection show id $profile >/dev/null 2>&1 \
    || { (( dry )) && echo "note: the hotspot is not installed yet"; } \
    || die "the hotspot is not installed; run sudo deploy/install.sh first"

[[ -r /sys/class/net/eth0/carrier && $(cat /sys/class/net/eth0/carrier 2>/dev/null) == 1 ]] \
    || die "no cable in eth0; you would lose the connection"
wifi_ip=$(ip -4 -o addr show dev wlan0 | awk '{sub("/.*","",$4); print $4; exit}')
if [[ -n $wifi_ip ]] && ss -Htn state established "( sport = :22 )" | grep -qF "$wifi_ip:22"; then
    echo "Note: an ssh login over Wi-Fi ($wifi_ip) is open; it will be cut."
    echo "Log in over the cable instead: ssh $(logname 2>/dev/null || echo you)@192.168.50.2"
    if (( ! dry )); then
        read -r -p "Is this terminal on the wired link, and may that login drop? [y/N] " answer
        [[ $answer == [yY]* ]] || exit 1
    fi
fi

uuid=$(nmcli -t -f GENERAL.CON-UUID device show wlan0 | cut -d: -f2)
[[ $uuid =~ ^[0-9a-f-]{36}$ ]] || die "wlan0 is not on Wi-Fi now, so there is nothing to return to"
[[ $(nmcli -t -f GENERAL.CONNECTION device show wlan0 | cut -d: -f2-) != "$profile" ]] \
    || die "the hotspot is already on"

# Self-contained on purpose: it must not depend on files in this checkout.
back="mkdir -p /run/turret; echo auto > $choice
for i in 1 2 3 4 5 6 7 8 9 10; do
  nmcli -w 15 connection down id $profile
  nmcli -w 30 connection up uuid $uuid && exit 0
  sleep 10
done
exit 1"

if (( dry )); then
    echo "would set a timer for $minutes min that runs:"
    while IFS= read -r line; do echo "    $line"; done <<< "$back"
    echo "would then run: nmcli connection up id $profile"
    exit 0
fi

# Left over from an earlier test.
systemctl stop $timer.timer $timer.service 2>/dev/null || true
systemctl reset-failed $timer.timer $timer.service 2>/dev/null || true
systemd-run --unit=$timer --on-active="${minutes}min" --timer-property=AccuracySec=1s \
    --description="Return from the hotspot test to Wi-Fi" /bin/sh -c "$back"
systemctl is-active --quiet $timer.timer || die "the return timer did not start; nothing was switched"

echo "Back on Wi-Fi in $minutes min, whatever happens to this script."
echo "Join 'turret' with password: $(cat /etc/turret/hotspot-password 2>/dev/null || echo '?')"
echo "Then open http://10.42.0.1:8080"
mkdir -p /run/turret
echo hotspot > $choice   # keeps the fallback watcher from ending the test early
nmcli -w 30 connection up id $profile || {
    echo "The hotspot did not start; returning to Wi-Fi now." >&2
    systemctl start $timer.service
    exit 1
}
echo "Hotspot is on. Watch the return with: journalctl -fu $timer"
