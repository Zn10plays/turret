#!/usr/bin/env bash
# Install the turret service from a built checkout. Safe to run again.
#
#   scripts/dev_build.sh            build and test first
#   deploy/install.sh --dry-run     show every step, change nothing (no sudo)
#   sudo deploy/install.sh          install; asks before it starts the service
#
# Options: --yes         don't ask before starting the service
#          --no-start    install everything but leave the service as it is
#          --no-hotspot  leave out the fallback hotspot
#          --root DIR    only put files under DIR (for tests)
set -euo pipefail
export LC_ALL=C
src="$(cd "$(dirname "$0")/.." && pwd)"
root="" dry=0 yes=0 start=1 hotspot=1
while (( $# )); do
    case $1 in
        --dry-run) dry=1 ;;
        --yes) yes=1 ;;
        --no-start) start=0 ;;
        --no-hotspot) hotspot=0 ;;
        --root) root=${2:?--root needs a folder}; shift ;;
        -h|--help) sed -n '2,12p' "$0"; exit 0 ;;
        *) echo "unknown option $1 (see --help)" >&2; exit 2 ;;
    esac
    shift
done

wifi_if=wlan0
profile=turret-hotspot
need_mb=200
config=$root/etc/turret/turret.yaml
password_file=$root/etc/turret/hotspot-password
units=$root/etc/systemd/system
nm_file=$root/etc/NetworkManager/system-connections/$profile.nmconnection
ctl=$src/build/apps/turretctl

step() { echo "==> $*"; }
warn() { echo "warning: $*" >&2; }
die() { echo "install.sh: $*" >&2; exit 1; }
run() {
    if (( dry )); then echo "    would run: $*"; else "$@"; fi
}
# Commands that act on the running system, not on files.
sys() {
    if [[ -n $root ]]; then echo "    skipped with --root: $*"; else run "$@"; fi
}

# ---- Checks ------------------------------------------------------------
if (( EUID != 0 && dry == 0 )) && [[ -z $root ]]; then die "run with sudo (or try --dry-run)"; fi
for f in build/apps/turretd build/apps/turretctl web/index.html; do
    [[ -e $src/$f ]] || die "$f is missing; run scripts/dev_build.sh first"
done
space_at=${root:-/}
free_mb=$(( $(df -Pk "$space_at" | awk 'NR==2 {print $4}') / 1024 ))
(( free_mb >= need_mb )) \
    || die "only $free_mb MB free on $space_at, need $need_mb MB. Free some space and run again."
step "Disk space: $free_mb MB free"

# ---- Files -------------------------------------------------------------
if [[ -e $config ]]; then
    step "Keeping your config $config"
    run "$ctl" check-config "$config"
else
    step "Creating $config"
    run install -d -m 755 "$(dirname "$config")"
    if (( dry )); then
        echo "    would copy config/turret.yaml with web.root: /opt/turret/web"
    else
        # The shipped path is relative to the checkout.
        sed 's|^\( *root:\) *\.\./web\b|\1 /opt/turret/web|' "$src/config/turret.yaml" > "$config.new"
        grep -q '^ *root: /opt/turret/web' "$config.new" \
            || { rm -f "$config.new"; die "could not set web.root in the config"; }
        "$ctl" check-config "$config.new" || { rm -f "$config.new"; die "config/turret.yaml is invalid"; }
        mv "$config.new" "$config"
    fi
fi

step "Installing the systemd units"
run install -d -m 755 "$units"
run install -m 644 "$src/deploy/turret.service" "$units/"
(( hotspot )) && run install -m 644 "$src/deploy/turret-hotspot.service" "$units/"
sys systemctl daemon-reload

step "Installing the turretctl command"
run install -d -m 755 "$root/usr/local/bin"
run ln -sfn /opt/turret/bin/turretctl "$root/usr/local/bin/turretctl"

# ---- Blocked Wi-Fi -------------------------------------------------------
if [[ -e $root/etc/turret/blocked-wifi ]]; then
    step "Keeping your list of blocked Wi-Fi networks"
else
    step "Creating $root/etc/turret/blocked-wifi"
    run install -d -m 755 "$root/etc/turret"
    run install -m 644 "$src/deploy/blocked-wifi" "$root/etc/turret/blocked-wifi"
fi
list=$root/etc/turret/blocked-wifi
[[ -e $list ]] || list=$src/deploy/blocked-wifi
echo "    the Pi will not join: $(grep -v '^#' "$list" | paste -sd, | sed 's/,/, /g')"
sys "$src/deploy/turret-hotspot-watch" --block-only

# ---- Hotspot -----------------------------------------------------------
if (( hotspot )); then
    if [[ -z $root ]]; then
        command -v nmcli >/dev/null || die "nmcli is missing (NetworkManager); use --no-hotspot"
        command -v iw >/dev/null || warn "iw is missing: the Pi can't see whether the hotspot is used, so it won't go back to Wi-Fi by itself (sudo apt install iw)"
        [[ -x /usr/sbin/dnsmasq ]] || warn "dnsmasq is missing: the hotspot can't hand out addresses (sudo apt install dnsmasq-base)"
    fi
    # NetworkManager may move the file (Ubuntu keeps it in /etc/netplan), so
    # ask it rather than look for the file.
    exists=0
    if [[ -n $root ]]; then
        [[ -e $nm_file ]] && exists=1
    elif nmcli -t -f connection.id connection show id "$profile" >/dev/null 2>&1; then
        exists=1
    fi
    if (( exists )); then
        step "Keeping the hotspot profile $profile and its password"
    elif (( dry )); then
        step "Creating the hotspot"
        echo "    would make a random password, save it in $password_file (root only)"
        echo "    would write $nm_file and load it into NetworkManager"
    else
        step "Creating the hotspot"
        # No characters that look alike (0/o, 1/l/i); 12 of 31 is about 59 bits.
        password=""
        while (( ${#password} < 12 )); do
            password+=$(head -c 64 /dev/urandom | tr -dc 'abcdefghjkmnpqrstuvwxyz23456789')
        done
        password=${password:0:4}-${password:4:4}-${password:8:4}
        install -d -m 700 "$(dirname "$nm_file")"
        # Files instead of nmcli arguments, which other users could see in `ps`.
        (
            umask 077
            echo "$password" > "$password_file"
            cat > "$nm_file" <<EOF
[connection]
id=$profile
uuid=$(cat /proc/sys/kernel/random/uuid)
type=wifi
interface-name=$wifi_if
autoconnect=false

[wifi]
mode=ap
ssid=turret
band=bg
channel=6

# pmf=1 turns protected management frames off: the Pi's radio can't do them
# as an access point.
[wifi-security]
key-mgmt=wpa-psk
proto=rsn;
pairwise=ccmp;
group=ccmp;
pmf=1
psk=$password

[ipv4]
method=shared
address1=10.42.0.1/24

[ipv6]
method=disabled
EOF
        )
        sys nmcli connection load "$nm_file"
        if [[ -z $root ]]; then
            nmcli -t -f connection.id connection show id "$profile" >/dev/null \
                || die "NetworkManager did not accept the hotspot profile"
        fi
    fi
fi

# ---- Firewall ----------------------------------------------------------
port=$(sed -n '/^web:/,/^[^ #]/ s/^ *port: *\([0-9]\+\).*/\1/p' \
       "$( [[ -e $config ]] && echo "$config" || echo "$src/config/turret.yaml" )" | head -n 1)
port=${port:-8080}
ufw_on=0
if [[ -z $root ]] && command -v ufw >/dev/null; then
    if (( EUID == 0 )); then
        if ufw status | grep -q '^Status: active'; then ufw_on=1; fi
    elif grep -qs '^ENABLED=yes' /etc/ufw/ufw.conf; then
        ufw_on=1
    fi
fi
if (( ufw_on )); then
    step "Opening the firewall (ufw): web page, and address service on the hotspot"
    run ufw allow "$port/tcp" comment turret
    if (( hotspot )); then
        run ufw allow in on "$wifi_if" to any port 67 proto udp comment turret-hotspot
        run ufw allow in on "$wifi_if" from 10.42.0.0/24 to any port 53 comment turret-hotspot
    fi
fi

# ---- Raspberry Pi settings ------------------------------------------------
if [[ -z $root ]]; then
    step "Raspberry Pi settings (trigger PWM, cameras, processor)"
    "$src/deploy/setup-pi.sh" --check \
        || warn "do this once: sudo deploy/setup-pi.sh (without it the trigger does not work)"
fi

# ---- Program files and start -------------------------------------------
deploy_args=(--source "$src")
[[ -n $root ]] && deploy_args+=(--root "$root" --files-only --skip-tests)
if (( dry )); then
    "$ctl" deploy --dry-run "${deploy_args[@]}"
elif [[ -n $root ]]; then
    "$ctl" deploy "${deploy_args[@]}"
    echo "Files are under $root."
    exit 0
fi

if (( dry )); then
    step "Starting at boot"
    sys systemctl enable turret.service
    (( hotspot )) && sys systemctl enable turret-hotspot.service
    echo "Dry run: nothing was changed."
    exit 0
fi

echo
echo "Next step: start the turret service now."
echo "  The motors stay off until someone arms them from the web page or controller."
echo "  Anyone on the same network as the Pi can do that; there is no password."
echo "  Close any other program that uses the motors or cameras first."
if (( start && ! yes )); then
    if [[ -t 0 ]]; then
        read -r -p "Start it? [y/N] " answer
        [[ $answer == [yY]* ]] || start=0
    else
        echo "Not started: no terminal to ask on (use --yes)."
        start=0
    fi
fi
if (( start )); then
    "$ctl" deploy "${deploy_args[@]}"
    (( hotspot )) && systemctl restart turret-hotspot.service
else
    "$ctl" deploy --files-only "${deploy_args[@]}"
    echo "Not started. It starts at the next boot, or with: sudo turretctl start"
fi
# Only now, so that a failed install does not leave a broken service at boot.
systemctl enable turret.service
(( hotspot )) && systemctl enable turret-hotspot.service

echo
echo "Web page:"
echo "  http://$(hostname).local:$port"
ip -4 -o addr show scope global | awk -v p="$port" '{sub("/.*","",$4); print "  http://" $4 ":" p "  (" $2 ")"}'
if (( hotspot )); then
    echo "Without Wi-Fi, after about 45 s:"
    echo "  network 'turret', password $(cat "$password_file" 2>/dev/null || echo '(set earlier)')"
    echo "  http://10.42.0.1:$port"
fi
