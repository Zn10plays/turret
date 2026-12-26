#!/usr/bin/env bash
# Prepare the Raspberry Pi 4 for the turret. Safe to run again.
#
#   deploy/setup-pi.sh --check     show what is missing, change nothing (no sudo)
#   sudo deploy/setup-pi.sh        set it up; says whether a reboot is needed
#
# - The hardware PWM for the trigger motor on GPIO13; DIR (GPIO12) low from boot.
# - The Basler cameras are never put to sleep by USB power saving.
# - The processor always runs at full speed.
# - Checks the USB buffer memory that the cameras need.
#
# Options: --isolate-cpu N  keep all programs off processor core N (1-3) unless
#                           they ask for it. Nothing in turretd does today, so
#                           this only takes a core away from it.
#          --root DIR       only change files under DIR (for tests)
# Changed files are first copied to <file>.turret-<date>.
set -euo pipefail
export LC_ALL=C
root="" check=0 isolate=""
while (( $# )); do
    case $1 in
        --check) check=1 ;;
        --isolate-cpu) isolate=${2:?--isolate-cpu needs a core, 1-3}; shift ;;
        --root) root=${2:?--root needs a folder}; shift ;;
        -h|--help) sed -n '2,17p' "$0"; exit 0 ;;
        *) echo "unknown option $1 (see --help)" >&2; exit 2 ;;
    esac
    shift
done
[[ -z $isolate || $isolate == [1-3] ]] || { echo "--isolate-cpu: core 1, 2 or 3" >&2; exit 2; }

config=$root/boot/firmware/config.txt
cmdline=$root/boot/firmware/cmdline.txt
udev=$root/etc/udev/rules.d/70-turret-usb.rules
tmpfiles=$root/etc/tmpfiles.d/turret.conf
governor=/sys/devices/system/cpu/cpufreq/policy0/scaling_governor
overlay=dtoverlay=pwm,pin=13,func=4
dir_low=gpio=12=op,dl
usb_mb=1000

missing=0 reboot=0
die() { echo "setup-pi.sh: $*" >&2; exit 1; }
ok() { echo "ok       $*"; }
did() { echo "changed  $*"; }
note() { echo "         $*"; }
# In --check mode: report, and return false so that the caller leaves it alone.
todo() {
    (( check )) || return 0
    echo "MISSING  $*"
    missing=1
    return 1
}
sys() { if [[ -n $root ]]; then note "skipped with --root: $*"; else "$@"; fi; }
# Replaces a file by what comes in, after a backup if it exists.
replace() {
    local file=$1 backup
    cat > "$file.new"
    if [[ -e $file ]]; then
        backup=$file.turret-$(date +%Y%m%d-%H%M%S)
        cp "$file" "$backup"
        note "backup: $backup"
    fi
    mv "$file.new" "$file"
    sync -f "$file"
}

if (( EUID != 0 && ! check )) && [[ -z $root ]]; then die "run with sudo (or try --check)"; fi
if [[ -z $root ]] && ! grep -qa "Raspberry Pi 4" /proc/device-tree/model; then
    die "this is only for the Raspberry Pi 4"
fi
[[ -f $config ]] || die "$config is missing"

# ---- PWM for the trigger motor -------------------------------------------
# The lines of config.txt that count on a Pi 4.
active=$(awk '/^\[/ {skip = !/^\[(all|pi4)\]/} !/^ *#/ && !skip {sub(/[ \r]+$/, ""); print}' "$config")
has_line() { grep -qxF -- "$1" <<< "$active"; }
other=$(grep -E '^dtoverlay=(pwm|audremap)' <<< "$active" | grep -vxF "$overlay" || true)
[[ -z $other ]] || die "$config has '$other', which would get in the way of the trigger's
$overlay (the overlay's default pin, 18, belongs to the pi3hat). Remove it first."

# The PWM that serves GPIO13 is there, and leads to it.
pwm_ready() {
    local pins=$root/proc/device-tree/soc/gpio@7e200000/pwm_pins/brcm,pins
    local chip found=1
    for chip in "$root"/sys/class/pwm/pwmchip*; do
        [[ $(readlink "$chip/device" 2>/dev/null) == *20c000.pwm ]] && found=0
    done
    (( found == 0 )) && [[ -e $pins && $(od -An -tx1 "$pins" | tr -d ' \n') == 0000000d ]]
}

if has_line "$overlay" && has_line "$dir_low"; then
    ok "trigger PWM is in config.txt"
elif todo "trigger PWM in config.txt"; then
    {
        cat "$config"
        printf '\n[all]\n# Turret trigger motor (setup-pi.sh): PWM on GPIO13, DIR on GPIO12 always low.\n'
        has_line "$dir_low" || echo "$dir_low"
        has_line "$overlay" || echo "$overlay"
    } | replace "$config"
    did "trigger PWM added to config.txt"
fi
if pwm_ready; then
    ok "trigger PWM is running"
elif (( check )); then
    todo "trigger PWM is not running yet (sudo deploy/setup-pi.sh, or a reboot after it)" || true
else
    sys dtoverlay -d "$root/boot/firmware/overlays" pwm pin=13 func=4 || true
    for _ in {1..20}; do
        [[ -n $root ]] && break
        pwm_ready && break
        sleep 0.1
    done
    if pwm_ready; then
        did "trigger PWM switched on"
        note "the turret service finds it after: sudo systemctl restart turret"
    else
        note "the trigger PWM could not be switched on right away"
        reboot=1
    fi
fi

# ---- USB cameras -----------------------------------------------------------
rule='ACTION=="add|change", SUBSYSTEM=="usb", ENV{DEVTYPE}=="usb_device", ATTR{idVendor}=="2676", TEST=="power/control", ATTR{power/control}="on"'
if [[ -e $udev ]] && grep -qxF -- "$rule" "$udev"; then
    ok "Basler cameras stay awake"
elif todo "rule that keeps the Basler cameras awake"; then
    mkdir -p "$(dirname "$udev")"
    printf '# Turret (setup-pi.sh): no USB power saving for Basler cameras.\n%s\n' "$rule" | replace "$udev"
    sys udevadm control --reload
    sys udevadm trigger --subsystem-match=usb --attr-match=idVendor=2676
    did "Basler cameras stay awake"
fi

# ---- Processor speed ---------------------------------------------------------
line="w $governor - - - - performance"
now=$(cat "$root$governor" 2>/dev/null || true)
if [[ -e $tmpfiles ]] && grep -qxF -- "$line" "$tmpfiles" && [[ $now == performance ]]; then
    ok "processor always at full speed"
elif todo "processor always at full speed (now: ${now:-unknown})"; then
    if ! grep -qsxF -- "$line" "$tmpfiles"; then
        mkdir -p "$(dirname "$tmpfiles")"
        printf '# Turret (setup-pi.sh): no waiting for the processor to speed up.\n%s\n' "$line" | replace "$tmpfiles"
    fi
    sys systemd-tmpfiles --create "$tmpfiles"
    did "processor always at full speed"
fi

# ---- USB buffer memory: only checked -------------------------------------------
mb=$(cat "$root/sys/module/usbcore/parameters/usbfs_memory_mb" 2>/dev/null || echo 0)
if (( mb >= usb_mb )); then
    ok "USB buffer memory: $mb MB"
else
    echo "MISSING  USB buffer memory is $mb MB, the cameras need $usb_mb:"
    note "add usbcore.usbfs_memory_mb=$usb_mb to the one line of $cmdline, then reboot"
    missing=1
fi

# ---- Processor core of its own: only if asked for --------------------------------
if [[ -n $isolate ]]; then
    [[ -f $cmdline ]] || die "$cmdline is missing"
    there=$(grep -oE '(^| )isolcpus=[^ ]*' "$cmdline" | tr -d ' ' || true)
    if [[ $there == "isolcpus=$isolate" ]]; then
        ok "core $isolate is isolated"
    elif [[ -n $there ]]; then
        die "$cmdline already has $there; change it by hand"
    elif todo "core $isolate is not isolated"; then
        sed "1s/[[:space:]]*\$/ isolcpus=$isolate/" "$cmdline" | replace "$cmdline"
        did "core $isolate isolated; to undo, remove isolcpus=$isolate from $cmdline"
        reboot=1
    fi
fi

echo
if (( check )); then
    if (( missing )); then echo "Something is missing: sudo deploy/setup-pi.sh"; exit 1; fi
    echo "Everything is set up."
elif (( reboot )); then
    echo "Reboot needed: sudo reboot"
else
    echo "No reboot needed."
fi
