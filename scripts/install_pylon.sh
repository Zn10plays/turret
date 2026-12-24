#!/usr/bin/env bash
# Install the Basler pylon SDK on the Pi and prepare USB3 for high frame rates.
#
#   1. Download "pylon ... Linux ARM 64 bit" from
#      https://www.baslerweb.com/en/downloads/software/  (filter: pylon, Linux ARM)
#      Either the Debian bundle (*_debs.tar.gz / *.deb) or the setup tar.gz works.
#   2. sudo ./scripts/install_pylon.sh ~/Downloads/<the file you downloaded>
#   3. Reboot (needed once for the USB memory kernel setting), then rebuild:
#      cd build && cmake .. && make -j3
#
# Safe to re-run. What it does:
#   * installs pylon (to /opt/pylon)
#   * installs udev rules so Basler cameras are usable without root
#   * raises usbfs memory to 1000 MB now and on every boot (cmdline.txt is
#     backed up first)
# CodeMeter (licensing for pylon vTools) is skipped unless --with-codemeter.

set -euo pipefail

USBFS_MB=1000
CMDLINE=/boot/firmware/cmdline.txt
WITH_CODEMETER=0
ARCHIVE=""

for arg in "$@"; do
    case "$arg" in
        --with-codemeter) WITH_CODEMETER=1 ;;
        -h|--help) sed -n '2,20p' "$0"; exit 0 ;;
        *) ARCHIVE="$arg" ;;
    esac
done

if [[ $EUID -ne 0 ]]; then
    echo "Run with sudo: sudo $0 $*" >&2
    exit 1
fi
if [[ -z "$ARCHIVE" || ! -f "$ARCHIVE" ]]; then
    echo "usage: sudo $0 <pylon download (.tar.gz or .deb)> [--with-codemeter]" >&2
    exit 1
fi
if [[ "$(uname -m)" != "aarch64" ]]; then
    echo "warning: this machine is $(uname -m), not aarch64 - is this the right download?" >&2
fi

WORK=$(mktemp -d)
trap 'rm -rf "$WORK"' EXIT

echo "==> Unpacking $(basename "$ARCHIVE")"
case "$ARCHIVE" in
    *.deb) cp "$ARCHIVE" "$WORK/" ;;
    *.tar.gz|*.tgz) tar -xzf "$ARCHIVE" -C "$WORK" ;;
    *) echo "unknown archive type: $ARCHIVE" >&2; exit 1 ;;
esac

mapfile -t PYLON_DEBS < <(find "$WORK" -name 'pylon*.deb' | sort)
mapfile -t CM_DEBS < <(find "$WORK" -iname 'codemeter*.deb' | sort)

if (( ${#PYLON_DEBS[@]} > 0 )); then
    # ---- Debian package route --------------------------------------------
    DEBS=("${PYLON_DEBS[@]}")
    if (( WITH_CODEMETER )) && (( ${#CM_DEBS[@]} > 0 )); then
        DEBS+=("${CM_DEBS[@]}")
    fi
    echo "==> Installing: ${DEBS[*]##*/}"
    apt-get update -qq || true
    apt-get install -y "${DEBS[@]}"
else
    # ---- Plain tar.gz route ----------------------------------------------
    INNER=$(find "$WORK" -name 'pylon*.tar.gz' | head -n1)
    if [[ -z "$INNER" ]]; then
        echo "No pylon .deb or inner pylon*.tar.gz found in the archive. Contents:" >&2
        find "$WORK" -maxdepth 2 >&2
        exit 1
    fi
    echo "==> Extracting $(basename "$INNER") to /opt/pylon"
    mkdir -p /opt/pylon
    tar -xzf "$INNER" -C /opt/pylon
    chmod 755 /opt/pylon
fi

if [[ ! -d /opt/pylon/lib ]]; then
    echo "pylon does not appear in /opt/pylon - check the output above." >&2
    exit 1
fi

# ---- udev rules: camera access without root ----------------------------
if ! ls /etc/udev/rules.d/*basler* >/dev/null 2>&1 && \
   ! ls /lib/udev/rules.d/*basler* >/dev/null 2>&1; then
    echo "==> Installing udev rule for Basler USB cameras"
    cat > /etc/udev/rules.d/69-basler-cameras.rules <<'EOF'
# Basler USB3 Vision cameras: allow access without root.
SUBSYSTEM=="usb", ATTRS{idVendor}=="2676", MODE="0666"
EOF
fi
udevadm control --reload-rules
udevadm trigger --subsystem-match=usb --attr-match=idVendor=2676 || true

# ---- usbfs memory: now and on every boot ------------------------------
echo "==> usbfs memory -> ${USBFS_MB} MB"
echo "$USBFS_MB" > /sys/module/usbcore/parameters/usbfs_memory_mb
if [[ -f "$CMDLINE" ]] && ! grep -q 'usbcore.usbfs_memory_mb=' "$CMDLINE"; then
    cp "$CMDLINE" "${CMDLINE}.bak-$(date +%Y%m%d-%H%M%S)"
    sed -i "1 s/\$/ usbcore.usbfs_memory_mb=${USBFS_MB}/" "$CMDLINE"
    echo "    added to $CMDLINE (backup saved next to it)"
fi

echo
echo "==> Done."
cat /opt/pylon/share/pylon/version.txt 2>/dev/null || ls /opt/pylon
echo "usbfs_memory_mb is now $(cat /sys/module/usbcore/parameters/usbfs_memory_mb)"
echo
echo "Next:  cd build && cmake .. && make -j3      (look for 'Basler pylon support: ON')"
echo "       ./build/camera_probe                  (should list the acA2000-165um)"
