#!/usr/bin/env bash
# install.sh, turretctl deploy/rollback and uninstall.sh in a temp folder, with
# a fake systemctl. Nothing outside the folder is changed.
set -u
ctl=$1
repo="$(cd "$(dirname "$0")/.." && pwd)"
dir=$(mktemp -d /tmp/turret-deploy-XXXXXX)
web_pid=""
trap '[[ -n $web_pid ]] && kill "$web_pid" 2>/dev/null; rm -rf "$dir"' EXIT
failed=0
check() { local what=$1; shift; "$@" && return; echo "FAIL $what"; cat "$dir/out" "$dir/calls"; failed=1; }
has() { grep -qF -- "$1" "$dir/out"; }

# ---- A checkout with a "build", fakes, and a fake service ----------------
src=$dir/checkout root=$dir/root
mkdir -p "$src/build/apps" "$src/web" "$dir/bin" "$root"
cp -r "$repo/deploy" "$repo/config" "$repo/CMakeLists.txt" "$src/"
echo v1 > "$src/web/index.html"
echo "#!/bin/sh" > "$src/build/apps/turretd"
ln -s "$ctl" "$src/build/apps/turretctl"
for tool in nmcli ufw systemd-run; do
    printf '#!/bin/sh\necho "%s $*" >> %s/calls\nexit 1\n' $tool "$dir" > "$dir/bin/$tool"
done
printf '#!/bin/sh\nexit 0\n' > "$dir/bin/journalctl"
# Healthy unless the installed page says "bad"; a restart gives a new pid.
cat > "$dir/bin/systemctl" <<F
#!/bin/sh
echo "systemctl \$*" >> $dir/calls
case "\$1" in
  is-active) if grep -q bad $root/opt/turret/web/index.html 2>/dev/null; then echo failed; else echo active; fi ;;
  show) cat $dir/pid ;;
  restart) echo \$\$ > $dir/pid ;;
esac
F
chmod +x "$dir/bin/"*
echo 1 > "$dir/pid"
touch "$dir/calls"
export PATH="$dir/bin:$PATH"

cat > "$dir/web.py" <<'F'
import http.server, sys
class H(http.server.BaseHTTPRequestHandler):
    def do_GET(self):
        body = open(sys.argv[1] + "/state.json", "rb").read()
        self.send_response(200); self.send_header("Content-Length", str(len(body)))
        self.end_headers(); self.wfile.write(body)
    def log_message(self, *a): pass
s = http.server.HTTPServer(("127.0.0.1", 0), H)
open(sys.argv[1] + "/port", "w").write(str(s.server_port) + "\n")
s.serve_forever()
F
state() { echo "{\"type\":\"state\",\"motion\":{\"state\":\"$1\"}}" > "$dir/state.json"; }
state safe
python3 -I "$dir/web.py" "$dir" & web_pid=$!
for _ in {1..100}; do [[ -s $dir/port ]] && break; sleep 0.05; done

# ---- install.sh ----------------------------------------------------------
"$src/deploy/install.sh" --dry-run --root "$root" > "$dir/out" 2>&1
check "dry run succeeds" test $? = 0
check "dry run changes nothing" test -z "$(ls -A "$root")"

"$src/deploy/install.sh" --root "$root" > "$dir/out" 2>&1
check "install succeeds" test $? = 0
base=$root/opt/turret conf=$root/etc/turret/turret.yaml
check "binary" test -x "$base/bin/turretd"
check "watcher" test -x "$base/bin/turret-hotspot-watch"
check "page" test "$(cat "$base/web/index.html")" = v1
check "absolute web root" grep -q "root: /opt/turret/web" "$conf"
check "units" test -e "$root/etc/systemd/system/turret-hotspot.service"
nm=$root/etc/NetworkManager/system-connections/turret-hotspot.nmconnection
check "profile is root-only" test "$(stat -c %a "$nm")" = 600
check "password is root-only" test "$(stat -c %a "$root/etc/turret/hotspot-password")" = 600
check "same password" grep -qx "psk=$(cat "$root/etc/turret/hotspot-password")" "$nm"
check "no autoconnect" grep -qx "autoconnect=false" "$nm"
check "no system calls" test ! -s "$dir/calls"

echo "# mine" >> "$conf"
before=$(md5sum "$conf" "$nm")
sleep 1.1  # release ids have a resolution of 1 s
"$src/deploy/install.sh" --root "$root" > "$dir/out" 2>&1
check "second install succeeds" test $? = 0
check "config and password kept" test "$before" = "$(md5sum "$conf" "$nm")"

# ---- deploy with a service -----------------------------------------------
cat > "$dir/test.yaml" <<F
service: {loan_socket: $dir/none.sock}
web: {port: $(cat "$dir/port")}
F
deploy() { "$ctl" --config "$dir/test.yaml" "$@" --root "$root" > "$dir/out" 2>&1; }
page() { cat "$base/web/index.html"; }

echo v2 > "$src/web/index.html"
state armed; deploy deploy --skip-tests --source "$src"
check "refused while armed" test $? = 1; check "says why" has "armed"
check "armed: unchanged" test "$(page)" = v1
deploy deploy --dry-run --source "$src"
check "deploy dry run" test $? = 0; check "dry run text" has "Nothing was changed"
state safe; sleep 1.1; deploy deploy --skip-tests --source "$src"
check "deploy" test $? = 0
check "new page" test "$(page)" = v2
check "restarted" grep -q "systemctl restart" "$dir/calls"

# No CTestTestfile here, so make ctest fail on purpose.
printf 'add_test(no false)\n' > "$src/build/CTestTestfile.cmake"
echo v3 > "$src/web/index.html"; deploy deploy --source "$src"
check "failing tests stop it" test $? = 1; check "tests: unchanged" test "$(page)" = v2

deploy rollback; check "rollback" test "$(page)" = v1
deploy rollback; check "and forward again" test "$(page)" = v2

echo bad > "$src/web/index.html"; sleep 1.1
TURRET_HEALTHY_WITHIN_S=6 deploy deploy --skip-tests --source "$src"
check "unhealthy version fails" test $? = 1; check "says so" has "rolled back; the old version is running"
check "old version is back" test "$(page)" = v2
check "only two versions kept" test "$(ls "$base/releases" | wc -l)" = 2

# ---- uninstall -----------------------------------------------------------
"$src/deploy/uninstall.sh" --root "$root" > "$dir/out" 2>&1
check "uninstall succeeds" test $? = 0
check "program gone" test ! -e "$base"
check "password gone" test ! -e "$root/etc/turret/hotspot-password"
check "config kept" test -e "$conf"

# ---- setup-pi.sh ----------------------------------------------------------
pi=$dir/pi boot=$dir/pi/boot/firmware
gov=$pi/sys/devices/system/cpu/cpufreq/policy0/scaling_governor
mkdir -p "$boot" "$(dirname "$gov")" "$pi/sys/module/usbcore/parameters"
echo ondemand > "$gov"
echo 1000 > "$pi/sys/module/usbcore/parameters/usbfs_memory_mb"
# Lines for other models don't count.
printf '[all]\ndtparam=spi=on\n#dtoverlay=pwm\n[pi3]\ndtoverlay=pwm,pin=13,func=4\ngpio=12=op,dl\n' > "$boot/config.txt"
echo "console=tty1 quiet" > "$boot/cmdline.txt"
setup() { "$src/deploy/setup-pi.sh" --root "$pi" "$@" > "$dir/out" 2>&1; }
files() { find "$pi" -type f -exec md5sum {} + | sort; }
: > "$dir/calls"
original=$(cat "$boot/config.txt") before=$(files)
setup --check --isolate-cpu 3
check "check finds what is missing" test $? = 1
check "names the PWM" has "MISSING  trigger PWM in config.txt"
check "names the governor" has "now: ondemand"
check "check changes nothing" test "$before" = "$(files)"

setup
check "setup succeeds" test $? = 0
check "wants a reboot" has "Reboot needed"
check "PWM lines, for this Pi" test "$(tail -n 4 "$boot/config.txt" | grep -v '^#' | paste -sd' ')" = "[all] gpio=12=op,dl dtoverlay=pwm,pin=13,func=4"
check "the rest is untouched" test "$(head -n 6 "$boot/config.txt")" = "$original"
check "backup" test "$(cat "$boot"/config.txt.turret-*)" = "$original"
check "camera rule" grep -q 'ATTR{idVendor}=="2676".*ATTR{power/control}="on"' "$pi/etc/udev/rules.d/70-turret-usb.rules"
check "governor" grep -q 'scaling_governor - - - - performance' "$pi/etc/tmpfiles.d/turret.conf"
check "cores are left alone" test "$(cat "$boot/cmdline.txt")" = "console=tty1 quiet"
check "setup makes no system calls" test ! -s "$dir/calls"

# After the reboot.
mkdir -p "$pi/sys/class/pwm/pwmchip0" "$pi/proc/device-tree/soc/gpio@7e200000/pwm_pins"
ln -s ../../../fe20c000.pwm "$pi/sys/class/pwm/pwmchip0/device"
printf '\0\0\0\r' > "$pi/proc/device-tree/soc/gpio@7e200000/pwm_pins/brcm,pins"
echo performance > "$gov"
before=$(files); setup
check "second setup succeeds" test $? = 0
check "second setup changes nothing" test "$before" = "$(files)"
check "no reboot" has "No reboot needed"
setup --check; check "check is content" test $? = 0
setup --isolate-cpu 3
check "isolated" test "$(cat "$boot/cmdline.txt")" = "console=tty1 quiet isolcpus=3"
before=$(files); setup --isolate-cpu 3; check "isolated once" test "$before" = "$(files)"
setup --isolate-cpu 2; check "another core: refused" test $? = 1
check "refusal changes nothing" test "$before" = "$(files)"

echo "dtoverlay=pwm-2chan" >> "$boot/config.txt"; before=$(files); setup
check "another PWM overlay is refused" test $? = 1
check "and named" has "dtoverlay=pwm-2chan"
check "nothing changed then" test "$before" = "$(files)"

# ---- the service switches the PWM off, whoever was killed ------------------
pwm=$dir/soc/fe20c000.pwm/pwm/pwmchip2/pwm1
mkdir -p "$pwm"; echo 36667 > "$pwm/duty_cycle"; echo 1 > "$pwm/enable"
line=$(sed -n "s/^ExecStopPost=-\/bin\/sh -c '\(.*\)'\$/\1/p" "$repo/deploy/turret.service")
sh -c "$(sed "s#/sys/devices/platform/soc#$dir/soc#" <<< "$line" | tr -s '$')"  # $$ is systemd's $
check "PWM off after a stop" test "$(cat "$pwm/duty_cycle" "$pwm/enable" | paste -sd' ')" = "0 0"

# ---- the units are valid -------------------------------------------------
for unit in turret turret-hotspot; do
    sed 's#^ExecStart=/opt/turret/bin/[a-z-]*#ExecStart=/bin/true#' "$repo/deploy/$unit.service" > "$dir/$unit.service"
    if command -v systemd-analyze >/dev/null; then
        check "$unit.service" test -z "$(systemd-analyze verify "$dir/$unit.service" 2>&1 | grep -F "$dir")"
    fi
done
(( failed )) || echo "all passed"
exit $failed
