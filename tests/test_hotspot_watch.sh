#!/usr/bin/env bash
# The fallback watcher's decisions, with a fake nmcli/iw and short timings.
set -u
watch="$(cd "$(dirname "$0")/.." && pwd)/deploy/turret-hotspot-watch"
dir=$(mktemp -d /tmp/turret-watch-XXXXXX)
pid=""
trap '[[ -n $pid ]] && kill "$pid" 2>/dev/null; rm -rf "$dir"' EXIT
mkdir "$dir/bin"
# `state` is what is on wlan0; `known` = Wi-Fi comes back once the hotspot is down.
cat > "$dir/bin/nmcli" <<'F'
#!/usr/bin/env bash
cd "$FAKE" || exit 1
case "$*" in
  *GENERAL.STATE*)
    case $(cat state) in
      wifi) echo "GENERAL.STATE:100 (connected)"; echo "GENERAL.CONNECTION:My: Net" ;;
      nointernet) echo "GENERAL.STATE:100 (connected (site only))"; echo "GENERAL.CONNECTION:Cafe" ;;
      hotspot) echo "GENERAL.STATE:100 (connected)"; echo "GENERAL.CONNECTION:turret-hotspot" ;;
      connecting) echo "GENERAL.STATE:50 (connecting)"; echo "GENERAL.CONNECTION:My: Net" ;;
      down) echo "GENERAL.STATE:30 (disconnected)"; echo "GENERAL.CONNECTION:" ;;
      radio-off) echo "GENERAL.STATE:20 (unavailable)"; echo "GENERAL.CONNECTION:" ;;
      nm-dead) exit 8 ;;
    esac ;;
  *"connection up id turret-hotspot ifname wlan0"*) echo up >> log; echo hotspot > state ;;
  *"connection down id turret-hotspot"*) echo down >> log
     if [[ -e known ]]; then echo wifi > state; else echo down > state; fi ;;
  *) echo "UNEXPECTED $*" >> log ;;
esac
F
cat > "$dir/bin/iw" <<'F'
#!/usr/bin/env bash
[[ -e "$FAKE/client" ]] && echo "Station aa:bb:cc:dd:ee:ff (on wlan0)"
exit 0
F
chmod +x "$dir/bin/"*
export FAKE=$dir PATH="$dir/bin:$PATH" TURRET_CHOICE_FILE="$dir/choice"
export TURRET_NO_WIFI_MS=600 TURRET_IDLE_MS=600 TURRET_RETRY_MS=400 TURRET_SETTLE_MS=600 TURRET_POLL_MS=50

failed=0
# scenario NAME STATE CHOICE: starts the watcher from a clean slate
scenario() {
    name=$1
    [[ -n $pid ]] && { kill "$pid"; wait "$pid" 2>/dev/null; }
    rm -f "$dir"/{client,known,choice,log}
    touch "$dir/log"
    echo "$2" > "$dir/state"
    [[ -n $3 ]] && echo "$3" > "$dir/choice"
    [[ -n ${4:-} ]] && touch "$dir/$4"
    "$watch" > "$dir/out" & pid=$!
}
log() { tr '\n' ' ' < "$dir/log"; }
expect() {  # exact list of switches so far
    [[ "$(log)" == "$1" ]] && return
    echo "FAIL $name: expected '$1', got '$(log)'"; cat "$dir/out"; failed=1
}
eventually() {
    for _ in {1..100}; do [[ "$(log)" == "$1"* ]] && return; sleep 0.05; done
    expect "$1"
}

scenario "Wi-Fi connected: hands off" wifi ""; sleep 1.5; expect ""
scenario "no internet still counts as connected" nointernet ""; sleep 1.5; expect ""
scenario "radio switched off: hands off" radio-off ""; sleep 1.5; expect ""
scenario "NetworkManager down: hands off" nm-dead ""; sleep 1; expect ""
scenario "no Wi-Fi: waits, then hotspot" down ""; sleep 0.25; expect ""; eventually "up "
scenario "connecting gets more time" connecting ""; sleep 0.8; expect ""; eventually "up "
scenario "a short drop does nothing" wifi ""; sleep 0.3; echo down > "$dir/state"; sleep 0.25
echo wifi > "$dir/state"; sleep 0.8; expect ""
scenario "idle hotspot, Wi-Fi is back" hotspot "" known; eventually "down "; sleep 1; expect "down "
scenario "idle hotspot, no Wi-Fi: hotspot again" hotspot ""; eventually "down up "
scenario "hotspot in use stays" hotspot "" client; sleep 1.5; expect ""
scenario "chosen hotspot stays though idle" hotspot hotspot; sleep 1.5; expect ""
scenario "chosen hotspot comes back at once" down hotspot; eventually "up "
scenario "Wi-Fi picked later ends the choice" wifi hotspot; sleep 0.3
[[ $(cat "$dir/choice") == hotspot ]] || { echo "FAIL $name: too early"; failed=1; }
sleep 1; expect ""
[[ $(cat "$dir/choice") == auto ]] || { echo "FAIL $name: still forced"; failed=1; }
(( failed )) || echo "all passed"
exit $failed
