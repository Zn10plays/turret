#!/usr/bin/env bash
# Configure + build this checkout, then run the tests.
#   scripts/dev_build.sh                 everything, then all tests
#   scripts/dev_build.sh test_gimbal     just that target; runs it if it is a test
#   scripts/dev_build.sh --no-test [target...]
# Works from any git worktree: downloaded dependencies are shared with the main
# checkout, and a lock lets only one build run at a time (the Pi has 4 GB).
set -euo pipefail
src="$(cd "$(dirname "$0")/.." && pwd)"
main="$(dirname "$(git -C "$src" rev-parse --path-format=absolute --git-common-dir)")"
test=1
if [[ "${1:-}" == "--no-test" ]]; then test=0; shift; fi
targets=()
for t in "$@"; do targets+=(--target "$t"); done

args=()
for dep in moteus pi3hat; do
  d="$main/build/_deps/$dep-src"
  [[ -d "$d" ]] && args+=("-DFETCHCONTENT_SOURCE_DIR_${dep^^}=$d")
done

(
  flock 9
  cmake -S "$src" -B "$src/build" "${args[@]}" >"/tmp/turret-cmake-$$.log" 2>&1 \
    || { cat "/tmp/turret-cmake-$$.log"; rm -f "/tmp/turret-cmake-$$.log"; exit 1; }
  rm -f "/tmp/turret-cmake-$$.log"
  cmake --build "$src/build" -j3 "${targets[@]}"
) 9>"$main/.git/turret-build.lock"
[[ $test == 1 ]] || exit 0
if (( $# == 0 )); then
  ctest --test-dir "$src/build" --output-on-failure -j4 | tail -n 25
else
  for t in "$@"; do
    if [[ $t == test_* ]]; then "$src/build/tests/$t"; fi
  done
fi
