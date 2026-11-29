#!/usr/bin/env bash
# Compares the vehicle's motion at two physics step sizes, deterministically.
#
# Gazebo runs on its own (no firmware, no bridges). For each step size it
# starts paused, sets fixed thruster rpm, and advances an exact amount of
# simulated time per phase, while recording the vehicle's pose:
#   phase 1 (10 s): thrusters 1, 3, 4 at +1500 rpm   (surge, heave, some yaw)
#   phase 2 (10 s): thruster 5 +1500, 6 -1500 rpm    (sway and yaw)
#   phase 3 (10 s): all thrusters 0                  (coasting, damping)
# Because nothing depends on the wall clock, the two runs see identical inputs
# at identical simulated times, so any difference comes from the step size.
#
# Usage: bash firmware_runtime/physics_step_compare.sh [STEP_A STEP_B]   (default 0.001 0.002)
# Results: logs/physics_step-<date>/ (pose recordings, comparison.txt, comparison.png)
set -eu

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
steps=("${1:-0.001}" "${2:-0.002}")
phase_seconds=10
world_topic=/world/underwater_world

if pgrep -f '^ign gazebo' > /dev/null; then
  echo "A Gazebo is already running; close it first." >&2
  exit 1
fi

out="$root/logs/physics_step-$(date +%Y%m%d-%H%M%S)"
mkdir -p "$out"

sim_time() {  # current simulated time in seconds, or empty
  timeout 3 ign topic -e -n 1 -t "$world_topic/stats" 2>/dev/null |
    awk '# Zero fields are omitted (at t = 0 the block is empty), so default to 0.
         /^sim_time/ {f = 1; s = 0; n = 0; next}
         f && /^  sec:/ {s = $2} f && /^  nsec:/ {n = $2}
         f && /^}/ {printf "%.3f\n", s + n / 1e9; exit}'
}

set_rpm() {  # set_rpm r1 r2 r3 r4 r5 r6
  local i=1
  for rpm in "$@"; do
    ign topic -t "/blucy/thruster$i/rpm" -m ignition.msgs.Double -p "data: $rpm"
    i=$((i + 1))
  done
  sleep 1  # let the thruster plugins receive the commands before stepping
}

advance() {  # advance <steps> <target sim time>: step exactly, stay paused, wait until done
  # pause: true matters: a request without it also unpauses the world.
  ign service -s "$world_topic/control" --reqtype ignition.msgs.WorldControl \
    --reptype ignition.msgs.Boolean --timeout 3000 --req "pause: true, multi_step: $1" > /dev/null
  for _ in $(seq 1 600); do
    now="$(sim_time)"
    if [ -n "$now" ] && awk -v a="$now" -v b="$2" 'BEGIN {exit !(a >= b - 0.0005)}'; then return 0; fi
    sleep 0.2
  done
  echo "Gazebo did not reach t=$2 s." >&2
  return 1
}

for step in "${steps[@]}"; do
  echo "=== physics step $step s ==="
  world="$out/world_$step.world"
  sed "s|<max_step_size>[^<]*</max_step_size>|<max_step_size>$step</max_step_size>|" \
    "$root/gazebo/worlds/underwater.world" > "$world"
  # No -r: Gazebo starts paused, so nothing moves before the first phase.
  BLUCY_WORLD="$world" setsid bash "$root/launch_gazebo.sh" -s --headless-rendering \
    > "$out/gazebo_$step.log" 2>&1 < /dev/null &
  gazebo=$!
  for _ in $(seq 1 120); do [ -n "$(sim_time)" ] && break; sleep 0.5; done
  # Stop this run's Gazebo by its command line (setsid may fork, so $! is not reliable).
  stop_gazebo() {
    pkill -INT -f "^ign gazebo -s --headless-rendering $world" 2>/dev/null || true
    sleep 3
    pkill -KILL -f "^ign gazebo -s --headless-rendering $world" 2>/dev/null || true
    wait "$gazebo" 2>/dev/null || true
  }
  [ -n "$(sim_time)" ] || { echo "Gazebo did not start; see $out/gazebo_$step.log" >&2; stop_gazebo; exit 1; }

  ign topic -e -t "$world_topic/pose/info" > "$out/pose_$step.txt" 2>/dev/null &
  recorder=$!
  sleep 1

  steps_per_phase="$(awk -v s="$step" -v p="$phase_seconds" 'BEGIN {printf "%d", p / s + 0.5}')"
  start="$(sim_time)"
  target="$start"
  phase=0
  for rpms in "1500 0 1500 1500 0 0" "0 0 0 0 1500 -1500" "0 0 0 0 0 0"; do
    phase=$((phase + 1))
    # shellcheck disable=SC2086  # six separate rpm values
    set_rpm $rpms
    target="$(awk -v t="$target" -v p="$phase_seconds" 'BEGIN {printf "%.3f", t + p}')"
    echo "phase $phase: starts at t=$(sim_time) s (should equal the previous target), rpm $rpms, $steps_per_phase steps, until t=$target s"
    advance "$steps_per_phase" "$target"
  done
  echo "$start" > "$out/start_$step.txt"

  kill "$recorder" 2>/dev/null || true
  wait "$recorder" 2>/dev/null || true
  stop_gazebo
done

python3 -W ignore "$root/firmware_runtime/physics_step_compare.py" "$out" "${steps[@]}"
