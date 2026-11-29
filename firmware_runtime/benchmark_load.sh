#!/usr/bin/env bash
# Measures how well the simulation keeps real time with different windows open.
#
# For each configuration it starts the closed loop (core firmware, idle
# controllers), opens the requested windows, waits for them to settle, and
# then measures for a fixed time:
#   - Gazebo speed (simulated seconds per real second, 1 s windows, the same
#     way the sensor bridge judges it),
#   - how many sensor samples the bridge held back and how many it delivered,
#   - CPU use per program group (Gazebo, firmware, HMI, ground station, ...).
#
# Usage: bash firmware_runtime/benchmark_load.sh [--seconds N] [CONFIG...]
#   CONFIG is any of: headless hmi gs hmi+gs gui+gs gui+hmi+gs   (default: five, no gui+gs)
#   Diagnostic variants of 'hmi' (one change each):
#     hmi-offscreen    HMI runs without a window (Qt offscreen): drawing vs data handling
#     hmi-cpusensors   Gazebo's lidar sensors render on the CPU instead of the GPU
#     hmi-pinned       Gazebo on CPUs 2-5, HMI on CPUs 6-11 (firmware stays on CPU 0)
# Results: logs/benchmark-<date>/summary.txt
set -eu

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
measure=60   # seconds measured per configuration
settle=25    # seconds after the bridges start, so windows finish loading
configs=()
while [ "$#" -gt 0 ]; do
  case "$1" in
    --seconds) measure="$2"; shift ;;
    headless|hmi|gs|hmi+gs|gui+gs|gui+hmi+gs|hmi-offscreen|hmi-cpusensors|hmi-pinned) configs+=("$1") ;;
    *) echo "Unknown argument: $1" >&2; exit 2 ;;
  esac
  shift
done
[ "${#configs[@]}" -gt 0 ] || configs=(headless hmi gs hmi+gs gui+hmi+gs)

if pgrep -f 'ign gazebo' >/dev/null || ss -Hltn 'sport = :1883' | grep -q .; then
  echo "A Gazebo or an MQTT broker on port 1883 is already running; close it first." >&2
  exit 1
fi

out="$root/logs/benchmark-$(date +%Y%m%d-%H%M%S)"
mkdir -p "$out"
summary="$out/summary.txt"
hz="$(getconf CLK_TCK)"

# CPU ticks used so far by every process, one line: "<group> <ticks>".
cpu_snapshot() {
  local pid stat ticks group cmd
  for dir in /proc/[0-9]*; do
    pid="${dir#/proc/}"
    stat="$(cat "$dir/stat" 2>/dev/null)" || continue
    # Fields after the command name in parentheses; utime and stime are 12 and 13.
    ticks="$(awk '{print $12 + $13}' <<< "${stat##*) }")"
    [ "$ticks" -gt 0 ] 2>/dev/null || continue
    cmd="$(tr '\0' ' ' < "$dir/cmdline" 2>/dev/null)" || continue
    if grep -q docker "$dir/cgroup" 2>/dev/null; then group=firmware
    elif [[ "$cmd" == *"ign gazebo -g"* ]]; then group=gazebo_window
    elif [[ "$cmd" == *"ign gazebo"* ]]; then group=gazebo
    elif [[ "$cmd" == *main.py* ]]; then group=hmi
    elif [[ "$cmd" == *sushidrop.jar* || "$cmd" == *" Launcher"* ]]; then group=ground_station
    elif [[ "$cmd" == *sensor_bridge* || "$cmd" == *thruster_bridge* ]]; then group=bridges
    elif [[ "$cmd" == *vscode-server* || "$cmd" == *copilot* ]]; then group=vscode
    else group=other
    fi
    echo "$group $ticks $pid"
  done
}

# Gazebo speed over 1 s windows from a stream of world statistics.
speed_windows() {
  awk '
    /^sim_time/ {which = "sim"} /^real_time [{]/ {which = "real"}
    /^  sec:/  {sec = $2} /^  nsec:/ {v = sec + $2 / 1e9; if (which == "sim") sim = v; else if (which == "real") real = v; which = ""}
    /^real_time_factor/ {
      if (start_real == "") { start_real = real; start_sim = sim; next }
      if (real - start_real >= 1.0) { printf "%.3f\n", (sim - start_sim) / (real - start_real); start_real = real; start_sim = sim }
    }' "$1"
}

held_so_far() {  # largest "N held so far" in the first $2 lines of $1
  head -n "$2" "$1" 2>/dev/null | grep -o '([0-9]* held so far)' | tr -dc '0-9\n' | sort -n | tail -n 1
}

printf '%-12s %6s %6s %7s %6s %6s | %s\n' config mean min "<0.95" held sent "CPU (cores, 1.00 = one core)" > "$summary"

for config in "${configs[@]}"; do
  echo "=== $config ==="
  # No time limit: a slow start-up must not end the run before the measurement.
  # The launcher is stopped with TERM below (background jobs ignore INT).
  options=(--realtime --hmi --duration 0)
  [[ "$config" == gui* ]] && options+=(--gui)
  gpu=1; [ "$config" = hmi-cpusensors ] && gpu=0
  BLUCY_WSL_GPU=$gpu bash "$root/firmware_runtime/run_closed_loop.sh" "${options[@]}" > "$out/$config.launcher.log" 2>&1 &
  launcher=$!
  for _ in $(seq 1 240); do
    grep -q '^Bridges running' "$out/$config.launcher.log" 2>/dev/null && break
    kill -0 "$launcher" 2>/dev/null || break
    sleep 0.5
  done
  if ! grep -q '^Bridges running' "$out/$config.launcher.log"; then
    echo "$config: simulation did not start; see $out/$config.launcher.log" | tee -a "$summary"
    wait "$launcher" 2>/dev/null || true
    continue
  fi
  run="$(sed -n 's/^Logs: //p' "$out/$config.launcher.log" | head -n 1)"

  windows=()
  hmi_prefix=()
  if [ "$config" = hmi-pinned ]; then
    # All Gazebo threads onto CPUs 2-5; the HMI starts on CPUs 6-11.
    for pid in $(pgrep -f 'ign gazebo -s'); do taskset -a -p -c 2-5 "$pid" > /dev/null; done
    hmi_prefix=(taskset -c 6-11)
  fi
  hmi_env=()
  [ "$config" = hmi-offscreen ] && hmi_env=(QT_QPA_PLATFORM=offscreen)
  if [[ "$config" == *hmi* ]]; then
    setsid env "${hmi_env[@]}" "${hmi_prefix[@]}" bash "$root/run_hmi.sh" > "$out/$config.hmi.log" 2>&1 < /dev/null &
    windows+=("$!")
  fi
  if [[ "$config" == *gs* ]]; then
    setsid bash "$root/run_ground_station.sh" > "$out/$config.gs.log" 2>&1 < /dev/null &
    windows+=("$!")
  fi
  sleep "$settle"

  # Measurement window.
  timeout "$measure" ign topic -e -t /world/underwater_world/stats > "$out/$config.stats" 2>/dev/null &
  stats=$!
  cpu_snapshot > "$out/$config.cpu0"
  err0="$(wc -l < "$run/sensors.err")"; sent0="$(wc -l < "$run/sensors.out")"
  sleep "$measure"
  cpu_snapshot > "$out/$config.cpu1"
  err1="$(wc -l < "$run/sensors.err")"; sent1="$(wc -l < "$run/sensors.out")"
  wait "$stats" 2>/dev/null || true
  # Every window this configuration asked for must still be open, or the
  # numbers describe a lighter setup than the name says.
  missing=""
  [[ "$config" == gui* ]] && ! pgrep -f 'ign gazebo -g' > /dev/null && missing+=" gazebo-window"
  [[ "$config" == *gs* ]] && ! pgrep -f 'sushidrop.jar' > /dev/null && missing+=" ground-station"
  [[ "$config" == *hmi* ]] && ! pgrep -f 'main.py' > /dev/null && missing+=" hmi"

  for pid in "${windows[@]}"; do kill -TERM -- -"$pid" 2>/dev/null || true; done
  kill -TERM "$launcher" 2>/dev/null || true
  wait "$launcher" 2>/dev/null || true

  speed_windows "$out/$config.stats" > "$out/$config.speed"
  read -r mean min slow < <(awk '{s += $1; n++; if (min == "" || $1 < min) min = $1; if ($1 < 0.95) slow++}
    END {if (n) printf "%.3f %.3f %d/%d\n", s / n, min, slow, n; else print "- - -"}' "$out/$config.speed")
  h0="$(held_so_far "$run/sensors.err" "$err0")"; h1="$(held_so_far "$run/sensors.err" "$err1")"
  held=$(( ${h1:-0} - ${h0:-0} )); sent=$((sent1 - sent0))
  cpu="$(awk -v hz="$hz" -v secs="$measure" '
    NR == FNR {before[$3] = $2; next}
    {used[$1] += $2 - ($3 in before ? before[$3] : 0)}
    END {for (g in used) if (used[g] / hz / secs >= 0.02) printf "%s %.2f  ", g, used[g] / hz / secs}' \
    "$out/$config.cpu0" "$out/$config.cpu1")"
  printf '%-12s %6s %6s %7s %6s %6s | %s\n' "$config" "$mean" "$min" "$slow" "$held" "$sent" "$cpu${missing:+ !! CLOSED/CRASHED:$missing}" | tee -a "$summary"
  sleep 3
done

echo
echo "Summary: $summary"
cat "$summary"
