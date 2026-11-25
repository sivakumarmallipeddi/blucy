#!/usr/bin/env bash
# One launcher for the Blucy software-in-the-loop setup:
#   Gazebo (headless) -> sensor_bridge (--clock firmware) -> firmware routers,
#   NGC, controllers, ThrustMapping -> thruster bridge -> Gazebo thrusters.
#
# The firmware runs in Docker with bounded real-time scheduling (needed by
# Clock.out), the same limits as the other --realtime tests, so --realtime
# is required. No controller is enabled by this script.
set -eu

usage() {
  cat >&2 <<'EOF'
Usage: bash firmware_runtime/run_closed_loop.sh --realtime [--gui] [--hmi] [--open-loop-check|--heading-hold-check] [--duration SECONDS] [--use-running-gazebo] [--all-firmware]
  --open-loop-check     apply a manual yaw force, then a manual dive force, and check
                        that heading and depth change the way the firmware intends
  --heading-hold-check  first closed loop: turn on the firmware heading controller with a
                        target 0.5 rad clockwise, run 30 s, report settling and accuracy
  --gui                 open a Gazebo window to watch the vehicle (GPU on WSL). The window
                        slows Gazebo to about 0.94x, so the bridges accept 0.9x-1.05x
                        instead of 0.95x-1.05x; use headless runs for timing-critical work
  --hmi                 make the simulated vehicle broker reachable at 127.0.0.1:1883 so the
                        HMI can connect (set its broker-ip to 127.0.0.1). Port 1883 must be
                        free: the system Mosquitto service must not use it
  --duration SECONDS    how long to run without a check (default 300; 0 = until Ctrl+C)
  --use-running-gazebo  use a Gazebo you already started headless with -r
  --all-firmware        start every Roboworld program except the Logger (all routers, filters
                        and controllers, e.g. for the ground station) instead of the core set
                        (Clock, ThrustMapping, NGC, five routers, Filter_Alt, heading, yaw-rate
                        and depth control). Costs Gazebo speed: in the heading-hold check the
                        spread grew from 0.16 to 0.23 rad (2026-11-25)
Logs: logs/closed_loop-<time>/ (firmware, bridges and every MQTT message).
EOF
  exit 2
}
realtime=0; mode=run; duration=300; own_gazebo=1; gui=0; hmi=0; programs=core
while [ "$#" -gt 0 ]; do
  case "$1" in
    --realtime) realtime=1 ;;
    --open-loop-check) [ "$mode" = run ] || usage; mode=open-loop ;;
    --heading-hold-check) [ "$mode" = run ] || usage; mode=heading-hold ;;
    --use-running-gazebo) own_gazebo=0 ;;
    --gui) gui=1 ;;
    --hmi) hmi=1 ;;
    --all-firmware) programs=all ;;
    --duration) [ "$#" -ge 2 ] || usage; duration="$2"; shift ;;
    *) usage ;;
  esac
  shift
done
[ "$realtime" = 1 ] || usage
if ! [[ "$duration" =~ ^[0-9]+$ ]] || { [ "$duration" -ne 0 ] && [ "$duration" -lt 10 ]; }; then
  echo "--duration must be 0 (until Ctrl+C) or at least 10 seconds." >&2; exit 2
fi

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
build="$root/mqtt_bridge/build"
firmware="${BLUCY_FIRMWARE_DIR:-$root/firmware}"
for binary in sensor_bridge thruster_bridge; do
  [ -x "$build/$binary" ] || { echo "Missing $build/$binary; build mqtt_bridge first (see README.md)." >&2; exit 1; }
done
[ -f "$firmware/wsl-drone-home/rob/bin/mqtt_thrusters.par" ] ||
  { echo "Firmware checkout missing at $firmware; set BLUCY_FIRMWARE_DIR." >&2; exit 1; }
firmware="$(cd -- "$firmware" && pwd -P)"
docker image inspect blucy-firmware-baseline >/dev/null 2>&1 ||
  { echo "Missing blucy-firmware-baseline image; see WORKFLOW_A_GUIDE.md." >&2; exit 1; }
network_options=(--network none)
if [ "$hmi" = 1 ]; then
  if ss -Hltn 'sport = :1883' 2>/dev/null | grep -q .; then
    echo "Port 1883 is in use (probably the system Mosquitto service). See the guide: 'HMI connection'." >&2
    exit 1
  fi
  # Localhost only: the HMI on this machine can connect, nothing else can.
  network_options=(--network bridge --publish 127.0.0.1:1883:1883)
fi
cpu="$(awk '/^Cpus_allowed_list:/ {split($2, groups, ","); split(groups[1], range, "-"); print range[1]}' /proc/self/status)"
[ -n "$cpu" ] || { echo "Could not determine an allowed CPU." >&2; exit 1; }

run="$root/logs/closed_loop-$(date +%Y%m%d-%H%M%S)"
mkdir -p "$run"
chmod 770 "$run"
echo "Logs: $run"

gazebo=""; gui_pid=""; docker_pid=""; bridges=(); bridge_names=(); thruster=""
stop_all() {
  trap - EXIT INT TERM
  # Thrusters first: the bridge publishes 0 rpm on exit.
  if [ -n "$thruster" ]; then kill -INT "$thruster" 2>/dev/null || true; wait "$thruster" 2>/dev/null || true; fi
  for pid in "${bridges[@]}"; do kill -INT "$pid" 2>/dev/null || true; done
  for pid in "${bridges[@]}"; do wait "$pid" 2>/dev/null || true; done
  if [ -f "$run/container-id" ]; then
    container_id="$(cat "$run/container-id")"
    if [[ "$container_id" =~ ^[0-9a-f]{64}$ ]]; then docker stop -t 3 "$container_id" >/dev/null 2>&1 || true; fi
  fi
  if [ -n "$docker_pid" ]; then wait "$docker_pid" 2>/dev/null || true; fi
  if [ -n "$gui_pid" ]; then kill -INT -- -"$gui_pid" 2>/dev/null || true; fi
  if [ -n "$gazebo" ]; then
    kill -INT -- -"$gazebo" 2>/dev/null || true; sleep 3; kill -KILL -- -"$gazebo" 2>/dev/null || true
  fi
  rm -f "$run/container-id" "$run/mqtt.sock" "$run/ready" "$run/feedback" 2>/dev/null || true
  echo "Stopped. Logs: $run"
}
trap stop_all EXIT
trap 'echo "Interrupted."; exit 130' INT TERM

wait_for_stats() {
  for _ in $(seq 1 90); do
    if timeout 2 ign topic -e -n 1 -t /world/underwater_world/stats >/dev/null 2>&1; then return 0; fi
    if [ -n "$gazebo" ] && ! kill -0 "$gazebo" 2>/dev/null; then break; fi
  done
  return 1
}
if [ "$own_gazebo" = 1 ]; then
  if pgrep -f 'ign gazebo' >/dev/null; then
    echo "A Gazebo is already running. Stop it, or pass --use-running-gazebo." >&2; exit 1
  fi
  echo "Starting Gazebo (headless)..."
  setsid bash "$root/launch_gazebo.sh" -s -r --headless-rendering > "$run/gazebo.log" 2>&1 < /dev/null &
  gazebo=$!
fi
wait_for_stats || { tail -n 20 "$run/gazebo.log" >&2 2>/dev/null; echo "Gazebo world statistics not available." >&2; exit 1; }
rate_options=()
if [ "$gui" = 1 ]; then
  echo "Opening the Gazebo window (closing it does not stop the simulation)..."
  setsid bash "$root/launch_gazebo.sh" -g > "$run/gazebo_gui.log" 2>&1 < /dev/null &
  gui_pid=$!
  rate_options=(--min-rate 0.9)
fi
echo "Gazebo is running."

# Long enough for startup plus the check (open loop about 25 s, heading
# hold about 35 s) or the duration.
container_seconds=$((duration + 90))
if [ "$mode" != run ]; then container_seconds=150; fi
if [ "$mode" = run ] && [ "$duration" = 0 ]; then container_seconds=0; fi  # 0 = no time limit
echo "Starting firmware (bounded real-time scheduling on CPU $cpu)..."
docker run --rm --cidfile "$run/container-id" "${network_options[@]}" --read-only \
  --tmpfs /tmp:rw,nosuid,nodev,exec,size=128m \
  --cap-drop ALL --cap-add SYS_NICE --user 0:0 --group-add "$(id -g)" --cpus 0.25 \
  --cpuset-cpus "$cpu" --ulimit rtprio=1:1 --ulimit rttime=100000:100000 \
  --security-opt no-new-privileges --pids-limit 256 \
  --mount "type=bind,src=$firmware,dst=/firmware,readonly" \
  --mount "type=bind,src=$root/firmware_runtime/closed_loop.sh,dst=/closed_loop.sh,readonly" \
  --mount "type=bind,src=$run,dst=/bridge" \
  --entrypoint /usr/bin/timeout blucy-firmware-baseline \
  --kill-after=3s "${container_seconds}s" bash /closed_loop.sh "$duration" "$mode" "$hmi" "$programs" &
docker_pid=$!
for attempt in $(seq 1 300); do
  if [ -f "$run/ready" ] && [ -S "$run/mqtt.sock" ]; then break; fi
  if ! kill -0 "$docker_pid" 2>/dev/null || [ "$attempt" -eq 300 ]; then
    echo "Firmware container did not become ready." >&2; exit 1
  fi
  sleep 0.1
done

sock="$run/mqtt.sock"
start_bridge() {  # start_bridge <name> <binary> <args...>
  local name="$1"; shift
  "$@" > "$run/$name.out" 2> "$run/$name.err" &
  bridges+=("$!"); bridge_names+=("$name")
}
start_bridge sensors "$build/sensor_bridge" --socket "$sock" --clock firmware "${rate_options[@]}" \
  --orientation --microstrain --altimeter --mini-svs --mini-ct --dvl
"$build/thruster_bridge" --socket "$sock" > "$run/thruster.out" 2> "$run/thruster.err" &
thruster=$!
echo "Bridges running: ${bridge_names[*]} thruster"

while kill -0 "$docker_pid" 2>/dev/null; do
  for i in "${!bridges[@]}"; do
    if ! kill -0 "${bridges[$i]}" 2>/dev/null; then
      tail -n 20 "$run/${bridge_names[$i]}.err" >&2
      echo "Bridge exited: ${bridge_names[$i]}" >&2; exit 1
    fi
  done
  if ! kill -0 "$thruster" 2>/dev/null; then
    tail -n 20 "$run/thruster.err" >&2; echo "Thruster bridge exited." >&2; exit 1
  fi
  if [ -n "$gazebo" ] && ! kill -0 "$gazebo" 2>/dev/null; then echo "Gazebo exited." >&2; exit 1; fi
  sleep 0.5
done
status=0
wait "$docker_pid" || status=$?
if [ "$status" -ne 0 ]; then
  echo "Firmware container exited with status $status." >&2
  for name in "${bridge_names[@]}"; do tail -n 3 "$run/$name.err" >&2 2>/dev/null || true; done
fi
exit "$status"
