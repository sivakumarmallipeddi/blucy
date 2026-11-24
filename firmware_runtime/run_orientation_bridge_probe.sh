#!/usr/bin/env bash
set -eu
usage() {
  echo "Usage: $0 [--with-altimeter|--with-mini-svs|--with-dvl|--with-mini-ct|--with-microstrain] [--firmware-clock --realtime]" >&2
  echo "  --firmware-clock runs the firmware Clock.out (bounded real-time scheduling, so --realtime" >&2
  echo "  is required) and starts the bridges with --clock firmware. Start Gazebo running (-r)." >&2
  exit 2
}
combined=0
mode_set=0
firmware_clock=0
realtime=0
for argument in "$@"; do
  case "$argument" in
    --with-altimeter|--with-mini-svs|--with-dvl|--with-mini-ct|--with-microstrain)
      if [ "$mode_set" = 1 ]; then usage; fi
      mode_set=1
      case "$argument" in
        --with-altimeter) combined=1 ;;
        --with-mini-svs) combined=2 ;;
        --with-dvl) combined=3 ;;
        --with-mini-ct) combined=4 ;;
        --with-microstrain) combined=5 ;;
      esac ;;
    --firmware-clock) firmware_clock=1 ;;
    --realtime) realtime=1 ;;
    *) usage ;;
  esac
done
if [ "$firmware_clock" != "$realtime" ]; then usage; fi
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
sensor_bridge="$root/mqtt_bridge/build/sensor_bridge"
firmware="${BLUCY_FIRMWARE_DIR:-$root/firmware}"
if [ ! -x "$sensor_bridge" ]; then echo "Build mqtt_bridge first (sensor_bridge is missing)." >&2; exit 1; fi
# Two sensor_bridge processes: orientation first; the others once the angular
# router has confirmed orientation. Which sensors depends on the mode.
first_sensors=(--orientation)
other_sensors=()
if [ "$combined" -ge 5 ]; then first_sensors+=(--microstrain); fi
if [ "$combined" -ge 1 ]; then other_sensors+=(--altimeter); fi
if [ "$combined" -ge 2 ]; then other_sensors+=(--mini-svs); fi
if [ "$combined" -ge 3 ]; then other_sensors+=(--dvl); fi
if [ "$combined" -ge 4 ]; then other_sensors+=(--mini-ct); fi
if [ "$firmware_clock" = 1 ] && [ ! -f "$firmware/wsl-drone-home/rob/Roboworld/sushidrop/Clock/bin/x86/Sushidrop/Clock.out" ]; then
  echo "Firmware Clock.out not found at $firmware; set BLUCY_FIRMWARE_DIR." >&2; exit 1
fi
if [ ! -f "$firmware/wsl-drone-home/rob/Roboworld/sushidrop/MeasureRouting_Ang/bin/x86/Sushidrop/MeasureRouting_Ang.out" ]; then
  echo "Angular router binary not found at $firmware; set BLUCY_FIRMWARE_DIR." >&2; exit 1
fi
if [ "$combined" -ge 1 ] && [ ! -f "$firmware/wsl-drone-home/rob/Roboworld/sushidrop/MeasureRouting_Alt/bin/x86/Sushidrop/MeasureRouting_Alt.out" ]; then
  echo "Altitude router binary not found at $firmware; set BLUCY_FIRMWARE_DIR." >&2; exit 1
fi
if [ "$combined" -ge 2 ] &&
   [ ! -f "$firmware/wsl-drone-home/rob/Roboworld/sushidrop/MeasureRouting_VerPos/bin/x86/Sushidrop/MeasureRouting_VerPos.out" ]; then
  echo "Vertical router binary is missing." >&2; exit 1
fi
if [ "$combined" -ge 3 ] &&
   [ ! -f "$firmware/wsl-drone-home/rob/Roboworld/sushidrop/MeasureRouting_HorVel/bin/x86/Sushidrop/MeasureRouting_HorVel.out" ]; then
  echo "Horizontal velocity router binary is missing." >&2; exit 1
fi
firmware="$(cd -- "$firmware" && pwd -P)"
if ! docker image inspect blucy-firmware-baseline >/dev/null 2>&1; then
  echo "Missing blucy-firmware-baseline image; see WORKFLOW_A_GUIDE.md." >&2; exit 1
fi
dir="$(mktemp -d)"
# Container user and limits. Firmware clock mode needs bounded real-time
# scheduling for Clock.out, with the same limits as run_closed_loop.sh.
container_options=(--cap-drop ALL --user "$(id -u):$(id -g)" --cpus 0.25)
bridge_clock=()
if [ "$firmware_clock" = 1 ]; then
  cpu="$(awk '/^Cpus_allowed_list:/ {split($2, groups, ","); split(groups[1], range, "-"); print range[1]}' /proc/self/status)"
  if [ -z "$cpu" ]; then echo "Could not determine an allowed CPU." >&2; exit 1; fi
  chmod 770 "$dir"
  container_options=(--cap-drop ALL --cap-add SYS_NICE --user 0:0 --group-add "$(id -g)"
    --cpus 0.25 --cpuset-cpus "$cpu" --ulimit rtprio=1:1 --ulimit rttime=100000:100000)
  bridge_clock=(--clock firmware)
fi
cleanup() {
  if [ -n "${others:-}" ]; then kill "$others" 2>/dev/null || true; wait "$others" 2>/dev/null || true; fi
  if [ -n "${bridge:-}" ]; then kill "$bridge" 2>/dev/null || true; wait "$bridge" 2>/dev/null || true; fi
  if [ -f "$dir/container-id" ]; then
    container_id="$(cat "$dir/container-id")"
    if [[ "$container_id" =~ ^[0-9a-f]{64}$ ]]; then docker stop -t 2 "$container_id" >/dev/null 2>&1 || true; fi
  fi
  if [ -n "${docker_pid:-}" ]; then wait "$docker_pid" 2>/dev/null || true; fi
  rm -f "$dir/ready" "$dir/orientation_ready" "$dir/mqtt.sock" "$dir/bridge.log" "$dir/others.log" "$dir/container-id" 2>/dev/null || true
  rmdir "$dir"
}
trap cleanup EXIT
docker run --rm --cidfile "$dir/container-id" --network none --read-only --tmpfs /tmp:rw,nosuid,nodev,exec,size=32m \
  "${container_options[@]}" \
  --security-opt no-new-privileges --pids-limit 64 \
  --mount "type=bind,src=$firmware,dst=/firmware,readonly" \
  --mount "type=bind,src=$root/firmware_runtime/orientation_bridge_probe.sh,dst=/probe.sh,readonly" \
  --mount "type=bind,src=$dir,dst=/bridge" \
  --entrypoint /usr/bin/timeout blucy-firmware-baseline \
  --kill-after=2s 80s bash /probe.sh "$combined" "$firmware_clock" &
docker_pid=$!
for attempt in {1..150}; do
  if [ -f "$dir/ready" ] && [ -S "$dir/mqtt.sock" ]; then break; fi
  if ! kill -0 "$docker_pid" 2>/dev/null || [ "$attempt" -eq 150 ]; then
    echo "Isolated angular router did not become ready." >&2; exit 1
  fi
  sleep 0.1
done
"$sensor_bridge" --socket "$dir/mqtt.sock" "${first_sensors[@]}" "${bridge_clock[@]}" > "$dir/bridge.log" 2>&1 &
bridge=$!
if [ "$combined" -ge 1 ]; then
  for attempt in {1..300}; do
    if [ -f "$dir/orientation_ready" ]; then break; fi
    if ! kill -0 "$docker_pid" 2>/dev/null || ! kill -0 "$bridge" 2>/dev/null || [ "$attempt" -eq 300 ]; then
      tail -n 40 "$dir/bridge.log" >&2
      echo "Orientation did not become ready for the combined test." >&2; exit 1
    fi
    sleep 0.1
  done
  "$sensor_bridge" --socket "$dir/mqtt.sock" "${other_sensors[@]}" "${bridge_clock[@]}" > "$dir/others.log" 2>&1 &
  others=$!
fi
show_bridge_logs() {
  tail -n 40 "$dir/bridge.log" >&2
  if [ -f "$dir/others.log" ]; then tail -n 40 "$dir/others.log" >&2; fi
}
while kill -0 "$docker_pid" 2>/dev/null; do
  if ! kill -0 "$bridge" 2>/dev/null || { [ -n "${others:-}" ] && ! kill -0 "$others" 2>/dev/null; }; then
    for attempt in {1..20}; do
      if ! kill -0 "$docker_pid" 2>/dev/null; then break; fi
      sleep 0.1
    done
    if kill -0 "$docker_pid" 2>/dev/null; then
      show_bridge_logs
      echo "A sensor bridge exited before the test completed." >&2; exit 1
    fi
    break
  fi
  sleep 0.1
done
if ! wait "$docker_pid"; then
  show_bridge_logs
  echo "Isolated sensor bridge test failed." >&2; exit 1
fi
