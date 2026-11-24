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
bridge_binary="$root/mqtt_bridge/build/orientation_bridge"
altimeter_binary="$root/mqtt_bridge/build/altimeter_bridge"
mini_svs_binary="$root/mqtt_bridge/build/mini_svs_bridge"
dvl_binary="$root/mqtt_bridge/build/dvl_bridge"
firmware="${BLUCY_FIRMWARE_DIR:-$root/firmware}"
if [ ! -x "$bridge_binary" ]; then echo "Build the orientation bridge first." >&2; exit 1; fi
if [ "$combined" -ge 1 ] && [ ! -x "$altimeter_binary" ]; then
  echo "Build the altimeter bridge first." >&2; exit 1
fi
if [ "$firmware_clock" = 1 ] && [ ! -f "$firmware/wsl-drone-home/rob/Roboworld/sushidrop/Clock/bin/x86/Sushidrop/Clock.out" ]; then
  echo "Firmware Clock.out not found at $firmware; set BLUCY_FIRMWARE_DIR." >&2; exit 1
fi
if [ ! -f "$firmware/wsl-drone-home/rob/Roboworld/sushidrop/MeasureRouting_Ang/bin/x86/Sushidrop/MeasureRouting_Ang.out" ]; then
  echo "Angular router binary not found at $firmware; set BLUCY_FIRMWARE_DIR." >&2; exit 1
fi
if [ "$combined" -ge 1 ] && [ ! -f "$firmware/wsl-drone-home/rob/Roboworld/sushidrop/MeasureRouting_Alt/bin/x86/Sushidrop/MeasureRouting_Alt.out" ]; then
  echo "Altitude router binary not found at $firmware; set BLUCY_FIRMWARE_DIR." >&2; exit 1
fi
if [ "$combined" -ge 2 ] && { [ ! -x "$mini_svs_binary" ] ||
   [ ! -f "$firmware/wsl-drone-home/rob/Roboworld/sushidrop/MeasureRouting_VerPos/bin/x86/Sushidrop/MeasureRouting_VerPos.out" ]; }; then
  echo "miniSVS bridge or vertical router binary is missing." >&2; exit 1
fi
if [ "$combined" -ge 3 ] && { [ ! -x "$dvl_binary" ] ||
   [ ! -f "$firmware/wsl-drone-home/rob/Roboworld/sushidrop/MeasureRouting_HorVel/bin/x86/Sushidrop/MeasureRouting_HorVel.out" ]; }; then
  echo "DVL bridge or horizontal velocity router binary is missing." >&2; exit 1
fi
firmware="$(cd -- "$firmware" && pwd -P)"
if ! docker image inspect blucy-firmware-baseline >/dev/null 2>&1; then
  echo "Missing blucy-firmware-baseline image; see WORKFLOW_A_GUIDE.md." >&2; exit 1
fi
dir="$(mktemp -d)"
# Container user and limits. Firmware clock mode needs bounded real-time
# scheduling for Clock.out, with the same limits as run_clock_orientation_probe.sh.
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
  if [ -n "${dvl:-}" ]; then kill "$dvl" 2>/dev/null || true; wait "$dvl" 2>/dev/null || true; fi
  if [ -n "${mini_svs:-}" ]; then kill "$mini_svs" 2>/dev/null || true; wait "$mini_svs" 2>/dev/null || true; fi
  if [ -n "${altimeter:-}" ]; then kill "$altimeter" 2>/dev/null || true; wait "$altimeter" 2>/dev/null || true; fi
  if [ -n "${bridge:-}" ]; then kill "$bridge" 2>/dev/null || true; wait "$bridge" 2>/dev/null || true; fi
  if [ -f "$dir/container-id" ]; then
    container_id="$(cat "$dir/container-id")"
    if [[ "$container_id" =~ ^[0-9a-f]{64}$ ]]; then docker stop -t 2 "$container_id" >/dev/null 2>&1 || true; fi
  fi
  if [ -n "${docker_pid:-}" ]; then wait "$docker_pid" 2>/dev/null || true; fi
  rm -f "$dir/ready" "$dir/orientation_ready" "$dir/mqtt.sock" "$dir/bridge.log" "$dir/altimeter.log" "$dir/mini_svs.log" "$dir/dvl.log" "$dir/container-id" 2>/dev/null || true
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
bridge_options=()
if [ "$combined" -ge 5 ]; then bridge_options+=(--with-microstrain); fi
"$bridge_binary" --socket "$dir/mqtt.sock" "${bridge_options[@]}" "${bridge_clock[@]}" > "$dir/bridge.log" 2>&1 &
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
  "$altimeter_binary" --socket "$dir/mqtt.sock" "${bridge_clock[@]}" > "$dir/altimeter.log" 2>&1 &
  altimeter=$!
  if [ "$combined" -ge 2 ]; then
    mini_svs_options=()
    if [ "$combined" -ge 4 ]; then mini_svs_options+=(--with-mini-ct); fi
    "$mini_svs_binary" --socket "$dir/mqtt.sock" "${mini_svs_options[@]}" "${bridge_clock[@]}" > "$dir/mini_svs.log" 2>&1 &
    mini_svs=$!
  fi
  if [ "$combined" -ge 3 ]; then
    "$dvl_binary" --socket "$dir/mqtt.sock" "${bridge_clock[@]}" > "$dir/dvl.log" 2>&1 &
    dvl=$!
  fi
fi
while kill -0 "$docker_pid" 2>/dev/null; do
  if ! kill -0 "$bridge" 2>/dev/null || { [ "$combined" -ge 1 ] && ! kill -0 "$altimeter" 2>/dev/null; } ||
     { [ "$combined" -ge 2 ] && ! kill -0 "$mini_svs" 2>/dev/null; } ||
     { [ "$combined" -ge 3 ] && ! kill -0 "$dvl" 2>/dev/null; }; then
    for attempt in {1..20}; do
      if ! kill -0 "$docker_pid" 2>/dev/null; then break; fi
      sleep 0.1
    done
    if kill -0 "$docker_pid" 2>/dev/null; then
      tail -n 40 "$dir/bridge.log" >&2
      if [ "$combined" -ge 1 ]; then tail -n 40 "$dir/altimeter.log" >&2; fi
      if [ "$combined" -ge 2 ]; then tail -n 40 "$dir/mini_svs.log" >&2; fi
      if [ "$combined" -ge 3 ]; then tail -n 40 "$dir/dvl.log" >&2; fi
      echo "A sensor bridge exited before the test completed." >&2; exit 1
    fi
    break
  fi
  sleep 0.1
done
if ! wait "$docker_pid"; then
  tail -n 40 "$dir/bridge.log" >&2
  if [ "$combined" -ge 1 ] && [ -f "$dir/altimeter.log" ]; then tail -n 40 "$dir/altimeter.log" >&2; fi
  if [ "$combined" -ge 2 ] && [ -f "$dir/mini_svs.log" ]; then tail -n 40 "$dir/mini_svs.log" >&2; fi
  if [ "$combined" -ge 3 ] && [ -f "$dir/dvl.log" ]; then tail -n 40 "$dir/dvl.log" >&2; fi
  echo "Isolated sensor bridge test failed." >&2; exit 1
fi
