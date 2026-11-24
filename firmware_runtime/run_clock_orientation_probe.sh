#!/usr/bin/env bash
set -eu

if [ "$#" -lt 1 ] || [ "$1" != "--realtime" ]; then
  echo "Usage: bash firmware_runtime/run_clock_orientation_probe.sh --realtime [--min-rate 0.95] [--max-rate 1.05]" >&2
  echo "Runs an isolated Clock.out test with bounded real-time scheduling." >&2
  echo "Start Gazebo first, running (-r); Gazebo speed must stay inside the rate range." >&2
  exit 2
fi
shift
# Container lifetime: up to 15 s to become ready, then the probe's 30 s ready
# timeout and 8 s pass window (clock_orientation_probe.cc), plus margin.
container_seconds=75
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
firmware="${BLUCY_FIRMWARE_DIR:-$root/firmware}"
clock="$firmware/wsl-drone-home/rob/Roboworld/sushidrop/Clock/bin/x86/Sushidrop/Clock.out"
probe="$root/mqtt_bridge/build/clock_orientation_probe"
if [ ! -f "$clock" ] || [ ! -x "$probe" ]; then
  echo "Clock.out or clock_orientation_probe missing; check firmware and build mqtt_bridge." >&2
  exit 1
fi
firmware="$(cd -- "$firmware" && pwd -P)"
if ! docker image inspect blucy-firmware-baseline >/dev/null 2>&1; then
  echo "Missing blucy-firmware-baseline image; see WORKFLOW_A_GUIDE.md." >&2
  exit 1
fi
cpu="$(awk '/^Cpus_allowed_list:/ {split($2, groups, ","); split(groups[1], range, "-"); print range[1]}' /proc/self/status)"
if [ -z "$cpu" ]; then echo "Could not determine an allowed CPU." >&2; exit 1; fi
dir="$(mktemp -d)"
chmod 770 "$dir"
cleanup() {
  if [ -f "$dir/container-id" ]; then
    container_id="$(cat "$dir/container-id")"
    if [[ "$container_id" =~ ^[0-9a-f]{64}$ ]]; then docker stop -t 2 "$container_id" >/dev/null 2>&1 || true; fi
  fi
  if [ -n "${docker_pid:-}" ]; then wait "$docker_pid" 2>/dev/null || true; fi
  rm -f "$dir/container-id" "$dir/ready" "$dir/mqtt.sock" "$dir/broker.log" "$dir/clock.log" "$dir/output.log"
  rmdir "$dir"
}
trap cleanup EXIT
docker run --rm --cidfile "$dir/container-id" --network none --read-only \
  --tmpfs /tmp:rw,nosuid,nodev,exec,size=32m --cap-drop ALL --cap-add SYS_NICE \
  --user 0:0 --group-add "$(id -g)" --cpus 0.25 --cpuset-cpus "$cpu" --ulimit rtprio=1:1 --ulimit rttime=100000:100000 \
  --security-opt no-new-privileges --pids-limit 64 \
  --mount "type=bind,src=$firmware,dst=/firmware,readonly" \
  --mount "type=bind,src=$root/firmware_runtime/clock_orientation_probe.sh,dst=/probe.sh,readonly" \
  --mount "type=bind,src=$dir,dst=/bridge" \
  --entrypoint /usr/bin/timeout blucy-firmware-baseline --kill-after=2s "${container_seconds}s" bash /probe.sh &
docker_pid=$!
for attempt in {1..150}; do
  if [ -f "$dir/ready" ] && [ -S "$dir/mqtt.sock" ]; then break; fi
  if ! kill -0 "$docker_pid" 2>/dev/null || [ "$attempt" -eq 150 ]; then
    if [ -f "$dir/clock.log" ]; then tail -n 40 "$dir/clock.log" >&2; fi
    echo "Isolated clock container did not become ready." >&2
    exit 1
  fi
  sleep 0.1
done
if ! "$probe" --socket "$dir/mqtt.sock" "$@"; then
  if [ -f "$dir/clock.log" ]; then tail -n 40 "$dir/clock.log" >&2; fi
  exit 1
fi
if ! kill -0 "$docker_pid" 2>/dev/null; then
  echo "Clock container exited before the probe completed." >&2
  exit 1
fi
# Give the private subscriber up to 2 s to write the last samples to the log.
for attempt in {1..20}; do
  if grep -q '^test/clocked/ib_ins/heading ' "$dir/output.log" 2>/dev/null; then break; fi
  sleep 0.1
done
sleep 0.3
if ! awk '
  $1 == "clock/timestamp" { clocks[$2] = 1 }
  $1 ~ /^test\/clocked\/ib_ins\/(roll|pitch|heading)$/ {
    if (!($3 in clocks) || $4 != 1) bad = 1
    seen[$1] = 1
  }
  END {
    exit bad || !seen["test/clocked/ib_ins/roll"] ||
      !seen["test/clocked/ib_ins/pitch"] || !seen["test/clocked/ib_ins/heading"]
  }
' "$dir/output.log"; then
  echo "Clocked orientation samples missing or did not match observed firmware timestamps." >&2
  exit 1
fi
echo "Private subscriber verified all three orientation topics against firmware timestamps."
