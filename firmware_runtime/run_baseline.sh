#!/usr/bin/env bash
set -eu

mode="${1:-}"
if [ "$#" -gt 1 ] || { [ -n "$mode" ] && [ "$mode" != "--realtime" ]; }; then
  echo "Usage: bash firmware_runtime/run_baseline.sh [--realtime]" >&2
  exit 1
fi

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
firmware="${BLUCY_FIRMWARE_DIR:-$root/firmware}"
if [ ! -d "$firmware" ]; then
  echo "Firmware checkout not found at $firmware; set BLUCY_FIRMWARE_DIR." >&2
  exit 1
fi
firmware="$(cd -- "$firmware" && pwd -P)"
if [ ! -f "$firmware/wsl-drone-home/rob/bin/mqtt_thrusters.par" ]; then
  echo "Firmware checkout not found at $firmware." >&2
  exit 1
fi

docker build -t blucy-firmware-baseline "$root/firmware_runtime"
options=(--cap-drop ALL --user "$(id -u):$(id -g)")
if [ "$mode" = "--realtime" ]; then
  cpu="$(awk '/^Cpus_allowed_list:/ {split($2, groups, ","); split(groups[1], range, "-"); print range[1]}' /proc/self/status)"
  options=(--cap-drop ALL --cap-add SYS_NICE --user 0:0 --cpus 0.25 \
    --cpuset-cpus "$cpu" --ulimit rtprio=1:1 --ulimit rttime=100000:100000 \
    --env BLUCY_REALTIME_TEST=1)
  echo "Running bounded real-time test on CPU $cpu with temporary priority 1." >&2
fi
docker run --rm --network none --read-only --tmpfs /tmp:rw,nosuid,nodev,exec,size=64m \
  "${options[@]}" --security-opt no-new-privileges --pids-limit 128 \
  --mount "type=bind,src=$firmware/wsl-drone-home/rob,dst=/firmware,readonly" \
  --entrypoint /usr/bin/timeout blucy-firmware-baseline --kill-after=2s 20s bash /usr/local/bin/baseline.sh
