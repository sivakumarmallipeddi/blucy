#!/usr/bin/env bash
set -eu

if [ "$#" -ne 1 ] || [ "$1" != "--realtime" ]; then
  echo "Usage: bash firmware_runtime/run_pa200_driver_probe.sh --realtime" >&2
  echo "This bounded test grants real-time scheduling inside the container." >&2
  exit 1
fi
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
firmware="${BLUCY_FIRMWARE_DIR:-$root/firmware}"
if [ ! -f "$firmware/wsl-drone-home/rob/bin/mqtt_pax00" ] ||
   [ ! -f "$firmware/wsl-drone-home/rob/bin/mqtt_pax00.par" ] ||
   [ ! -f "$firmware/wsl-drone-home/rob/Roboworld/sushidrop/MeasureRouting_Alt/bin/x86/Sushidrop/MeasureRouting_Alt.out" ]; then
  echo "PA200 driver or altitude router missing at $firmware; set BLUCY_FIRMWARE_DIR." >&2
  exit 1
fi
firmware="$(cd -- "$firmware" && pwd -P)"
if ! docker image inspect blucy-firmware-baseline >/dev/null 2>&1; then
  echo "Missing blucy-firmware-baseline image; see WORKFLOW_A_GUIDE.md." >&2
  exit 1
fi
cpu="$(awk '/^Cpus_allowed_list:/ {split($2, groups, ","); split(groups[1], range, "-"); print range[1]}' /proc/self/status)"
if [ -z "$cpu" ]; then
  echo "Could not determine an allowed CPU." >&2
  exit 1
fi
echo "Starting isolated PA200 driver test with real-time scheduling on CPU $cpu." >&2
docker run --rm --network none --read-only --tmpfs /tmp:rw,nosuid,nodev,exec,size=32m \
  --cap-drop ALL --cap-add SYS_NICE --user 0:0 --cpus 0.25 \
  --cpuset-cpus "$cpu" --ulimit rtprio=1:1 --ulimit rttime=100000:100000 \
  --security-opt no-new-privileges --pids-limit 64 \
  --mount "type=bind,src=$firmware,dst=/firmware,readonly" \
  --mount "type=bind,src=$root/firmware_runtime/pa200_driver_probe.sh,dst=/probe.sh,readonly" \
  --entrypoint /usr/bin/timeout blucy-firmware-baseline \
  --kill-after=2s 20s bash /probe.sh
