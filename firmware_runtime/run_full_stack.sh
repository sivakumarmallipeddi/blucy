#!/usr/bin/env bash
set -eu

if [ "$#" -ne 1 ] || [ "$1" != "--realtime" ]; then
  echo "Usage: bash firmware_runtime/run_full_stack.sh --realtime" >&2
  echo "This bounded test grants real-time scheduling inside the container." >&2
  exit 1
fi

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
firmware="${BLUCY_FIRMWARE_DIR:-$root/firmware}"
if [ ! -f "$firmware/wsl-drone-home/rob/bin/mqtt_thrusters.par" ] ||
   [ ! -f "$firmware/drivers/c++-mscl/libmscl.so" ]; then
  echo "Firmware checkout or IMU library missing at $firmware; set BLUCY_FIRMWARE_DIR." >&2
  exit 1
fi
firmware="$(cd -- "$firmware" && pwd -P)"
cpu="$(awk '/^Cpus_allowed_list:/ {split($2, groups, ","); split(groups[1], range, "-"); print range[1]}' /proc/self/status)"
if [ -z "$cpu" ]; then
  echo "Could not determine an allowed CPU." >&2
  exit 1
fi

docker build -t blucy-firmware-baseline "$root/firmware_runtime"
echo "Starting bounded real-time full-stack test on CPU $cpu." >&2
docker run --rm --network none --read-only --tmpfs /tmp:rw,nosuid,nodev,exec,size=128m \
  --cap-drop ALL --cap-add SYS_NICE --user 0:0 --cpus 0.25 \
  --cpuset-cpus "$cpu" --ulimit rtprio=1:1 --ulimit rttime=100000:100000 \
  --security-opt no-new-privileges --pids-limit 256 \
  --mount "type=bind,src=$firmware,dst=/firmware,readonly" \
  --entrypoint /usr/bin/timeout blucy-firmware-baseline \
  --kill-after=2s 20s bash /usr/local/bin/full_stack.sh
