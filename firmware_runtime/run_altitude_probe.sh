#!/usr/bin/env bash
set -eu

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
firmware="${BLUCY_FIRMWARE_DIR:-$root/firmware}"
if [ ! -f "$firmware/wsl-drone-home/rob/Roboworld/sushidrop/MeasureRouting_Alt/bin/x86/Sushidrop/MeasureRouting_Alt.out" ]; then
  echo "Altitude router binary not found at $firmware; set BLUCY_FIRMWARE_DIR." >&2
  exit 1
fi
firmware="$(cd -- "$firmware" && pwd -P)"
if ! docker image inspect blucy-firmware-baseline >/dev/null 2>&1; then
  echo "Missing blucy-firmware-baseline image; build it with: docker build -t blucy-firmware-baseline firmware_runtime" >&2
  exit 1
fi

docker run --rm --network none --read-only --tmpfs /tmp:rw,nosuid,nodev,exec,size=32m \
  --cap-drop ALL --user 65534:65534 --cpus 0.25 \
  --security-opt no-new-privileges --pids-limit 64 \
  --mount "type=bind,src=$firmware,dst=/firmware,readonly" \
  --mount "type=bind,src=$root/firmware_runtime/altitude_probe.sh,dst=/altitude_probe.sh,readonly" \
  --entrypoint /usr/bin/timeout blucy-firmware-baseline \
  --kill-after=2s 20s bash /altitude_probe.sh
