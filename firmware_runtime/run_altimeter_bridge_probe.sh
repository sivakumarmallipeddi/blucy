#!/usr/bin/env bash
set -eu

expected_valid=1
if [ "$#" -eq 1 ] && [ "$1" = "--expect-no-return" ]; then
  expected_valid=0
elif [ "$#" -ne 0 ]; then
  echo "Usage: $0 [--expect-no-return]" >&2
  exit 2
fi

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
bridge_binary="$root/mqtt_bridge/build/altimeter_bridge"
if [ ! -x "$bridge_binary" ]; then
  echo "C++ altimeter bridge is missing. Build it; see WORKFLOW_A_GUIDE.md." >&2
  exit 1
fi
firmware="${BLUCY_FIRMWARE_DIR:-$root/firmware}"
if [ ! -f "$firmware/wsl-drone-home/rob/Roboworld/sushidrop/MeasureRouting_Alt/bin/x86/Sushidrop/MeasureRouting_Alt.out" ]; then
  echo "Altitude router binary not found at $firmware; set BLUCY_FIRMWARE_DIR." >&2
  exit 1
fi
firmware="$(cd -- "$firmware" && pwd -P)"
if ! docker image inspect blucy-firmware-baseline >/dev/null 2>&1; then
  echo "Missing blucy-firmware-baseline image; see WORKFLOW_A_GUIDE.md." >&2
  exit 1
fi

dir="$(mktemp -d)"
cleanup() {
  if [ -n "${bridge:-}" ]; then
    kill "$bridge" 2>/dev/null || true
    wait "$bridge" 2>/dev/null || true
  fi
  if [ -f "$dir/container-id" ]; then
    container_id="$(cat "$dir/container-id")"
    if [[ "$container_id" =~ ^[0-9a-f]{64}$ ]]; then
      docker stop -t 2 "$container_id" >/dev/null 2>&1 || true
    fi
  fi
  if [ -n "${docker_pid:-}" ]; then
    wait "$docker_pid" 2>/dev/null || true
  fi
  rm -f "$dir/ready" "$dir/mqtt.sock" "$dir/bridge.log" "$dir/container-id"
  rmdir "$dir"
}
trap cleanup EXIT

docker run --rm --cidfile "$dir/container-id" --network none --read-only --tmpfs /tmp:rw,nosuid,nodev,exec,size=32m \
  --cap-drop ALL --user "$(id -u):$(id -g)" --cpus 0.25 \
  --security-opt no-new-privileges --pids-limit 64 \
  --mount "type=bind,src=$firmware,dst=/firmware,readonly" \
  --mount "type=bind,src=$root/firmware_runtime/altimeter_bridge_probe.sh,dst=/probe.sh,readonly" \
  --mount "type=bind,src=$dir,dst=/bridge" \
  --entrypoint /usr/bin/timeout blucy-firmware-baseline \
  --kill-after=2s 50s bash /probe.sh "$expected_valid" &
docker_pid=$!

for attempt in {1..150}; do
  if [ -f "$dir/ready" ] && [ -S "$dir/mqtt.sock" ]; then
    break
  fi
  if ! kill -0 "$docker_pid" 2>/dev/null || [ "$attempt" -eq 150 ]; then
    echo "Isolated router did not become ready." >&2
    exit 1
  fi
  sleep 0.1
done

"$bridge_binary" --socket "$dir/mqtt.sock" > "$dir/bridge.log" 2>&1 &
bridge=$!
while kill -0 "$docker_pid" 2>/dev/null; do
  if ! kill -0 "$bridge" 2>/dev/null; then
    for attempt in {1..20}; do
      if ! kill -0 "$docker_pid" 2>/dev/null; then
        break
      fi
      sleep 0.1
    done
    if kill -0 "$docker_pid" 2>/dev/null; then
      cat "$dir/bridge.log" >&2
      echo "Altimeter bridge exited before the test completed." >&2
      exit 1
    fi
    break
  fi
  sleep 0.1
done
if ! wait "$docker_pid"; then
  cat "$dir/bridge.log" >&2
  echo "Isolated altitude bridge test failed." >&2
  exit 1
fi
