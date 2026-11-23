#!/usr/bin/env bash
set -eu

base=/firmware/wsl-drone-home/rob/Roboworld/sushidrop/MeasureRouting_Alt
mkdir -p /tmp/router
cp "$base/bin/x86/Sushidrop/MeasureRouting_Alt.out" /tmp/router/router
cp -R "$base/robots/sushidrop/config" /tmp/router/config
chmod u+x /tmp/router/router
sed -i -E 's/^(Broker-address:|Ground-Broker-address:)[[:space:]]+.*/\1 127.0.0.1/' /tmp/router/config/topics.cfg

pids=()
cleanup() {
  for pid in "${pids[@]}"; do
    kill "$pid" 2>/dev/null || true
  done
  wait 2>/dev/null || true
}
trap cleanup EXIT

stdbuf -oL mosquitto -p 1883 -v > /tmp/broker.log 2>&1 &
pids+=("$!")
for attempt in {1..50}; do
  if mosquitto_pub -h 127.0.0.1 -t probe/ready -m ready >/dev/null 2>&1; then
    break
  fi
  if [ "$attempt" -eq 50 ]; then
    cat /tmp/broker.log >&2
    echo "Broker did not start." >&2
    exit 1
  fi
  sleep 0.1
done

stdbuf -oL mosquitto_sub -h 127.0.0.1 -t NGC/pose/a/raw -v > /tmp/output.log 2>&1 &
subscriber=$!
pids+=("$subscriber")
/tmp/router/router /tmp/router/config/ > /tmp/router.log 2>&1 &
router=$!
pids+=("$router")

for attempt in {1..50}; do
  if grep -Fq 'pa200/range' /tmp/broker.log &&
     grep -Fq 'NGC/pose/theta/actual' /tmp/broker.log &&
     grep -Fq 'NGC/pose/a/raw' /tmp/broker.log; then
    break
  fi
  if ! kill -0 "$router" 2>/dev/null || ! kill -0 "$subscriber" 2>/dev/null ||
     [ "$attempt" -eq 50 ]; then
    cat /tmp/router.log /tmp/broker.log >&2
    echo "Router or subscriber did not become ready." >&2
    exit 1
  fi
  sleep 0.1
done

probe() {
  local label="$1" roll="$2" pitch="$3" stamp="$4" valid="$5"
  local payload="10 $stamp $valid"
  if [ "$#" -eq 6 ]; then
    payload="$payload $6"
  fi
  mosquitto_pub -h 127.0.0.1 -q 1 -t NGC/pose/phi/actual -m "$roll 0 1"
  mosquitto_pub -h 127.0.0.1 -q 1 -t NGC/pose/theta/actual -m "$pitch 0 1"
  sleep 0.3
  mosquitto_pub -h 127.0.0.1 -q 1 -t pa200/range -m "$payload"
  for attempt in {1..50}; do
    if awk -v stamp="$stamp" -v valid="$valid" '$1 == "NGC/pose/a/raw" && $3 == stamp && $4 == valid {found=1} END {exit !found}' /tmp/output.log; then
      printf '%s: ' "$label"
      awk -v stamp="$stamp" -v valid="$valid" '$1 == "NGC/pose/a/raw" && $3 == stamp && $4 == valid {print; exit}' /tmp/output.log
      return
    fi
    if ! kill -0 "$router" 2>/dev/null || ! kill -0 "$subscriber" 2>/dev/null; then
      break
    fi
    sleep 0.1
  done
  cat /tmp/router.log /tmp/broker.log /tmp/output.log >&2
  echo "No matching router output for $label." >&2
  return 1
}

probe "level      roll=0   pitch=0  " 0 0 101 1
probe "pitch only roll=0   pitch=0.5" 0 0.5 102 1
probe "roll only  roll=0.5 pitch=0  " 0.5 0 103 1
probe "invalid    roll=0   pitch=0  " 0 0 104 0
probe "with std   roll=0   pitch=0  " 0 0 105 1 0.25

mosquitto_pub -h 127.0.0.1 -q 1 -t pa200/range -m '10 106.5 0'
for attempt in {1..50}; do
  if awk '$1 == "NGC/pose/a/raw" && $3 == 106 && $4 == 1 {found=1} END {exit !found}' /tmp/output.log; then
    printf 'fractional timestamp (input: 10 106.5 0): '
    awk '$1 == "NGC/pose/a/raw" && $3 == 106 && $4 == 1 {print; exit}' /tmp/output.log
    exit 0
  fi
  if ! kill -0 "$router" 2>/dev/null || ! kill -0 "$subscriber" 2>/dev/null; then
    break
  fi
  sleep 0.1
done
cat /tmp/router.log /tmp/broker.log /tmp/output.log >&2
echo "Fractional-timestamp probe did not produce the expected output." >&2
exit 1
