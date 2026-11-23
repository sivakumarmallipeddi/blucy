#!/usr/bin/env bash
set -eu

expected_valid="${1:?Expected validity flag is required}"
base=/firmware/wsl-drone-home/rob/Roboworld/sushidrop/MeasureRouting_Alt
mkdir -p /tmp/router
cp "$base/bin/x86/Sushidrop/MeasureRouting_Alt.out" /tmp/router/router
cp -R "$base/robots/sushidrop/config" /tmp/router/config
chmod u+x /tmp/router/router
sed -i -E 's/^(Broker-address:|Ground-Broker-address:)[[:space:]]+.*/\1 127.0.0.1/' /tmp/router/config/topics.cfg

printf 'listener 1883 127.0.0.1\nlistener 0 /bridge/mqtt.sock\nallow_anonymous true\n' > /tmp/mosquitto.conf
pids=()
cleanup() {
  for pid in "${pids[@]}"; do
    kill "$pid" 2>/dev/null || true
  done
  wait 2>/dev/null || true
}
trap cleanup EXIT

stdbuf -oL mosquitto -c /tmp/mosquitto.conf -v > /tmp/broker.log 2>&1 &
pids+=("$!")
for attempt in {1..100}; do
  if mosquitto_pub -h 127.0.0.1 -t probe/ready -m ready >/dev/null 2>&1; then
    break
  fi
  if [ "$attempt" -eq 100 ]; then
    cat /tmp/broker.log >&2
    echo "Broker did not start." >&2
    exit 1
  fi
  sleep 0.1
done

stdbuf -oL mosquitto_sub -h 127.0.0.1 -t 'pa200/range' -t 'NGC/pose/a/raw' -v > /tmp/output.log 2>&1 &
subscriber=$!
pids+=("$subscriber")
/tmp/router/router /tmp/router/config/ > /tmp/router.log 2>&1 &
router=$!
pids+=("$router")
for attempt in {1..100}; do
  if grep -Fq 'pa200/range' /tmp/broker.log &&
     grep -Fq 'NGC/pose/theta/actual' /tmp/broker.log &&
     grep -Fq 'NGC/pose/a/raw' /tmp/broker.log; then
    break
  fi
  if ! kill -0 "$router" 2>/dev/null || ! kill -0 "$subscriber" 2>/dev/null ||
     [ "$attempt" -eq 100 ]; then
    cat /tmp/router.log /tmp/broker.log >&2
    echo "Router or subscriber did not become ready." >&2
    exit 1
  fi
  sleep 0.1
done

mosquitto_pub -h 127.0.0.1 -q 1 -t NGC/pose/phi/actual -m '0 0 1'
mosquitto_pub -h 127.0.0.1 -q 1 -t NGC/pose/theta/actual -m '0 0 1'
sleep 0.3
touch /bridge/ready

for attempt in {1..300}; do
  if awk -v expected="$expected_valid" '
    $1 == "pa200/range" && $4 == expected {value[$3]=$2; input[$3]=$0}
    $1 == "NGC/pose/a/raw" && $4 == expected && ($3 in value) {
      delta=$2-value[$3]; if (delta < 0) delta=-delta
      if (delta < 0.000001) {
        print "Gazebo bridge: " input[$3]
        print "Router output: " $0
        found=1; exit
      }
    }
    END {exit !found}
  ' /tmp/output.log; then
    exit 0
  fi
  if ! kill -0 "$router" 2>/dev/null || ! kill -0 "$subscriber" 2>/dev/null; then
    break
  fi
  sleep 0.1
done
cat /tmp/output.log /tmp/router.log /tmp/broker.log >&2
echo "No matching altitude with validity $expected_valid reached the router." >&2
exit 1
