#!/usr/bin/env bash
set -eu

bin=/firmware/wsl-drone-home/rob/bin
base=/firmware/wsl-drone-home/rob/Roboworld/sushidrop/MeasureRouting_Alt
mkdir -p /tmp/driver /tmp/router
cp "$bin/mqtt_pax00" "$bin/mqtt_pax00.par" /tmp/driver/
chmod u+x /tmp/driver/mqtt_pax00
config=/tmp/driver/mqtt_pax00.par
if ! grep -A 1 '^# simulation flag:' "$config" | grep -qx '1'; then
  echo "PA200 driver is not configured for simulation; refusing to run." >&2
  exit 1
fi
sed -i '/^# process priority$/{n;s/^[0-9][0-9]*$/1/;}' "$config"
if ! grep -A 1 '^# process priority$' "$config" | grep -qx '1' ||
   ! grep -A 1 '^# MQTT broker IP address$' "$config" | grep -qx '127.0.0.1'; then
  echo "PA200 priority or local broker configuration is invalid." >&2
  exit 1
fi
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

printf 'user root\nlistener 1883 127.0.0.1\nallow_anonymous true\n' > /tmp/mosquitto.conf
stdbuf -oL mosquitto -c /tmp/mosquitto.conf -v > /tmp/broker.log 2>&1 &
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

stdbuf -oL mosquitto_sub -h 127.0.0.1 -t pa200/range -t NGC/pose/a/raw -v > /tmp/output.log 2>&1 &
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
mosquitto_pub -h 127.0.0.1 -q 1 -t NGC/pose/phi/actual -m '0 0 1'
mosquitto_pub -h 127.0.0.1 -q 1 -t NGC/pose/theta/actual -m '0 0 1'
sleep 0.3
(cd /tmp/driver && exec ./mqtt_pax00 mqtt_pax00.par) > /tmp/driver.log 2>&1 &
driver=$!
pids+=("$driver")

for stamp in 1176184 1176284; do
  mosquitto_pub -h 127.0.0.1 -q 1 -t clock/timestamp -m "$stamp 0 1"
  matched=0
  for attempt in {1..70}; do
    if awk -v stamp="$stamp" '
      $1 == "pa200/range" && NF == 4 && $3 == stamp && $4 == 1 &&
      $2 ~ /^-?[0-9]+[.][0-9][0-9][0-9]$/ {
        key=sprintf("%.3f", $2); input[key]=$0
      }
      $1 == "NGC/pose/a/raw" && NF == 5 && $3 == stamp && $4 == 1 {
        key=sprintf("%.3f", $2)
        if (key in input) {
          delta=$2-key; if (delta < 0) delta=-delta
          if (delta < 0.000001) {
            print "Driver output: " input[key]
            print "Router output: " $0
            found=1; exit
          }
        }
      }
      END {exit !found}
    ' /tmp/output.log; then
      matched=1
      break
    fi
    if ! kill -0 "$driver" 2>/dev/null || ! kill -0 "$router" 2>/dev/null ||
       ! kill -0 "$subscriber" 2>/dev/null; then
      break
    fi
    sleep 0.1
  done
  if [ "$matched" -ne 1 ]; then
    cat /tmp/driver.log /tmp/router.log /tmp/broker.log /tmp/output.log >&2
    echo "Driver and router did not produce matching data with timestamp $stamp." >&2
    exit 1
  fi
done
