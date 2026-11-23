#!/usr/bin/env bash
set -eu

mkdir -p /tmp/firmware-bin
cp /firmware/bin/mqtt_clock /firmware/bin/mqtt_clock.par \
   /firmware/bin/mqtt_thrusters /firmware/bin/mqtt_thrusters.par /tmp/firmware-bin/
chmod u+x /tmp/firmware-bin/mqtt_clock /tmp/firmware-bin/mqtt_thrusters
cd /tmp/firmware-bin

if [ "${BLUCY_REALTIME_TEST:-0}" = 1 ]; then
  for config in mqtt_clock.par mqtt_thrusters.par; do
    sed -i '/^# process priority$/{n;s/^[0-9][0-9]*$/1/;}' "$config"
    if ! grep -A 1 '^# process priority$' "$config" | grep -qx '1'; then
      echo "Unable to set temporary priority in $config." >&2
      exit 1
    fi
  done
  printf 'user root\nlistener 1883 127.0.0.1\nallow_anonymous true\n' > /tmp/mosquitto.conf
  mosquitto -c /tmp/mosquitto.conf -v > /tmp/broker.log 2>&1 &
else
  mosquitto -p 1883 -v > /tmp/broker.log 2>&1 &
fi
broker=$!
cleanup() {
  for pid in ${subscriber:-} ${clock:-} ${thrusters:-} "$broker"; do
    kill "$pid" 2>/dev/null || true
  done
  wait 2>/dev/null || true
}
trap cleanup EXIT

ready=0
for attempt in 1 2 3 4 5; do
  if mosquitto_pub -h 127.0.0.1 -p 1883 -t baseline/ready -m ready 2>/tmp/broker-check.log; then
    ready=1
    break
  fi
  sleep 1
done
if [ "$ready" -ne 1 ]; then
  cat /tmp/broker.log >&2
  cat /tmp/broker-check.log >&2
  echo "MQTT broker did not start." >&2
  exit 1
fi

stdbuf -oL mosquitto_sub -h 127.0.0.1 -p 1883 -t '#' -v > /tmp/topics.log 2>&1 &
subscriber=$!
sleep 1
./mqtt_clock mqtt_clock.par > /tmp/clock.log 2>&1 &
clock=$!
./mqtt_thrusters mqtt_thrusters.par > /tmp/thrusters.log 2>&1 &
thrusters=$!
sleep 5

echo '=== Firmware process logs ==='
cat /tmp/clock.log /tmp/thrusters.log
echo '=== MQTT messages observed ==='
cat /tmp/topics.log
for pid in "$subscriber" "$clock" "$thrusters"; do
  if ! kill -0 "$pid" 2>/dev/null; then
    echo "A baseline process exited unexpectedly; see its log above." >&2
    exit 1
  fi
done
if ! grep -q '^clock/timestamp ' /tmp/topics.log; then
  echo "No clock messages were observed." >&2
  exit 1
fi
for id in 1 2 3 4 5 6; do
  if ! grep -q "^thrusters/EnableStatus${id} " /tmp/topics.log; then
    echo "No thruster $id status messages were observed." >&2
    exit 1
  fi
done
