#!/usr/bin/env bash
set -eu

base=/firmware/wsl-drone-home/rob/Roboworld/sushidrop/Clock
mkdir -p /tmp/clock
cp "$base/bin/x86/Sushidrop/Clock.out" /tmp/clock/clock
cp -R "$base/robots/sushidrop/config" /tmp/clock/config
chmod u+x /tmp/clock/clock
sed -i -E 's/^(Broker-address:|Ground-Broker-address:)[[:space:]]+.*/\1 127.0.0.1/' /tmp/clock/config/topics.cfg
printf 'user root\nlistener 1883 127.0.0.1\nlistener 0 /bridge/mqtt.sock\nallow_anonymous true\n' > /tmp/mosquitto.conf
pids=()
cleanup() {
  for pid in "${pids[@]}"; do kill "$pid" 2>/dev/null || true; done
  wait 2>/dev/null || true
}
trap cleanup EXIT

mosquitto -c /tmp/mosquitto.conf > /bridge/broker.log 2>&1 &
pids+=("$!")
for attempt in {1..100}; do
  if [ -S /bridge/mqtt.sock ] && mosquitto_pub -h 127.0.0.1 -t test/ready -m ready 2>/dev/null; then break; fi
  if ! kill -0 "${pids[0]}" 2>/dev/null || [ "$attempt" -eq 100 ]; then
    cat /bridge/broker.log >&2
    echo "Private broker failed to start." >&2
    exit 1
  fi
  sleep 0.1
done
chmod 777 /bridge/mqtt.sock
stdbuf -oL mosquitto_sub -h 127.0.0.1 -t 'clock/timestamp' -t 'test/clocked/ib_ins/#' -v > /bridge/output.log 2>&1 &
subscriber=$!
pids+=("$subscriber")
sleep 0.2
(cd /tmp/clock && exec ./clock /tmp/clock/config/) > /bridge/clock.log 2>&1 &
clock=$!
pids+=("$clock")
touch /bridge/ready
while kill -0 "$clock" 2>/dev/null && kill -0 "$subscriber" 2>/dev/null && kill -0 "${pids[0]}" 2>/dev/null; do
  sleep 0.2
done
cat /bridge/clock.log /bridge/broker.log >&2
echo "Clock, broker, or subscriber exited unexpectedly." >&2
exit 1
