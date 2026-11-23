#!/usr/bin/env bash
set -eu

drivers=(mqtt_us_imu mqtt_ana_dig_io mqtt_thrusters mqtt_pax00 mqtt_mini_ct mqtt_mini_svs mqtt_ib_ins)
controllers=(Clock ThrustMapping MeasureRouting_Ang MeasureRouting_HorPos MeasureRouting_HorVel
  MeasureRouting_VerPos MeasureRouting_Alt NGC Filter_Alt Control_AngPos Control_AngVel Control_VerPos)
pids=()
names=()
mkdir -p /tmp/drivers /tmp/controllers /tmp/logs
export LD_LIBRARY_PATH=/firmware/drivers/c++-mscl

cleanup() {
  for pid in "${pids[@]}"; do
    kill "$pid" 2>/dev/null || true
  done
  wait 2>/dev/null || true
}
trap cleanup EXIT

for name in "${drivers[@]}"; do
  cp "/firmware/wsl-drone-home/rob/bin/$name" "/firmware/wsl-drone-home/rob/bin/$name.par" /tmp/drivers/
  chmod u+x "/tmp/drivers/$name"
  config="/tmp/drivers/$name.par"
  if ! grep -A 1 '^# simulation flag:' "$config" | grep -qx '1'; then
    echo "$name is not configured for simulation; refusing to run." >&2
    exit 1
  fi
  sed -i '/^# process priority$/{n;s/^[0-9][0-9]*$/1/;}' "$config"
  if ! grep -A 1 '^# process priority$' "$config" | grep -qx '1'; then
    echo "Could not set temporary priority for $name." >&2
    exit 1
  fi
done

for name in "${controllers[@]}"; do
  base="/firmware/wsl-drone-home/rob/Roboworld/sushidrop/$name"
  mkdir -p "/tmp/controllers/$name"
  cp "$base/bin/x86/Sushidrop/$name.out" "/tmp/controllers/$name/"
  chmod u+x "/tmp/controllers/$name/$name.out"
  cp -R "$base/robots/sushidrop/config" "/tmp/controllers/$name/config"
  config="/tmp/controllers/$name/config/topics.cfg"
  sed -i -E 's/^(Broker-address:|Ground-Broker-address:)[[:space:]]+.*/\1 127.0.0.1/' "$config"
  if ! grep -Eq '^Broker-address:[[:space:]]+127\.0\.0\.1$' "$config"; then
    echo "Could not configure local broker for $name." >&2
    exit 1
  fi
done

printf 'user root\nlistener 1883 127.0.0.1\nallow_anonymous true\n' > /tmp/mosquitto.conf
mosquitto -c /tmp/mosquitto.conf > /tmp/logs/broker.log 2>&1 &
pids+=("$!")
names+=(broker)
ready=0
for attempt in 1 2 3 4 5; do
  if mosquitto_pub -h 127.0.0.1 -t test/ready -m ready 2>/tmp/logs/broker-check.log; then
    ready=1
    break
  fi
  sleep 1
done
if [ "$ready" -ne 1 ]; then
  cat /tmp/logs/broker.log /tmp/logs/broker-check.log >&2
  echo "MQTT broker did not start." >&2
  exit 1
fi

stdbuf -oL mosquitto_sub -h 127.0.0.1 -t '#' -v > /tmp/topics.log 2>&1 &
pids+=("$!")
names+=(subscriber)
sleep 1

for name in "${controllers[@]}"; do
  (cd "/tmp/controllers/$name" && exec "./$name.out" "/tmp/controllers/$name/config/") > "/tmp/logs/$name.log" 2>&1 &
  pids+=("$!")
  names+=("$name")
done
for name in "${drivers[@]}"; do
  (cd /tmp/drivers && exec "./$name" "$name.par") > "/tmp/logs/$name.log" 2>&1 &
  pids+=("$!")
  names+=("$name")
done

sleep 8
failed=0
echo '=== Process status ==='
for i in "${!pids[@]}"; do
  if kill -0 "${pids[$i]}" 2>/dev/null; then
    echo "${names[$i]}: running"
  else
    echo "${names[$i]}: exited"
    if [ -f "/tmp/logs/${names[$i]}.log" ]; then
      cat "/tmp/logs/${names[$i]}.log"
    fi
    failed=1
  fi
done

echo '=== MQTT topics observed (count and first payload) ==='
awk '{topic=$1; $1=""; if (!(topic in count)) sample[topic]=substr($0,2); count[topic]++}
  END {for (topic in count) printf "%5d %s %s\n", count[topic], topic, sample[topic]}' /tmp/topics.log | sort -k2
expected_topics=(clock/timestamp us_imu/latitude ana_dig_io/AI00 pa200/range
  miniCT/temperature miniSVS/pressure ib_ins/heading NGC/force/fu/actual
  controls/angular/position/execution/status controls/angular/velocity/execution/status
  controls/vertical/position/execution/status filters/altitude/execution/status)
for id in 1 2 3 4 5 6; do
  expected_topics+=("thrusters/EnableStatus$id" "thrusters/VelocityReference$id")
done
for topic in "${expected_topics[@]}"; do
  if ! awk -v topic="$topic" '$1 == topic {found=1; exit} END {exit !found}' /tmp/topics.log; then
    echo "Expected MQTT topic not observed: $topic" >&2
    failed=1
  fi
done
exit "$failed"
