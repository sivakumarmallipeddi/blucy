#!/usr/bin/env bash
# Runs inside the firmware container for run_closed_loop.sh.
# Firmware controllers and the simulated thruster driver, with a private
# broker that the host bridges reach through /bridge/mqtt.sock. The simulated
# sensor drivers are NOT started: Gazebo bridges replace them.
#
# Usage: closed_loop.sh <duration-seconds> <mode: run|open-loop|heading-hold> [hmi 0|1] [programs core|all]
set -eu
# Logs are written as root without CAP_CHOWN; keep them deletable by the host user.
umask 000
duration="${1:?duration}"
mode="${2:?mode}"
hmi="${3:-0}"
programs="${4:-core}"
case "$mode" in run|open-loop|heading-hold) ;; *) echo "Invalid mode: $mode" >&2; exit 2 ;; esac
case "$programs" in all|core) ;; *) echo "Invalid program set: $programs" >&2; exit 2 ;; esac

drivers=(mqtt_ana_dig_io mqtt_thrusters)
# "all": every Roboworld program except the Logger, so each ground-station panel
# has a program behind it. Controllers stay idle until a start command (2) arrives.
controllers=(Clock ThrustMapping NGC
  MeasureRouting_Ang MeasureRouting_Alt MeasureRouting_HorPos MeasureRouting_HorVel
  MeasureRouting_VerPos MeasureRouting_VerVel
  Filter_Ang Filter_Alt Filter_HorPos Filter_HorVel Filter_VerPos Filter_VerVel
  Control_AngPos Control_AngVel Control_Alt Control_HorPos Control_HorVel
  Control_VerPos Control_VerVel)
control_loops=(angular/position angular/velocity vertical/position vertical/velocity
  vertical/altitude horizontal/position horizontal/velocity)
if [ "$programs" = core ]; then
  # Default ("core"): enough for the heading and depth checks, and lighter on
  # Gazebo's speed than "all".
  controllers=(Clock ThrustMapping MeasureRouting_Ang MeasureRouting_HorPos MeasureRouting_HorVel
    MeasureRouting_VerPos MeasureRouting_Alt NGC Filter_Alt Control_AngPos Control_AngVel Control_VerPos)
fi
pids=()
names=()
mkdir -p /tmp/drivers /tmp/controllers
logs=/bridge/logs
mkdir -p "$logs"
export LD_LIBRARY_PATH=/firmware/drivers/c++-mscl

publish() { mosquitto_pub -h 127.0.0.1 -q 1 -t "$1" -m "$2"; }
zero_forces() {
  for axis in fu fv fw tr; do publish "NGC/force/$axis/manual" "0 0 1 0" 2>/dev/null || true; done
}
controllers_off() {
  for loop in "${control_loops[@]}"; do
    publish "controls/$loop/execution/command" "0 0 1" 2>/dev/null || true
  done
}
# Thruster power lines, as the ground station switches them (topics.cfg
# thruster-*-power-command): DO00 HR, DO01 HL, DO02 VF, DO03 VR, DO04 BOW,
# DO05 STERN. The thruster bridge runs a thruster only while the matching
# status DI00..DI05 reports 1, so switch them on and wait for the status.
power_thrusters_on() {
  local now line i attempt missing
  now="$(awk '$1 == "clock/timestamp" { v = $2 } END { print v + 0 }' "$logs/topics.log")"
  line=$(wc -l < "$logs/topics.log")
  for i in 0 1 2 3 4 5; do publish "ana_dig_io/DO0$i" "1 $now 1"; done
  for attempt in {1..100}; do
    missing=0
    for i in 0 1 2 3 4 5; do
      tail -n +"$((line + 1))" "$logs/topics.log" | grep -q "^ana_dig_io/DI0$i 1 .* 1$" || missing=1
    done
    [ "$missing" = 0 ] && { echo "Thrusters powered on (DI00-DI05 = 1)."; return 0; }
    check_processes || return 1
    sleep 0.1
  done
  echo "Thruster power status did not turn on within 10 s." >&2
  return 1
}
cleanup() {
  controllers_off
  zero_forces
  sleep 0.5
  for pid in "${pids[@]}"; do kill "$pid" 2>/dev/null || true; done
  wait 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 143' TERM INT  # so the EXIT trap (zero forces) also runs on docker stop

for name in "${drivers[@]}"; do
  cp "/firmware/wsl-drone-home/rob/bin/$name" "/firmware/wsl-drone-home/rob/bin/$name.par" /tmp/drivers/
  chmod u+x "/tmp/drivers/$name"
  config="/tmp/drivers/$name.par"
  if ! grep -A 1 '^# simulation flag:' "$config" | grep -qx '1'; then
    echo "$name is not configured for simulation; refusing to run." >&2
    exit 1
  fi
  sed -i '/^# process priority$/{n;s/^[0-9][0-9]*$/1/;}' "$config"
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

# With the HMI option the container port 1883 is published to the host's
# 127.0.0.1:1883 only (see run_closed_loop.sh), so listen on all container interfaces.
broker_address=127.0.0.1
if [ "$hmi" = 1 ]; then broker_address=0.0.0.0; fi
printf 'user root\nlistener 1883 %s\nlistener 0 /bridge/mqtt.sock\nallow_anonymous true\n' "$broker_address" > /tmp/mosquitto.conf
mosquitto -c /tmp/mosquitto.conf > "$logs/broker.log" 2>&1 &
pids+=("$!"); names+=(broker)
for attempt in {1..50}; do
  if [ -S /bridge/mqtt.sock ] && publish test/ready ready 2>/dev/null; then break; fi
  if [ "$attempt" -eq 50 ]; then cat "$logs/broker.log" >&2; echo "MQTT broker did not start." >&2; exit 1; fi
  sleep 0.1
done
chmod 777 /bridge/mqtt.sock
stdbuf -oL mosquitto_sub -h 127.0.0.1 -t '#' -v > "$logs/topics.log" 2>&1 &
pids+=("$!"); names+=(subscriber)
sleep 0.5
zero_forces

for name in "${controllers[@]}"; do
  (cd "/tmp/controllers/$name" && exec "./$name.out" "/tmp/controllers/$name/config/") > "$logs/$name.log" 2>&1 &
  pids+=("$!"); names+=("$name")
done
for name in "${drivers[@]}"; do
  (cd /tmp/drivers && exec "./$name" "$name.par") > "$logs/$name.log" 2>&1 &
  pids+=("$!"); names+=("$name")
done

check_processes() {
  local i
  for i in "${!pids[@]}"; do
    if ! kill -0 "${pids[$i]}" 2>/dev/null; then
      echo "Firmware process exited: ${names[$i]}" >&2
      tail -n 20 "$logs/${names[$i]}.log" >&2 2>/dev/null || true
      return 1
    fi
  done
}

# Ready for the host bridges once the firmware clock runs.
for attempt in {1..100}; do
  if grep -q '^clock/timestamp ' "$logs/topics.log"; then break; fi
  check_processes || exit 1
  if [ "$attempt" -eq 100 ]; then echo "Firmware clock did not start." >&2; exit 1; fi
  sleep 0.1
done
touch /bridge/ready
echo "Firmware stack running: ${names[*]}"

# Wait until the routers publish heading and depth from the Gazebo bridges.
for attempt in {1..600}; do
  if grep -q '^NGC/pose/psi/actual .* 1 ' "$logs/topics.log" &&
     grep -q '^NGC/pose/z/actual .* 1 ' "$logs/topics.log"; then break; fi
  check_processes || exit 1
  if [ "$attempt" -eq 600 ]; then
    echo "No heading or depth from the routers after 60 s; are the bridges publishing?" >&2
    exit 1
  fi
  sleep 0.1
done
echo "Sensor feedback reaches the firmware (heading and depth)."
power_thrusters_on || exit 1
touch /bridge/feedback

# Latest valid value of a topic in the log.
latest() { awk -v t="$1" '$1 == t && $4 == 1 { v = $2 } END { if (v == "") exit 1; print v }' "$logs/topics.log"; }
hold() {  # hold <axis> <value> <seconds>: keep publishing a manual force
  local end=$((SECONDS + $3))
  while [ "$SECONDS" -lt "$end" ]; do
    publish "NGC/force/$1/manual" "$2 0 1 0"
    check_processes || exit 1
    sleep 0.2
  done
}
# step <axis> <value> <topic> <expected sign> <label>: baseline 5 s, force 5 s, 0.
step() {
  local axis="$1" value="$2" topic="$3" expect="$4" label="$5" a b c
  a="$(latest "$topic")"; hold "$axis" 0 5
  b="$(latest "$topic")"; hold "$axis" "$value" 5
  c="$(latest "$topic")"; hold "$axis" 0 1
  awk -v a="$a" -v b="$b" -v c="$c" -v e="$expect" -v l="$label" -v topic="$topic" 'BEGIN {
    pi = atan2(0, -1)
    d0 = b - a; d1 = c - b
    if (topic ~ /psi/) {  # wrap heading differences to [-pi, pi]
      while (d0 > pi) d0 -= 2*pi; while (d0 < -pi) d0 += 2*pi
      while (d1 > pi) d1 -= 2*pi; while (d1 < -pi) d1 += 2*pi
    }
    change = d1 - d0
    ok = (e > 0 ? change > 0 : change < 0) && (change > 0 ? change : -change) > 0.01
    printf "%s: %s before %.4f, after baseline %.4f, after force %.4f; drift-corrected change %+.4f -> %s\n",
      l, topic, a, b, c, change, ok ? "PASS" : "FAIL"
    exit !ok
  }'
}

if [ "$mode" = open-loop ]; then
  echo "Open-loop check: manual forces only; no controller is enabled."
  failed=0
  step tr 40 NGC/pose/psi/actual 1 "Yaw (tr=+40, clockwise expected)" || failed=1
  step fw 50 NGC/pose/z/actual 1 "Heave (fw=+50, down expected)" || failed=1
  zero_forces
  if [ "$failed" = 0 ]; then echo "Open-loop check passed."; else echo "Open-loop check FAILED." >&2; fi
  exit "$failed"
fi

if [ "$mode" = heading-hold ]; then
  # First closed loop: the unchanged angular position controller, force mode
  # (angular velocity controller off), with the firmware's configured gains.
  psi0="$(latest NGC/pose/psi/actual)"
  target="$(awk -v p="$psi0" 'BEGIN { pi = atan2(0, -1); t = p + 0.5; while (t > pi) t -= 2*pi; printf "%.6f", t }')"
  echo "Heading-hold check: heading $psi0 rad, target $target rad (0.5 rad clockwise)."
  echo "Controller gains: $(tr '\n' ' ' < /tmp/controllers/Control_AngPos/config/AngPosControl.cfg)"
  hold tr 0 2
  start_line=$(wc -l < "$logs/topics.log")
  publish NGC/pose/psi/manual "$target 0 1 0"
  sleep 0.3
  publish controls/angular/position/execution/command "2 0 1"
  aborted=0
  for _ in $(seq 1 150); do  # 30 s, checking every 0.2 s
    check_processes || exit 1
    if ! awk -v t="$target" -v from="$start_line" 'NR > from {
        if ($1 == "NGC/pose/psi/actual" && $4 == 1) { e = t - $2; pi = atan2(0, -1)
          while (e > pi) e -= 2*pi; while (e < -pi) e += 2*pi; last_e = e }
        if ($1 == "NGC/velocity/body/r/actual" && $4 == 1) last_r = $2 }
      END { if ((last_e > 1.5 || last_e < -1.5) || (last_r > 1 || last_r < -1)) exit 1 }' "$logs/topics.log"; then
      echo "SAFETY ABORT: heading error over 1.5 rad or yaw rate over 1 rad/s." >&2
      aborted=1; break
    fi
    sleep 0.2
  done
  controllers_off
  zero_forces
  sleep 0.5
  awk -v t="$target" -v from="$start_line" -v aborted="$aborted" '
    function wrap(x) { while (x > pi) x -= 2*pi; while (x < -pi) x += 2*pi; return x }
    BEGIN { pi = atan2(0, -1); t0 = "" }
    NR <= from { next }
    $1 == "controls/angular/position/execution/status" && $2 == 3 && running == 0 { running = 1 }
    $1 == "NGC/force/tr/actual" && running { if ($2 > maxtr) maxtr = $2; if ($2 < mintr) mintr = $2 }
    $1 == "NGC/pose/psi/actual" && $4 == 1 && running {
      if (t0 == "") { t0 = $3; e0 = wrap(t - $2) }
      n++; time[n] = ($3 - t0) / 1000.0; err[n] = wrap(t - $2)
    }
    END {
      if (n < 20) { print "Heading-hold check FAILED: too few heading samples while the controller ran."; exit 1 }
      settle = -1
      for (i = 1; i <= n; i++) {
        ok = 1
        for (j = i; j <= n; j++) if (err[j] > 0.05 || err[j] < -0.05) { ok = 0; break }
        if (ok) { settle = time[i]; break }
      }
      overshoot = 0
      for (i = 1; i <= n; i++) if (-err[i] * (e0 > 0 ? 1 : -1) > overshoot) overshoot = -err[i] * (e0 > 0 ? 1 : -1)
      tail_start = time[n] - 10; m = 0; s = 0; s2 = 0
      for (i = 1; i <= n; i++) if (time[i] >= tail_start) { m++; s += err[i]; s2 += err[i] * err[i] }
      mean = s / m; sd = sqrt(s2 / m - mean * mean > 0 ? s2 / m - mean * mean : 0)
      printf "Controller ran %.1f s: initial error %+.3f rad, overshoot %.3f rad, ", time[n], e0, overshoot
      if (settle >= 0) printf "settled within 0.05 rad after %.1f s", settle; else printf "did NOT settle within 0.05 rad"
      printf "; last 10 s: mean error %+.4f rad, spread %.4f rad; yaw force range %.0f to %.0f\n", mean, sd, mintr, maxtr
      ok = !aborted && settle >= 0 && (mean > -0.05 && mean < 0.05)
      print (ok ? "Heading-hold check passed." : "Heading-hold check FAILED.")
      exit !ok
    }' "$logs/topics.log"
  exit $?
fi

if [ "$duration" = 0 ]; then
  echo "Running until stopped. Press Ctrl+C on the host to stop."
else
  echo "Running for $duration s. Press Ctrl+C on the host to stop."
fi
end=$((SECONDS + duration))
while [ "$duration" = 0 ] || [ "$SECONDS" -lt "$end" ]; do
  check_processes || exit 1
  sleep 1
done
echo "Duration reached."
