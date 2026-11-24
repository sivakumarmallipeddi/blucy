#!/usr/bin/env bash
set -eu
combined="${1:?Expected combined-mode flag}"
firmware_clock="${2:-0}"
if [ "$firmware_clock" != 0 ] && [ "$firmware_clock" != 1 ]; then
  echo "Invalid firmware-clock flag: $firmware_clock" >&2
  exit 2
fi
if [ "$combined" != 0 ] && [ "$combined" != 1 ] && [ "$combined" != 2 ] && [ "$combined" != 3 ] && [ "$combined" != 4 ] && [ "$combined" != 5 ]; then
  echo "Invalid combined-mode flag: $combined" >&2
  exit 2
fi

# In firmware clock mode, every sensor input must carry a timestamp that
# Clock.out actually published, and the clock must still be running.
check_firmware_clock() {
  if [ "$firmware_clock" != 1 ]; then return 0; fi
  if ! kill -0 "$clock" 2>/dev/null; then
    cat /tmp/clock.log >&2; echo "Firmware clock exited during the test." >&2; return 1
  fi
  awk '
    $1 == "clock/timestamp" { clocks[$2] = 1; next }
    $1 ~ /^(ib_ins\/(roll|pitch|heading)|pa200\/range|miniSVS\/(pressure|soundSpeed)|miniCT\/(temperature|conductivity)|us_imu\/scaledGyro[XYZ]|sensors\/DVL\/(surge|sway))$/ {
      inputs++; topics[$1] = 1
      if (!($3 in clocks)) { bad++; if (bad <= 3) print "Not a firmware clock value: " $0 }
    }
    END {
      n = 0; for (t in topics) n++
      printf "Firmware clock: %d sensor inputs on %d topics, %d not matching a published clock value.\n", inputs, n, bad
      exit (inputs == 0 || bad > 0)
    }
  ' /tmp/output.log || { echo "Firmware clock timestamp check failed." >&2; return 1; }
  echo "Firmware clock mode passed: sensor inputs carry firmware clock timestamps."
}
finish() { check_firmware_clock; exit $?; }

base=/firmware/wsl-drone-home/rob/Roboworld/sushidrop/MeasureRouting_Ang
mkdir -p /tmp/router
cp "$base/bin/x86/Sushidrop/MeasureRouting_Ang.out" /tmp/router/router
cp -R "$base/robots/sushidrop/config" /tmp/router/config
chmod u+x /tmp/router/router
sed -i -E 's/^(Broker-address:|Ground-Broker-address:)[[:space:]]+.*/\1 127.0.0.1/' /tmp/router/config/topics.cfg
if [ "$combined" -ge 1 ]; then
  base=/firmware/wsl-drone-home/rob/Roboworld/sushidrop/MeasureRouting_Alt
  mkdir -p /tmp/altitude
  cp "$base/bin/x86/Sushidrop/MeasureRouting_Alt.out" /tmp/altitude/router
  cp -R "$base/robots/sushidrop/config" /tmp/altitude/config
  chmod u+x /tmp/altitude/router
  sed -i -E 's/^(Broker-address:|Ground-Broker-address:)[[:space:]]+.*/\1 127.0.0.1/' /tmp/altitude/config/topics.cfg
fi
if [ "$combined" -ge 2 ]; then
  base=/firmware/wsl-drone-home/rob/Roboworld/sushidrop/MeasureRouting_VerPos
  mkdir -p /tmp/vertical
  cp "$base/bin/x86/Sushidrop/MeasureRouting_VerPos.out" /tmp/vertical/router
  cp -R "$base/robots/sushidrop/config" /tmp/vertical/config
  chmod u+x /tmp/vertical/router
  sed -i -E 's/^(Broker-address:|Ground-Broker-address:)[[:space:]]+.*/\1 127.0.0.1/' /tmp/vertical/config/topics.cfg
fi
if [ "$combined" -ge 3 ]; then
  base=/firmware/wsl-drone-home/rob/Roboworld/sushidrop/MeasureRouting_HorVel
  mkdir -p /tmp/horizontal
  cp "$base/bin/x86/Sushidrop/MeasureRouting_HorVel.out" /tmp/horizontal/router
  cp -R "$base/robots/sushidrop/config" /tmp/horizontal/config
  chmod u+x /tmp/horizontal/router
  sed -i -E 's/^(Broker-address:|Ground-Broker-address:)[[:space:]]+.*/\1 127.0.0.1/' /tmp/horizontal/config/topics.cfg
fi
if [ "$firmware_clock" = 1 ]; then
  # Firmware clock mode runs as root with SYS_NICE only (bounded real-time
  # scheduling for Clock.out), like run_clock_orientation_probe.sh.
  base=/firmware/wsl-drone-home/rob/Roboworld/sushidrop/Clock
  mkdir -p /tmp/clock
  cp "$base/bin/x86/Sushidrop/Clock.out" /tmp/clock/clock
  cp -R "$base/robots/sushidrop/config" /tmp/clock/config
  chmod u+x /tmp/clock/clock
  sed -i -E 's/^(Broker-address:|Ground-Broker-address:)[[:space:]]+.*/\1 127.0.0.1/' /tmp/clock/config/topics.cfg
  printf 'user root\n' > /tmp/mosquitto.conf
else
  : > /tmp/mosquitto.conf
fi
printf 'listener 1883 127.0.0.1\nlistener 0 /bridge/mqtt.sock\nallow_anonymous true\n' >> /tmp/mosquitto.conf
pids=()
cleanup() {
  for pid in "${pids[@]}"; do kill "$pid" 2>/dev/null || true; done
  wait 2>/dev/null || true
}
trap cleanup EXIT

stdbuf -oL mosquitto -c /tmp/mosquitto.conf -v > /tmp/broker.log 2>&1 &
pids+=("$!")
for attempt in {1..100}; do
  if mosquitto_pub -h 127.0.0.1 -t probe/ready -m ready >/dev/null 2>&1; then break; fi
  if [ "$attempt" -eq 100 ]; then cat /tmp/broker.log >&2; exit 1; fi
  sleep 0.1
done
if [ "$firmware_clock" = 1 ]; then chmod 777 /bridge/mqtt.sock; fi
stdbuf -oL mosquitto_sub -h 127.0.0.1 -t 'ib_ins/roll' -t 'ib_ins/pitch' \
  -t 'ib_ins/heading' -t 'NGC/pose/phi/raw' -t 'NGC/pose/phi/actual' \
  -t 'NGC/pose/theta/raw' -t 'NGC/pose/theta/actual' \
  -t 'NGC/pose/psi/raw' -t 'NGC/pose/psi/actual' \
  -t 'pa200/range' -t 'NGC/pose/a/raw' -t 'NGC/pose/a/actual' \
  -t 'miniSVS/pressure' -t 'miniSVS/soundSpeed' \
  -t 'miniCT/temperature' -t 'miniCT/conductivity' \
  -t 'us_imu/scaledGyroX' -t 'us_imu/scaledGyroY' -t 'us_imu/scaledGyroZ' \
  -t 'NGC/velocity/body/p/raw' -t 'NGC/velocity/body/p/actual' \
  -t 'NGC/velocity/body/q/raw' -t 'NGC/velocity/body/q/actual' \
  -t 'NGC/velocity/body/r/raw' -t 'NGC/velocity/body/r/actual' \
  -t 'NGC/pose/z/raw' -t 'NGC/pose/z/actual' \
  -t 'sensors/DVL/surge' -t 'sensors/DVL/sway' \
  -t 'sensors/measures/horizontal_velocity/sensor' \
  -t 'NGC/velocity/body/u/raw' -t 'NGC/velocity/body/u/actual' \
  -t 'NGC/velocity/body/v/raw' -t 'NGC/velocity/body/v/actual' \
  -t 'clock/timestamp' -v > /tmp/output.log 2>&1 &
subscriber=$!
pids+=("$subscriber")
if [ "$firmware_clock" = 1 ]; then
  (cd /tmp/clock && exec ./clock /tmp/clock/config/) > /tmp/clock.log 2>&1 &
  clock=$!
  pids+=("$clock")
  for attempt in {1..100}; do
    if grep -q '^clock/timestamp ' /tmp/output.log; then break; fi
    if ! kill -0 "$clock" 2>/dev/null || [ "$attempt" -eq 100 ]; then
      cat /tmp/clock.log >&2
      echo "Firmware clock did not start (it needs bounded real-time scheduling)." >&2
      exit 1
    fi
    sleep 0.1
  done
fi
/tmp/router/router /tmp/router/config/ > /tmp/router.log 2>&1 &
router=$!
pids+=("$router")
if [ "$combined" -ge 1 ]; then
  /tmp/altitude/router /tmp/altitude/config/ > /tmp/altitude.log 2>&1 &
  altitude_router=$!
  pids+=("$altitude_router")
fi
if [ "$combined" -ge 2 ]; then
  /tmp/vertical/router /tmp/vertical/config/ > /tmp/vertical.log 2>&1 &
  vertical_router=$!
  pids+=("$vertical_router")
fi
if [ "$combined" -ge 3 ]; then
  /tmp/horizontal/router /tmp/horizontal/config/ > /tmp/horizontal.log 2>&1 &
  horizontal_router=$!
  pids+=("$horizontal_router")
fi
for attempt in {1..100}; do
  if grep -Fq 'ib_ins/heading' /tmp/broker.log && grep -Fq 'NGC/pose/psi/actual' /tmp/broker.log &&
     { [ "$combined" -lt 2 ] || { grep -Fq 'miniSVS/pressure' /tmp/broker.log && grep -Fq 'NGC/pose/z/raw' /tmp/broker.log; }; } &&
     { [ "$combined" -lt 3 ] || grep -Fq 'sensors/measures/horizontal_velocity/sensor 1 ' /tmp/output.log; }; then break; fi
  if ! kill -0 "$router" 2>/dev/null || ! kill -0 "$subscriber" 2>/dev/null ||
     { [ "$combined" -ge 1 ] && ! kill -0 "$altitude_router" 2>/dev/null; } ||
     { [ "$combined" -ge 2 ] && ! kill -0 "$vertical_router" 2>/dev/null; } ||
     { [ "$combined" -ge 3 ] && ! kill -0 "$horizontal_router" 2>/dev/null; } || [ "$attempt" -eq 100 ]; then
    cat /tmp/router.log /tmp/broker.log >&2
    echo "Angular router or subscriber did not become ready." >&2
    exit 1
  fi
  sleep 0.1
done
if [ "$combined" -ge 3 ]; then
  mosquitto_pub -h 127.0.0.1 -q 1 -t sensors/measures/horizontal_velocity/sensor -m '2 0 1'
  sleep 0.3
fi
touch /bridge/ready

orientation_found=0
for attempt in {1..300}; do
  if awk '
    BEGIN { pi=atan2(0,-1); symbols[1]="phi"; symbols[2]="theta"; symbols[3]="psi" }
    $1 == "ib_ins/roll" {symbol="phi"}
    $1 == "ib_ins/pitch" {symbol="theta"}
    $1 == "ib_ins/heading" {symbol="psi"}
    symbol != "" && $4 == 1 {value[symbol,$3]=$2; input[symbol,$3]=$0; stamps[$3]=1}
    {symbol=""}
    $1 ~ /^NGC\/pose\/(phi|theta|psi)\/(raw|actual)$/ && $4 == 1 {
      split($1, parts, "/"); out[parts[3],parts[4],$3]=$2; line[parts[3],parts[4],$3]=$0
    }
    END {
      for (stamp in stamps) {
        good=1
        for (i=1; i<=3; i++) {
          s=symbols[i]
          if (!((s,stamp) in value) || !((s,"raw",stamp) in out) || !((s,"actual",stamp) in out)) {good=0; break}
          expected=value[s,stamp]*pi/180
          while (expected > pi) expected-=2*pi
          while (expected < -pi) expected+=2*pi
          for (j=1; j<=2; j++) {
            type=(j==1 ? "raw" : "actual")
            delta=out[s,type,stamp]-expected; if (delta < 0) delta=-delta
            if (delta > 0.000001) good=0
          }
        }
        if (good) {
          for (i=1; i<=3; i++) {
            s=symbols[i]
            print "Gazebo bridge: " input[s,stamp]
            print "Router output: " line[s,"raw",stamp]
            print "Router output: " line[s,"actual",stamp]
          }
          exit 0
        }
      }
      exit 1
    }
  ' /tmp/output.log; then orientation_found=1; break; fi
  if ! kill -0 "$router" 2>/dev/null || ! kill -0 "$subscriber" 2>/dev/null ||
     { [ "$combined" -ge 1 ] && ! kill -0 "$altitude_router" 2>/dev/null; } ||
     { [ "$combined" -ge 2 ] && ! kill -0 "$vertical_router" 2>/dev/null; } ||
     { [ "$combined" -ge 3 ] && ! kill -0 "$horizontal_router" 2>/dev/null; }; then break; fi
  sleep 0.1
done
if [ "$orientation_found" -ne 1 ]; then
  tail -n 100 /tmp/output.log /tmp/router.log /tmp/broker.log >&2
  echo "No matching orientation messages reached the router." >&2
  exit 1
fi
if [ "$combined" -eq 0 ]; then finish; fi
touch /bridge/orientation_ready

altitude_found=0
mini_svs_found=0
for attempt in {1..300}; do
  if awk '
    $1 == "NGC/pose/phi/actual" && $4 == 1 {
      count++; roll[count]=$2; roll_stamp[count]=$3; roll_line[count]=$0
    }
    $1 == "pa200/range" && $4 == 1 && $2 > 0 && count > 0 {
      range[$3]=$2; input[$3]=$0; last_roll[$3]=count
    }
    ($1 == "NGC/pose/a/raw" || $1 == "NGC/pose/a/actual") && $4 == 1 && ($3 in range) {
      split($1, parts, "/"); type=parts[4]
      output[type,$3]=$2; line[type,$3]=$0
    }
    END {
      for (stamp in range) {
        if (!(("raw",stamp) in output) || !(("actual",stamp) in output)) continue
        for (i=last_roll[stamp]; i>=1; i--) {
          time_delta=stamp-roll_stamp[i]; if (time_delta < 0) time_delta=-time_delta
          if (time_delta > 1000) continue
          expected=range[stamp]*cos(roll[i])*cos(roll[i])
          raw_delta=output["raw",stamp]-expected; if (raw_delta < 0) raw_delta=-raw_delta
          actual_delta=output["actual",stamp]-expected; if (actual_delta < 0) actual_delta=-actual_delta
          if (raw_delta < 0.00001 && actual_delta < 0.00001) {
            print "Recent roll sample for comparison: " roll_line[i]
            print "Gazebo bridge: " input[stamp]
            print "Router output: " line["raw",stamp]
            print "Router output: " line["actual",stamp]
            print "Combined test passed: altitude matches the known firmware roll-squared formula for a recent roll."
            exit 0
          }
        }
      }
      exit 1
    }
  ' /tmp/output.log; then altitude_found=1; break; fi
  if ! kill -0 "$router" 2>/dev/null || ! kill -0 "$altitude_router" 2>/dev/null || ! kill -0 "$subscriber" 2>/dev/null; then break; fi
  sleep 0.1
done
if [ "$altitude_found" -ne 1 ]; then
  tail -n 100 /tmp/output.log /tmp/router.log /tmp/altitude.log /tmp/broker.log >&2
  echo "No matching altitude and recent live roll reached both routers." >&2
  exit 1
fi
if [ "$combined" -eq 1 ]; then finish; fi
for attempt in {1..300}; do
  if awk '
    $1 == "miniSVS/pressure" && $4 == 1 { pressure[$3]=$2; input[$3]=$0 }
    $1 == "miniSVS/soundSpeed" && $4 == 1 && $2 == 1509.046 { sound[$3]=$0 }
    ($1 == "NGC/pose/z/raw" || $1 == "NGC/pose/z/actual") && $4 == 1 {
      split($1, parts, "/"); type=parts[4]; output[type,$3]=$2; line[type,$3]=$0
    }
    END {
      for (stamp in pressure) {
        if (!(stamp in sound) || !(("raw",stamp) in output) || !(("actual",stamp) in output)) continue
        expected=pressure[stamp]-10.13
        delta=output["raw",stamp]-expected; if (delta < 0) delta=-delta
        delta2=output["actual",stamp]-expected; if (delta2 < 0) delta2=-delta2
        if (delta < 0.000001 && delta2 < 0.000001) {
          print "Gazebo bridge: " input[stamp]
          print "Gazebo bridge: " sound[stamp]
          print "Router output: " line["raw",stamp]
          print "Router output: " line["actual",stamp]
          print "miniSVS pressure and sound speed passed."
          exit 0
        }
      }
      exit 1
    }
  ' /tmp/output.log; then mini_svs_found=1; break; fi
  if ! kill -0 "$router" 2>/dev/null || ! kill -0 "$altitude_router" 2>/dev/null ||
     ! kill -0 "$vertical_router" 2>/dev/null || ! kill -0 "$subscriber" 2>/dev/null; then break; fi
  sleep 0.1
done
if [ "$mini_svs_found" -ne 1 ]; then
  tail -n 100 /tmp/output.log /tmp/vertical.log /tmp/broker.log >&2
  echo "No matching miniSVS readings reached the vertical router." >&2
  exit 1
fi
if [ "$combined" -eq 2 ]; then finish; fi
dvl_found=0
for attempt in {1..300}; do
  if awk '
    $1 == "sensors/DVL/surge" && $4 == 1 { input["u",$3]=$2; source["u",$3]=$0; stamps[$3]=1 }
    $1 == "sensors/DVL/sway" && $4 == 1 { input["v",$3]=$2; source["v",$3]=$0; stamps[$3]=1 }
    $1 ~ /^NGC\/velocity\/body\/(u|v)\/(raw|actual)$/ && $4 == 1 {
      split($1, parts, "/"); out[parts[4],parts[5],$3]=$2; line[parts[4],parts[5],$3]=$0
    }
    END {
      for (stamp in stamps) {
        good=1
        for (i=1; i<=2; i++) {
          axis=(i==1 ? "u" : "v")
          if (!((axis,stamp) in input) || !((axis,"raw",stamp) in out) || !((axis,"actual",stamp) in out)) {good=0; break}
          for (j=1; j<=2; j++) {
            type=(j==1 ? "raw" : "actual")
            delta=out[axis,type,stamp]-input[axis,stamp]; if (delta < 0) delta=-delta
            if (delta > 0.000001) good=0
          }
        }
        if (good) {
          for (i=1; i<=2; i++) {
            axis=(i==1 ? "u" : "v")
            print "Gazebo bridge: " source[axis,stamp]
            print "Router output: " line[axis,"raw",stamp]
            print "Router output: " line[axis,"actual",stamp]
          }
          print "DVL direct routing passed."
          exit 0
        }
      }
      exit 1
    }
  ' /tmp/output.log; then dvl_found=1; break; fi
  if ! kill -0 "$horizontal_router" 2>/dev/null || ! kill -0 "$subscriber" 2>/dev/null; then break; fi
  sleep 0.1
done
if [ "$dvl_found" -ne 1 ]; then
  tail -n 100 /tmp/output.log /tmp/horizontal.log /tmp/broker.log >&2
  echo "No matching valid DVL readings reached the horizontal velocity router." >&2
  exit 1
fi
if [ "$combined" -eq 3 ]; then
  if grep -Eq '^miniCT/(temperature|conductivity) ' /tmp/output.log; then
    echo "Unexpected miniCT telemetry in DVL-only mode." >&2
    exit 1
  fi
  finish
fi
mini_ct_found=0
for attempt in {1..300}; do
  if awk '
    $1 == "miniSVS/pressure" && $4 == 1 { depth_stamp[$3]=1 }
    $1 == "miniCT/temperature" && $2 == "14.437" && $4 == 1 { temperature[$3]=$0 }
    $1 == "miniCT/conductivity" && $2 == "44.980" && $4 == 1 { conductivity[$3]=$0 }
    END {
      for (stamp in temperature) {
        if ((stamp in conductivity) && (stamp in depth_stamp)) {
          print "Fixed miniCT telemetry: " temperature[stamp]
          print "Fixed miniCT telemetry: " conductivity[stamp]
          print "miniCT fixed telemetry passed."
          exit 0
        }
      }
      exit 1
    }
  ' /tmp/output.log; then mini_ct_found=1; break; fi
  if ! kill -0 "$subscriber" 2>/dev/null; then break; fi
  sleep 0.1
done
if [ "$mini_ct_found" -ne 1 ]; then
  tail -n 100 /tmp/output.log /tmp/broker.log >&2
  echo "No matching fixed miniCT messages received." >&2
  exit 1
fi
if [ "$combined" -eq 4 ]; then
  if grep -Eq '^us_imu/scaledGyro[XYZ] ' /tmp/output.log; then
    echo "Unexpected MicroStrain gyro telemetry in miniCT-only mode." >&2
    exit 1
  fi
  finish
fi

for attempt in {1..300}; do
  if awk '
    $1 ~ /^us_imu\/scaledGyro[XYZ]$/ && $4 == 1 {
      axis=substr($1, length($1), 1); input[axis,$3]=$2; source[axis,$3]=$0; stamps[$3]=1
    }
    $1 ~ /^NGC\/velocity\/body\/(p|q|r)\/(raw|actual)$/ && $4 == 1 {
      split($1, parts, "/"); out[parts[4],parts[5],$3]=$2; line[parts[4],parts[5],$3]=$0
    }
    END {
      for (stamp in stamps) {
        if (!(("X",stamp) in input) || !(("Y",stamp) in input) || !(("Z",stamp) in input)) continue
        good=1
        for (i=1; i<=3; i++) {
          axis=(i==1 ? "p" : i==2 ? "q" : "r")
          source_axis=(i==3 ? "Z" : "X")
          for (j=1; j<=2; j++) {
            type=(j==1 ? "raw" : "actual")
            if (!((axis,type,stamp) in out)) {good=0; continue}
            delta=out[axis,type,stamp]-input[source_axis,stamp]; if (delta < 0) delta=-delta
            if (delta > 0.000001) good=0
          }
        }
        if (good) {
          print "Gazebo gyro bridge: " source["X",stamp]
          print "Gazebo gyro bridge: " source["Y",stamp]
          print "Gazebo gyro bridge: " source["Z",stamp]
          for (i=1; i<=3; i++) {
            axis=(i==1 ? "p" : i==2 ? "q" : "r")
            print "Router output: " line[axis,"raw",stamp]
            print "Router output: " line[axis,"actual",stamp]
          }
          print "MicroStrain gyro routing observed; WARNING: q follows gyro X, not Y."
          exit 0
        }
      }
      exit 1
    }
  ' /tmp/output.log; then finish; fi
  if ! kill -0 "$router" 2>/dev/null || ! kill -0 "$subscriber" 2>/dev/null; then break; fi
  sleep 0.1
done
tail -n 100 /tmp/output.log /tmp/router.log /tmp/broker.log >&2
echo "No matching gyro readings reached the angular router with its original mapping." >&2
exit 1
