#!/usr/bin/env bash
set -eu

base=/firmware/wsl-drone-home/rob/Roboworld/sushidrop/MeasureRouting_Ang
mkdir -p /tmp/router
cp "$base/bin/x86/Sushidrop/MeasureRouting_Ang.out" /tmp/router/router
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

stdbuf -oL mosquitto_sub -h 127.0.0.1 -t NGC/pose/phi/raw -t NGC/pose/phi/actual \
  -t NGC/pose/theta/raw -t NGC/pose/theta/actual \
  -t NGC/pose/psi/raw -t NGC/pose/psi/actual \
  -t NGC/velocity/body/p/raw -t NGC/velocity/body/p/actual \
  -t NGC/velocity/body/q/raw -t NGC/velocity/body/q/actual \
  -t NGC/velocity/body/r/raw -t NGC/velocity/body/r/actual -v > /tmp/output.log 2>&1 &
subscriber=$!
pids+=("$subscriber")
/tmp/router/router /tmp/router/config/ > /tmp/router.log 2>&1 &
router=$!
pids+=("$router")
for attempt in {1..50}; do
  if grep -Fq 'ib_ins/roll' /tmp/broker.log &&
     grep -Fq 'ib_ins/pitch' /tmp/broker.log &&
     grep -Fq 'ib_ins/heading' /tmp/broker.log &&
     grep -Fq 'us_imu/scaledGyroX' /tmp/broker.log &&
     grep -Fq 'us_imu/scaledGyroZ' /tmp/broker.log &&
     grep -Fq 'NGC/pose/psi/actual' /tmp/broker.log; then
    break
  fi
  if ! kill -0 "$router" 2>/dev/null || ! kill -0 "$subscriber" 2>/dev/null ||
     [ "$attempt" -eq 50 ]; then
    cat /tmp/router.log /tmp/broker.log >&2
    echo "Angular router or subscriber did not become ready." >&2
    exit 1
  fi
  sleep 0.1
done

probe() {
  local input="$1" degrees="$2" stamp="$3" symbol="$4" radians="$5"
  mosquitto_pub -h 127.0.0.1 -q 1 -t "$input" -m "$degrees $stamp 1"
  for attempt in {1..50}; do
    if awk -v topic="NGC/pose/$symbol" -v stamp="$stamp" -v expected="$radians" '
      ($1 == topic "/raw" || $1 == topic "/actual") && $3 == stamp && $4 == 1 {
        delta=$2-expected; if (delta < 0) delta=-delta
        if (delta < 0.000001) found[$1]=$0
      }
      END {
        if ((topic "/raw" in found) && (topic "/actual" in found)) {
          print found[topic "/raw"]
          print found[topic "/actual"]
          exit 0
        }
        exit 1
      }
    ' /tmp/output.log; then
      return
    fi
    if ! kill -0 "$router" 2>/dev/null || ! kill -0 "$subscriber" 2>/dev/null; then
      break
    fi
    sleep 0.1
  done
  cat /tmp/router.log /tmp/broker.log /tmp/output.log >&2
  echo "No matching angular router output for $input." >&2
  return 1
}

echo 'Published: ib_ins/roll 30 201 1'
probe ib_ins/roll 30 201 phi 0.523598775598
echo 'Published: ib_ins/pitch -20 202 1'
probe ib_ins/pitch -20 202 theta -0.349065850399
echo 'Published: ib_ins/heading 90 203 1'
probe ib_ins/heading 90 203 psi 1.570796326795
echo 'Published: ib_ins/heading 270 204 1'
probe ib_ins/heading 270 204 psi -1.570796326795

mosquitto_pub -h 127.0.0.1 -q 1 -t us_imu/scaledGyroX -m '0.25 205 1'
mosquitto_pub -h 127.0.0.1 -q 1 -t us_imu/scaledGyroY -m '0.50 206 1'
mosquitto_pub -h 127.0.0.1 -q 1 -t us_imu/scaledGyroZ -m '0.75 207 1'
for attempt in {1..50}; do
  if awk '
    $1 ~ /^NGC\/velocity\/body\/(p|q)\/(raw|actual)$/ && $2 == 0.25 && $3 == 205 && $4 == 1 { found[$1]=$0 }
    $1 ~ /^NGC\/velocity\/body\/r\/(raw|actual)$/ && $2 == 0.75 && $3 == 207 && $4 == 1 { found[$1]=$0 }
    END {
      n=split("p q r", axes, " ")
      for (i=1; i<=n; i++)
        for (j=1; j<=2; j++) {
          topic="NGC/velocity/body/" axes[i] "/" (j==1 ? "raw" : "actual")
          if (!(topic in found)) exit 1
        }
      for (i=1; i<=n; i++)
        for (j=1; j<=2; j++) {
          topic="NGC/velocity/body/" axes[i] "/" (j==1 ? "raw" : "actual")
          print found[topic]
        }
      exit 0
    }
  ' /tmp/output.log; then
    sleep 0.5
    if awk '$1 ~ /^NGC\/velocity\/body\/q\/(raw|actual)$/ && $3 == 206 {found=1} END {exit !found}' /tmp/output.log; then
      echo "Unexpected q output for scaledGyroY." >&2
      exit 1
    fi
    echo "Default angular router: X feeds p and q; Z feeds r; no q output observed for Y."
    exit 0
  fi
  if ! kill -0 "$router" 2>/dev/null || ! kill -0 "$subscriber" 2>/dev/null; then break; fi
  sleep 0.1
done
cat /tmp/router.log /tmp/broker.log /tmp/output.log >&2
echo "Gyro routing did not match the configured mapping." >&2
exit 1
