#!/usr/bin/env bash
set -eu

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
firmware="${BLUCY_FIRMWARE_DIR:-$root/firmware}"

echo "Workflow A status"
echo "-----------------"
if [ -f "$root/gazebo/worlds/underwater.world" ] && \
   [ -f "$root/gazebo/urdf/blucy.urdf" ]; then
  echo "Gazebo world and model: present"
else
  echo "Gazebo world or model: missing"
fi

if [ -f "$firmware/wsl-drone-home/rob/bin/mqtt_thrusters.par" ]; then
  echo "Firmware checkout: present at $firmware"
else
  echo "Firmware checkout: missing at $firmware (set BLUCY_FIRMWARE_DIR if elsewhere)"
fi

echo "Firmware baseline: isolated clock and thruster status messages observed with bounded real-time test"
echo "Firmware-only stack: isolated upstream driver/controller test observed MQTT topics"
echo "Gazebo sensors: ideal IMU, depth, altimeter and DVL tested"
echo "Sensor bridges: isolated altimeter, FOG, miniSVS, direct DVL, fixed miniCT and MicroStrain gyro tests passed"
echo "Sensor conventions, shared clock, MQTT commands and closed-loop operation: not fully verified"
echo "Known issue: altitude-router pitch correction (see ALTITUDE_ROUTER_ISSUE.txt)"
echo "Known issue: angular router maps both roll and pitch rates to MicroStrain gyro X"
echo "Full plan and verified progress: $root/WORKFLOW_A_GUIDE.md"
