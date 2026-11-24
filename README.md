# Blucy Gazebo and MQTT workspace

This workspace connects a Gazebo Fortress model to the supplied Blucy firmware
for software-in-the-loop experiments. ROS 2 is not required.

## Start Gazebo

From the workspace root, build the plugins if necessary, then launch Gazebo:

```bash
cmake -S gazebo/plugins -B gazebo/plugins/build
cmake --build gazebo/plugins/build -j4
cmake --install gazebo/plugins/build --prefix "$PWD/gazebo/plugins"
bash ./launch_gazebo.sh
```

For a headless server, use `bash ./launch_gazebo.sh -s -r --headless-rendering`.
See the [main guide](WORKFLOW_A_GUIDE.md) for dependencies and troubleshooting.

## Sensor bridges

The C++ bridges are isolated test prototypes, not a complete firmware
integration. Build and test them with:

```bash
cmake -S mqtt_bridge -B mqtt_bridge/build
cmake --build mqtt_bridge/build -j4
ctest --test-dir mqtt_bridge/build --output-on-failure
```

To test the altimeter, orientation, miniSVS, DVL, fixed miniCT and MicroStrain
gyro telemetry **together**, start Gazebo as
shown above. In another terminal, from the workspace root, run:

```bash
bash firmware_runtime/run_orientation_bridge_probe.sh --with-microstrain
```

This uses one private broker and four firmware routers. See the
[combined test](WORKFLOW_A_GUIDE.md#combined-sensor-bridge-test) for what it
checks and its limitations.

| Sensor | Bridge source | Firmware input | Instructions |
| --- | --- | --- | --- |
| Altimeter | [altimeter_bridge.cc](mqtt_bridge/altimeter_bridge.cc) | `pa200/range` | [Altimeter probe](WORKFLOW_A_GUIDE.md#test-only-gazebo-altimeter-bridge) |
| FOG orientation | [orientation_bridge.cc](mqtt_bridge/orientation_bridge.cc) | `ib_ins/roll`, `ib_ins/pitch`, `ib_ins/heading` | [Orientation probe](WORKFLOW_A_GUIDE.md#isolated-c-fog-orientation-bridge) |
| miniSVS | [mini_svs_bridge.cc](mqtt_bridge/mini_svs_bridge.cc) | `miniSVS/pressure`, `miniSVS/soundSpeed` | [miniSVS bridge](WORKFLOW_A_GUIDE.md#minisvs-pressure-and-sound-speed-bridge) |
| DVL | [dvl_bridge.cc](mqtt_bridge/dvl_bridge.cc) | `sensors/DVL/surge`, `sway` | [DVL bridge](WORKFLOW_A_GUIDE.md#dvl-direct-router-bridge) |
| miniCT | [mini_svs_bridge.cc](mqtt_bridge/mini_svs_bridge.cc) (optional fixed telemetry) | `miniCT/temperature`, `conductivity` | [miniCT telemetry](WORKFLOW_A_GUIDE.md#minict-fixed-telemetry) |
| MicroStrain gyro | [orientation_bridge.cc](mqtt_bridge/orientation_bridge.cc) (optional gyro telemetry) | `us_imu/scaledGyroX`, `Y`, `Z` | [MicroStrain gyro](WORKFLOW_A_GUIDE.md#microstrain-gyro-bridge) |

The actuator bridge runs in the opposite direction, from firmware to Gazebo:

| Actuator | Bridge source | Firmware output → Gazebo input | Instructions |
| --- | --- | --- | --- |
| Thrusters | [thruster_bridge.cc](mqtt_bridge/thruster_bridge.cc) | `thrusters/VelocityReference1`..`6` (motor rpm) → `/blucy/thrusterN/rpm` | [Thruster command bridge](WORKFLOW_A_GUIDE.md#thruster-command-bridge) |

The thruster channel table was measured with
[test_thruster_directions.py](gazebo/test_thruster_directions.py). It
maps HR→thruster2 and HL→thruster1, and every channel has sign −1. A 0.5 s
watchdog zeros silent channels. The bridge is unit-tested, but the closed loop
with the firmware has not been run yet.

The probes use a private broker and firmware router in an isolated Docker
container. They require the local firmware image; see the linked instructions.
Do not run another publisher on the same sensor topics. The old
`mqtt_bridge/bridge.py` is an MQTT traffic monitor, not these sensor bridges.

## Where things are

| Path | Purpose |
| --- | --- |
| [gazebo/urdf/](gazebo/urdf/) | Blucy robot model and sensor mounts |
| [gazebo/worlds/](gazebo/worlds/) | Simulation world |
| [gazebo/meshes/](gazebo/meshes/) | Model geometry |
| [gazebo/plugins/](gazebo/plugins/) | Physics and sensor plugin source and builds |
| [mqtt_bridge/](mqtt_bridge/) | C++ bridges and their tests |
| [firmware_runtime/](firmware_runtime/) | Isolated firmware and bridge probes |
| [firmware/](firmware/) | Upstream firmware checkout and supplied files |
| [config/](config/) | MQTT topic inventory |

Build directories and installed plugin libraries are generated, but retained so
the existing launch and probe commands remain usable.

## Current limitations

The altimeter, orientation, miniSVS and direct DVL paths have passed isolated
router tests. The angular router incorrectly maps both roll and pitch rates to
gyro X; the MicroStrain probe preserves and reports this behavior. The DVL path bypasses INS fusion.
The FOG heading and axis conventions are simulation assumptions, not verified
real-device calibration. The bridges use Gazebo simulation time by default;
`--clock firmware` stamps with the firmware clock instead (see the
[firmware clock mode](WORKFLOW_A_GUIDE.md#firmware-clock-mode-for-the-sensor-bridges)),
and passed the combined router test with the real firmware clock. Real sensor behavior and complete closed-loop operation
remain unverified. The altitude router also has a known pitch-correction defect;
see [ALTITUDE_ROUTER_ISSUE.txt](ALTITUDE_ROUTER_ISSUE.txt).

## More information

- [Main workflow and detailed tests](WORKFLOW_A_GUIDE.md)
- [World and URDF integration](WORLD_AND_URDF_INTEGRATION.md)
- [Plugin build guide](gazebo/plugins/README.md) and [plugin structure](gazebo/plugins/STRUCTURE.md)
- [Firmware payload reference and compatibility notes](firmware/BLUCY_DATA_ARCHITECTURE.md)
