# Blucy Gazebo and firmware simulation

Software-in-the-loop simulation of the Blucy underwater vehicle: Gazebo
Fortress simulates the vehicle, the vehicle's own firmware runs unchanged in
Docker, and C++ bridges connect them over MQTT. No ROS 2.

**Everything is explained in [WORKFLOW_A_GUIDE.md](WORKFLOW_A_GUIDE.md)**:
architecture, setup, running, tests, verified results and open issues.

## Quick start

One-time setup (details in the guide, section 4):

```bash
cmake -S gazebo/plugins -B gazebo/plugins/build && cmake --build gazebo/plugins/build -j4 \
  && cmake --install gazebo/plugins/build --prefix "$PWD/gazebo/plugins"
cmake -S mqtt_bridge -B mqtt_bridge/build && cmake --build mqtt_bridge/build -j4
docker build -t blucy-firmware-baseline firmware_runtime
```

Run (Ctrl+C stops everything and sets the thrusters to 0):

```bash
# First closed loop, with a Gazebo window
bash firmware_runtime/run_closed_loop.sh --realtime --gui --heading-hold-check

# Everything until Ctrl+C, with HMI access; then in another terminal: bash run_hmi.sh
bash firmware_runtime/run_closed_loop.sh --realtime --gui --hmi --duration 0
```

## Status (2026-11-24)

| Part | Status |
| --- | --- |
| Sensor path (6 sensors → firmware routers), firmware clock | Working |
| Thruster path (firmware → Gazebo), directions | Working |
| Heading hold (first closed loop) | Runs; oscillates about ±8° with the configured gains |
| Gazebo window, HMI | Working |
| Depth hold, horizontal control, command interface | Not yet |

Known firmware defects: altitude router uses roll twice
([ALTITUDE_ROUTER_ISSUE.txt](ALTITUDE_ROUTER_ISSUE.txt)); angular router maps
both roll and pitch rate to gyro X.

## Layout

| Path | Contents |
| --- | --- |
| `firmware_runtime/` | `run_closed_loop.sh` (start everything), combined sensor test, Dockerfile |
| `mqtt_bridge/` | `sensor_bridge` (all sensors) and `thruster_bridge`, with unit tests |
| `gazebo/` | World, vehicle model, plugins, Gazebo tests |
| `launch_gazebo.sh`, `run_hmi.sh` | Start Gazebo; start the HMI |
| `config/` | Firmware MQTT topic catalog |
| `firmware/` | Vehicle firmware checkout (separate, unchanged, not in this repository) |
| `archive/` | Superseded tests and tools |
| `logs/` | Run logs (not in Git) |
