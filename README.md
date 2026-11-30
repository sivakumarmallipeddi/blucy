# Blucy Gazebo and firmware simulation

Software-in-the-loop simulation of the Blucy underwater vehicle. Gazebo
simulates the vehicle, the vehicle firmware runs in Docker, and C++ bridges
connect the two over MQTT. No ROS 2.

The full explanation (architecture, tests, results, open issues) is in
[WORKFLOW_A_GUIDE.md](WORKFLOW_A_GUIDE.md).

## How it fits together

```
Gazebo (vehicle, sensors, thrusters)
   │ sensors                          ▲ thruster rpm
   ▼                                  │
sensor_bridge                   thruster_bridge
   │                                  ▲
   └──────────► MQTT broker ──────────┘
                    ▲ │
                    │ ▼
        Firmware (Docker): drivers, routers,
        filters, NGC, controllers, thrust mapping
```

## Setup (once)

```bash
# Gazebo plugins
cmake -S gazebo/plugins -B gazebo/plugins/build && cmake --build gazebo/plugins/build -j4 \
  && cmake --install gazebo/plugins/build --prefix "$PWD/gazebo/plugins"

# Bridges
cmake -S mqtt_bridge -B mqtt_bridge/build && cmake --build mqtt_bridge/build -j4

# Firmware container image
docker build -t blucy-firmware-baseline firmware_runtime

# Firmware programs (the firmware is a separate checkout in firmware/)
make -C firmware/rob/Roboworld/sushidrop -j8
```

## Run

```bash
# Closed loop with a Gazebo window; Ctrl+C stops everything (thrusters to 0)
bash firmware_runtime/run_closed_loop.sh --realtime --gui

# Scripted checks
bash firmware_runtime/run_closed_loop.sh --realtime --open-loop-check
bash firmware_runtime/run_closed_loop.sh --realtime --heading-hold-check
```

Run the script without options to see all of them.

## Layout

| Path | Contents |
| --- | --- |
| `gazebo/` | World, vehicle model, plugins |
| `mqtt_bridge/` | Sensor and thruster bridges, with unit tests |
| `firmware_runtime/` | Scripts that run the firmware in Docker, Dockerfile |
| `firmware/` | Vehicle firmware (separate checkout, not in this repository) |
| `config/` | Firmware MQTT topic catalog |
| `logs/` | Run logs (not in Git) |
| `archive/` | Old tests and tools |
