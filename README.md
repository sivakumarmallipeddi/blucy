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

## Getting the code

The vehicle firmware lives in a separate **private** repository, linked here
as a Git submodule at `firmware/`. The firmware is proprietary software of a
partner company, so it is not public.

**Requesting firmware access.** If you need the firmware (for example to run
the closed loop), you can request access: open an
[issue in this repository](https://github.com/sivakumarmallipeddi/blucy/issues)
with your name, affiliation and what you want to use it for. Requests are
reviewed **case by case**, and access is granted only where the partner
company's terms allow it.

Once you have access:

```bash
git clone --recurse-submodules https://github.com/sivakumarmallipeddi/blucy.git
# or, in an existing clone:
git submodule update --init
```

Without firmware access you can still build and run Gazebo with the bridges,
but not the closed loop (no controllers or thrust mapping).

## Setup (once)

```bash
# Gazebo plugins
cmake -S gazebo/plugins -B gazebo/plugins/build && cmake --build gazebo/plugins/build -j4 \
  && cmake --install gazebo/plugins/build --prefix "$PWD/gazebo/plugins"

# Bridges
cmake -S mqtt_bridge -B mqtt_bridge/build && cmake --build mqtt_bridge/build -j4

# Firmware container image
docker build -t blucy-firmware-baseline firmware_runtime

# Firmware programs (from the firmware submodule; rebuilt binaries are not committed)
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
| `firmware/` | Vehicle firmware: private Git submodule (`blucy_firmware`) |
| `config/` | Firmware MQTT topic catalog |
| `logs/` | Run logs (not in Git) |
| `archive/` | Old tests and tools |

## License

This repository is licensed under the [Apache License 2.0](LICENSE): you may
use, modify and share it, including commercially, as long as you keep the
copyright and [NOTICE](NOTICE). The license includes a patent grant and ends
for anyone who sues over patents on this work.

The vehicle firmware in `firmware/` is **not** covered: it is proprietary
software of a partner company, in a separate private repository. Access can
be requested and is granted case by case (see
[Requesting firmware access](#getting-the-code)).
