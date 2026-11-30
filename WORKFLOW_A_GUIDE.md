# Blucy software-in-the-loop guide (Workflow A)

Gazebo Fortress simulates the Blucy vehicle; the vehicle's own firmware runs
unchanged in Docker; small C++ bridges connect them over MQTT. No ROS 2.
This guide is the single reference for how it fits together, how to run it,
what has been verified and what is still open.

Last updated: 2026-11-24. History of every change: `git log`.

**Contents**

1. [Status](#1-status)
2. [How it fits together](#2-how-it-fits-together)
3. [Quick start](#3-quick-start)
4. [One-time setup](#4-one-time-setup)
5. [Running the simulation](#5-running-the-simulation)
6. [Tests](#6-tests)
7. [Component reference](#7-component-reference)
8. [Verified findings and decisions](#8-verified-findings-and-decisions)
9. [Known issues and limitations](#9-known-issues-and-limitations)
10. [Next steps](#10-next-steps)
11. [History of earlier tests](#11-history-of-earlier-tests)
12. [Troubleshooting](#12-troubleshooting)

---

## 1. Status

| Part | Status | Evidence |
| --- | --- | --- |
| Gazebo model, physics and sensors | Working | [7.1](#71-gazebo-model-and-world) |
| Sensor bridge (FOG, MicroStrain gyro, altimeter, miniSVS, miniCT, DVL) | Working, firmware-clock timestamps | Combined test passed with the real clock ([6.2](#62-combined-sensor-test)) |
| Thruster bridge | Working, directions measured | Open-loop check passed ([6.3](#63-open-loop-check)) |
| Firmware clock and Gazebo speed | Real-time paced, not lockstep | [8.1](#81-clock-and-timing) |
| First closed loop (heading hold) | Runs and holds the heading; oscillates about ±0.15 rad with the configured gains | [6.4](#64-heading-hold-check) |
| Depth hold, horizontal control | Not tried yet | [10](#10-next-steps) |
| Watching (Gazebo window) and HMI | Working | [5.3](#53-watching-the-simulation), [HMI connection](#46-hmi-connection) |
| Commands (targets, controller on/off) from a user interface | Not available; the HMI does not send them | [9](#9-known-issues-and-limitations) |

---

## 2. How it fits together

```
 ┌──────────────── GAZEBO (your machine): simulated vehicle ────────────────┐
 │ gazebo/worlds/underwater.world + gazebo/urdf/blucy.urdf                   │
 │ plugins: buoyancy, drag, 6 thrusters, depth, DVL; IMUs; altimeter lidar   │
 └──────┬───────────────────────────────────────────────────────▲───────────┘
        │ Gazebo topics (sensors)              /blucy/thrusterN/rpm
        ▼                                                         │
 ┌─ SENSOR BRIDGE (mqtt_bridge/) ──────┐      ┌─ THRUSTER BRIDGE ──────────┐
 │ orientation, gyro, altimeter,       │      │ VelocityReference1..6 → rpm │
 │ miniSVS/miniCT, DVL                 │      │ channel/sign table, 0.5 s   │
 │ timestamps = firmware clock         │      │ watchdog → 0 rpm            │
 └──────┬──────────────────────────────┘      └──────────────▲──────────────┘
        ▼  socket file logs/closed_loop-<time>/mqtt.sock      │
 ╔══════════════ MQTT BROKER (inside the firmware container) ═══════════════╗
 ╚══════╤═══════════════════════════════════════════════════▲══════════════╝
        ▼                                                   │
 ┌─ FIRMWARE (Docker, unchanged binaries from firmware/) ───┴──────────────┐
 │ Clock → clock/timestamp, clock/dt                                        │
 │ MeasureRouting_* : sensor topics → NGC/pose/*, NGC/velocity/*            │
 │ Control_AngPos / AngVel / VerPos: pose + target → NGC/force/*/automatic  │
 │ NGC: force reference = automatic (controller on) or manual (off)         │
 │ ThrustMapping: fu, fv, fw, tr → thrusters/VelocityReference1..6          │
 │ mqtt_thrusters, mqtt_ana_dig_io: simulated device drivers                │
 └──────────────────────────────────────────────────────────────────────────┘
        ▲ 127.0.0.1:1883 (with --hmi)
 ┌─ HMI (run_hmi.sh) ─┐   ┌─ Gazebo window (--gui) ─┐
 └────────────────────┘   └─────────────────────────┘
```

**What runs where.** The firmware programs and their MQTT broker run in a
Docker container started from the `blucy-firmware-baseline` image; it behaves
like a separate small computer with no network. Gazebo, the bridges and the
HMI run directly on your machine (WSL). The firmware folder is lent to the
container read-only for each run; the container is deleted when the run ends.

**One trip around the loop (heading hold).** The FOG IMU in Gazebo reports
orientation → the orientation bridge publishes `ib_ins/heading` → the angular
router publishes `NGC/pose/psi/actual` → Control_AngPos compares it with the
target and publishes `NGC/force/tr/automatic` → NGC copies it to the yaw
force reference → ThrustMapping sets BOW and STERN commands → the thruster
bridge sends rpm to Gazebo → the vehicle turns → the IMU reading changes.

**Where things are**

| Path | Contents |
| --- | --- |
| `launch_gazebo.sh` | Start Gazebo (server, window, or both) |
| `firmware_runtime/run_closed_loop.sh` | Start everything; `closed_loop.sh` runs inside Docker |
| `firmware_runtime/run_orientation_bridge_probe.sh` | Combined sensor test; `orientation_bridge_probe.sh` runs inside Docker |
| `firmware_runtime/Dockerfile` | Recipe for the `blucy-firmware-baseline` image |
| `run_hmi.sh` | Start the HMI |
| `mqtt_bridge/` | `sensor_bridge.cc` (all sensors) and `thruster_bridge.cc`; conversions (`*_message.cc`), firmware clock gate (`firmware_clock.cc`); unit tests in `mqtt_bridge/tests/` |
| `gazebo/` | World, URDF, meshes, plugin source, Gazebo tests |
| `config/mqtt_topic_catalog.csv` | Inventory of 657 firmware topic names ([11](#11-history-of-earlier-tests)) |
| `firmware/` | Vehicle firmware: private Git submodule (`sivakumarmallipeddi/blucy-firmware`, forked from the upstream checkout); the AltFilter fix and Makefiles live there |
| `ALTITUDE_ROUTER_ISSUE.txt` | Firmware defect report for the altitude router |
| `FIRMWARE_INTERFACE.md` | Every topic the firmware needs, who provides it (vehicle, simulation) and the firmware to-do list; regenerate the input list with `firmware_runtime/list_firmware_inputs.py` |
| `archive/` | Superseded tests and tools, not maintained ([archive/README.md](archive/README.md)) |
| `logs/` | Run logs (ignored by Git) |

---

## 3. Quick start

After the [one-time setup](#4-one-time-setup):

```bash
cd ~/blucy_mqtt_gazebo_ws
# Watch the first closed loop: a 0.5 rad heading change
bash firmware_runtime/run_closed_loop.sh --realtime --gui --heading-hold-check

# Or run everything with the window and HMI access until Ctrl+C
bash firmware_runtime/run_closed_loop.sh --realtime --gui --hmi --duration 0
# ...and in a second terminal
bash run_hmi.sh
```

Ctrl+C stops everything: thrusters to 0 first, then bridges, firmware and
Gazebo. `--realtime` grants the firmware container real-time scheduling
([5.4](#54-what---realtime-grants)).

---

## 4. One-time setup

### 4.1 Requirements

Ubuntu 22.04 (WSL2 is fine), Gazebo Fortress (`ignition-gazebo6` 6.18,
`ignition-transport11`, `ignition-msgs8`) with development packages, CMake,
`libmosquitto-dev`, Mosquitto clients, Docker, and the firmware checkout in
`firmware/` (or set `BLUCY_FIRMWARE_DIR`).

### 4.2 Gazebo plugins

```bash
cmake -S gazebo/plugins -B gazebo/plugins/build
cmake --build gazebo/plugins/build -j4
cmake --install gazebo/plugins/build --prefix "$PWD/gazebo/plugins"
```

The libraries are installed to `gazebo/plugins/lib/`; `launch_gazebo.sh`
sets the search paths. Rebuild and install after editing plugin source. More
detail: [gazebo/plugins/README.md](gazebo/plugins/README.md).

### 4.3 Bridges and unit tests

```bash
cmake -S mqtt_bridge -B mqtt_bridge/build
cmake --build mqtt_bridge/build -j4
ctest --test-dir mqtt_bridge/build --output-on-failure   # 6 suites
```

### 4.4 Docker image

```bash
docker build -t blucy-firmware-baseline firmware_runtime
```

The image is Ubuntu 22.04 plus the Mosquitto broker and client libraries. The
firmware is not inside it; every run mounts `firmware/` read-only and mounts
the script to run. The current image was built on 2026-11-19.

### 4.5 GPU rendering on WSL

`launch_gazebo.sh` enables the GPU (Mesa D3D12) for a headless server (`-s`)
or a separate window (`-g`) when `/dev/dxg` exists. It sets
`GALLIUM_DRIVER=d3d12`, `MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA` and
`MESA_GL_VERSION_OVERRIDE=4.3` (Ogre-Next needs OpenGL 4.3; D3D12 reports 4.2
and crashes without the override). Disable with `BLUCY_WSL_GPU=0`. Not
applied to the combined server+window mode (no `-s` or `-g`). See
[8.2](#82-gazebo-speed-and-rendering) for why.

### 4.6 HMI connection

The HMI (`firmware/HMI-devs`, Python/Qt) connects to the vehicle broker on
TCP port **1883** (fixed in `controller/DataHandler.py`) at `broker-ip` from
`~/.blucy-logger/config.json`.

1. **Free port 1883.** The system Mosquitto service in WSL used it; it was
   moved to 1885 on 2026-11-24 (needs sudo):
   ```bash
   sudo bash -c 'printf "listener 1885 localhost\nallow_anonymous true\n" > /etc/mosquitto/conf.d/blucy-port.conf'
   sudo systemctl restart mosquitto
   ```
   Undo: `sudo rm /etc/mosquitto/conf.d/blucy-port.conf && sudo systemctl restart mosquitto`.
   `run_closed_loop.sh --hmi` refuses to start while 1883 is in use.
2. **Python environment** `.venv-hmi` (ignored by Git). `python3-venv` is not
   installed, so it is made without pip and uses the system pip:
   ```bash
   python3 -m venv --without-pip --system-site-packages .venv-hmi
   .venv-hmi/bin/python -m pip install "PySide6==6.9.1" pyqtgraph paramiko python-dotenv pywebview "paho-mqtt<2"
   ```
   PySide6 must be older than 6.12 (6.12.0 aborts with `none_dealloc` while
   drawing the thruster bars) and paho-mqtt must be 1.x (the HMI calls
   `mqtt.Client()` without the callback version 2.x requires).
3. **Settings.** `~/.blucy-logger/config.json` holds the HMI defaults with
   `broker-ip` and `ground-machine-ip` set to `127.0.0.1`. Change `broker-ip`
   back to the vehicle address (`192.168.29.111`) for real use.

### 4.7 Ground station

`sushidrop.jar` is the Java command program (2021; compiled only, no source):
sensor routing, controller start/stop and gains, filter parameters, path
following, thruster enables, device power, heartbeat `HMI/timeStamp`. The
local copy is in `ground_station/` (ignored by Git, 46 MB; from
"Firmware comando di controllo Desktop"). Its `topics.cfg` matches the
firmware's except for the broker addresses, which the copy sets to
`127.0.0.1`; the vehicle values are kept in `ground_station/topics.cfg.original`.

```bash
firmware_runtime/run_closed_loop.sh --hmi   # first terminal
./run_ground_station.sh                    # second terminal
```

The script refuses to start unless every broker address is `127.0.0.1`.
The bundled 3D library (JOGL) is older than 2.0-rc11 and has Windows DLLs
only; no Linux build of it is published. On Linux the script therefore puts
JOGL 2.0-rc11 (Java classes and Linux libraries from Maven Central, in
`ground_station/jogl-linux-2.0-rc11/`) ahead of the bundled classes. The
window starts this way (2026-11-25). Messages about missing
`*-natives-linux-amd64.jar` are harmless (the libraries load from the
folder). The thread for surface telemetry (`SushidropGroundTopicThread`) stops
at start-up on a topic missing from `topics.cfg`; the vehicle threads are not
affected. On Windows, Java 8 x64 with the bundled DLLs also works
(`java -jar sushidrop.jar` from `hmi/robots/sushidrop`). The joypad program
(`pilot_devices/Joypad`) is a Windows debug build without source.

---

## 5. Running the simulation

### 5.1 `run_closed_loop.sh`

```bash
bash firmware_runtime/run_closed_loop.sh --realtime [--gui] [--hmi] \
     [--open-loop-check | --heading-hold-check] [--duration SECONDS] [--use-running-gazebo]
```

| Option | Effect |
| --- | --- |
| `--realtime` | Required; acknowledges real-time scheduling in the container ([5.4](#54-what---realtime-grants)) |
| `--gui` | Open a Gazebo window; bridges then accept speed 0.9–1.05 instead of 0.95–1.05 |
| `--hmi` | Publish the simulated broker on `127.0.0.1:1883` for the HMI |
| `--open-loop-check` | Manual yaw and heave forces; check directions ([6.3](#63-open-loop-check)) |
| `--heading-hold-check` | Enable the heading controller with a 0.5 rad step ([6.4](#64-heading-hold-check)) |
| `--duration SECONDS` | Run time without a check (default 300; `0` = until Ctrl+C) |
| `--use-running-gazebo` | Use a Gazebo you started yourself (headless, `-r`) |

What it does, in order:

1. Checks that bridges, firmware and the Docker image exist; refuses to start
   if another Gazebo is running.
2. Creates `logs/closed_loop-<time>/`.
3. Starts Gazebo headless (`launch_gazebo.sh -s -r --headless-rendering`) and,
   with `--gui`, a window (`launch_gazebo.sh -g`).
4. Starts the firmware container: Clock, ThrustMapping, NGC, five measure
   routers, Filter_Alt, Control_AngPos, Control_AngVel, Control_VerPos,
   `mqtt_thrusters`, `mqtt_ana_dig_io` and a broker (the core set).
   `--all-firmware` starts every Roboworld program except the Logger instead
   (all six routers, six filters and seven controllers, idle until started),
   for example so each ground-station panel has a program behind it. It costs
   Gazebo speed (see 6.4). The simulated sensor drivers are **not** started;
   the bridges replace them. All manual forces are set to 0.
5. Starts `sensor_bridge` with all six sensors and `--clock firmware`, and the
   thruster bridge. Once sensor feedback arrives, switches the six thruster
   power lines on (`ana_dig_io/DO00`–`DO05`) and waits for their status
   ([7.4](#74-thruster-bridge)).
6. Watches every process; if any exits, everything stops.
7. On exit or Ctrl+C: all controllers off and forces 0 (inside the
   container), thruster bridge stops first (publishes 0 rpm), then the other
   bridges, the container and Gazebo.

No controller is enabled except by `--heading-hold-check`. Closing the Gazebo
window does not stop the run.

### 5.2 Logs and watching messages

Each run folder `logs/closed_loop-<time>/` contains:

- `logs/topics.log`: every MQTT message (`topic value timestamp valid [std]`)
- `logs/<Program>.log`: output of each firmware program
- `sensors.err`, `thruster.err`: bridge state changes, for example "holding
  samples: Gazebo speed 0.91 outside 0.95-1.05" or "firmware clock timestamps
  active"; `sensors.out` and `thruster.out` list what was published
- `gazebo.log`, `gazebo_gui.log`

Live, during a run:

```bash
mosquitto_sub --unix logs/closed_loop-<time>/mqtt.sock -v -t 'NGC/pose/#' -t 'NGC/force/#' -t 'thrusters/VelocityReference#'
mosquitto_sub -h 127.0.0.1 -p 1883 -v -t '#'     # only with --hmi
docker ps                                         # the firmware container
```

### 5.3 Watching the simulation

`--gui` keeps the server headless and attaches a separate GPU-rendered window.
With the window open the server runs at about 0.94 (30 Hz scene updates; 0.92
at the default 60 Hz), so the bridges accept 0.9–1.05 in this mode (user
decision): the firmware clock may run up to about 10% ahead of the
simulation. Use headless runs for tuning and timing-sensitive work.

### 5.4 What `--realtime` grants

The firmware programs start their main loops as real-time threads; without
permission they fail with `RobotThread::create - thread create error`. The
container gets `SYS_NICE` as root **inside the container**, with:

- one CPU core (`--cpuset-cpus`) and a 0.25 CPU quota (the quota does not
  reliably limit real-time threads);
- `rttime` 100 ms: a real-time thread is stopped after 100 ms of
  uninterrupted CPU time;
- `rtprio` limit 1, but `SYS_NICE` lets a process exceed it: the drivers'
  temporary `.par` copies use priority 1, while the controllers request
  compiled priorities of about 60–80;
- no network (`--network none`, or only `127.0.0.1:1883` with `--hmi`), a
  read-only file system, the firmware mounted read-only, no devices.

`SYS_NICE` can affect host scheduling. These limits reduce but do not remove
that risk. This is a simulation setup, not a real-time performance test.
Running the firmware natively instead of in Docker would need the same
real-time permission for your user (one-time sudo); it was discussed on
2026-11-24 and not adopted.

### 5.5 Gazebo alone

```bash
bash ./launch_gazebo.sh -s -r --headless-rendering   # server only, running
bash ./launch_gazebo.sh -g                           # window for a running server
bash ./launch_gazebo.sh                              # server and window together (slow, software rendering)
```

Without `-r`, Gazebo starts paused. Use the same `IGN_PARTITION` in all
terminals if you set one.

---

## 6. Tests

| Test | Command | Needs | Last result |
| --- | --- | --- | --- |
| Unit tests | `ctest --test-dir mqtt_bridge/build --output-on-failure` | build | 6/6 pass |
| Combined sensor test | `run_orientation_bridge_probe.sh --with-microstrain` | Gazebo running | pass |
| …with the real firmware clock | add `--firmware-clock --realtime` | Gazebo running, headless | pass (2026-11-24) |
| Open-loop check | `run_closed_loop.sh --realtime --open-loop-check` | — | pass (2026-11-24) |
| Heading-hold check | `run_closed_loop.sh --realtime --heading-hold-check` | — | runs; criteria not met ([6.4](#64-heading-hold-check)) |
| Thruster directions | `python3 -B gazebo/test_thruster_directions.py --rpm 2000` | — | signs measured (2026-11-24) |
| IMU world reference | `python3 gazebo/test_imu_reference.py -v` | Docker | passed 2026-11-23 (Copilot session); not re-run since |
| DVL plugin | `python3 -m unittest discover -s gazebo -p 'test_dvl_system.py' -v` | GPU rendering | not re-run since 2026-11-23 |

### 6.1 Unit tests

One test program per conversion library, in `mqtt_bridge/tests/`:
`test_altimeter_message`, `test_orientation_message` (orientation, gyro
signs), `test_mini_svs_message`, `test_dvl_message`, `test_thruster_message`
(parsing, channel table, watchdog, options) and `test_firmware_clock` (gate,
restamping, options). Each feeds made-up inputs to the pure conversion code
and checks the exact output; no Gazebo, MQTT or Docker is needed. Run them
after any change to a `*_message.cc` or `firmware_clock.cc`, and update the
expected values when a behaviour is changed on purpose.

### 6.2 Combined sensor test

Start Gazebo first (`launch_gazebo.sh -s -r --headless-rendering`), then:

```bash
bash firmware_runtime/run_orientation_bridge_probe.sh --with-microstrain
bash firmware_runtime/run_orientation_bridge_probe.sh --with-microstrain --firmware-clock --realtime
```

It runs a private broker and the angular, altitude, vertical and
horizontal-velocity routers in a container, starts the bridges, and checks:

- orientation: router `phi`, `theta`, `psi` raw and actual equal the bridge's
  degrees converted to radians, at the same timestamp;
- altitude: router output equals `range * cos(roll)^2` for a recent roll (the
  known [firmware defect](ALTITUDE_ROUTER_ISSUE.txt));
- depth: router `z` equals `pressure − 10.13`;
- DVL: after selecting DVL (`2` on
  `sensors/measures/horizontal_velocity/sensor`), router `u`, `v` equal the
  bridge's surge and sway;
- miniCT: fixed values arrive with the depth timestamp;
- gyro: `p` and `q` both follow gyro X and `r` follows Z (the original
  firmware mapping, reported as a warning).

Smaller modes: `--with-altimeter`, `--with-mini-svs`, `--with-dvl`,
`--with-mini-ct`. With `--firmware-clock --realtime` it also runs `Clock.out`,
starts the bridges with `--clock firmware`, and checks that every sensor input
carries a published clock value. Result 2026-11-24 (user run): all six paths
matched; 85 sensor inputs on 13 topics, 0 not matching a clock value (for
example timestamps 1701 and 5205 ms). With the Gazebo GUI open (about
0.8–0.9 speed), the bridges held every sample and the test timed out, as
designed; run it headless.

### 6.3 Open-loop check

With no controller running, NGC copies `NGC/force/<axis>/manual` to the
reference force. For yaw (`tr` = +40) and then heave (`fw` = +50) the check
records 5 s with zero force (drift baseline), 5 s with the force, then sets
it to 0. It passes if, after drift correction, `NGC/pose/psi/actual` increases
(clockwise) and `NGC/pose/z/actual` increases (deeper).

Result 2026-11-24 (user run): **pass**, Gazebo speed about 0.99. `tr` = +40
gave BOW −1200 and STERN +1200 rpm; heading +0.55 rad (about 32°) in 5 s.
`fw` = +50 gave VF and VR −1500 rpm; depth +0.53 m.

### 6.4 Heading-hold check

Enables the unchanged Control_AngPos (`2 0 1` on
`controls/angular/position/execution/command`) with a target 0.5 rad
clockwise of the current heading (`NGC/pose/psi/manual`). Control_AngVel
stays off, so the controller sets `tr` directly (force mode) with the
configured gains Kp 12500, Ki 1116, Kd 1116 (`AngPosControl.cfg`); `tr`
saturates (±100) at about 0.5° of error. Runs 30 s; aborts if the error
exceeds 1.5 rad or the yaw rate 1 rad/s; then all controllers off and forces
0. Pass criteria: error stays within 0.05 rad from some point on, and the
mean error over the last 10 s is within 0.05 rad.

Result 2026-11-24 (user run), after the gyro sign fix: no abort; initial
error +0.494 rad, overshoot 0.298 rad, did not settle within 0.05 rad; last
10 s mean error −0.022 rad, spread 0.148 rad; `tr` from −100 to +100. The loop
is closed and holds the heading on average, with a bounded oscillation of
about ±0.15 rad (±8°), as expected for near bang-bang gains. Tuning was set
aside by the user.

Results 2026-11-25, after the thruster bridge started following thruster
power (both checks first switch the six power lines on):

| Run | Open-loop check | Heading hold: overshoot, last-10-s spread | Sensor-holding messages |
| --- | --- | --- | --- |
| core set (default) | passed (yaw +0.28 rad, heave +0.52 m) | 0.297 rad, 0.156 rad (as on 11-24) | 5 / 1 |
| `--all-firmware` | passed (yaw +0.50 rad, heave +0.52 m) | 0.542 rad, 0.230 rad | 8 / 12 |

With every program running, Gazebo dips below 0.95× more often, the bridge
holds sensor samples, and the near bang-bang heading loop swings wider. Single
runs each. Earlier failures the same day ("No heading or depth after 60 s")
came from a ground-station process left running (62 % CPU) and the VS Code
C/C++ indexer (40 %); close both before checks.

### 6.5 Thruster direction test

`gazebo/test_thruster_directions.py` starts a fresh headless server (private
`IGN_PARTITION`) per run, applies one thruster for about 3 s of simulation
time, subtracts a no-thrust baseline and prints body-frame motion in Gazebo
(FLU) and firmware (FRD) conventions. It uses a stripped world copy (no Fuel
model or rendering sensors, Blucy level at 10 m). About 2.5 min per run.
Results are in [7.4](#74-thruster-bridge).

---

## 7. Component reference

### 7.1 Gazebo model and world

`gazebo/worlds/underwater.world` sets the physics (1 ms step, real-time
factor 1), Gazebo systems (Physics, UserCommands, SceneBroadcaster at 30 Hz,
IMU, Sensors with ogre2, Contact, ApplyLinkWrench), a flat 2000 × 2000 m
seabed with its top at `z = −40`, a turbidity model from Gazebo Fuel, and
includes `gazebo/urdf/blucy.urdf` at pose `0 0 5 0.17 0 0`. The URDF holds
the links, the thruster links `propeller1`–`propeller6`, the sensor mounts and
all model plugins: buoyancy (`force 0 0 2091.4`; weight is about 2093.7 N, so
the vehicle sinks about 3 mm/s), hydrodynamics, six thrusters, depth and DVL.
Plugin parameters are edited in the URDF; no rebuild is needed.

**Gazebo topics**

| Topic | Content |
| --- | --- |
| `/blucy/sensors/imu` | FOG mount IMU, 10 Hz, orientation relative to the world |
| `/blucy/sensors/microstrain/imu` | MicroStrain mount IMU, 10 Hz |
| `/blucy/sensors/depth` | `Double`, metres below `z = 10` at the miniSVS mount, clamped to 0 above, 10 Hz |
| `/blucy/sensors/altimeter` | `LaserScan`, 11 × 11 rays over ±10° around straight down, 0.7–100 m, 1 mm, 10 Hz ([PA200](#altimeter-tritech-pa200)) |
| `/blucy/sensors/dvl` | `Param`: `valid`, and when valid velocity and four beam ranges; beams 25°, 0.3–200 m, 2 Hz ([DVL500](#dvl-nortek-dvl500)) |
| `/blucy/thruster1/rpm`…`6/rpm` | `Double` motor rpm commands |
| `/world/underwater_world/stats` | Simulation time, real-time factor, paused |

The depth surface is `z = 10`, so the vehicle starts at about 5 m depth; the
seabed is 50 m below the surface.

**Sensor mounts** (fixed joints relative to `base_link`, metres):

| Mount | x | y | z |
| --- | ---: | ---: | ---: |
| FOG | −0.20191 | −0.011926 | −0.12565 |
| MicroStrain | 0.42359 | 0.00057381 | 0.47035 |
| miniSVS | 0.69259 | 0.10057 | −0.28065 |
| Altimeter | −0.95191 | 0.00057254 | −0.28565 |
| DVL | −0.50942 | −0.0059041 | −0.29765 |

#### Altimeter (Tritech PA200)

Checked against the vehicle documentation on 2026-11-25 (U-NavCom sheet:
the page is titled PA-500 but lists the PA200's values; the user confirmed a
**PA200**, which also matches the firmware topic `pa200/range`).

| Item | PA200 specification | Model |
| --- | --- | --- |
| Mounting | vertical, in a clamp on the frame, looking down | joint `rpy 0 0 0`; Ø 47 × 161 mm cylinder along body z; measures from its lower end ✔ |
| Pointing | straight down | lidar x axis pitched +90° → body −z ✔ |
| Beam | 20° conical, nearest echo | 11 × 11 rays over ±10°; `sensor_bridge` keeps the 81 rays inside the 10° half-angle and reports the nearest echo |
| Range | 0.7–100 m | 0.7–100 m (was 0.3 m, the PA500 value) |
| Resolution | 1 mm digital | lidar 1 mm; payload 3 decimals (was 1 cm and 9 decimals) |
| Rate | — | 10 Hz (the firmware driver reads every 100 ms) |
| Position | — (to be checked against CAD) | x −0.952, y 0.0006, z −0.286 m from `base_link`; about 3 cm above the lowest point of the hull |
| Mass | — (to be checked) | 1.15 kg |

Effect of the cone: with the vehicle tilted less than 10°, a flat seabed gives
the **vertical** height, as the real device does. At the start (roll 0.17 rad
= 9.7°) Gazebo measured 44.721 m nearest echo against 45.315 m for the centre
ray alone (the old single-ray model, 1.3 % long). The vehicle rolls back and
forth at the start (initial roll and the buoyancy restoring moment) until the
hydrodynamic damping settles it; within ±10° the reading stays at the vertical
height. Beyond 10° of tilt both the device and the model report the nearest
point on the cone's edge. The firmware's tilt correction
(`range · cos · cos`, currently with the [roll-twice defect](ALTITUDE_ROUTER_ISSUE.txt))
assumes a slanted reading, so with a cone reading it reports slightly less
than the true height at small tilts (about 3 % at 9.7° roll with the
roll-twice formula); this is firmware behaviour, not changed.

Observed artefacts: the first frame after Gazebo starts (simulation time
1 ms) reads about 2 m, every run (in firmware-clock mode such samples are held
back while Gazebo's speed is measured). One reading of 8.485 m at 1.1 s was
seen once with the Fuel turbidity model 4 m away and was not reproduced in 6
further runs. The model is geometric (no acoustics, noise, multipath or
seabed type). Gazebo speed with 1, 25 or 121 rays was the same within the
measurement spread.

**IMU reference.** Gazebo's default IMU reports orientation relative to its
start pose; the FOG IMU uses the world reference explicitly, so it reports
world-relative attitude (verified with a controlled rig). The IMUs are ideal:
no noise, bias, filtering or device estimator.

#### DVL (Nortek DVL500)

Checked against the vehicle documentation on 2026-11-25 (U-NavCom sheet,
Nortek DVL500 300 m: 500 kHz, bottom track 0.3–200 m, RS232/RS422, NMEA0183
and Nortek proprietary output, mounted in one frame with the FOG, head
protruding below the frame's base plate).

Fortress has no DVL sensor. `DvlSystem` uses a 2 × 2 GPU lidar as four beams
and the true link velocity at the mount (no acoustics, water track or noise;
detected geometry assumed stationary). All four returns are needed for
`valid = true`.

| Item | DVL500 | Model |
| --- | --- | --- |
| Beams | 4, 25° from vertical, X pattern | 4 at 25.00°, azimuths 45°, 135°, 225°, 315° ✔ |
| Bottom track range | 0.3–200 m | 0.3–200 m (max was 100 m) |
| Pointing | head down | beams start at the DVL's lower face and pass through the hull's opening (≥ 25 cm wide) without touching the hull ✔ |
| Position | in the FOG frame | x −0.509, y −0.006, z −0.298 m; 0.31 m behind and 0.17 m below the FOG mount |
| Head height | protrudes below the frame | DVL face 1.8 cm **above** the hull's lowest plate — to be confirmed |
| Rate | not in the sheet | 2 Hz (placeholder) |
| Mass | not in the sheet | 4.88 kg (probably including the frame) |

**Vehicle log `log009` (2025-02-21 10:24:44–10:25:27, 43 s; local copy in
`logs/vehicle/`, not in git).** The vehicle descends from 7.7 to 10.8 m
depth, then drives forward with `NGC/force/fu` rising from 27 to 61 N and
`fv` = 0.

- *Wiring.* The DVL feeds the iXblue INS directly; the INS echoes its inputs
  as `ib_ins/input/dvlGroundSpeed1/*` (bottom track `xv1..xv3` m/s,
  `dvl_altitude_m`) and `ib_ins/input/dvlWaterSpeed1/*` (water track). No
  `sensors/DVL/*` message exists, and `NGC/velocity/body/u/raw` and `v/raw`
  are invalid (0) for the whole log: the controller had no velocity input.
  The reason is in `MeasureRouting_HorVel`: it picks one source from
  `sensors/measures/horizontal_velocity/sensor` (1 GPS-AHRS, the value it
  publishes at start-up; 2 DVL; 6 USBL). In this log the selector stayed at 1,
  so the router copied the MicroStrain's GNSS velocity (`us_imu/northVelocity`,
  `eastVelocity`, `speed`, `heading`), which is invalid underwater (all 0,
  valid 0; `NGC/velocity/inertial/course/raw` −1.783 rad = `us_imu/heading`
  257.84°). In DVL mode it reads `sensors/DVL/surge` and `sway` as body-frame
  u (forward) and v (starboard, from `xDot = u cos ψ − v sin ψ`), and uses
  them only when both carry the same timestamp and valid = 1. The bridge
  meets all three conditions, and the combined test selects 2. On the vehicle
  nothing publishes `sensors/DVL/*` (the DVL is wired to the INS), so the
  DVL mode has no input there.
- *`ib_ins/navigation/surge_speed`/`sway_speed` are not vehicle speed.* They
  stay within ±0.06 m/s with mean 0 while the DVL shows 0.37 m/s; they are
  iXblue's wave-motion (surge/sway/heave) outputs.
- *Mount rotation.* While driving straight ahead, `xv1` ≈ `xv2` (median
  direction atan2(xv2, xv1) = 46°, steady for 15 s while the heading turns
  from 58° to 67°). Forward travel therefore shows up equally on the DVL's X
  and Y axes: **the DVL's X axis is about 45° from the vehicle's forward
  axis**, not along it as the model assumes. While descending, `xv3` is
  negative (−0.17 m/s against a depth rate of +0.17 m/s), so Z is up and,
  for right-handed axes, Y points to port. That puts X about 45° to
  **starboard** of forward. Confirm with the DVL alignment angle in the INS
  configuration before changing the model (it also turns the beams from an X
  pattern into a + pattern relative to the hull).
- *Rate.* New DVL samples arrive 0.1 s apart in runs, separated by 0.7–0.9 s
  gaps (130 samples in 43 s, about 3 Hz on average). The logger itself runs
  at 10 Hz, so the DVL may be faster than 10 Hz. The model's 2 Hz is too slow.
- *Altitude.* Depth + DVL altitude is steady (29.3 ± 0.7 m water depth);
  depth + PA200 range is 32.2 ± 2.6 m. The PA200 reads a median 1.156× the
  DVL altitude (1/cos 30° = 1.155) and drops to 14.5 m in the last 6 s while
  the DVL stays at 17.7 m. The firmware's altitude (`NGC/pose/a/raw`) is the
  PA200 range. A PA200 tilted about 30° from vertical would explain the ratio.
- *Other.* The DVL uses a fixed 1500 m/s sound speed (the miniSVS gives
  1509.1, a 0.6% difference); every standard deviation is 0; water-track
  velocity is noisy (−0.45 to +0.84 m/s on `xv1`). The rates of the other
  sensors' logs are PA200 10 Hz, miniSVS 2 Hz, miniCT 1 Hz, MicroStrain about
  9 Hz, and FOG 10 Hz. The log's 10 Hz cap limits these values.

Open questions: the DVL alignment angle configured in the INS (to confirm
the 45° starboard rotation; if confirmed, the bridge must rotate the DVL
velocity back into the body frame, because the router expects surge
forward and sway starboard); which program is meant to publish
`sensors/DVL/*` on the vehicle; whether the PA200
is tilted; and whether 3-beam solutions are used. Fortress reports `nan` angle steps for a
one-ray scan; consumers must not assume they are finite.

### 7.2 Sensor bridge

`sensor_bridge` handles every sensor; options choose which (at least one):

```bash
mqtt_bridge/build/sensor_bridge --socket <broker-socket> [--clock simulation|firmware] \
  [--orientation] [--microstrain] [--altimeter] [--mini-svs] [--mini-ct] [--dvl]
```

Each sensor keeps its own conversion (`*_message.cc`, unit-tested); the MQTT
connection, the firmware clock gate and shutdown are shared, so all sensors
use the same clock state. The thruster bridge is a separate program on
purpose: a crash cannot send "0 rpm", and the Gazebo thruster plugin keeps
its last command, so a sensor problem must never take the thrusters with it.
The combined sensor test runs two `sensor_bridge` processes (orientation
first, then the others).

The sensors publish `value timestamp valid` text payloads with QoS 1 to a
private broker through a Unix socket, stop on malformed input or broker
failure, and fail after 30 s without Gazebo data (not counting time while
Gazebo is paused in firmware-clock mode). Do not run another publisher, such
as the firmware's simulated drivers, on the same topics.

| Option | Gazebo input | MQTT output | Conversion |
| --- | --- | --- | --- |
| `--orientation` | `/blucy/sensors/imu` | `ib_ins/roll`, `pitch`, `heading` | degrees; roll = −Gazebo roll, pitch = +Gazebo pitch, heading = −Gazebo yaw in [0, 360) |
| `--microstrain` | `/blucy/sensors/microstrain/imu` | `us_imu/scaledGyroX`, `Y`, `Z` | rad/s, 6 decimals; X = −wx, Y = +wy, Z = −wz (each the rate of the matching angle) |
| `--altimeter` | `/blucy/sensors/altimeter` | `pa200/range` | metres, 3 decimals (like the real driver); nearest echo inside the 20° cone; no echo in range → `0 timestamp 0` |
| `--mini-svs` | `/blucy/sensors/depth` | `miniSVS/pressure`, `miniSVS/soundSpeed` | dbar = `10.13 + 1025 · 9.80665 · depth / 10000`; sound speed fixed 1509.046 m/s |
| `--mini-ct` (needs `--mini-svs`) | (same) | `miniCT/temperature`, `conductivity` | fixed 14.437 and 44.980 from a vehicle log, same timestamp as the depth sample |
| `--dvl` | `/blucy/sensors/dvl` | `sensors/DVL/surge`, `sway` | m/s; surge = sensor X, sway = −sensor Y; invalid → `0 timestamp 0` |

**Conventions** assumed for the simulation: world +X north, +Y west, +Z up;
vehicle +X forward, +Y left, +Z up; heading clockwise from world +X. These are
simulation choices, not verified device calibration. The DVL velocity is at
its mount (not corrected to the vehicle origin) and bypasses the INS.

### 7.3 Firmware clock mode

Every sensor bridge accepts `--clock simulation` (default: Gazebo simulation
milliseconds) or `--clock firmware`, plus `--min-rate` and `--max-rate`
(defaults 0.95 and 1.05). In firmware mode the bridge subscribes to
`clock/timestamp` and to Gazebo's world statistics and replaces each payload's
timestamp with the latest clock value (100 ms steps). A sample is **held
back** while:

- the clock has not advanced yet, has stalled for over 1 s, or restarted;
- Gazebo is paused, its statistics are missing or older than 1.5 s, or its
  speed is still being measured (1 s windows) after start or play;
- the measured speed is outside the rate range;
- the sample's simulation time is more than 1 s from the statistics.

The bridges keep running and resume when conditions recover, and log each
change on stderr. Code: `mqtt_bridge/firmware_clock.{hh,cc}`.

### 7.4 Thruster bridge

`thruster_bridge` subscribes to `thrusters/VelocityReference1`–`6` and
publishes motor rpm on `/blucy/thrusterN/rpm`. Payload
`value timestamp valid std` (`%.8lf %llu %d %.8lf`); `value` is the Faulhaber
`V` command in motor rpm (ThrustMapping sends `3000 · force% / 100`, ±3000).
Like the real `mqtt_thrusters` driver it truncates to an integer and ignores
values outside [−4500, 4499]; accepted values are clamped to ±3000. The Gazebo
plugin applies the 4:1 gearhead itself.

| Channel | Firmware | Gazebo | Sign | Positive command means |
| --- | --- | --- | --- | --- |
| 1 | HR | thruster2 (starboard) | −1 | aft thrust |
| 2 | HL | thruster1 (port) | −1 | forward thrust |
| 3 | VF | thruster3 | −1 | upward thrust |
| 4 | VR | thruster4 | −1 | upward thrust |
| 5 | BOW | thruster5 | −1 | port force |
| 6 | STERN | thruster6 | −1 | port force |

Firmware intent (`ThrustMapping.cpp`, FRD body forces in %): `hl = 30·fu`,
`hr = −30·fu`, `vf = vr = −30·fw`, `bow = 30·(−fv − tr)`,
`stern = 30·(−fv + tr)`. Measured in Gazebo at ±2000 rpm: thruster1 aft,
thruster2 forward, thrusters 3 and 4 down, thrusters 5 and 6 starboard; every
sign flipped at −2000; effects 0.1–0.25 m and 5–20° against a baseline drift
of 0.0005 m and 0.06°; repeated with the 1 ms physics step with the same
signs. With this table +fu, +fv, +fw, +tr move the vehicle forward, starboard,
down and clockwise. Confirmed in the firmware loop for yaw and heave
([6.3](#63-open-loop-check)); sway not checked.

**Safety.** 0 rpm on all channels before connecting; a channel with no message
for `--timeout` seconds (default 0.5, minimum 0.3) is zeroed; a rejected
payload holds the last command (like the real driver); disconnect zeros all
and exits; SIGINT/SIGTERM publish 0 rpm four times before shutting down.
`EnableCommandN` is not bridged.

**Power** (2026-11-25). A thruster runs only while its power status reports 1:
channel N follows `ana_dig_io/DI0(N−1)` (HR DI00, HL DI01, VF DI02, VR DI03,
BOW DI04, STERN DI05; `topics.cfg` `thruster-*-power-status`), which the
simulated `mqtt_ana_dig_io` sets when the ground station switches
`ana_dig_io/DO00`–`DO05`. Every thruster starts unpowered. Without power the
bridge sends 0 rpm but remembers the last command, which applies again as
soon as power returns. Invalid status payloads are ignored (previous state
kept). `--ignore-power` restores the old behaviour. `closed_loop.sh` switches
all six on and waits for the six statuses before any check or run.

### 7.5 Firmware side

- **Payloads.** Doubles: `value timestamp valid std` (std optional, default
  0); integers such as commands and statuses: `value timestamp valid`. Clock:
  `clock/timestamp` in ms and `clock/dt` (about 0.1 s), from elapsed
  `CLOCK_REALTIME`.
- **Routers** convert sensor topics to `NGC/pose/*` and `NGC/velocity/*`
  (raw and actual). Defaults from source: angular uses the FOG (degrees →
  radians) and `scaledGyroX/X/Z` for p, q, r; vertical uses
  `miniSVS/pressure − 10.13`; altitude uses `pa200/range` with tilt
  correction; horizontal velocity defaults to GPS-AHRS (select DVL with `2`
  on `sensors/measures/horizontal_velocity/sensor`).
- **NGC** copies, for each axis, the controller's `automatic` value when that
  controller is running, otherwise the `manual` value, into the reference
  (`NGC/force/*/reference`, `NGC/pose/*/reference`).
- **Controllers** start with `2 0 1` (init → running) and stop with `0 0 1` on
  `controls/<loop>/execution/command`. Control_AngPos computes
  `e = ψref − ψ`, `de = dψref/dt − r`, and outputs either `tr` (force mode)
  or an `r` reference when Control_AngVel runs. Its integral resets while the
  reference timestamp is within 150 ms of the clock.
- **ThrustMapping** saturates forces to ±100 % and outputs
  `VelocityReference1`–`6` every 100 ms.
- **Controllers keep computing when the clock is frozen** (an isolated test
  of Control_AngVel emitted 28 changing outputs with a fixed timestamp), so
  there is no per-step handshake for lockstep.
- The controller source has no build system in this checkout; the binaries
  cannot be rebuilt yet. Firmware files are never modified by this workspace.

---

## 8. Verified findings and decisions

### 8.1 Clock and timing

- Gazebo simulation time stops when paused and depends on machine load; the
  firmware clock follows wall time and keeps running (observed: Gazebo at
  360.3625 s while the clock went 600 → 4004 ms during a 3.4 s pause).
- Lockstep is not possible with the unchanged binaries ([7.5](#75-firmware-side)).
- **Decision:** real-time-paced simulation. One firmware clock stamps all
  sensor messages; the bridges hold samples when Gazebo is paused or its
  speed is outside the allowed range ([7.3](#73-firmware-clock-mode)).

### 8.2 Gazebo speed and rendering

| Configuration (this machine, 2026-11-24) | Speed (mean, min–max) |
| --- | --- |
| 0.5 ms physics step (previous) | 0.56 (0.38–0.62) |
| 0.5 ms, rendering sensors and Fuel model removed | 0.67 (0.43–0.82) |
| **1 ms step** (current) | 1.00 (0.98–1.06) |
| 1 ms, lidars rendering on the CPU (llvmpipe) | 0.91–0.94 |
| 1 ms, lidars rendering on the GPU (D3D12) | 0.98–0.99 |
| GPU, separate window open, 60 Hz / 30 Hz scene | 0.92 / 0.94 |
| Server and window together, CPU rendering | 0.77–0.93 |

**Decisions:** physics step changed to 1 ms (user approved; thruster signs
re-verified); GPU rendering for headless runs; 30 Hz scene updates; speed
range 0.9–1.05 when the window is open.

**Update 2026-11-29: 2 ms step, turbidity off.** Measured with
`firmware_runtime/benchmark_load.sh` (60 s per setup, core firmware, idle
controllers):

| Setup | Step | Speed mean (min) | Samples held / sent | Gazebo CPU |
| --- | --- | --- | --- | --- |
| Headless | 1 ms | 0.999 (0.990) | 0 / 6 908 | 1.42 cores |
| Gazebo window + ground station | 1 ms | 0.906 (0.845) | 689 / 4 458 | 1.63 + 1.31 window |
| **Gazebo window + ground station** | **2 ms** | **0.997 (0.977)** | **0 / 6 943** | 1.20 + 1.29 window |

- **2 ms gives the same physics.** `firmware_runtime/physics_step_compare.sh`
  runs Gazebo alone, paused, with identical thruster inputs in three 10 s
  phases (surge+heave, sway+yaw, coasting). 1 ms vs 2 ms differed by at most
  0.4 mm in position and 0.02° in angle over 30 s; the fast wobble in yaw rate
  and sway speed was identical. The open-loop check passed at 2 ms.
- **The HMI costs about 1.1 cores even with no window** (it handles every MQTT
  message). Neither GPU contention nor shared cores explained the slowdown it
  causes; the likely cause is the laptop CPU's clock dropping as more cores
  get busy. The HMI is optional; `firmware_runtime/plot_run.py` plots a run
  afterwards from its recording.
- **The turbidity generator is commented out** in the world file (visual only,
  and it needs the internet at start-up).

**Update 2026-11-30: depth (miniSVS) at the vehicle's 2 Hz.** The simulated
depth sensor published at 10 Hz, but the vehicle's miniSVS reports at 2 Hz
(log009: 86 samples in 43 s), so the depth controller saw fresher data in the
simulation than on the vehicle. `DepthSystem` now takes `<update_rate>` (Hz,
default 10) and the URDF sets 2. Checked: exactly 20 samples in 10 s of
simulated time; open-loop check passed; 1.8 Hz reached the firmware. The
miniCT values ride along with each depth sample, so they now arrive at 2 Hz
too (vehicle: 1 Hz; they are constants and do not affect control).

### 8.3 Signs and conventions

- **Gyro** (changed 2026-11-24, user decision): the open-loop run showed the
  yaw rate opposite to heading (+0.11 rad/s heading change, `r` = −0.118
  rad/s), which would make the heading controller's derivative term
  destabilising. Gyro rates now match the orientation angles' signs.
- **Thrusters:** measured table in [7.4](#74-thruster-bridge).
- **Kept by user decision:** the firmware's angular router maps both `p` and
  `q` to gyro X; it is reported, not changed.
- **Deferred by user decision:** GPS and USBL (no USBL driver available).

### 8.4 HMI

The HMI displays telemetry (heading, forces, references, thruster enable
states, CTD and more), switches sensor power (`ana_dig_io/DOxx`, answered by
the simulated `mqtt_ana_dig_io`) and cameras, and tries to start scripts on
the vehicle over SSH (fails harmlessly in simulation). No code that publishes
targets or controller commands was found; its embedded windows open web
pages, including "SiNAPS" at `http://localhost:9200`, which is not in this
repository. It ran against the simulator with PySide6 6.9.1 without crashing.

---

## 9. Known issues and limitations

**Firmware defects (not changed):**
- Altitude router uses roll twice: `range · cos(roll)²` instead of
  `range · cos(roll) · cos(pitch)` ([ALTITUDE_ROUTER_ISSUE.txt](ALTITUDE_ROUTER_ISSUE.txt)).
- Angular router maps roll rate and pitch rate both to gyro X, so pitch rate
  is wrong.

**Simulation:**
- Not lockstep; with the window open, the firmware clock may run up to 10 %
  ahead of the simulation.
- Heading hold oscillates about ±0.15 rad with the configured gains.
- No horizontal position source (GPS/USBL deferred); horizontal velocity
  router defaults to GPS-AHRS, so DVL is used only if selected.
- Sensors are ideal (no noise, bias, failures); frames and signs are
  simulation conventions, not verified device calibration.
- Gazebo thrust is asymmetric (reverse up to about 30 % different); equal
  VF/VR rpm adds pitch; tunnel thrusters add about 1.5° roll.
- The thruster bridge's watchdog and zero-on-exit do not exist on the real
  vehicle; `EnableCommandN` is not bridged; the 4:1 gearhead assumption is
  not checked against a datasheet.
- No user interface sends targets or switches controllers; the checks in
  `closed_loop.sh` do it by script.
- The HMI's embedded web windows (FOG, SiNAPS) are untested.

**Workspace:**
- `firmware/` is a separate checkout and not included when the workspace is
  shared; firmware binaries cannot be rebuilt from this checkout.

---

## 10. Next steps

1. Depth hold: enable Control_VerPos with a `NGC/pose/z/manual` target, as a
   check like the heading-hold one.
2. Controller tuning in simulation (heading oscillation), headless.
3. A command source: find out what SiNAPS is and connect it, or add a small
   command panel (targets, controller on/off, stop).
4. Decide the gyro X mapping and altitude-router fixes with the firmware
   maintainers; establish how controllers are rebuilt.
5. Horizontal position (later, with GPS/USBL decisions).

---

## 11. History of earlier tests

Superseded scripts are in [archive/](archive/README.md); their results:

- **Firmware baseline (2026-11-19).** First isolated run of `Clock.out` and the
  simulated thruster driver in Docker; observed `clock/timestamp` and
  `thrusters/EnableStatus1`–`6`.
- **Full stack (2026-11-19).** All seven simulated drivers and twelve
  controller and clock processes from the upstream MOD launcher ran for 20 s;
  135 distinct topics observed. Combined with all 23 controller `topics.cfg`
  files this produced `config/mqtt_topic_catalog.csv` (657 names; categories
  are name-based, not a protocol specification).
- **Altitude router.** Range 10 with roll/pitch inputs gave 10.00 (level),
  10.00 (pitch 0.5) and 7.7015 (roll 0.5), matching `10 · cos(roll)²`. The
  router forwards validity and std; a fractional timestamp `106.5` was parsed
  as 106 with validity defaulted to 1, so never send fractional timestamps.
- **PA200 driver.** The simulated driver copied injected clock values into
  three-decimal range messages, which the router forwarded unchanged.
- **Angular router.** `ib_ins/roll 30`, `pitch −20`, `heading 90` and `270`
  gave 0.52359878, −0.34906585, 1.57079633 and −1.57079633 rad.
- **DVL router selection.** The horizontal-velocity router ignored DVL input
  until `2` was published on its selection topic, then passed surge and sway
  through unchanged.
- **IMU reference.** A rig starting at 0.3 rad roll reported 0 with the
  default IMU reference; with an explicit world reference it reported the
  true attitude. The FOG IMU was changed accordingly.
- **First firmware-clock probe (2026-11-24).** Orientation only, publishing
  to `test/clocked/*`; passed once with the real `Clock.out` (first sample
  2206 ms, speed 0.9999). Replaced by the bridges' firmware-clock mode.

---

## 12. Troubleshooting

| Symptom | Cause and fix |
| --- | --- |
| `Unable to load plugin …lib*.so` | Plugins not built or installed ([4.2](#42-gazebo-plugins)); start Gazebo with `launch_gazebo.sh` |
| `A Gazebo is already running` | Stop the other Gazebo (Ctrl+C or close its window), or use `--use-running-gazebo` |
| `Port 1883 is in use` | System Mosquitto still on 1883 ([HMI connection](#46-hmi-connection)) |
| Bridges log `holding samples: Gazebo speed … outside …` | Gazebo too slow: run headless, check the GPU line `WSL GPU rendering enabled`, close other heavy programs |
| `RobotThread::create - thread create error` | Firmware started without real-time permission; use the `--realtime` scripts |
| Test times out with Gazebo paused | Start Gazebo with `-r` |
| HMI aborts with `none_dealloc` | PySide6 too new; install 6.9.1 ([HMI connection](#46-hmi-connection)) |
| HMI prints `QDialog::exec: Recursive call detected`, `ssh … port 22` | SSH to the vehicle is not available in simulation; harmless |
| Bridges log `MQTT broker disconnected` at the end of a check | The firmware container (with its broker) finished first; thrusters were set to 0 |
| Cannot delete files in an old log folder | Created by root in the container before logs were made world-writable; remove with `docker run --rm -v <folder>:/d --entrypoint rm blucy-firmware-baseline -rf /d/logs` |
