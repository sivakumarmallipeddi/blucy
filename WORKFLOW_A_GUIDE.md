# Blucy software-in-the-loop simulation: guide

Gazebo Fortress simulates the Blucy underwater vehicle, the vehicle's own
firmware runs in Docker, and small C++ bridges connect the two over MQTT. The
firmware cannot tell the simulation from the real vehicle: it receives the
same sensor topics and sends the same thruster commands. This guide explains
how the simulation is built and how to use it.

**Contents**

1. [Overview](#1-overview)
2. [How it fits together](#2-how-it-fits-together)
3. [Quick start](#3-quick-start)
4. [Setup](#4-setup)
5. [Using the simulation](#5-using-the-simulation)
6. [How it is built](#6-how-it-is-built)
7. [Checks](#7-checks)
8. [Limitations](#8-limitations)
9. [Troubleshooting](#9-troubleshooting)

---

## 1. Overview

| Part | Status |
| --- | --- |
| Gazebo model: hull, buoyancy, hydrodynamics, 6 thrusters, sensors | Working |
| Sensor bridge: FOG, MicroStrain gyro, PA200 altimeter, miniSVS, miniCT, DVL | Working |
| Thruster bridge: firmware thruster commands → Gazebo, with thruster power | Working |
| Closed-loop simulation: firmware controllers driving the Gazebo vehicle | Working |
| Ground station: connects to the simulation; targets, controllers on/off | Working |

The simulation runs in real time: the firmware keeps its own clock, as on the
vehicle, and Gazebo is kept at real-time speed ([6.3](#63-timing-the-firmware-clock)).

---

## 2. How it fits together

```
 ┌──────────────── GAZEBO (host): simulated vehicle ─────────────────────────┐
 │ gazebo/worlds/underwater.world + gazebo/urdf/blucy.urdf                   │
 │ plugins: buoyancy, hydrodynamics, 6 thrusters, depth, DVL; IMUs; altimeter│
 └──────┬───────────────────────────────────────────────────────▲───────────┘
        │ Gazebo topics (sensors)              /blucy/thrusterN/rpm
        ▼                                                         │
 ┌─ SENSOR BRIDGE (mqtt_bridge/) ──────┐      ┌─ THRUSTER BRIDGE ──────────┐
 │ orientation, gyro, altimeter,       │      │ VelocityReference1..6 → rpm │
 │ miniSVS/miniCT, DVL                 │      │ channel/sign table, power,  │
 │ timestamps = firmware clock         │      │ 0.5 s watchdog → 0 rpm      │
 └──────┬──────────────────────────────┘      └──────────────▲──────────────┘
        ▼  socket file logs/closed_loop-<time>/mqtt.sock      │
 ╔══════════════ MQTT BROKER (inside the firmware container) ═══════════════╗
 ╚══════╤═══════════════════════════════════════════════════▲══════════════╝
        ▼                                                   │
 ┌─ FIRMWARE (Docker, programs from firmware/) ─────────────┴──────────────┐
 │ Clock → clock/timestamp, clock/dt                                        │
 │ MeasureRouting_* : sensor topics → NGC/pose/*, NGC/velocity/*            │
 │ Control_* : pose + target → NGC/force/*/automatic                        │
 │ NGC: force reference = automatic (controller on) or manual (off)         │
 │ ThrustMapping: fu, fv, fw, tr → thrusters/VelocityReference1..6          │
 │ mqtt_thrusters, mqtt_ana_dig_io: simulated device drivers                │
 └──────────────────────────────────────────────────────────────────────────┘
        ▲ 127.0.0.1:1883 (with --hmi)
 ┌─ Ground station (run_ground_station.sh) ─┐   ┌─ Gazebo window (--gui) ─┐
 └──────────────────────────────────────────┘   └─────────────────────────┘
```

**What runs where.** The firmware programs and their MQTT broker run in a
Docker container started from the `blucy-firmware-baseline` image; it behaves
like a separate small computer with no network. Gazebo, the bridges and the
ground station run directly on the Linux host. The firmware folder is lent to
the container read-only for each run; the container is deleted when the run
ends.

**Where things are**

| Path | Contents |
| --- | --- |
| `launch_gazebo.sh` | Start Gazebo (server, window, or both); `BLUCY_WORLD` selects another world file |
| `firmware_runtime/run_closed_loop.sh` | Start everything; `closed_loop.sh` runs inside Docker |
| `firmware_runtime/Dockerfile` | Recipe for the `blucy-firmware-baseline` image |
| `firmware_runtime/plot_run.py` | Plot a finished run (`run_plot.png` in the run's log folder) |
| `firmware_runtime/run_orientation_bridge_probe.sh` | Combined sensor check; `orientation_bridge_probe.sh` runs inside Docker |
| `firmware_runtime/benchmark_load.sh` | Measure whether Gazebo keeps real time with windows open |
| `firmware_runtime/physics_step_compare.sh`, `.py` | Compare two physics step sizes with identical thruster inputs |
| `firmware_runtime/list_firmware_inputs.py` | List every topic the firmware reads, from its source |
| `firmware_runtime/full_stack.sh` | Interactive shell in a container with the firmware mounted (uses the local `blucy-firmware-learning` image, which has no recipe in this repository) |
| `run_ground_station.sh` | Start the ground station |
| `mqtt_bridge/` | `sensor_bridge.cc` (all sensors), `thruster_bridge.cc`, conversions (`*_message.cc`), firmware clock gate (`firmware_clock.cc`); unit tests in `mqtt_bridge/tests/` |
| `gazebo/` | World, URDF, meshes, plugin source, Gazebo tests |
| `firmware/` | Vehicle firmware: private Git submodule (`sivakumarmallipeddi/blucy_firmware`) |
| `FIRMWARE_INTERFACE.md` | Every topic the firmware needs and who provides it (vehicle, simulation) |
| `ALTITUDE_ROUTER_ISSUE.txt` | Firmware defect report for the altitude router |
| `config/mqtt_topic_catalog.csv` | Inventory of 657 firmware topic names |
| `archive/` | Superseded tools, not maintained |
| `logs/` | Run logs (not in Git) |
| `LICENSE`, `NOTICE` | Apache-2.0 for this repository; the firmware is not covered |

---

## 3. Quick start

After the [setup](#4-setup), from the repository folder:

```bash
# 1. Simulation with the Gazebo window, open for the ground station, until Ctrl+C
bash firmware_runtime/run_closed_loop.sh --realtime --gui --hmi --duration 0

# 2. In a second terminal: the ground station (targets, controllers on/off)
./run_ground_station.sh

# 3. After the run: plot it (saved as run_plot.png in the run's log folder)
python3 firmware_runtime/plot_run.py
```

| Option | What it does |
| --- | --- |
| `--realtime` | Required: lets the firmware use real-time scheduling, as on the vehicle ([5.5](#55-what---realtime-grants)) |
| `--gui` | Open the Gazebo window to watch the vehicle; leave it out to run headless (lighter) |
| `--hmi` | Open the simulation's MQTT broker on `127.0.0.1:1883`, so the ground station can connect |
| `--duration SECONDS` | How long to run; `0` = until Ctrl+C (default 300) |
| `--all-firmware` | Also start the programs the vehicle does not run (altitude, vertical-speed and horizontal controllers, the other filters and routers); default is the vehicle's own set |
| `--use-running-gazebo` | Use a Gazebo you already started yourself |

Ctrl+C stops everything: thrusters to 0 first, then bridges, firmware and
Gazebo. Closing the Gazebo window does not stop the run.

---

## 4. Setup

### 4.1 Requirements

- Linux (developed on Ubuntu 22.04)
- Gazebo Fortress (`ignition-gazebo6`, `ignition-transport11`,
  `ignition-msgs8`) with development packages
- CMake, a C++17 compiler, `libmosquitto-dev`, Mosquitto clients
- Docker
- Python 3 with matplotlib (for plots)
- Java 11 or newer (for the ground station)
- The firmware submodule in `firmware/`: it is private; request access as
  described in the [README](README.md#getting-the-code), then
  `git submodule update --init`. Another location can be set with
  `BLUCY_FIRMWARE_DIR`.

### 4.2 Gazebo plugins

```bash
cmake -S gazebo/plugins -B gazebo/plugins/build
cmake --build gazebo/plugins/build -j4
cmake --install gazebo/plugins/build --prefix "$PWD/gazebo/plugins"
```

The libraries go to `gazebo/plugins/lib/`; `launch_gazebo.sh` sets the search
paths. Rebuild and install after editing plugin source. Plugin parameters are
set in the URDF and need no rebuild. More detail:
[gazebo/plugins/README.md](gazebo/plugins/README.md).

### 4.3 Bridges

```bash
cmake -S mqtt_bridge -B mqtt_bridge/build
cmake --build mqtt_bridge/build -j4
ctest --test-dir mqtt_bridge/build --output-on-failure   # unit tests
```

### 4.4 Firmware programs

```bash
make -C firmware/rob/Roboworld/sushidrop -j8
```

Builds every Roboworld program (Clock, routers, filters, controllers, NGC,
ThrustMapping) from source. The device drivers in `firmware/rob/bin/` are
used as provided.

### 4.5 Docker image

```bash
docker build -t blucy-firmware-baseline firmware_runtime
```

The image is Ubuntu 22.04 plus the Mosquitto broker and client libraries. The
firmware is not inside it: every run mounts `firmware/` read-only.

### 4.6 MQTT port 1883

The ground station connects to the simulation's broker on TCP port **1883**,
which `run_closed_loop.sh --hmi` opens on `127.0.0.1` only. The script refuses
to start while something else uses 1883, typically a system Mosquitto
service. Move that one to another port (needs sudo):

```bash
sudo bash -c 'printf "listener 1885 localhost\nallow_anonymous true\n" > /etc/mosquitto/conf.d/blucy-port.conf'
sudo systemctl restart mosquitto
```

Undo: `sudo rm /etc/mosquitto/conf.d/blucy-port.conf && sudo systemctl restart mosquitto`.

### 4.7 Ground station

`sushidrop.jar` is the vehicle's Java command program: sensor routing,
controller start/stop and gains, filter parameters, path following, device
power. It is vendor software and not in this repository; place it in
`ground_station/` (ignored by Git). Its `topics.cfg` must point every broker
address at `127.0.0.1`, so it can only reach the simulation, never the
vehicle; `run_ground_station.sh` refuses to start otherwise.

The program's bundled 3D library has no Linux build, so the script loads
JOGL 2.0-rc11 (Java classes and Linux libraries from Maven Central) from
`ground_station/jogl-linux-2.0-rc11/` instead. Messages about missing
`*-natives-linux-amd64.jar` files are harmless.

---

## 5. Using the simulation

### 5.1 `run_closed_loop.sh`

```bash
bash firmware_runtime/run_closed_loop.sh --realtime [--gui] [--hmi] \
     [--duration SECONDS] [--all-firmware] [--use-running-gazebo] \
     [--open-loop-check | --heading-hold-check]
```

The options are listed in the [quick start](#3-quick-start); the two checks
are described in [7](#7-checks). With `--gui` the bridges accept a Gazebo
speed of 0.9–1.05 instead of 0.95–1.05 ([6.3](#63-timing-the-firmware-clock)).

What it does, in order:

1. Checks that the bridges, the firmware and the Docker image exist; refuses
   to start if another Gazebo is running.
2. Creates the log folder `logs/closed_loop-<time>/`.
3. Starts Gazebo headless and, with `--gui`, a separate window.
4. Starts the firmware container with the **vehicle's own program set**:
   Clock, ThrustMapping, NGC, five measure routers, Filter_Alt,
   Control_AngPos, Control_AngVel, Control_VerPos, the simulated drivers
   `mqtt_thrusters` and `mqtt_ana_dig_io`, and the broker. `--all-firmware`
   starts every Roboworld program except the Logger instead (all routers,
   filters and controllers, idle until started). The simulated sensor drivers
   are not started; the bridges replace them. All manual forces start at 0.
5. Starts the sensor and thruster bridges. Once sensor data reaches the
   firmware, switches the six thruster power lines on and waits for their
   status ([6.4](#64-thruster-bridge)).
6. Watches every process; if any exits, everything stops.
7. On exit or Ctrl+C: all controllers off and forces 0, the thruster bridge
   stops first (publishes 0 rpm), then the other bridges, the container and
   Gazebo.

No controller runs until it is started, from the ground station or by a check.

### 5.2 Driving with the ground station

Start the simulation with `--hmi`, then `./run_ground_station.sh`. A
controller follows a target only while it is **running**: setting a target
alone does nothing. Set the target first, then start the controller, so it
never chases a stale target.

**Depth autopilot**

1. In the position panel, type the depth in **z** (metres, positive down) and
   press **SET**. This sends `NGC/pose/z/manual`. (The **fw** box is a manual
   vertical *force*, not a depth.)
2. Turn the **VER** knob in the automatic-mode panel to **POS**. It starts the
   depth controller (`controls/vertical/position/execution/command` `2`);
   **ALT** starts the altitude controller instead (needs `--all-firmware`),
   **MAN** stops both.
3. The controller status changes to 3 (running) and the vehicle moves to the
   depth.

**Heading autopilot**

1. Type the heading in **psi** and press **SET** (`NGC/pose/psi/manual`).
2. Start the **angular velocity** (yaw-rate) controller, then the **angular
   position** (heading) controller. With both running, heading control is a
   cascade: the heading error sets a yaw-rate target and the yaw-rate
   controller sets the torque. With the heading controller alone, the heading
   error drives the torque directly.

**Manual forces.** With the controllers off, the force boxes (`fu`, `fv`,
`fw`, `tr`) push the vehicle directly. **Thruster power:** switching a
thruster's power off stops it in Gazebo.

The ground station does not send sensor choices
(`sensors/measures/*/sensor`) or gain changes.

### 5.3 Logs, live messages and plots

Each run folder `logs/closed_loop-<time>/` contains:

- `logs/topics.log`: every MQTT message (`topic value timestamp valid [std]`)
- `logs/<Program>.log`: output of each firmware program
- `sensors.err`, `thruster.err`: bridge state changes, for example
  "holding samples: Gazebo speed 0.91 outside 0.95-1.05"; `sensors.out` and
  `thruster.out` list what was published
- `gazebo.log`, `gazebo_gui.log`

```bash
python3 firmware_runtime/plot_run.py                      # newest run
python3 firmware_runtime/plot_run.py logs/closed_loop-<time>
```

The plot shows depth and heading with their targets, roll and pitch, forces,
the six thruster commands, which controllers ran, and how many depth samples
reached the firmware each second (0 = held back, see
[6.3](#63-timing-the-firmware-clock)).

Live, during a run:

```bash
mosquitto_sub --unix logs/closed_loop-<time>/mqtt.sock -v -t 'NGC/pose/#' -t 'NGC/force/#'
mosquitto_sub -h 127.0.0.1 -p 1883 -v -t '#'     # only with --hmi
```

### 5.4 Gazebo alone

```bash
bash ./launch_gazebo.sh -s -r --headless-rendering   # server only, running
bash ./launch_gazebo.sh -g                           # window for a running server
```

Without `-r`, Gazebo starts paused.

### 5.5 What `--realtime` grants

The firmware programs run their main loops as real-time threads; without
permission they fail with `RobotThread::create - thread create error`. The
container therefore gets `SYS_NICE` as root **inside the container**, limited
to:

- one CPU core and a 0.25 CPU quota;
- `rttime` 100 ms: a real-time thread is stopped after 100 ms of
  uninterrupted CPU time;
- no network (or only `127.0.0.1:1883` with `--hmi`), a read-only file system,
  the firmware mounted read-only, no devices.

`SYS_NICE` can affect host scheduling; these limits reduce that risk. This is
a simulation setup, not a real-time performance test.

---

## 6. How it is built

### 6.1 Gazebo model and world

`gazebo/worlds/underwater.world` sets the physics (**2 ms step**, real-time
factor 1), the Gazebo systems (physics, scene broadcast at 30 Hz, IMU,
sensors with the ogre2 renderer, contact, link wrench), a flat seabed with its
top at `z = −40`, and includes `gazebo/urdf/blucy.urdf` at pose
`0 0 5 0.17 0 0`. The water surface is at `z = 10`, so the vehicle starts at
about 5 m depth with 50 m of water.

The URDF holds the hull and component links, the six propeller links and the
sensor mounts, and the model plugins (all in `gazebo/plugins/`):

| Plugin | What it models |
| --- | --- |
| `ApplyBuoyancySystem` | Constant upward force 2091.4 N at the centre of buoyancy (weight about 2093.7 N: slightly heavy) |
| `ApplyHydrodynamicSystem` | 6 × 6 added mass, Coriolis, linear and quadratic damping, at the vehicle's centre of gravity |
| `ApplyThrusterSystem` (× 6) | Propeller thrust and torque from rpm and inflow speed; 4:1 gearhead; first-order rpm response (12.5 ms); limits ±3000 motor rpm |
| `DepthSystem` | Depth at the miniSVS mount, **2 Hz** like the vehicle's miniSVS |
| `DvlSystem` | DVL from four lidar beams and the true velocity at the mount |

**Gazebo topics**

| Topic | Content |
| --- | --- |
| `/blucy/sensors/imu` | FOG mount IMU, 10 Hz, orientation relative to the world |
| `/blucy/sensors/microstrain/imu` | MicroStrain mount IMU, 10 Hz |
| `/blucy/sensors/depth` | `Double`, metres below the surface at the miniSVS mount (0 above it), 2 Hz |
| `/blucy/sensors/altimeter` | `LaserScan`, 11 × 11 rays over ±10° around straight down, 0.7–100 m, 10 Hz |
| `/blucy/sensors/dvl` | `Param`: `valid`, velocity and four beam ranges; 0.3–200 m, 2 Hz |
| `/blucy/thruster1/rpm`…`6/rpm` | `Double` motor rpm commands |
| `/world/underwater_world/stats` | Simulation time, real-time factor, paused |

**Sensor mounts** (relative to `base_link`, metres):

| Mount | x | y | z |
| --- | ---: | ---: | ---: |
| FOG | −0.202 | −0.012 | −0.126 |
| MicroStrain | 0.424 | 0.001 | 0.470 |
| miniSVS | 0.693 | 0.101 | −0.281 |
| Altimeter | −0.952 | 0.001 | −0.286 |
| DVL | −0.509 | −0.006 | −0.298 |

#### Altimeter (Tritech PA200)

Mounted vertically, looking straight down, like the device. The PA200 has a
20° conical beam and reports the nearest echo; the model casts 11 × 11 rays
over ±10° and the bridge keeps the rays inside the cone and reports the
nearest. So with the vehicle tilted less than 10°, a flat seabed gives the
vertical height, as on the device. Range 0.7–100 m, 1 mm resolution. The
model is geometric: no acoustics, noise or multipath.

#### DVL (Nortek DVL500)

Gazebo Fortress has no DVL sensor. `DvlSystem` uses a 2 × 2 lidar as four
beams, 25° from vertical in an X pattern (azimuths 45°, 135°, 225°, 315°),
bottom track 0.3–200 m, and the true link velocity at the mount. All four
returns are needed for a valid reading. The beams pass through the hull's
opening without touching it. No water track, acoustics or noise.

#### IMUs

The FOG IMU reports orientation relative to the world (an explicit world
reference; Gazebo's default would be relative to the start pose). Both IMUs
are ideal: no noise, bias or filtering.

### 6.2 Sensor bridge

`sensor_bridge` converts every sensor; options choose which:

```bash
mqtt_bridge/build/sensor_bridge --socket <broker-socket> [--clock simulation|firmware] \
  [--orientation] [--microstrain] [--altimeter] [--mini-svs] [--mini-ct] [--dvl]
```

Each sensor has its own unit-tested conversion (`*_message.cc`); the MQTT
connection, the firmware clock gate and shutdown are shared. The thruster
bridge is a separate program on purpose: a sensor problem must never take the
thrusters with it.

The bridge publishes `value timestamp valid` text payloads (QoS 1) to the
firmware's broker through a Unix socket, stops on malformed input or broker
failure, and fails after 30 s without Gazebo data. It replaces the vehicle's
sensor drivers, so no other publisher may use the same topics.

| Option | Gazebo input | MQTT output | Conversion |
| --- | --- | --- | --- |
| `--orientation` | `/blucy/sensors/imu` | `ib_ins/roll`, `pitch`, `heading` | degrees; roll = −Gazebo roll, pitch = +Gazebo pitch, heading = −Gazebo yaw in [0, 360) |
| `--microstrain` | `/blucy/sensors/microstrain/imu` | `us_imu/scaledGyroX`, `Y`, `Z` | rad/s; X = −wx, Y = +wy, Z = −wz (each the rate of the matching angle) |
| `--altimeter` | `/blucy/sensors/altimeter` | `pa200/range` | metres, 3 decimals; nearest echo inside the 20° cone; no echo → `0 timestamp 0` |
| `--mini-svs` | `/blucy/sensors/depth` | `miniSVS/pressure`, `miniSVS/soundSpeed` | dbar = `10.13 + 1025 · 9.80665 · depth / 10000`; sound speed 1509.046 m/s |
| `--mini-ct` (needs `--mini-svs`) | (same) | `miniCT/temperature`, `conductivity` | fixed 14.437 and 44.980, with each depth sample |
| `--dvl` | `/blucy/sensors/dvl` | `sensors/DVL/surge`, `sway` | m/s; surge = sensor X, sway = −sensor Y; invalid → `0 timestamp 0` |

**Conventions** used by the simulation: world +X north, +Y west, +Z up;
vehicle +X forward, +Y left, +Z up; heading clockwise from world +X. The
firmware uses forward-right-down; the conversions above translate.

### 6.3 Timing: the firmware clock

The firmware keeps time by the wall clock: its `Clock` program publishes
`clock/timestamp` (ms) every 100 ms, and every controller computes on its own
100 ms timer. It cannot be paused or stepped together with Gazebo, so the
simulation is **real-time paced**, not lockstep: Gazebo runs at real-time
speed, and the bridges stamp every sensor message with the latest firmware
clock value (`--clock firmware`).

A sample is **held back** (not sent) while:

- the firmware clock has not started, has stalled for over 1 s, or restarted;
- Gazebo is paused, its statistics are missing, or its speed is still being
  measured after start;
- Gazebo's speed is outside the allowed range (0.95–1.05, or 0.9–1.05 with the
  window open).

This keeps the firmware from acting on data from a simulation that runs at the
wrong speed. The bridges resume by themselves and log each change on stderr.
Code: `mqtt_bridge/firmware_clock.{hh,cc}`. The 2 ms physics step leaves
enough headroom for the Gazebo window and the ground station on a laptop; if
"holding samples" keeps appearing, run headless or close other heavy
programs.

### 6.4 Thruster bridge

`thruster_bridge` subscribes to `thrusters/VelocityReference1`–`6` and
publishes motor rpm on `/blucy/thrusterN/rpm`. The value is the motor rpm
command (ThrustMapping sends `3000 · force% / 100`). Like the vehicle's
`mqtt_thrusters` driver it truncates to an integer and ignores values outside
[−4500, 4499]; accepted values are clamped to ±3000.

| Channel | Firmware | Gazebo | Sign | Positive command means |
| --- | --- | --- | --- | --- |
| 1 | HR | thruster2 (starboard) | −1 | aft thrust |
| 2 | HL | thruster1 (port) | −1 | forward thrust |
| 3 | VF | thruster3 | −1 | upward thrust |
| 4 | VR | thruster4 | −1 | upward thrust |
| 5 | BOW | thruster5 | −1 | port force |
| 6 | STERN | thruster6 | −1 | port force |

With this table, positive `fu`, `fv`, `fw`, `tr` move the vehicle forward,
starboard, down and clockwise, as the firmware intends.

**Power.** A thruster runs only while its power status is 1: channel N follows
`ana_dig_io/DI0(N−1)` (HR DI00, HL DI01, VF DI02, VR DI03, BOW DI04, STERN
DI05), which the simulated `mqtt_ana_dig_io` sets when `ana_dig_io/DO00`–`DO05`
are switched. Without power the bridge sends 0 rpm but remembers the last
command. `--ignore-power` disables this.

**Safety.** 0 rpm on all channels at start; a channel with no message for
0.5 s is set to 0; a rejected payload keeps the last command; on disconnect,
SIGINT or SIGTERM all channels go to 0.

### 6.5 Firmware side

- **Payloads:** doubles `value timestamp valid std`; integers (commands,
  statuses) `value timestamp valid`.
- **Routers** (`MeasureRouting_*`) turn sensor topics into `NGC/pose/*` and
  `NGC/velocity/*`. Each picks its source from a selector topic
  `sensors/measures/<quantity>/sensor`; for example horizontal velocity starts
  on GPS-AHRS and switches to the DVL with `2`. Details:
  [FIRMWARE_INTERFACE.md](FIRMWARE_INTERFACE.md).
- **NGC** copies, for each axis, the running controller's `automatic` value,
  otherwise the `manual` value, into the reference.
- **Controllers** start with `2 0 1` and stop with `0 0 1` on
  `controls/<loop>/execution/command`; status 3 means running. Position
  controllers (heading, depth) feed a velocity controller when it runs
  (cascade), otherwise they set the force directly.
- **ThrustMapping** limits forces to ±100 % and outputs
  `thrusters/VelocityReference1`–`6` every 100 ms.
- **Program set:** by default the simulation runs exactly the programs the
  vehicle's start script runs (without the Logger). `--all-firmware` adds the
  rest.

---

## 7. Checks

Ways to confirm an installation works, or that a change did not break
anything.

| Check | Command | What it confirms |
| --- | --- | --- |
| Unit tests | `ctest --test-dir mqtt_bridge/build --output-on-failure` | Every bridge conversion gives the exact expected output (no Gazebo, MQTT or Docker needed) |
| Combined sensor check | start `launch_gazebo.sh -s -r --headless-rendering`, then `bash firmware_runtime/run_orientation_bridge_probe.sh --with-microstrain --firmware-clock --realtime` | Each sensor reaches the firmware's routers with the right value and a firmware clock timestamp |
| Open-loop check | `bash firmware_runtime/run_closed_loop.sh --realtime --open-loop-check` | A manual yaw force turns the vehicle clockwise and a heave force moves it down, through the whole firmware chain |
| Heading-hold check | `bash firmware_runtime/run_closed_loop.sh --realtime --heading-hold-check` | The heading controller closes the loop on a 0.5 rad step |
| Thruster directions | `python3 -B gazebo/test_thruster_directions.py --rpm 2000` | Each Gazebo thruster pushes in the direction the table in [6.4](#64-thruster-bridge) assumes |
| Physics step | `bash firmware_runtime/physics_step_compare.sh 0.001 0.002` | Two step sizes give the same motion for identical thruster inputs |
| Real-time speed | `bash firmware_runtime/benchmark_load.sh gui+gs` | Gazebo keeps real time with the window and ground station open; no samples held back |

The open-loop and heading-hold checks print PASS or FAIL. The heading-hold
check uses the configured gains in force mode, which hold the heading with an
oscillation of about ±0.15 rad; it fails its strict settling criterion until
the gains are tuned.

---

## 8. Limitations

**Simulation**
- Real-time paced, not lockstep; with the window open the firmware clock may
  run up to 10 % ahead of the simulation.
- Sensors are ideal (no noise, bias or failures); frames and signs are
  simulation conventions, not a verified device calibration.
- The water surface is not modelled for buoyancy: above `z = 10` the depth
  reads 0 but buoyancy does not decrease.
- The DVL is modelled with its X axis forward; vehicle data suggests the real
  DVL is turned about 45°, not yet confirmed. Its 2 Hz rate is a placeholder.
- Gazebo thrust is asymmetric (reverse up to about 30 % different).
- The thruster bridge's watchdog and zero-on-exit do not exist on the vehicle.

**Firmware** (reported, not changed by the simulation)
- The altitude router uses roll twice (`range · cos(roll)²`):
  [ALTITUDE_ROUTER_ISSUE.txt](ALTITUDE_ROUTER_ISSUE.txt).
- The angular router takes both roll and pitch rate from gyro X.
- On the vehicle nothing publishes `sensors/DVL/*`, and nothing switches the
  horizontal-velocity router to the DVL.
- The vertical-velocity router is not in the vehicle's program set, so the
  depth controller has no vertical-speed (damping) input.
- GPS/USBL position underwater is not available.

---

## 9. Troubleshooting

| Symptom | Cause and fix |
| --- | --- |
| `Unable to load plugin …lib*.so` | Plugins not built or installed ([4.2](#42-gazebo-plugins)); start Gazebo with `launch_gazebo.sh` |
| `A Gazebo is already running` | Stop the other Gazebo (Ctrl+C or close its window), or use `--use-running-gazebo` |
| `Port 1883 is in use` | A system Mosquitto uses 1883 ([4.6](#46-mqtt-port-1883)) |
| `Firmware checkout missing` | Initialise the submodule (`git submodule update --init`) or set `BLUCY_FIRMWARE_DIR` |
| Bridges log `holding samples: Gazebo speed … outside …` | Gazebo too slow: run headless (no `--gui`) and close other heavy programs |
| A target is set but the vehicle does not move | The controller is not running: start it ([5.2](#52-driving-with-the-ground-station)) |
| `RobotThread::create - thread create error` | Firmware started without real-time permission; use `--realtime` |
| A check times out with Gazebo paused | Start Gazebo with `-r` |
| Bridges log `MQTT broker disconnected` at the end of a check | The firmware container (with its broker) finished first; thrusters were already set to 0 |
| Cannot delete files in an old log folder | Created by root in the container: `docker run --rm -v <folder>:/d --entrypoint rm blucy-firmware-baseline -rf /d/logs` |
