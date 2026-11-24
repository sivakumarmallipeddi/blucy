# Workflow A: Gazebo + MQTT + Firmware (No ROS2)

**Complete guide for the independent Blucy AUV simulation workflow without ROS2 dependency.**

---

## 📋 Quick Navigation

| Need | Go Here |
|------|---------|
| **Quick start (5 min)** | [Quick Start](#-quick-start) |
| **Build plugins** | [Build Instructions](#-build-plugins) |
| **Understand architecture** | [Architecture](#-architecture) |
| **Troubleshoot** | [Troubleshooting](#-troubleshooting) |
| **Plugin details** | `gazebo/plugins/README.md` |
| **Full plugin guide** | `gazebo/plugins/STRUCTURE.md` |

---

## 🚀 Quick Start

Commands below assume the workspace root unless stated otherwise.

### Launch Simulation (5 seconds)

```bash
bash ./launch_gazebo.sh
```

Should display Blucy AUV with active physics (buoyancy, hydrodynamics, thrusters).

### Rebuild Plugins (2 minutes)

```bash
cmake -S gazebo/plugins -B gazebo/plugins/build
cmake --build gazebo/plugins/build -j4
cmake --install gazebo/plugins/build --prefix "$PWD/gazebo/plugins"
```

---

## 🏗️ Architecture

### Directory Structure

```
blucy_mqtt_gazebo_ws/
├── gazebo/
│   ├── urdf/
│   │   └── blucy.urdf                    ← Model definition + plugin references
│   ├── worlds/
│   │   └── underwater.world              ← Simulation configuration
│   ├── meshes/                           ← 3D mesh files
│   └── plugins/
│       ├── src/                          ← Source code (editable)
│       │   ├── physics/
│       │   │   ├── ApplyBuoyancySystem.cc/hh
│       │   │   ├── ApplyHydrodynamicSystem.cc/hh
│       │   │   ├── ApplyThrusterSystem.cc/hh
│       │   │   └── ModelCenterOfMass.hh
│       │   └── sensors/
│       │       ├── DepthSystem.cc
│       │       └── DvlSystem.cc
│       ├── lib/                          ← Compiled binaries (auto-generated)
│       │   ├── libApplyBuoyancySystem.so
│       │   ├── libApplyHydrodynamicSystem.so
│       │   ├── libApplyThrusterSystem.so
│       │   ├── libDepthSystem.so
│       │   └── libDvlSystem.so
│       ├── build/                        ← Build artifacts (temporary)
│       ├── CMakeLists.txt                ← Build configuration
│       ├── README.md                     ← Quick reference
│       └── STRUCTURE.md                  ← Detailed guide
└── WORKFLOW_A_GUIDE.md                   ← You are here
```

### Key Components

#### **Physics and Sensor Plugins** (in `gazebo/plugins/`)

| Plugin | Purpose | Input | Output |
|--------|---------|-------|--------|
| **libApplyBuoyancySystem.so** | Buoyancy force | Model properties | Upward force = ρgV |
| **libApplyHydrodynamicSystem.so** | Water drag & added mass | Velocity | Drag forces opposing motion |
| **libApplyThrusterSystem.so** | Thruster actuation | Gazebo Transport RPM commands | Thrust forces from 6 thrusters |
| **libDepthSystem.so** | Ideal depth | World pose, surface height | Gazebo Transport depth |
| **libDvlSystem.so** | Ideal DVL | Beam ranges, link velocity | Gazebo Transport validity and velocity |

#### **URDF Model** (`gazebo/urdf/blucy.urdf`)

Defines:
- Robot links (body, thrusters)
- Joints (fixed connections)
- **Plugin references** by library name; the launcher sets the search path.

Gazebo uses this to:
1. Build the model
2. Load plugins at startup
3. Connect physics callbacks

#### **World File** (`gazebo/worlds/underwater.world`)

Defines:
- Physics engine settings (gravity, timestep)
- Lighting and rendering
- Plugins to load globally (not in URDF)

---

## 🔄 Build Plugins

### Prerequisites

```bash
sudo apt-get install -y cmake libignition-gazebo6-dev libignition-math6-dev
```

### Build Steps

#### **1. Configure with CMake**
```bash
cmake -S gazebo/plugins -B gazebo/plugins/build
```

CMake will:
- Find Ignition Gazebo 6 and Math 6
- Configure build rules
- Create Makefile in `build/`

#### **2. Compile**
```bash
cmake --build gazebo/plugins/build -j4
```

Compilation output:
```
[ 16%] Building CXX object CMakeFiles/libApplyBuoyancySystem.dir/src/physics/ApplyBuoyancySystem.cc.o
[ 33%] Building CXX object ...
[ 66%] Linking CXX shared library lib/libApplyBuoyancySystem.so
[ 83%] Built target libApplyBuoyancySystem
...
[100%] Built target libApplyThrusterSystem
```

#### **3. Install Binaries**
```bash
cmake --install gazebo/plugins/build --prefix "$PWD/gazebo/plugins"
```

This copies compiled `.so` files from `build/lib/` to `lib/` where Gazebo expects them.

### Rebuild After Editing

If you modify `src/physics/ApplyBuoyancySystem.cc`:

```bash
cmake --build gazebo/plugins/build -j4
cmake --install gazebo/plugins/build --prefix "$PWD/gazebo/plugins"
```

---

## 🔧 Customization

### Edit a Plugin

1. Open source file: `gazebo/plugins/src/physics/ApplyBuoyancySystem.cc`
2. Modify physics equations or parameters
3. Rebuild using the instructions above.
4. From the workspace root, test: `bash ./launch_gazebo.sh`

### Add a New Plugin

1. Create `.cc` and `.hh` in `gazebo/plugins/src/physics/` or `gazebo/plugins/src/sensors/`
2. Add to `CMakeLists.txt`:
   ```cmake
   add_library(libMyNewPlugin SHARED src/physics/MyNewPlugin.cc)
   target_link_libraries(libMyNewPlugin ignition-gazebo6::ignition-gazebo6 ignition-math6::ignition-math6)
   ```
3. Add a `<plugin>` tag in `gazebo/urdf/blucy.urdf` using its library filename.
4. Rebuild and install using the instructions above.

### Change Physics Parameters

Look for configuration in URDF `<plugin>` tags:

```xml
<plugin name="blucy_plugins::ApplyBuoyancySystem" filename="libApplyBuoyancySystem.so">
    <force>0 0 2091.4</force>
</plugin>
```

Restart simulation to apply changes (no rebuild needed).

---

## 🧪 Verification

### Check Build Success
```bash
# Should show all four .so files
ls -lh ./gazebo/plugins/lib/*.so
```

Output:
```
-rw-r--r-- 1 siva siva 1.9M libApplyBuoyancySystem.so
-rw-r--r-- 1 siva siva 2.9M libApplyHydrodynamicSystem.so
-rw-r--r-- 1 siva siva 2.5M libApplyThrusterSystem.so
```

### Check Plugin Dependencies
```bash
ldd ./gazebo/plugins/lib/libApplyBuoyancySystem.so
```

Should show:
```
    libignition-gazebo6.so.6 => /usr/lib/...
    libignition-math6.so.6 => /usr/lib/...
    libc.so.6 => /lib64/...
```

### Test Simulation
```bash
bash ./launch_gazebo.sh -s -r -v 3 --iterations 5
```

Should show Gazebo starting without errors.

---

## 🐛 Troubleshooting

### "Cannot find plugin file"
**Symptom**: `Error: Unable to load plugin ...libApplyBuoyancySystem.so`

**Solution**:
1. Check URDF path is correct: `grep libApply ./gazebo/urdf/blucy.urdf`
2. Verify file exists: `ls ./gazebo/plugins/lib/`
3. Launch with `bash ./launch_gazebo.sh` so Gazebo receives the plugin search path.

### "Symbol not found in plugin"
**Symptom**: `symbol lookup error`

**Solution**:
1. Plugin was built against different Ignition version
2. Rebuild:
   ```bash
   cmake -S gazebo/plugins -B gazebo/plugins/build
   cmake --build gazebo/plugins/build -j4
   cmake --install gazebo/plugins/build --prefix "$PWD/gazebo/plugins"
   ```

### "CMake cannot find Ignition packages"
**Symptom**: `Could not find ignition-gazebo6`

**Solution**:
```bash
# Install development packages
sudo apt-get install -y libignition-gazebo6-dev libignition-math6-dev

# Try CMake again
cmake -S gazebo/plugins -B gazebo/plugins/build
```

### "Build directory too large"
**Symptom**: `build/` directory is several GB

**Solution** (safe to delete):
```bash
cd ./gazebo/plugins
rm -rf build/
# Rebuild when needed: mkdir -p build && cd build && cmake .. && make
```

---

## 📚 Documentation Structure

**Keep this hierarchy in mind:**

```
WORKFLOW_A_GUIDE.md                    ← You are here (START HERE)
├─ Quick overview of everything
├─ Build instructions
├─ Troubleshooting
└─ Points to detailed guides

gazebo/plugins/README.md               ← Plugin quick start
├─ Build steps
├─ Directory structure
└─ Common tasks

gazebo/plugins/STRUCTURE.md            ← Plugin deep dive
├─ Professional architecture
├─ Build system design
├─ Development workflow
└─ Full troubleshooting
```

**When to use each:**
- **New to this?** → Start with `WORKFLOW_A_GUIDE.md` (this file)
- **Need to build?** → Follow `gazebo/plugins/README.md`
- **Want details?** → Read `gazebo/plugins/STRUCTURE.md`

---

## Workflow A plan and progress

The firmware checkout is an independent Git repository inside this workspace:
`firmware/` (upstream
[SW-Simulator-Blucy](https://github.com/MaxPrandtl/SW-Simulator-Blucy)).
It was cloned from the existing sibling checkout at commit `d0a640c8`; the
original remains in place and no firmware source was changed. The workspace
is a local Git repository (no remote). `firmware/` is excluded by
`.gitignore`, so it is not a submodule and is not included when sharing the
workspace.
Workflow B remains independent.

| Step | Status | Evidence / next action |
|------|--------|------------------------|
| Gazebo world and plugins | Tested | Model loads; thrusters 1 and 2 were manually commanded. |
| Firmware checkout and inventory | Done | Separate checkout obtained; controller C++ source and precompiled MQTT drivers exist. |
| Isolated firmware | Tested | Full upstream MOD driver/controller set ran in a bounded container and published MQTT messages. |
| MQTT protocol discovery | In progress | Topic inventory and initial sensor-routing analysis completed; units and thruster mapping need verification. |
| MQTT–Gazebo bridge | In progress | Sensor bridges done (altimeter, FOG, miniSVS, DVL, miniCT, gyro). [Thruster command bridge](#thruster-command-bridge) implemented and unit-tested, channel table measured in Gazebo; closed loop with the firmware not yet run. |
| Sensors and closed-loop tests | In progress | The Gazebo world publishes ideal IMU, depth, altimeter and DVL readings; firmware feedback and closed-loop tests remain. |

### Firmware baseline

`firmware_runtime/run_baseline.sh` builds a small Ubuntu 22.04 Docker image
and starts a temporary, network-isolated container with a private Mosquitto
broker, MQTT monitor, firmware clock and simulated thruster driver. The checkout
is mounted read-only; no host broker, devices, network interfaces or firmware
files are modified. It does not run the upstream startup script or the complete
firmware stack.

```bash
bash firmware_runtime/run_baseline.sh
```

By default the checkout is `firmware/`. If it is elsewhere, set
`BLUCY_FIRMWARE_DIR` to its location before running the command. Docker and
access to its daemon are required; building the image requires network access.

The default test remains unprivileged and currently fails when the binaries
request real-time scheduling. To opt in to the bounded test that was approved
for this session:

```bash
bash firmware_runtime/run_baseline.sh --realtime
```

This mode grants `SYS_NICE` to a root user **inside the container**, pins the
test to one CPU, sets a 100 ms real-time CPU-time limit and a 20-second
wall-clock limit, and uses temporary priority-1 copies of the `.par` files.
Ordinary processes also have a CPU quota. `SYS_NICE` can affect host scheduling;
the real-time CPU-time limit is not a wall-clock limit, and the CPU quota does
not guarantee a limit on real-time threads. `SYS_NICE` also allows a process to
exceed the configured real-time priority limit. Do not use this mode without
understanding those risks on a shared system. This is a reduced-priority
simulation test, not a validation of real-time performance.

The test ran for five seconds and observed `clock/timestamp` and
`thrusters/EnableStatus1` through `6`; it checks for each topic. For example,
`thrusters/EnableStatus1` emitted `0 0 1`. The meaning of the payload fields
is not yet established. No command was sent and no controller, IMU or Gazebo
bridge was tested.

### Firmware-only full-stack test

From the workspace root, with Docker available:

```bash
bash firmware_runtime/run_full_stack.sh --realtime
```

This runs the components selected by the upstream `sushidrop_start_MOD.sh`:
seven simulated MQTT drivers and twelve controller/clock processes, plus a
private Mosquitto broker and subscriber. It uses `Clock.out` as the sole clock
publisher, as the upstream MOD scripts do. The firmware checkout is mounted
read-only, and executable files and configurations are copied to temporary
container storage. Driver configurations are checked for simulation mode and
their temporary priorities set to 1; temporary controller broker addresses
are set to `127.0.0.1`. Nothing is installed into the host firmware checkout.

The test prints process status and each observed topic with its message count
and first payload. It checks representative topics from the drivers and
controllers and all six thruster status and velocity-reference topics. A
successful bounded test observed 135 distinct topics, including `us_imu/`,
`ib_ins/`, `miniCT/`, `miniSVS/`, `pa200/`, `ana_dig_io/`, `NGC/`, `controls/`,
`filters/`, `sensors/`, `clock/` and `thrusters/`. Counts and sensor values can
vary. These are firmware simulation values, not Gazebo sensor feedback.
Publication and process liveness alone do not prove that controls or navigation
work correctly. The first observed velocity references were zero; their
payload fields, units and mapping to Gazebo remain unverified.

**Scheduling and isolation:** this explicit opt-in grants `SYS_NICE` to root
inside a network-isolated container, with no host device mounts. The test is
pinned to one CPU and has a 100 ms continuous real-time CPU-time limit and a
20-second wall-clock timeout. Controllers request compiled real-time priorities
around 60–80, unlike the priority-1 driver configurations. `SYS_NICE` can
override the configured real-time priority limit; real-time threads that block
can reset their CPU-time limit, and the ordinary CPU quota does not reliably
limit real-time threads. These safeguards do not eliminate host scheduling
risk on a shared system. This is a short test, not a production or
real-time-performance validation. The broker is inaccessible from the host;
the output is printed at the end, not streamed to MQTT Explorer.

Set `BLUCY_FIRMWARE_DIR` if the checkout is elsewhere. The included executables
are x86-64 binaries; editing controller source does not automatically rebuild
them. A controller build workflow still needs investigation. The runtime
does not launch Gazebo or provide an MQTT–Gazebo bridge.

### Topic inventory and sensor candidates

[The topic catalog](config/mqtt_topic_catalog.csv) combines a bounded
firmware-only capture from 2026-11-19 with topic names in all 23 controller
`robots/sushidrop/config/topics.cfg` files at firmware commit `d0a640c8`.
It contains 657 distinct names: 135 appeared in the capture, and 29 of those
were not present in the controller configuration files. The capture ran the
MOD process set above for eight seconds; a zero observed count means only
that a topic was not published during that run, not that it is unused.
Configuration entries include components not started by the MOD launcher.
Names shown for configured-only topics are raw configuration values, not proof
that a process publishes or subscribes to them; prefixes or other modes can
change actual topic names. The catalog does not cover every possible firmware
mode, external client or topic generated dynamically by binary-only drivers.

The columns are the topic name, a **name-based candidate category**, whether
it appeared in controller configurations, the captured publication count,
and matching configuration keys. Categories are for navigation, not a verified
protocol specification or a list of mandatory sensors. For example, `NGC/`
and `controls/` are control/navigation topics, not physical sensors, and
`sensors/measures/` configures routing rather than providing a measurement.

To refresh the inventory, run the bounded test (with the scheduling risks
above), then generate the catalog only if the test succeeds:

```bash
bash firmware_runtime/run_full_stack.sh --realtime > firmware_runtime/topic-capture.log &&
  python3 firmware_runtime/catalog_topics.py firmware_runtime/topic-capture.log \
    --output config/mqtt_topic_catalog.csv
```

The `.log` file contains sample simulated payloads and may be deleted after
the catalog is generated. `--firmware` selects another checkout for the
catalog command; use the same checkout as `BLUCY_FIRMWARE_DIR` for the test.

The following are candidates for later firmware integration, based on the
controller source and configuration—not yet a validated sensor specification:

| Function | Firmware inputs / source evidence | Initial simulation investigation |
|----------|-----------------------------------|-------------------------------|
| Orientation | `ib_ins/roll`, `pitch`, `heading`; angular routing source initially selects FOG. `us_imu/roll`, `pitch`, `yaw` is another option. | IMU/orientation; confirm frames, angles, timestamps and whether both devices are needed. |
| Horizontal position and velocity | `us_imu/latitude`, `longitude`; velocity routing also subscribes to `us_imu/northVelocity`, `eastVelocity`, speed and course, or DVL alternatives. Source initially selects GPS-AHRS. | Define a local/geographic origin and underwater availability. The velocity topics were not observed in the capture. |
| Vertical position | `miniSVS/pressure`; vertical routing initially selects CTD and subtracts `10.13` before assigning the raw value. | Pressure/depth model; determine actual units, the offset's meaning, water surface and vertical conventions before conversion. |
| Altitude | `pa200/range`; altitude routing initially selects the PA200 input (the code calls its internal choice PA500). | Downward range/altimeter; requires a seafloor and a validated range convention. |
| Horizontal velocity / altitude alternative | `sensors/DVL/surge`, `sway`, `altitude` are subscribed by routing source, but were not published in the capture. | DVL is an alternative, not proven necessary for the initial default routing. |
| Water properties | `miniCT/temperature`, `conductivity`, and `miniSVS/soundSpeed` were observed. | Environmental models only if the selected workflow consumes them. |
| Thruster actuation | `thrusters/VelocityReference1`–`6` were observed; config labels them HR, HL, VF, VR, BOW, STERN. `EnableCommand1`–`6` were configured but not observed. | Map physical positions and directions to Gazebo's six `/blucy/thrusterN/rpm` topics; verify units, enable state and a command-loss stop before connecting. |

**DVL and INS investigation:** The physical iXblue INS can fuse aiding data;
the existing Gazebo FOG bridge provides attitude only and does not simulate
that estimator. The alternative `ib_ins_src/udp_listener.cpp` decodes INS
output and can publish `ib_ins/input/dvlGroundSpeed*` fields. Those MQTT
messages are publications of decoded data, not evidence that publishing to
them feeds a DVL measurement into the INS. `go.sh` instead starts
`mqtt_ib_ins`, whose decompilation shows an orientation-oriented parser and a
timestamp subscription; do not assume the alternative publisher's topics
exist in that binary.

The horizontal-velocity router has a separate direct DVL input. In an isolated
test of the supplied binary, it started with sensor selection `1` (GPS-AHRS);
a DVL input produced no matching output during a 0.5-second observation. After
selecting `2` on `sensors/measures/horizontal_velocity/sensor`, inputs
`sensors/DVL/surge 1.25 503 1` and `sensors/DVL/sway -0.5 504 1` produced
`NGC/velocity/body/u/raw` and `/actual` of `1.25000000 503 1 0.00000000`
and `NGC/velocity/body/v/raw` and `/actual` of
`-0.50000000 504 1 0.00000000`, respectively. The timestamps are test
markers. This verifies a direct router path, not DVL-to-INS fusion, physical
axis signs, units, invalid-data behavior, or the real vehicle configuration.
The [topic catalog](config/mqtt_topic_catalog.csv) did not observe the
`sensors/DVL/*` topics in the prior bounded capture.

The user-supplied `log009.log` (outside this workspace) contains
`ib_ins/input/dvlGroundSpeed1/*`, `ib_ins/input/dvlWaterSpeed1/*`, and
`ib_ins/navigation/surge_speed` and `sway_speed`. No `sensors/DVL/*` or
horizontal-velocity sensor-selection messages were found in that file. This
supports the distinction between INS-reported aiding data and its navigation
outputs, but does not independently prove which measurements the estimator
accepted or identify the executable/configuration used for that recording.
In this checkout's router source the default horizontal-velocity input is
`us_imu` rather than `ib_ins/navigation/*`; the recording alone does not
establish that the controller consumes the INS estimates.

Routing defaults are taken from the checked-in source and may be changed at
runtime; confirm they match the supplied binaries. See the upstream
[angular](firmware/wsl-drone-home/rob/Roboworld/sushidrop/MeasureRouting_Ang/robots/sushidrop/ngc/measure_routing/main_measure_routing_ang.cpp),
[vertical](firmware/wsl-drone-home/rob/Roboworld/sushidrop/MeasureRouting_VerPos/robots/sushidrop/ngc/measure_routing/main_measure_routing_ver_pos.cpp),
and [altitude](firmware/wsl-drone-home/rob/Roboworld/sushidrop/MeasureRouting_Alt/robots/sushidrop/ngc/measure_routing/main_measure_routing_alt.cpp)
routers. The controller's
[DoubleVariable](firmware/wsl-drone-home/rob/Roboworld/sushidrop/ThrustMapping/generic/Variable.h)
serializes four fields in the order value, timestamp, valid, standard deviation;
that does not establish the units or prove that all binary drivers use the same
format. The thrust mapping source scales values to ±3000 but also contains a
voltage comment; do not assume these values are Gazebo RPM without a test.

### Isolated altitude router test

After building the `blucy-firmware-baseline` Docker image as described above,
run:

```bash
bash firmware_runtime/run_altitude_probe.sh
```

This starts only the supplied `MeasureRouting_Alt` binary and a local Mosquitto
broker in a bounded container with no network, devices, added capabilities or
real-time scheduling. It uses a read-only firmware checkout and a temporary
copy of the router configuration. It does not start Gazebo, drivers, other
controllers or a bridge.

The test publishes a range value of 10 with separately controlled roll and
pitch inputs in radians, then reads `NGC/pose/a/raw`. For the supplied binary,
the observed values were 10.00 for level, 10.00 for roll 0 / pitch 0.5, and
7.7015 for roll 0.5 / pitch 0. These match `10 * cos(roll)^2`, rather than the
intended `10 * cos(roll) * cos(pitch)`. The checked-in source likewise assigns
roll to both `phi` and `theta`. The test establishes behavior for these cases,
not the complete binary implementation or the range units. Firmware has not
been modified or rebuilt.

The same isolated test also sends `10 104 0` and `10 105 1 0.25` on
`pa200/range`. The binary forwarded the first with validity 0, and the second
with standard deviation 0.25, to `NGC/pose/a/raw`. It also preserved the test
timestamp fields. These timestamp values are correlation markers in this test,
not evidence of a firmware timestamp convention. Earlier, the simulated PA200
driver was observed publishing three fields, for example `29.684 0 1`; the
router's missing standard deviation defaults to zero.

The test also sends malformed input `10 106.5 0`. The supplied router emits
`10.00000000 106 1 0.00000000`: it parses the integer portion of the timestamp
and defaults the validity to 1 rather than reading the intended 0. Do not send
fractional timestamps to this router. This result is specific to the tested
binary and input, not a general validation of malformed payload handling.

The candidate mapping is Gazebo `/blucy/sensors/altimeter` `ranges[0]`
(geometric slant distance in metres) to firmware `pa200/range` (text payload).
The PA200 driver's real-device units and interpretation of no return remain
unverified. The checked-in firmware clock source accumulates elapsed wall-clock
milliseconds on `clock/timestamp`, but the binary driver's timestamp behavior
in real-device mode and its relationship to Gazebo simulation time must be
established before using this mapping beyond an isolated test. The PA200 configuration specifies
simulation mode, a 100 ms loop and the `clock/timestamp` topic. The isolated
driver comparison below confirms that the simulated binary copies test clock
values into range messages; it does not synchronize Gazebo and firmware clocks.
Never run that driver and a bridge as uncoordinated publishers on the same topic.

### Isolated PA200 driver comparison

The supplied driver requires real-time scheduling even in simulation mode.
After building the `blucy-firmware-baseline` image, an explicitly authorized
test can be run with:

```bash
bash firmware_runtime/run_pa200_driver_probe.sh --realtime
```

This bounded test grants `SYS_NICE`, limits real-time priority and execution
time, pins execution to one CPU, and runs a private broker, the simulated PA200
binary and altitude router in a network-isolated container. Real-time
scheduling can affect host responsiveness. No devices or other firmware
processes are started. The original configuration is read-only; the test uses
a temporary copy with priority 1 and refuses a non-simulated driver config.

With zero roll and pitch supplied to the router, the test injected two integer
markers on `clock/timestamp` and observed:

```text
Driver output: pa200/range 29.677 1176184 1
Router output: NGC/pose/a/raw 29.67700000 1176184 1 0.00000000
Driver output: pa200/range 29.687 1176284 1
Router output: NGC/pose/a/raw 29.68700000 1176284 1 0.00000000
```

Actual ranges vary. This verifies that the simulated binary copied both
injected markers, produced three-field valid messages with three decimal
places, and that the isolated router forwarded matching values. Markers are
not proof of the clock's units or real-device acquisition timing.

The Gazebo bridge produces the same field order and the router accepted it in
a separate test, but it prints nine decimal places, uses MQTT QoS 1 (the PA200
config requests QoS 2), uses Gazebo simulation timestamps instead of the
firmware clock, and publishes validity 0 on no return. The real driver was not
connected to hardware; actual PA200 units, failures and no-return behavior
remain unverified. The simulated driver's random range cannot be compared
numerically with Gazebo's independently generated range.

### Test-only Gazebo altimeter bridge

First build the `blucy-firmware-baseline` image as described above, and build
the C++ bridge (requires Gazebo Fortress development libraries and
`libmosquitto-dev`):

```bash
cmake -S mqtt_bridge -B mqtt_bridge/build
cmake --build mqtt_bridge/build -j4
```

The bridge uses Gazebo Transport and libmosquitto directly. Start the
sensor-enabled Gazebo world, for example in one terminal:

```bash
bash ./launch_gazebo.sh -s -r --headless-rendering
```

In another terminal, from the workspace root, run:

```bash
bash firmware_runtime/run_altimeter_bridge_probe.sh
```

The bounded test starts a private MQTT broker and the supplied altitude router
in a `--network none` container. The host bridge connects to that broker via a
Unix socket in a temporary private directory; it cannot connect to a network
broker. The simulated PA200 driver is not started. The router is fed test roll
and pitch values of zero, then the test compares a live Gazebo range with the
corresponding `NGC/pose/a/raw` message. This verifies the transport path, not
the vehicle's actual attitude or the router's tilt correction. The world's
spawn pose may itself include a nonzero roll; inspect the world configuration.

The bridge publishes `ranges[0]` in metres as `value timestamp valid`. For this
test only, the timestamp is Gazebo simulation time in integer milliseconds,
**not** the firmware clock. A non-finite or out-of-range reading, including a
reading at the maximum range, produces `0 timestamp 0`; zero is only a
placeholder and must not be interpreted as a valid distance. An empty-world
test exercises this no-return case through the router, but the real PA200
driver's conventions and downstream handling of invalid data are still
unverified. Do not use this prototype to control a vehicle or as a complete
firmware integration.

Run the C++ conversion tests and the no-bottom integration test with:

```bash
ctest --test-dir mqtt_bridge/build --output-on-failure
python3 -m unittest mqtt_bridge.test_altimeter_gazebo -v
```

These tests need Gazebo Fortress, Mosquitto clients, Docker and the local
firmware image. If using a custom `IGN_PARTITION`, use the same value in both
terminals.

### Combined sensor bridge test

The full combined test includes MicroStrain gyro, fixed miniCT telemetry, DVL
and miniSVS in addition to the FOG and altimeter:

```bash
bash firmware_runtime/run_orientation_bridge_probe.sh --with-microstrain
```

It adds the vertical and horizontal-velocity firmware routers and checks the
miniSVS and DVL messages and matching router outputs, checks the miniCT
messages on the private broker (no miniCT firmware consumer is tested), and
checks gyro routing with the original firmware configuration. Build and install the
Gazebo plugins after changes to the sensors, and start Gazebo first as described
below. The existing `--with-mini-ct` omits the MicroStrain gyro,
`--with-dvl` omits miniCT and gyro, `--with-mini-svs` omits DVL, miniCT and
gyro, and `--with-altimeter` tests only FOG and altimeter.

The existing probe can test the C++ FOG and altimeter bridges together with
one broker and both firmware routers. First build the bridges and the
`blucy-firmware-baseline` Docker image as described above. Start the existing
Gazebo world in one terminal:

```bash
bash ./launch_gazebo.sh -s -r --headless-rendering
```

From the workspace root in another terminal, run:

```bash
bash firmware_runtime/run_orientation_bridge_probe.sh --with-altimeter
```

Use the same `IGN_PARTITION` in both terminals if set. The test starts the
orientation bridge first, checks all three angle paths through the angular
router, and then starts the altimeter bridge while orientation continues. Both
routers and both bridges share one isolated broker; no artificial roll or pitch
is injected. It checks matching range and altitude timestamps and valid flags,
and compares raw and actual altitude with the known firmware
`range*cos(roll)^2` behavior using an observed roll within one simulation
second. A successful comparison is a smoke test, not proof of which roll
sample the asynchronous router used or of continuous correct behavior.

The pitch-correction defect remains: the firmware uses roll twice instead of
roll and pitch. The probe does not fix or validate correct tilt correction.
It also does not verify physical sensor conventions, synchronize Gazebo with
the firmware clock, or test all sensors or closed-loop control. Do not run
another publisher on the same sensor topics. The individual tests remain useful
for diagnosing a failure; the combined mode adds no sensor-specific test file.

### Clock verification

The combined sensor probe does not run the firmware clock. Sensor bridges
timestamp messages using Gazebo simulation milliseconds, so passing the
combined probe does not establish a shared clock with the firmware.

In an isolated test with the supplied Roboworld `Clock.out` and a private
broker, Gazebo was paused for approximately 3.4 wall-clock seconds.
Gazebo's reported simulation time stayed at `360.3625` seconds, while
`clock/timestamp` increased from `600` to `4004` milliseconds. The firmware
also published `clock/dt` at approximately 0.1 seconds. A separate running
Gazebo observation advanced about 1.25 simulation seconds in 2.21 wall-clock
seconds; its speed depends on machine load. The clock binary needed a bounded
real-time-permission test; it failed to start its thread without that permission.

The checked-in Roboworld clock source uses elapsed `CLOCK_REALTIME`, whereas
the bridges use Gazebo message timestamps. The clocks therefore have different
origins and can advance at different rates; pausing Gazebo does not pause the
firmware clock. The bridges also treat 30 wall-clock seconds without sensor
messages as an error, including during a long pause. A shared-clock design,
including pause, resume, reset, controller timing and the existing `clock/dt`
consumers, must be tested before closed-loop operation. Do not start multiple
publishers on the same clock topic.

In a separate isolated real-time test, the supplied angular-velocity controller
binary received a single `clock/timestamp` value of `1000`, a fixed `clock/dt`
of `0.1`, fixed synthetic yaw-rate inputs, and an initialization command.
With no subsequent inputs, it emitted 28 valid force outputs bearing timestamp
`1000`; their values increased from `39.30343496` to `40.98487526`. Thus this
controller continues computing while the supplied clock is frozen. Its
repeated execution-status messages are not evidence of a per-step completion
handshake. This characterizes one controller, not every firmware component;
no actuators or real hardware were connected. True lockstep requires an
explicit, verified way to gate computation and acknowledge each completed
step, not just replacing the clock publisher.

### Firmware-clock orientation probe

This open-loop test is the first step of the chosen real-time-paced design:
one firmware clock stamps the sensor messages. It runs the unchanged
Roboworld `Clock.out` with a private broker in the firmware container. The
probe, [clock_orientation_probe.cc](mqtt_bridge/clock_orientation_probe.cc),
reads Gazebo's FOG IMU (`/blucy/sensors/imu`) and world statistics, and
republishes roll, pitch and heading stamped with the latest
`clock/timestamp`. It publishes only to `test/clocked/ib_ins/*`, so no
firmware router consumes these samples. No actuators are connected.

Publishing is allowed only while:

- the firmware clock has advanced within the last second;
- Gazebo's speed (simulation time divided by wall time, measured over 1 s) is
  between `--min-rate` and `--max-rate` (defaults 0.95 and 1.05);
- the IMU timestamp is within 1 s of the world statistics.

If Gazebo starts paused, the probe waits up to 30 s for play. A pause after
publishing has started, 3 s outside the speed range, a stalled clock, or
missing Gazebo data ends the probe with an error. The probe passes after 8 s
of publishing, and the script then checks that every sample carries a
timestamp the firmware clock actually published.

**Gazebo speed on this machine (2026-11-24, headless, 12 CPUs, light load):**

| World | Speed (mean, min–max) |
| --- | --- |
| `underwater.world` with the previous 0.5 ms physics step | 0.56 (0.38–0.62) |
| Same, rendering sensors and Fuel model removed | 0.67 (0.43–0.82) |
| Same world with a 1 ms physics step (now the default) | 1.00 (0.98–1.06) |

With the previous 0.5 ms step, the probe stopped after about 4 s because the
speed stayed near 0.6. The world's physics step was therefore changed to 1 ms
(`max_step_size` 0.001, matching the physics block's name `1ms`) on
2026-11-24. The thruster direction test was repeated with the 1 ms step and
gave the same signs and similar magnitudes, so the thruster channel table is
unchanged.

With the 1 ms step, the real `--realtime` probe passed on 2026-11-24 (user
approved, one run): first sample stamped with firmware clock 2206 ms, measured
Gazebo speed 0.9999, 8 s of publishing, and all three topics matched
published firmware timestamps. A smoke test without Docker also passed when
Gazebo started paused and was then unpaused; one such run failed on a brief
dip to about 0.88 just after play, so the margin is small.

To run it, start Gazebo running (`-r`), then in another terminal:

```bash
bash ./launch_gazebo.sh -s -r --headless-rendering
bash firmware_runtime/run_clock_orientation_probe.sh --realtime
```

`--realtime` gives the clock container bounded real-time scheduling, the same
way as the earlier clock test; run it only when that is approved. A pass
prints `Open-loop clock probe passed for 8 seconds.` followed by
`Private subscriber verified all three orientation topics against firmware
timestamps.`

Limitations: this is not lockstep and it covers orientation only. The sensor
bridges now have the same stamping as an option; see below.

### Firmware clock mode for the sensor bridges

All four sensor bridges (altimeter, orientation with MicroStrain gyro, miniSVS
with miniCT, DVL) accept `--clock firmware`. The default, `--clock
simulation`, keeps the previous Gazebo-simulation-millisecond timestamps, so
existing tests behave as before. The shared code is
[firmware_clock.hh](mqtt_bridge/firmware_clock.hh) and is unit-tested in
[test_firmware_clock.cc](mqtt_bridge/test_firmware_clock.cc).

In firmware mode each bridge also subscribes to `clock/timestamp` on its
broker and to Gazebo's world statistics. It replaces the timestamp field of
every payload with the latest firmware clock value. A sample is **held back**
(not published) while:

- the firmware clock has not advanced yet, has stalled for over 1 s, or has
  just restarted;
- Gazebo is paused, its statistics are missing, or its speed is still being
  measured after start or play;
- Gazebo's speed is outside `--min-rate`/`--max-rate` (defaults 0.95–1.05);
- the sample's simulation time is over 1 s from the world statistics.

Unlike the probe, the bridges keep running and resume when conditions recover.
Each bridge logs every change ("holding samples: …" or "firmware clock
timestamps active") on stderr. The 30 s no-data watchdog does not count time
while Gazebo is paused. Timestamps follow the firmware clock's 100 ms steps.

**Rendering speed on WSL.** With software rendering (llvmpipe), the lidar
sensors render once the altimeter and DVL bridges subscribe, and Gazebo fell
to about 0.91–0.94, so the bridges held most samples. WSL exposes the GPU
through Mesa's D3D12 driver. Ogre-Next needs OpenGL 4.3 while D3D12 reports
4.2, so it crashes unless the version is overridden; with the override it ran
with identical altimeter readings at about 0.98–0.99. `launch_gazebo.sh` now
sets these variables for headless (`-s`) runs on WSL; set `BLUCY_WSL_GPU=0` to
disable. The GUI was not tested with them. The older `ogre` engine crashed.

**Smoke test (2026-11-24, no Docker or real-time scheduling):** private broker,
fake clock publisher, private-partition Gazebo with GPU rendering, all four
bridges in firmware mode, Gazebo paused for 6 s mid-run:

- 1,666 samples on 13 topics; every timestamp was a published clock value;
- no samples while paused; publishing resumed after play (798 samples);
- all bridges stayed running.

The same test in simulation mode gave Gazebo-millisecond timestamps and no
clock messages, as before.

**Combined test with the real firmware clock.** The combined test has a
firmware clock mode. Start Gazebo **headless** first; with the GUI, Gazebo
ran at about 0.8–0.9 and the bridges correctly held every sample, so the test
timed out:

```bash
bash ./launch_gazebo.sh -s -r --headless-rendering
bash firmware_runtime/run_orientation_bridge_probe.sh --with-microstrain --firmware-clock --realtime
```

It runs `Clock.out` with bounded real-time scheduling (the same limits as the
clock probe), starts every bridge with `--clock firmware`, runs the usual
router checks, and then checks that every sensor input carries a timestamp
the firmware clock published. The user ran it on 2026-11-24 and it passed:
all six sensor paths matched through the unchanged routers with firmware
timestamps (for example 1701 and 5205 ms), and 85 sensor inputs on 13 topics
had 0 timestamps that were not published clock values. The known gyro X → q
routing warning still appears. Without `--firmware-clock`, the test is
unchanged and still passes.

### miniSVS pressure and sound speed bridge

The test-only C++ `mqtt_bridge/mini_svs_bridge.cc` reads the Gazebo miniSVS
mount's `/blucy/sensors/depth` and publishes `miniSVS/pressure` and
`miniSVS/soundSpeed` to the isolated test broker. The depth plugin now includes
its simulation timestamp in the existing message header; the depth value and
topic are unchanged.

Pressure is an idealized absolute pressure in dbar, calculated as
`10.13 + 1025 * 9.80665 * depth_m / 10000`. The 10.13 dbar surface
assumption matches the firmware router's fixed subtraction; 1025 kg/m³ matches
the Gazebo seawater density and 9.80665 m/s² is standard gravity. The depth
plugin clamps above-surface readings to zero depth. Sound speed is the fixed
**1509.046 m/s** from the supplied log, not a modeled measurement. The bridge
publishes three-decimal `value timestamp valid` messages with QoS 1; it uses
Gazebo simulation milliseconds, not the firmware clock. Both values are
marked valid for every valid depth reading; missing or invalid input stops the
bridge rather than simulating device faults.

The supplied decompilation suggests the real driver parses two values from the
device and forwards them at three decimal places; actual hardware behavior and
pressure calibration have not been independently tested. The firmware vertical
router subtracts 10.13 from pressure; its output is not an exact conversion to
metres. Do not run `mqtt_mini_svs` and this bridge as concurrent publishers on
the same topics.

### miniCT fixed telemetry

The optional `--with-mini-ct` mode of the miniSVS bridge publishes fixed
`miniCT/temperature 14.437` and `miniCT/conductivity 44.980` values from the
supplied log, using three-decimal `value timestamp valid` payloads and QoS 1.
The miniSVS depth message supplies the Gazebo simulation timestamp and triggers
each publication (currently 10 Hz), not a miniCT measurement. The values do
not vary with location or water conditions, and are always valid when the
depth input is valid. The log and decompiled driver support the topic names
and payload format; conductivity units and real-device behavior are not
verified. This does not model water properties or prove firmware consumption.
Do not run the real or simulated `mqtt_mini_ct` driver on the same topics.

### MicroStrain gyro bridge

The optional `--with-microstrain` mode of `mqtt_bridge/orientation_bridge.cc`
reads `/blucy/sensors/microstrain/imu` and publishes
`us_imu/scaledGyroX`, `scaledGyroY` and `scaledGyroZ`. It copies Gazebo's
sensor-frame X, Y and Z angular velocities in rad/s without a frame conversion.
The URDF mount has zero rotation relative to `base_link`, but the physical
device mounting, output frame and signs are unverified. Messages use six
decimal places, Gazebo simulation milliseconds, validity 1 and MQTT QoS 1.
Missing or malformed input, non-finite values or broker failure stops the
bridge. This is ideal gyro telemetry, not a model of noise, bias, magnetic
behavior, GNSS or the MicroStrain estimator.

The supplied `mqtt_us_imu` decompilation uses MSCL and forwards scaled gyro
values with six decimal places. The checkout's `hardware.txt` identifies its
configured serial port as MicroStrain; the newer architecture document instead
calls the device VectorNav, so the actual installed device needs confirmation.
The [MicroStrain MIP scaled-gyro specification](https://docs.ros.org/en/melodic/api/microstrain_inertial_driver/html/api/structmip__sensor__scaled__gyro__data.html)
uses radians/second, but the complete deployed configuration is unverified.

**Known router mapping defect:** the supplied angular router configuration
uses `scaledGyroX` for both roll rate `p` and pitch rate `q`, and
`scaledGyroZ` for yaw rate `r`. The isolated `run_angular_probe.sh` verified
that X reaches both p and q, and that no q output followed a Y message during
the observation. The combined test preserves this original configuration and
checks the observed behavior; a passing test **does not validate pitch
rate**. Firmware files are not changed. Do not use this route for closed-loop
control until the mapping and frames have been resolved. Do not run
`mqtt_us_imu` concurrently on the same gyro topics.

### DVL direct router bridge

The test-only C++ `mqtt_bridge/dvl_bridge.cc` reads `/blucy/sensors/dvl` and
publishes `sensors/DVL/surge` and `sensors/DVL/sway`, in m/s, to the private
test broker. It bypasses the INS estimator; it does not publish to
`ib_ins/input/*` or simulate sensor fusion. The probe explicitly selects DVL
(`2`) on `sensors/measures/horizontal_velocity/sensor` **only in the isolated
broker**. The supplied router defaults to GPS-AHRS, so publishing DVL messages
without changing selection will not make it use them.

The current simulation assumes Gazebo +X forward, +Y left and a zero-rotation
DVL mount. For the existing clockwise-heading navigation test convention, the
bridge maps sensor X to surge and negates sensor Y for sway (positive right).
This is a test convention; real DVL and firmware frame/sign compatibility
remains unverified. The velocity is at the DVL mount, including rotation
lever-arm effects; it is **not corrected to the vehicle origin**. The Gazebo
DVL assumes static bottom targets. This prototype does not model current,
water-track, noise, heave, or a full DVL.

Messages use `value simulation_milliseconds valid`, QoS 1. No bottom or stale
beam data produces `0 timestamp 0` on both topics; zero is a placeholder, not a
valid measured velocity. The controlled Gazebo test verifies that the bridge
emits those invalid messages, but the firmware's downstream invalid-data
handling is not yet verified. Malformed input, missing timestamps, non-finite
velocity or a broker failure stops the bridge. Gazebo simulation time is not
the firmware clock. Do not run another publisher on the same DVL topics.

Build the bridges and test controlled motion and no-bottom behavior using:

```bash
cmake --build mqtt_bridge/build
ctest --test-dir mqtt_bridge/build --output-on-failure
python3 -B gazebo/test_dvl_system.py -v
```

### Thruster command bridge

`mqtt_bridge/thruster_bridge.cc` subscribes to the firmware's
`thrusters/VelocityReference1`..`6` on the private test broker and publishes
`ignition.msgs.Double` motor-rpm commands on `/blucy/thrusterN/rpm`. The pure
parsing, mapping, watchdog and argument logic lives in
`thruster_message.{hh,cc}` and is covered by the `thruster_message` ctest.

**Units.** The payload is `value timestamp valid std` (`%.8lf %llu %d %.8lf`).
`value` is the Faulhaber `V` velocity command in **motor rpm**: ThrustMapping
sends `3000 * force% / 100`, saturated to ±3000. The Gazebo plugin's
`rpm` input is also motor rpm (it applies the 4:1 gearhead itself), so the
default `--scale` is 1. Like the real `mqtt_thrusters` driver
(`sscanf("%d")`), the bridge truncates toward zero and ignores values outside
[-4500, 4499]. Accepted values are clamped to ±3000 rpm. The bridge also
rejects malformed or non-finite payloads and `valid != 1`.

**Channel table** (firmware channel → Gazebo thruster, `rpm = sign × value`):

| Channel | Firmware | Gazebo | Sign | Positive command means |
| --- | --- | --- | --- | --- |
| 1 | HR | thruster2 (starboard) | −1 | aft thrust |
| 2 | HL | thruster1 (port) | −1 | forward thrust |
| 3 | VF | thruster3 | −1 | upward thrust |
| 4 | VR | thruster4 | −1 | upward thrust |
| 5 | BOW | thruster5 | −1 | port force |
| 6 | STERN | thruster6 | −1 | port force |

The firmware intent comes from `ThrustMapping.cpp` (`hl = 30·fu`,
`hr = −30·fu`, `vf = vr = −30·fw`, `bow = 30·(−fv−tr)`,
`stern = 30·(−fv+tr)`, FRD body forces). The Gazebo response was
measured with `gazebo/test_thruster_directions.py` at ±2000 rpm, using one fresh
headless server per thruster with a baseline subtracted. A positive rpm on
thruster1 gives aft thrust and on thruster2 forward thrust. Thruster3 and 4
give downward thrust, and thruster5 and 6 a starboard force. Every sign flipped at −2000 rpm,
and each effect (0.1–0.25 m, 5–20°) was far above the baseline drift
(0.0005 m, 0.06°). With this table, +fu/+fv/+fw/+tr move the vehicle
forward/starboard/down/clockwise. Confidence is high for the Gazebo side. It
is medium that the firmware uses FRD for `fv`; this was not cross-checked
against the DVL or the HorVel controller.

To re-run the measurement (about 2.5 min per run, headless, no GPU needed,
private `IGN_PARTITION`):

```bash
python3 -B gazebo/test_thruster_directions.py --rpm 2000
python3 -B gazebo/test_thruster_directions.py --rpm -2000
```

**Watchdog and safety.** All channels are commanded 0 rpm before the MQTT
connection, and again on every 50 ms tick for any channel without a held
command. A channel that receives **no message** for `--timeout` seconds
(default 0.5, minimum 0.3, because the firmware publishes about every 100–200 ms) is
logged once and zeroed. A rejected payload, such as `nan` from an upstream
NaN, keeps the channel alive and holds the last command, like the real
driver. It is logged once until the next valid command. MQTT disconnect
zeros everything and exits with status 1. On SIGINT/SIGTERM, 0 rpm is
published four times, and only then is MQTT torn down. The bridge never holds
its lock during console I/O, and stderr is untied from stdout, so a blocked
`--verbose` stdout pipe cannot stall the watchdog or the shutdown.

Build and run:

```bash
cmake --build mqtt_bridge/build -j4
ctest --test-dir mqtt_bridge/build --output-on-failure
mqtt_bridge/build/thruster_bridge --socket <private-broker-socket> [--timeout 0.5] [--scale 1] [--verbose]
```

**Limitations.**
- The closed loop with the firmware has not been run.
- `EnableCommandN` and `EnableStatusN` are not bridged. On hardware, a
  disabled Faulhaber would not spin.
- The watchdog and the zero-on-exit are SIL additions. The real driver has
  neither and would hold its last command if the firmware stalled.
- Gazebo thrust is asymmetric: reverse thrust is up to about 30% different.
- Equal VF/VR rpm produces some pitch, and the tunnel thrusters add about 1.5° of
  roll.
- The 4:1 gearhead assumption (V = motor rpm) is consistent with the ±3000
  limits but has not been checked against a datasheet.
- Do not run another publisher on `/blucy/thrusterN/rpm`.

### Closed-loop launcher and open-loop check

[run_closed_loop.sh](firmware_runtime/run_closed_loop.sh) starts the whole
software-in-the-loop setup with one command:

1. Gazebo, headless (`launch_gazebo.sh -s -r --headless-rendering`), unless
   `--use-running-gazebo` is given.
2. The firmware in Docker ([closed_loop.sh](firmware_runtime/closed_loop.sh)):
   Clock, ThrustMapping, NGC, the five measure routers, Filter_Alt, the
   angular and vertical controllers, `mqtt_thrusters` and `mqtt_ana_dig_io`.
   The simulated sensor drivers are **not** started; the Gazebo bridges
   replace them. Bounded real-time scheduling, same limits as the other
   `--realtime` tests.
3. The four sensor bridges with `--clock firmware`, and the thruster bridge.

No controller is enabled. All manual forces are set to 0 at start and on exit,
and the thruster bridge stops first on shutdown, so the thrusters are set to
0 rpm. Any process that exits stops the whole run. Logs, including every MQTT
message, go to `logs/closed_loop-<time>/` (ignored by Git).

```bash
# Open-loop check: about 25 s after the sensors reach the firmware
bash firmware_runtime/run_closed_loop.sh --realtime --open-loop-check
# Or just run everything for 10 minutes
bash firmware_runtime/run_closed_loop.sh --realtime --duration 600
```

The open-loop check uses the firmware's own path: with no controller running,
NGC copies `NGC/force/<axis>/manual` to the reference force that
ThrustMapping turns into thruster commands. For yaw (`tr` = +40) and then
heave (`fw` = +50), it records 5 s with zero force as a drift baseline, 5 s
with the force, and then sets the force back to 0. It passes if, after
subtracting the drift, the firmware's `NGC/pose/psi/actual` increases
(clockwise) and `NGC/pose/z/actual` increases (deeper).

A dry run without real-time permissions confirmed the container setup and
cleanup (Clock.out then fails, as expected).

**Result (user run, 2026-11-24): passed.** Gazebo ran at about 0.99 with
firmware timestamps. Yaw: `tr` = +40 gave BOW −1200 and STERN +1200 rpm
commands, and heading changed by +0.55 rad (about 32°, clockwise) in 5 s after
drift correction. Heave: `fw` = +50 gave VF and VR −1500 rpm commands, and
depth increased by 0.53 m. So the complete actuation path (NGC →
ThrustMapping → thruster bridge → Gazebo) and the sensor path back to the
firmware agree in sign for yaw and heave. At the end the bridges log "MQTT
broker disconnected", because the firmware container (and its broker) stops
first; the thruster bridge sets 0 rpm when that happens.

### Gyro sign fix and heading-hold check

**Gyro signs (changed 2026-11-24, user decision).** The open-loop run showed
the yaw rate with the opposite sign to heading: heading rose by about
+0.11 rad/s while `NGC/velocity/body/r/actual` read −0.118 rad/s. The heading
controller uses `de = dψref/dt − r` with `Kd_force` = 1116, so this would have
turned its damping into anti-damping. The MicroStrain gyro bridge now sends
each rate as the time derivative of the matching angle the orientation bridge
sends: `scaledGyroX` = −wx (roll), `scaledGyroY` = +wy (pitch),
`scaledGyroZ` = −wz (heading), where w is Gazebo's sensor-frame angular
velocity. A unit test checks that each rate's sign matches the change in its
angle. Roll and pitch conventions remain unverified against the real device,
and the router still maps gyro X to both p and q.

**Heading-hold check.** `run_closed_loop.sh --realtime --heading-hold-check`
turns on the unchanged angular position controller (command `2` on
`controls/angular/position/execution/command`) with the target 0.5 rad
clockwise of the current heading (`NGC/pose/psi/manual`). The angular velocity
controller stays off, so the controller sets the yaw force `tr` directly
(force mode) with the configured gains: Kp 12500, Ki 1116, Kd 1116, which
saturate `tr` (±100) at about 0.5° of error. It runs 30 s and aborts early if
the heading error exceeds 1.5 rad or the yaw rate exceeds 1 rad/s. Afterwards
all controllers are turned off and all forces set to 0. It passes if the error
stays within 0.05 rad (about 3°) from some point on and the mean error over
the last 10 s is within 0.05 rad. It also reports overshoot, settling time,
the spread of the error over the last 10 s, and the yaw force range.

### Watching the simulation and connecting the HMI

**Gazebo window (`--gui`).** `run_closed_loop.sh --realtime --gui` keeps the
Gazebo server headless and opens a separate Gazebo window that attaches to it
(`launch_gazebo.sh -g`, rendered on the GPU through WSL's D3D12 driver).
Closing the window does not stop the simulation. Measured on this machine
(2026-11-24): with the window open the server ran at about 0.92 with 60 Hz
scene updates and 0.94 with 30 Hz; the world now uses 30 Hz
(`<state_hertz>` of the SceneBroadcaster). The combined server+GUI mode
(`ign gazebo -r world`, no `-s`) ran at 0.77–0.93 with software rendering.
Because of this, `--gui` lets the bridges accept 0.9–1.05 instead of
0.95–1.05 (user decision): the firmware clock can run up to about 10% ahead
of the simulation. Use headless runs for timing-critical work and tuning.
`--duration 0` runs until Ctrl+C.

**HMI connection (`--hmi`).** The HMI in `firmware/HMI-devs` (Python/Qt)
connects to the vehicle broker over TCP port 1883 (the port is fixed in
`controller/DataHandler.py`; the address is `broker-ip` in
`~/.blucy-logger/config.json`). `--hmi` publishes the simulated broker on
`127.0.0.1:1883` only, using a Docker bridge network instead of
`--network none`. Set the HMI's `broker-ip` to `127.0.0.1`. The system
Mosquitto service in WSL also listens on 1883, so it must be moved to another
port first (needs sudo; see the commands in the README of this step). The
launcher refuses `--hmi` while 1883 is in use.

**HMI in WSL (set up 2026-11-24).** `run_hmi.sh` starts it with its own
Python environment `.venv-hmi` (ignored by Git). `python3-venv` is not
installed, so the environment was made without pip and uses the system pip:

```bash
python3 -m venv --without-pip --system-site-packages .venv-hmi
.venv-hmi/bin/python -m pip install "PySide6==6.9.1" pyqtgraph paramiko python-dotenv pywebview "paho-mqtt<2"
```

PySide6 must be older than 6.12: with 6.12.0 the HMI aborted with "Fatal
Python error: none_dealloc" while drawing the thruster bars
(`MotorStatusGraphHandler.py` line 90 calls Qt drawing functions with
non-integer coordinates). With 6.9.1 (current when the HMI was last updated,
July 2025) it ran against the live simulator without crashing. The embedded
web windows (FOG, SiNAPS) use a separate WebEngine package and are untested.
`paho-mqtt` must be 1.x: the HMI creates `mqtt.Client()` without the callback
API version that 2.x requires. `~/.blucy-logger/config.json` was created with
the HMI defaults except `broker-ip` and `ground-machine-ip` = `127.0.0.1`;
change `broker-ip` back to the vehicle address for real use. A hidden start
(offscreen) showed no errors.

From reading the HMI code: it displays telemetry (heading, forces, references,
thruster enable states, CTD and others), switches sensor power
(`ana_dig_io/DOxx`, handled by the simulated `mqtt_ana_dig_io`) and cameras,
and starts scripts on the vehicle over SSH (not applicable in simulation). No
code that publishes setpoints or controller commands was found; its embedded
windows open web pages, including "SiNAPS" at `http://localhost:9200`, which
may be the command interface but is not in this repository.

### Isolated orientation message test

The configured FOG inputs are `ib_ins/roll`, `ib_ins/pitch` and `ib_ins/heading`. The angular
router source defaults to the FOG and raw measurement selection and converts
these inputs from degrees to radians. With the local firmware image built,
test the supplied angular router binary independently of Gazebo using:

```bash
bash firmware_runtime/run_angular_probe.sh
```

The test uses a network-isolated container, a private broker and the angular
router only; it requires neither real-time privileges nor devices. It sends
`ib_ins/roll 30 201 1` and `ib_ins/pitch -20 202 1`. The tested binary emitted
`NGC/pose/phi/raw` and `/actual` as `0.52359878 201 1 0.00000000`, and
`NGC/pose/theta/raw` and `/actual` as `-0.34906585 202 1 0.00000000`.
It also sends `ib_ins/heading 90 203 1` and `ib_ins/heading 270 204 1`.
The router emitted `NGC/pose/psi/raw` and `/actual` as
`1.57079633 203 1 0.00000000` and `-1.57079633 204 1 0.00000000`,
respectively. These timestamps are correlation markers, not clock measurements.

The altitude router subscribes to `NGC/pose/phi/actual` and
`NGC/pose/theta/actual`. These tests confirm the binary's message paths and
degree-to-radian conversion for the values above. They do not establish the
physical INS axis or north conventions. The known altitude-router pitch
correction defect still applies.

A separate controlled test found that Gazebo's default IMU (`<imu/>`) reports orientation
relative to its initial pose: a rig starting at 0.3 rad roll reported zero,
then reported -0.3 rad roll when leveled. With an explicit world reference, the
test observed the expected initial roll and separate positive roll, pitch and
yaw rotations. The FOG IMU now explicitly uses the world reference; this changes
its orientation output from startup-relative to world-relative. Its fixed joint
has zero rotation relative to `base_link`. The MicroStrain IMU is unchanged.

### Isolated C++ FOG orientation bridge

The test bridge `mqtt_bridge/orientation_bridge.cc` consumes
`/blucy/sensors/imu` and publishes `ib_ins/roll`, `ib_ins/pitch`, and
`ib_ins/heading`. Each payload is `degrees simulation_milliseconds 1`, QoS 1,
on a local test-broker Unix socket. It assumes world +X north, +Y west, +Z up;
vehicle +X forward, +Y left, +Z up; and maps Gazebo fixed-axis RPY as follows:

| Gazebo | Test MQTT mapping |
| --- | --- |
| roll | negative roll, positive right side up |
| pitch | pitch, positive front down |
| yaw | negative yaw wrapped to [0, 360), clockwise from world +X |

This is a **simulation convention**, not verified INS calibration or true
north. The model's actual forward/left axes and the active real iXblue driver's
signs, mounting, reference and validity behavior still need physical evidence.
These messages approximate attitude only, not the full INS. The bridge stops
with an error for missing/invalid orientation or timestamps, an Euler
singularity near 90-degree pitch, an MQTT failure, or 30 seconds without an IMU
message; it does not simulate sensor failures. MQTT messages are separate, not
an atomic snapshot. Gazebo simulation time is **not** the firmware clock.
Do not run another publisher, including `mqtt_ib_ins`, on the same topics.

Build and run the controlled end-to-end test:

```bash
cmake -S mqtt_bridge -B mqtt_bridge/build
cmake --build mqtt_bridge/build
ctest --test-dir mqtt_bridge/build --output-on-failure
python3 mqtt_bridge/test_imu_reference.py -v
```

The last command uses a temporary Gazebo world, the configured FOG IMU reference,
an isolated broker and the supplied angular-router binary; it does not alter the
user's world or require real-time privileges. For a live Gazebo instance instead,
with the same `IGN_PARTITION`, use:

```bash
bash firmware_runtime/run_orientation_bridge_probe.sh
```

The probe checks matching timestamps and conversion through all three router
raw/actual outputs. It does not prove real north alignment, synchronize clocks,
or fix the altitude-router pitch correction defect. A headless run of the
actual Blucy world also passed this probe; the vehicle was moving, so its
observed angles were not a fixed-pose calibration.

The world places Blucy at `z=5`. The depth plugin uses `z=10` as its
water-surface reference, so the initial base-link depth is 5 m. The test
seabed is at `z=-40`, 50 m below the surface.
The pressure convention and physical sensor frames still need verification.

### Gazebo sensors

Build and install plugins using the instructions above, then run:

```bash
bash ./launch_gazebo.sh
```

For headless testing, use
`bash ./launch_gazebo.sh -s -r --headless-rendering`. The URDF defines
IMUs at the existing FOG and MicroStrain mounts, a downward single-beam GPU
lidar at the altimeter mount, and four GPU lidar beams at the existing DVL
mount. The URDF attaches the custom depth and DVL plugins to sensors at their
respective miniSVS and DVL mounts; the world enables Gazebo's
sensor systems and contains a flat 2000 x 2000 m seabed whose top is at `z=-40`.
The six thruster plugins and world's spawn pose remain unchanged. No temporary
world or model is created. The old `python3 gazebo/sensor_profile.py` command
remains as a compatibility shortcut to the same launcher. This does not start
firmware or use MQTT.

The sensor poses come from their fixed joints; no separate plugin mount
coordinates are needed. Gazebo combines the fixed links during conversion,
but preserves the mounted sensor poses. The DVL uses a separate GPU lidar at
the same mount for its four beams.

| Gazebo Transport topic | Meaning |
|------------------------|---------|
| `/blucy/sensors/imu` | Ideal Gazebo IMU at the FOG URDF mount, configured at 10 Hz. |
| `/blucy/sensors/microstrain/imu` | Ideal Gazebo IMU at the MicroStrain URDF mount, configured at 10 Hz. |
| `/blucy/sensors/depth` | Ideal `ignition.msgs.Double`, metres below `z=10` at the miniSVS URDF mount, clamped to zero above the surface, 10 Hz simulation time. |
| `/blucy/sensors/altimeter` | `ignition.msgs.LaserScan`, one downward geometric ray from the altimeter mount; 0.3–100 m range at 10 Hz. `ranges[0]` is slant range, not vertical depth. |
| `/blucy/sensors/dvl` | `ignition.msgs.Param` with a validity flag and, when valid, sensor-frame velocity and four geometric beam ranges. |
| `/blucy/thruster1/rpm`–`/blucy/thruster6/rpm` | Existing Gazebo Transport thruster command inputs, not MQTT. |

With Gazebo running, use another terminal to inspect:

```bash
ign topic -e -t /blucy/sensors/imu
ign topic -e -t /blucy/sensors/microstrain/imu
ign topic -e -t /blucy/sensors/depth
ign topic -e -t /blucy/sensors/altimeter
ign topic -e -t /blucy/sensors/dvl
```

The two IMUs publish orientation, angular velocity and linear acceleration.
They use their URDF link axes and lever arms; they are not calibrated models of
the approximately identified iXblue PHINS Compact C3 or the MicroStrain
3DM-GX5-45. The sensor frames, filtering, magnetic effects, noise, bias and
configured real-device rates still need verification. The IMU output is not an
implementation of either device's fused INS, GNSS or MQTT output. Ten Hz is an
initial simulation choice, not a claimed hardware setting. A headless test
observed 0.1 s steady-state simulation-time intervals on both IMUs, but also
observed a brief burst on subscription; consumers must use the timestamps.

The existing FOG, MicroStrain, miniSVS and altimeter mounts are in
`gazebo/urdf/blucy.urdf`, not recreated as additional physical parts. For a
level vehicle the altimeter points along body `-z`; it rotates with Blucy.
IMUs measure motion in three axes rather than emitting downward beams.
The URDF fixed-joint origins relative to `base_link`, in metres, are:

| Mount | x | y | z |
|-------|---:|---:|---:|
| FOG | -0.20191 | -0.011926 | -0.12565 |
| MicroStrain | 0.42359 | 0.00057381 | 0.47035 |
| MiniSVS | 0.69259 | 0.10057 | -0.28065 |
| Altimeter | -0.95191 | 0.00057254 | -0.28565 |
| DVL | -0.50942 | -0.0059041 | -0.29765 |

A headless test observed the existing sensors and all six thruster
subscriptions. With the vehicle near level at `z=6`, it measured about
4.28 m depth and 45.71 m altimeter range; these differ from the base-link
values because the sensors are offset. With a roughly 90-degree roll, depth
changed with the rotated mount and the horizontal beam returned `inf` when it
missed the seabed. The initially tilted and moving vehicle will produce
changing readings. The lidar is a geometric approximation, not an
acoustic model, and may see the vehicle or other geometry, or miss the bottom.
Fortress emits `nan` angle-step metadata for a one-ray LaserScan; consumers must
not assume those fields are finite. The selected surface defines depth only,
not a water boundary for physics. Depth is not calibrated pressure. Geographic
position and calibrated sensor noise are not implemented.

### Fortress DVL approximation

Fortress does not include Harmonic's DVL sensor. This workspace has a separate
Fortress system plugin which uses a 2-by-2 GPU lidar scan as four geometric
beams and the link's true velocity at the DVL mount. The beams point down with
a 25° tilt; 2 Hz and 0.3–100 m ray limits are provisional test settings.
The 25° tilt is consistent with published
[Nortek DVL 500 specifications](https://www.nortekgroup.com/products/dvl500-6000-m),
but Blucy's Generation 2 settings and frame convention are not confirmed.
No additional physical link is created.

The DVL message carries a simulation timestamp and `valid` and `status` fields.
When all four rays have returns and time-matched velocity is available, `valid`
is true and `velocity`, `beam_1_range` through `beam_4_range`, and
`mean_beam_range` are included. Velocity is in the URDF DVL link frame in m/s;
beam ranges are slant distances in metres, not vertical altitude. Missing or
stale returns produce `valid=false` and no velocity. Subscribers must check
validity and freshness and must not reuse a previous valid velocity.

**Limitations:** A ray hit is not proof of seabed lock. The approximation
assumes detected geometry is stationary and can hit the vehicle, walls, or
moving objects. It uses ground-truth kinematics rather than simulating acoustic
Doppler, and does not model water tracking, beam width, noise, range-dependent
accuracy, or the real instrument's frame or output protocol. It is not the
Harmonic DVL implementation and is not connected to MQTT.

After building the plugins, run the focused integration test:

```bash
python3 -m unittest discover -s gazebo -p 'test_dvl_system.py' -v
```

The test uses a controlled moving and rotating rig to check the mount lever arm,
a stationary rig, and loss of all bottom returns. It requires headless GPU
rendering.

The later firmware integration must provide one publisher per sensor topic
(disable corresponding firmware-simulated publishers when Gazebo supplies
those values), bridge verified thruster commands to Gazebo Transport, and
handle stale/invalid commands safely. First validate one sensor and one
thruster path in isolation, then add remaining channels and test the closed
loop. The sensor bridges and the thruster command bridge exist; **the closed
loop has not been run yet.**

### What the firmware contains

- `wsl-drone-home/rob/bin/mqtt_thrusters` and `mqtt_clock` are x86-64 binaries;
  their `.par` files set simulation mode and broker `127.0.0.1:1883`.
- The controller tree contains C++ source, including `ThrustMapping`; no
  Makefile or CMakeLists.txt was found in that controller tree. Rebuilding
  modified controllers therefore needs further investigation. The driver
  source corresponding to `mqtt_thrusters` has not been identified.
- The upstream startup scripts assume `/home/rob`, call `sudo` and launch
  multiple processes. They have not been run on the host.
- `ThrustMapping/robots/sushidrop/config/topics.cfg` lists candidate
  `thrusters/VelocityReference1` through `6` and `thrusters/EnableCommand1`
  through `6`. The controller source builds topic names using additional
  prefixes. Exact runtime topics, payloads, units, enable behavior and
  mapping to Gazebo thrusters are **not yet verified**.

### Next actions

1. Investigate actual message fields, units and publisher/subscriber
   directions, including thruster command and enable behavior.
2. Check how controller source can be rebuilt and changed; obtain missing
   source from the maintainers if required.
3. Implement and test the bridge only after the protocol and thruster mapping
   are confirmed. Add the required sensor feedback and test the closed loop.

---

## 🎯 Workflow A Goals

**Timeline**: 2 weeks of rapid development

**Objectives**:
1. ✅ Gazebo simulation of Blucy model
2. ✅ Physics plugins (buoyancy, drag, thrusters) working
3. 🔄 MQTT communication with firmware (isolated baseline tested)
4. 📋 Sensor data feedback loop
5. 📋 Closed-loop control testing

**NOT included** (by design):
- ROS2 (standalone Gazebo only)
- Autonomous control algorithms
- Path planning
- Sensor fusion

---

## 💡 Tips

### Performance
- Use `bash ./launch_gazebo.sh -s` to run the server without a GUI.
- Reduce physics timestep in world file for faster simulation

### Development
- Use `git diff` to track changes in `src/` files
- Commit only `src/` and `CMakeLists.txt`, ignore `lib/` and `build/`
- Keep `.gitignore`: `build/`, `lib/*.so`

### Debugging
- Add `std::cout` statements in plugin source code
- Rebuild and run simulation to see output
- Use `-d gazebo` for debug logs (verbose)

---

## 🔗 External Resources

- **Ignition Gazebo Docs**: https://gazebosim.org
- **Physics Plugins Guide**: https://gazebosim.org/docs/all/tutorials
- **C++ Ignition API**: https://gazebosim.org/api/

---

## 📝 Notes

- **Portable paths**: the launcher sets `IGN_GAZEBO_RESOURCE_PATH` and
  `IGN_GAZEBO_SYSTEM_PLUGIN_PATH` from its own location. URDF mesh paths are
  relative to the URDF, and plugin filenames are resolved using the latter.
  
- **No ROS2 required**: This is a standalone Gazebo simulation
  - No `source setup.bash` needed
  - No dependency on ROS2 environment
  - Direct plugin loading via `dlopen()`

- **Build system**: Standalone CMake (not ament_cmake)
  - Dependencies: Ignition Gazebo 6, Ignition Math 6
  - No ROS2 sourcing in CMakeLists.txt
  - Rebuild the plugins on each machine; generated binaries are not committed.

---

**Last Updated**: 2024-11-19  
**Architecture**: Standalone Gazebo; MQTT integration remains to be done.
**Next Step**: Verify firmware command formats and run the necessary controllers.
