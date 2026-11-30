# Firmware interface: what comes in, what goes out, what is missing

This page lists every MQTT topic the Blucy firmware (the `Roboworld/sushidrop`
programs) needs from outside, who provides it on the real vehicle, whether the
Gazebo simulation provides it, and what is still missing. Use it as the
to-do list when developing the firmware.

Sources, checked on 2026-11-25:
- the firmware source and `topics.cfg` (read only; never modified here);
- the vehicle start scripts `rob/sushidrop_start.sh`, `rob/bin/go.sh` and
  `rob/Demoni/Marco/dvl.sh`, and the driver `.par` files;
- the vehicle log `log009` (2025-02-21, 43 s underwater; local copy in
  `logs/vehicle/`, not in git);
- this workspace's bridges (`mqtt_bridge/`).

`archive/mqtt_bridge/bridge.py` does not recognise any particular topic: it
subscribes to `#` (everything) and prints what arrives. It was a discovery
tool only and is not a source for this list.

To regenerate the input list from the source (and count each topic in a log):

```bash
python3 firmware_runtime/list_firmware_inputs.py logs/vehicle/log009_2025-02-21.log
```

---

## 1. How the firmware picks its sensors

Six *measure routers* turn sensor topics into the `NGC/pose/*` and
`NGC/velocity/*` values that the filters and controllers use. Each router
takes **one sensor at a time**, chosen by a number on its selector topic
`sensors/measures/<quantity>/sensor`. At start-up every router publishes its
default choice itself. Nothing on the vehicle changes the selectors: they do
not appear in `log009`, and no driver or script publishes them.

Sensor numbers (`generic/define.h`): 0 FOG, 1 GPS-AHRS (MicroStrain),
2 DVL, 3 CTD (miniSVS pressure), 4 PA500 (the PA200 altimeter), 5 Echologger,
6 USBL, 7 u-blox.

A second selector, `sensors/measures/<quantity>/measure`, picks 0 raw or
1 filtered. Default: 0 raw.

| Router | Selector | Default | Other choices |
| --- | --- | --- | --- |
| `MeasureRouting_Ang` | `angular/sensor` | 0 FOG | 1 GPS-AHRS |
| `MeasureRouting_Alt` | `altitude/sensor` | 4 PA200 | 2 DVL |
| `MeasureRouting_VerPos` | `vertical_position/sensor` | 3 CTD | 6 USBL |
| `MeasureRouting_VerVel` | `vertical_velocity/sensor` | 3 CTD | 2 DVL, 4 PA500, 6 USBL |
| `MeasureRouting_HorPos` | `horizontal_position/sensor` | 1 GPS-AHRS | 6 USBL |
| `MeasureRouting_HorVel` | `horizontal_velocity/sensor` | 1 GPS-AHRS | 2 DVL, 6 USBL |

A router copies a sensor value only when its `valid` field is 1. Routers that
combine two values (for example DVL surge and sway) also need both to carry
the same timestamp.

---

## 2. Inputs, one row per topic

Columns:
- **Vehicle**: the program that publishes it on the real vehicle.
- **log009**: how many times it appears in the 43 s log.
- **Simulation**: what this workspace publishes.

Status key: ✅ works on vehicle and in simulation · 🟡 vehicle only ·
🔵 simulation only · ❌ nobody publishes it.

### Attitude: `MeasureRouting_Ang`

| Topic | Mode | Vehicle | log009 | Simulation | Status |
| --- | --- | --- | --- | --- | --- |
| `ib_ins/roll`, `pitch`, `heading` | 0 FOG (default) | `mqtt_ib_ins` (iXblue INS over UDP 8111) | 535 each | `sensor_bridge --orientation` | ✅ |
| `us_imu/scaledGyroX` | roll rate p **and** pitch rate q | `mqtt_us_imu` (MicroStrain, ttyS0) | 383 | `sensor_bridge --microstrain` | ✅ (firmware defect: q also reads X) |
| `us_imu/scaledGyroZ` | yaw rate r | `mqtt_us_imu` | 383 | `sensor_bridge --microstrain` | ✅ |
| `us_imu/roll`, `pitch`, `yaw` | 1 GPS-AHRS | `mqtt_us_imu` | 383 each | not published | 🟡 |

### Depth: `MeasureRouting_VerPos`, `MeasureRouting_VerVel`

| Topic | Mode | Vehicle | log009 | Simulation | Status |
| --- | --- | --- | --- | --- | --- |
| `miniSVS/pressure` (dbar; depth = value − 10.13) | 3 CTD (default) | `mqtt_mini_svs` (ttyS10) | 86 (2 Hz) | `sensor_bridge --mini-svs` | ✅ |
| `sensors/PINGER/z` | 6 USBL | none | 0 | none | ❌ (USBL deferred) |
| `sensors/DVL/heave` | VerVel 2 DVL | none | 0 | none | ❌ |
| *(empty topic name)* | VerVel 4 PA500 | — | — | — | ❌ firmware config defect, see 4.3 |

### Altitude: `MeasureRouting_Alt`

| Topic | Mode | Vehicle | log009 | Simulation | Status |
| --- | --- | --- | --- | --- | --- |
| `pa200/range` (m) | 4 PA200 (default) | `mqtt_pax00` (ttyS9) | 430 (10 Hz) | `sensor_bridge --altimeter` | ✅ (firmware defect: roll used twice) |
| `sensors/DVL/altitude` | 2 DVL | none | 0 | none | ❌ |

### Horizontal velocity: `MeasureRouting_HorVel`

| Topic | Mode | Vehicle | log009 | Simulation | Status |
| --- | --- | --- | --- | --- | --- |
| `us_imu/northVelocity`, `eastVelocity`, `speed`, `heading` | 1 GPS-AHRS (default) | `mqtt_us_imu` | 161 each, **all invalid** underwater | not published | 🟡 (no use underwater) |
| `sensors/DVL/surge`, `sway` (m/s, body: forward, starboard) | 2 DVL | **none** | 0 | `sensor_bridge --dvl` | 🔵 |
| `sensors/PINGER/x`, `y` | 6 USBL | none | 0 | none | ❌ (USBL deferred) |

### Horizontal position: `MeasureRouting_HorPos`

| Topic | Mode | Vehicle | log009 | Simulation | Status |
| --- | --- | --- | --- | --- | --- |
| `us_imu/latitude`, `longitude` | 1 GPS-AHRS (default) | `mqtt_us_imu` | 161 each | not published | 🟡 (no fix underwater) |
| `sensors/PINGER/x`, `y` | 6 USBL | none | 0 | none | ❌ (USBL deferred) |

### Not read by any router

These are published on the vehicle and logged, but no firmware program
subscribes to them:
- `ib_ins/input/dvlGroundSpeed1/*`, `dvlWaterSpeed1/*`: the DVL data as the
  INS receives it.
- `ib_ins/navigation/*`: INS position, geographic velocity, and wave-motion
  surge/sway/heave.
- `miniSVS/soundSpeed`, `miniCT/*`: forwarded to UDP by `connecto`.
- The other `us_imu/*` fields.

---

## 3. Outputs and commands

| Topic | Published by | Read by (vehicle) | Simulation |
| --- | --- | --- | --- |
| `thrusters/VelocityReference1`–`6` (motor rpm, ±3000) | `ThrustMapping` | `mqtt_thrusters` (ttyS4) | `thruster_bridge` → Gazebo |
| `thrusters/EnableCommand1`–`6` | HMI | `mqtt_thrusters` | not bridged |
| `thrusters/EnableStatus1`–`6` | `mqtt_thrusters` | HMI | not published |
| `ana_dig_io/DOxx` (power commands, e.g. DO08 DVL, DO06 PA200) | HMI | `mqtt_ana_dig_io` | simulated `mqtt_ana_dig_io` in Docker |
| `ana_dig_io/DIxx` (power status) | `mqtt_ana_dig_io` | HMI | simulated `mqtt_ana_dig_io` |
| `clock/timestamp`, `clock/dt` | `Clock` | every program and driver | firmware `Clock` |
| `controls/<loop>/execution/command` (`2 0 1` start, `0 0 1` stop) | ground station (`sushidrop.jar`); at start-up it stops `vertical/altitude` and `vertical/position` | controllers | ground station, or `closed_loop.sh` by script |
| `NGC/pose/*/manual`, `NGC/force/*/manual`, references | ground station (to be recorded panel by panel) | `NGC` | ground station, or `closed_loop.sh` |
| `HMI/timeStamp`, `ground/HMI/timeStamp` (heartbeat: firmware clock value only, about 4 Hz) | ground station | no firmware program | ground station |

### Ground-station commands (recorded 2026-11-25)

Everything `sushidrop.jar` published while every reachable control was
clicked, with the simulation running (recording kept locally in
`logs/ground_station/`). Payload `value timestamp 1`, stamped with the
firmware clock.

**Caveat.** While the ground-station window was open, Gazebo ran at 0.83–0.93×
real time, so the sensor bridge held back sensor samples (it accepts
0.95–1.05×). From about 330 s of firmware time (when the clicking started) to
the end, no heading sample reached the firmware. The commands and the
firmware's outputs below are correct, but the controllers worked without
feedback; this session does not show whether they control the vehicle
properly.

| Topic | Values seen | Firmware reaction in the simulation |
| --- | --- | --- |
| `HMI/timeStamp`, `ground/HMI/timeStamp` | clock value, about 4 Hz | none (no subscriber) |
| `controls/<loop>/execution/command` for angular position and velocity, vertical position, altitude and velocity, horizontal position and velocity | `2` start, `0` stop; at start-up `0` to altitude and vertical position | heading and depth controllers started and stopped (status `3` running); the others were not run by `closed_loop.sh` at the time (they run with `--all-firmware` since 2026-11-25) |
| `NGC/force/fu`, `fv`, `fw`, `tr` `/manual` | −28 … 23 (%) | copied to `NGC/force/*/reference`; thrusters moved |
| `NGC/velocity/body/u`, `v`, `w`, `r` `/manual` | m/s and rad/s steps | (velocity controllers not running) |
| `NGC/pose/x`, `y`, `z`, `a` `/manual` | 0, and `z` 5.0 | `NGC/pose/z/reference` 5.0: depth target |
| `sensors/measures/<quantity>/measure` for altitude, angular, horizontal position and velocity | 0 raw, 1 filtered | — |
| `ana_dig_io/DO00`–`DO14`, `DO24`–`DO26`, `DO30` | 1 (DO13 toggled 0/1) | each answered on the matching `DIxx` |

**Not sent by the ground station** (no control for it was found):
- `sensors/measures/<quantity>/sensor`: the ground station picks raw or
  filtered but **not the sensor**. Nothing can switch horizontal velocity to
  the DVL (see 4.2).
- Controller gains (`controls/.../K*/reference`): gains are shown, not set.
- `thrusters/EnableCommand1`–`6`. The real thrusters reported enabled (1) in
  `log009`; in the simulation `EnableStatus` stays 0, and the thruster bridge
  ignores it.
- `NGC/pose/psi/manual` (heading target): heading was changed through the
  rate (`r`) and torque (`tr`) manual values.

The channel-to-thruster table and signs are in
[WORKFLOW_A_GUIDE.md §6.4](WORKFLOW_A_GUIDE.md#64-thruster-bridge).

---

## 4. What to implement or fix in the firmware

In order of importance.

### 4.1 A DVL driver that publishes `sensors/DVL/*`

**Problem.** The horizontal-velocity, altitude (DVL mode) and vertical-velocity
(DVL mode) routers read `sensors/DVL/surge`, `sway`, `heave` and `altitude`,
but no program on the vehicle publishes them. The DVL serial line goes to
the iXblue INS. `dvl.sh` starts `connecto` and `sock2mqtt`, but these only
forward the raw DF21 bytes from `/dev/ttyS5` to UDP port 50005 and
`telemetry/DVL` (the `DVL_raw` connection is `"enabled": false`). In `log009`
the controller's velocity (`NGC/velocity/body/u`, `v`) is invalid for the
whole run.

**What the driver must publish.** Payload `value timestamp valid`, with the
same `clock/timestamp` on every topic of one ping:

| Topic | Meaning |
| --- | --- |
| `sensors/DVL/surge` | m/s forward, vehicle body frame |
| `sensors/DVL/sway` | m/s to starboard (the router uses `xDot = u·cos ψ − v·sin ψ`) |
| `sensors/DVL/heave` | m/s, vertical (sign to be checked against `MeasureRouting_VerVel`) |
| `sensors/DVL/altitude` | m above the seabed |
| `sensors/DVL/valid` | 1 with bottom lock, 0 without; send `valid` 0 on the values too |

**Mount rotation.** `log009` suggests the DVL is rotated about 45° (X axis
toward starboard of forward). The driver must rotate the DVL's X/Y velocity
into forward/starboard. Confirm the angle with the INS's DVL alignment
setting first ([guide, DVL section](WORKFLOW_A_GUIDE.md#dvl-nortek-dvl500)).

**Two ways to build it:**
- Read the DF21 frames directly from `/dev/ttyS5` at 115200 baud (a field
  list is in `rob/Demoni/Marco/connecto-main/formats/df21.json`). Two
  existing programs already open that port and only relay the data:
  `connecto`/`sock2mqtt` (`dvl.sh`) and the older `rob/bin/old/Sender_DVL.cpp`,
  which is a copy of the miniCT sender that broadcasts lines to UDP 50005.
  So the DVL's serial line does reach the computer.
- Use the DVL data the INS already passes on (`ib_ins/input/dvlGroundSpeed1/*`
  comes out of `mqtt_ib_ins`). This needs only software, but the samples
  arrive irregularly (bursts at 10 Hz with 0.8 s gaps in `log009`).

The simulation already publishes `surge` and `sway` this way
(`sensor_bridge --dvl`), so a firmware DVL driver can be tested against Gazebo
by switching the bridge's `--dvl` off.

### 4.2 Choose the sensors on start-up

**Problem.** The horizontal-velocity and horizontal-position routers start on
GPS-AHRS, which is invalid underwater (all zeros, valid 0 in `log009`).
Nothing on the vehicle switches them.

The ground station cannot do it either: it sends only the raw/filtered
choice (`.../measure`), never `.../sensor` (recorded 2026-11-25).

**Fix.** Either change the defaults in source (`sensor.value = SENSOR_DVL` in
`main_measure_routing_hor_vel.cpp`), or have a start-up script, the HMI or a
mission program publish `2 <timestamp> 1` on
`sensors/measures/horizontal_velocity/sensor`. The combined test does the
latter.

### 4.3 Missing `PA500-altitude:` key (vertical-velocity router)

`main_measure_routing_ver_vel.cpp` looks up the key `PA500-altitude:`, but
`topics.cfg` only has `PA200-altitude: pa200/range`. In PA500 mode (4) the
router therefore subscribes to an empty topic name and never receives
anything. Fix by adding `PA500-altitude: pa200/range` to `topics.cfg`, or by
changing the key in the source to `PA200-altitude:`.

### 4.4 Known router defects (already reported)

- **Altitude router uses roll twice** (`range · cos(roll)²`):
  [ALTITUDE_ROUTER_ISSUE.txt](ALTITUDE_ROUTER_ISSUE.txt).
- **Angular router reads pitch rate from gyro X.** In `topics.cfg`,
  `GPS-AHRS-pitch-rate:` is `us_imu/scaledGyroX`; it should be
  `us_imu/scaledGyroY`. Kept unchanged in the simulation by decision.
- **Logger** subscribes to GPS latitude and longitude without reading their
  topic names from `topics.cfg` (empty topic names). Harmless for control.

### 4.5 Altitude disagreement to explain

In `log009` the PA200 reads about 15 % more than the DVL altitude
(25.3 m against 22.1 m at the start), and it drops to 14.5 m in the last 6 s
while the DVL stays at 17.7 m. The firmware's altitude comes from the PA200.
Check whether the PA200 is tilted (a 30° tilt gives exactly 15 %) before
relying on altitude control.

### 4.6 Ground station for targets and controllers

The Python HMI only reads telemetry and switches power. Commands come from
the Java ground station `sushidrop.jar` (guide §4.7), which now runs against
the simulation. Its full command list is still to be recorded panel by
panel. Automated tests keep using `closed_loop.sh`.

### 4.7 Deferred: USBL and GPS position

`sensors/PINGER/x`, `y`, `z` have no driver. The MicroStrain GPS works only
at the surface. Deferred by decision; without them there is no horizontal
position underwater.

---

## 5. Simulation gaps (workspace side, not firmware)

These matter only if the simulation should behave exactly like `log009`:
- MicroStrain attitude (`us_imu/roll`, `pitch`, `yaw`) and GPS topics
  (`us_imu/northVelocity` and the others) are not published. A GPS-AHRS mode
  therefore gets no data at all, where the vehicle gets invalid data. The
  result is the same: no update.
- `sensors/DVL/heave`, `sensors/DVL/altitude` and `valid` are not published.
- `thrusters/EnableCommand`/`EnableStatus` are not bridged. Thruster *power*
  (`ana_dig_io/DI00`–`DI05`) is followed by the thruster bridge since
  2026-11-25: an unpowered thruster gets 0 rpm.
- The DVL model's mount rotation (45°?) and rate (2 Hz against about 10 Hz
  bursts) wait for confirmation.
