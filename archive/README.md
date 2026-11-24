# Archive

Earlier tests and tools that newer work has replaced. They are kept for
reference and are **not maintained**: paths inside them still assume their
original locations (`firmware_runtime/`, `mqtt_bridge/`, workspace root), and
the Docker image no longer contains `baseline.sh` or `full_stack.sh`. Their
results are recorded in [WORKFLOW_A_GUIDE.md](../WORKFLOW_A_GUIDE.md) under
"History of earlier tests". Moved here on 2026-11-24; `git log --follow <file>`
shows each file's history.

| File(s) | What it was | Replaced by |
| --- | --- | --- |
| `firmware_runtime/run_baseline.sh`, `baseline.sh` | First isolated firmware test (clock and thruster status) | `firmware_runtime/run_closed_loop.sh` |
| `firmware_runtime/run_full_stack.sh`, `full_stack.sh` | 20 s run of all firmware drivers and controllers with simulated drivers | `run_closed_loop.sh` |
| `firmware_runtime/catalog_topics.py`, `test_catalog_topics.py` | Built `config/mqtt_topic_catalog.csv` from a full-stack capture | (catalog kept in `config/`) |
| `firmware_runtime/run_altitude_probe.sh`, `altitude_probe.sh` | Altitude router alone; found the roll/pitch defect | Combined test (`run_orientation_bridge_probe.sh --with-altimeter`) |
| `firmware_runtime/run_pa200_driver_probe.sh`, `pa200_driver_probe.sh` | Simulated PA200 driver compared with the router | Combined test |
| `firmware_runtime/run_angular_probe.sh`, `angular_probe.sh` | Angular router gyro mapping | Combined test (`--with-microstrain`) |
| `firmware_runtime/run_altimeter_bridge_probe.sh`, `altimeter_bridge_probe.sh`, `mqtt_bridge/test_altimeter_gazebo.py` | First altimeter bridge test | Combined test |
| `firmware_runtime/run_clock_orientation_probe.sh`, `clock_orientation_probe.sh`, `mqtt_bridge/clock_orientation_probe.cc`, `clock_probe_guard.hh` | First firmware-clock test (orientation only) | `--clock firmware` in all bridges and `run_orientation_bridge_probe.sh --firmware-clock --realtime` |
| `mqtt_bridge/bridge.py`, `__init__.py`, `requirements.txt` | Old Python MQTT traffic monitor | `mosquitto_sub`, run logs |
| `gazebo/worlds/emptyworld.world` | Unused world | `gazebo/worlds/underwater.world` |
| `gazebo/sensor_profile.py`, `test_sensor_profile.py` | Old shortcut that only ran `launch_gazebo.sh`, and its test | `launch_gazebo.sh` |
| `check_progress.sh` | Printed fixed status text | Status section of the guide |
| `WORLD_AND_URDF_INTEGRATION.md` | Notes on how the world includes the URDF (partly outdated) | Guide section 7.1 |
