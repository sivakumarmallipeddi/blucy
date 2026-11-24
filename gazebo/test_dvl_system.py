import copy
import json
import math
import os
import signal
import subprocess
import tempfile
import time
import unittest
import uuid
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


class DvlSystemIntegrationTests(unittest.TestCase):
    def test_motion_lever_arm_and_missing_bottom(self):
        plugin = ROOT / "gazebo" / "plugins" / "lib" / "libDvlSystem.so"
        self.assertTrue(plugin.is_file(), "Build and install the Gazebo plugins first")
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)
            robot = ET.parse(ROOT / "gazebo" / "urdf" / "blucy.urdf").getroot()
            sensor = copy.deepcopy(robot.find(".//sensor[@name='dvl_beams']"))
            sensor.find("pose").text = "0.5 0 0 0 1.5707963267948966 0"
            dvl = copy.deepcopy(robot.find(".//sensor[@name='dvl']"))
            ET.SubElement(dvl, "pose").text = "0.5 0 0 0 0 1.5707963267948966"
            depth = copy.deepcopy(robot.find(".//sensor[@name='mini_svs_depth']"))
            ET.SubElement(depth, "pose").text = "0 0 -0.5 0 0 0"

            sdf = ET.fromstring("""
              <sdf version="1.6"><world name="dvl_test">
                <gravity>0 0 0</gravity>
                <physics name="test" type="ode"><max_step_size>0.001</max_step_size></physics>
                <plugin filename="ignition-gazebo-physics-system" name="ignition::gazebo::systems::Physics"/>
                <plugin filename="ignition-gazebo-user-commands-system" name="ignition::gazebo::systems::UserCommands"/>
                <plugin filename="ignition-gazebo-scene-broadcaster-system" name="ignition::gazebo::systems::SceneBroadcaster"/>
                <plugin filename="ignition-gazebo-sensors-system" name="ignition::gazebo::systems::Sensors">
                  <render_engine>ogre2</render_engine>
                </plugin>
                <model name="bottom"><static>true</static><pose>0 0 -0.5 0 0 0</pose>
                  <link name="bottom"><visual name="visual"><geometry>
                    <box><size>200 200 1</size></box>
                  </geometry></visual></link>
                </model>
                <model name="rig"><pose>0 0 5 0 0 0</pose>
                  <link name="base_link"><gravity>false</gravity>
                    <inertial><mass>1</mass><inertia><ixx>1</ixx><iyy>1</iyy><izz>1</izz></inertia></inertial>
                  </link>
                  <plugin filename="ignition-gazebo-velocity-control-system"
                    name="ignition::gazebo::systems::VelocityControl">
                    <initial_linear>1 0 0</initial_linear>
                    <initial_angular>0 0 0.5</initial_angular>
                  </plugin>
                </model>
              </world></sdf>
            """)
            model = sdf.find(".//model[@name='rig']")
            model.find("link").append(sensor)
            model.find("link").append(dvl)
            model.find("link").append(depth)
            world = path / "world.sdf"
            ET.ElementTree(sdf).write(world, encoding="utf-8", xml_declaration=True)
            env = os.environ.copy()
            env["IGN_PARTITION"] = "blucy_dvl_test_" + uuid.uuid4().hex
            env["IGN_GAZEBO_SYSTEM_PLUGIN_PATH"] = str(plugin.parent)
            with (path / "server.log").open("w+") as log:
                server = subprocess.Popen(
                    ["ign", "gazebo", "-s", "-r", "--headless-rendering", str(world)],
                    env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
                )
                broker = None
                bridge = None
                try:
                    message = self.wait_for_dvl(env, server, True)
                    velocity = message["params"]["velocity"]["vector3dValue"]
                    self.assertAlmostEqual(velocity.get("x", 0), 0.25, delta=0.03)
                    self.assertAlmostEqual(velocity.get("y", 0), -1, delta=0.03)
                    self.assertAlmostEqual(velocity.get("z", 0), 0, delta=0.03)
                    self.assertAlmostEqual(
                        message["params"]["mean_beam_range"]["doubleValue"],
                        5 / math.cos(math.radians(25)), delta=0.15,
                    )
                    depth_message = subprocess.run(
                        ["ign", "topic", "-e", "-t", "/blucy/sensors/depth", "-n", "1",
                         "--json-output"],
                        env=env, capture_output=True, text=True, timeout=10, check=True,
                    )
                    reading = json.loads(depth_message.stdout.splitlines()[0])
                    self.assertAlmostEqual(reading["data"], 5.5, delta=0.03)
                    stamp = reading["header"]["stamp"]
                    self.assertGreaterEqual(int(stamp.get("sec", 0)), 0)
                    self.assertGreaterEqual(int(stamp.get("nsec", 0)), 0)
                    self.assertLess(int(stamp.get("nsec", 0)), 1000000000)

                    socket = path / "mqtt.sock"
                    config = path / "mosquitto.conf"
                    config.write_text(f"listener 0 {socket}\nallow_anonymous true\n")
                    broker = subprocess.Popen(
                        ["mosquitto", "-c", str(config)],
                        stdout=log, stderr=subprocess.STDOUT,
                    )
                    deadline = time.monotonic() + 10
                    while not socket.exists() and time.monotonic() < deadline:
                        if broker.poll() is not None:
                            self.fail(f"Broker exited with {broker.returncode}")
                        time.sleep(0.1)
                    self.assertTrue(socket.exists(), "Test MQTT socket did not appear")
                    bridge = subprocess.Popen(
                        [str(ROOT / "mqtt_bridge" / "build" / "sensor_bridge"), "--socket", str(socket), "--dvl"],
                        env=env, stdout=log, stderr=subprocess.STDOUT,
                    )
                    valid_messages = self.dvl_mqtt_messages(socket, bridge)
                    self.assertEqual(valid_messages["sensors/DVL/surge"][2], "1")
                    self.assertEqual(valid_messages["sensors/DVL/sway"][2], "1")
                    self.assertAlmostEqual(float(valid_messages["sensors/DVL/surge"][0]), 0.25, delta=0.03)
                    self.assertAlmostEqual(float(valid_messages["sensors/DVL/sway"][0]), 1, delta=0.03)
                    self.assertEqual(valid_messages["sensors/DVL/surge"][1],
                                     valid_messages["sensors/DVL/sway"][1])

                    result = subprocess.run([
                        "ign", "service", "-s", "/world/dvl_test/set_pose",
                        "--reqtype", "ignition.msgs.Pose", "--reptype", "ignition.msgs.Boolean",
                        "--timeout", "5000", "--req",
                        'name: "rig", position: {x: 0, y: 0, z: -5}, orientation: {w: 1}',
                    ], env=env, capture_output=True, text=True, timeout=8, check=True)
                    self.assertIn("data: true", result.stdout)
                    message = self.wait_for_dvl(env, server, False)
                    self.assertNotIn("velocity", message["params"])
                    self.assertIn("no return", message["params"]["status"]["stringValue"])
                    invalid_messages = self.dvl_mqtt_messages(socket, bridge)
                    for fields in invalid_messages.values():
                        self.assertEqual(fields[0], "0.000000000")
                        self.assertEqual(fields[2], "0")
                finally:
                    for process in (bridge, broker):
                        if process is not None and process.poll() is None:
                            process.terminate()
                            try:
                                process.wait(timeout=10)
                            except subprocess.TimeoutExpired:
                                process.kill()
                                process.wait(timeout=10)
                    os.killpg(server.pid, signal.SIGTERM)
                    try:
                        server.wait(timeout=10)
                    except subprocess.TimeoutExpired:
                        os.killpg(server.pid, signal.SIGKILL)
                        server.wait(timeout=10)

            controller = model.find("./plugin[@name='ignition::gazebo::systems::VelocityControl']")
            controller.find("initial_linear").text = "0 0 0"
            controller.find("initial_angular").text = "0 0 0"
            ET.ElementTree(sdf).write(world, encoding="utf-8", xml_declaration=True)
            env["IGN_PARTITION"] = "blucy_dvl_test_" + uuid.uuid4().hex
            with (path / "stationary.log").open("w+") as log:
                server = subprocess.Popen(
                    ["ign", "gazebo", "-s", "-r", "--headless-rendering", str(world)],
                    env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
                )
                try:
                    message = self.wait_for_dvl(env, server, True)
                    velocity = message["params"]["velocity"]["vector3dValue"]
                    for axis in ("x", "y", "z"):
                        self.assertAlmostEqual(velocity.get(axis, 0), 0, delta=0.03)
                finally:
                    os.killpg(server.pid, signal.SIGTERM)
                    try:
                        server.wait(timeout=10)
                    except subprocess.TimeoutExpired:
                        os.killpg(server.pid, signal.SIGKILL)
                        server.wait(timeout=10)

    def dvl_mqtt_messages(self, socket, bridge):
        result = subprocess.run(
            ["mosquitto_sub", "--unix", str(socket), "-t", "sensors/DVL/surge",
             "-t", "sensors/DVL/sway", "-C", "6", "-W", "10", "-v"],
            capture_output=True, text=True, timeout=12,
        )
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIsNone(bridge.poll(), "DVL bridge exited unexpectedly")
        samples = {}
        for line in result.stdout.splitlines():
            topic, *fields = line.split()
            self.assertEqual(len(fields), 3)
            samples.setdefault(fields[1], {})[topic] = fields
        for messages in reversed(list(samples.values())):
            if set(messages) == {"sensors/DVL/surge", "sensors/DVL/sway"}:
                return messages
        self.fail(f"No matching DVL message pair: {result.stdout}")

    def wait_for_dvl(self, env, server, valid):
        deadline = time.monotonic() + 40
        last_message = None
        while time.monotonic() < deadline:
            if server.poll() is not None:
                self.fail(f"Gazebo server exited with {server.returncode}")
            try:
                result = subprocess.run(
                    ["ign", "topic", "-e", "-t", "/blucy/sensors/dvl",
                     "-n", "1", "--json-output"],
                    env=env, capture_output=True, text=True, timeout=5,
                )
            except subprocess.TimeoutExpired:
                continue
            for line in result.stdout.splitlines():
                if not line.startswith("{"):
                    continue
                message = json.loads(line)
                last_message = message
                if message["params"]["valid"]["boolValue"] == valid:
                    return message
        self.fail(f"No matching DVL message with valid={valid} before timeout; last={last_message}")


if __name__ == "__main__":
    unittest.main()
