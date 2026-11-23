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


class ImuReferenceTests(unittest.TestCase):
    def test_default_reference_is_initial_orientation(self):
        self.check_reference(
            "<imu/>",
            [(None, (0, 0, 0)), ((0, 0, 0), (-0.3, 0, 0))],
        )

    def test_explicit_world_reference_reports_world_axes(self):
        robot = ET.parse(ROOT / "gazebo" / "urdf" / "blucy.urdf").getroot()
        mount = robot.find(".//joint[@name='fog_joint']/origin")
        self.assertEqual(mount.attrib["rpy"], "0 0 0")
        sensor = robot.find(".//sensor[@name='fog_imu']")
        self.assertIsNotNone(sensor)
        self.assertIsNone(sensor.find("pose"))
        self.assertEqual(sensor.findtext("topic"), "/blucy/sensors/imu")
        self.assertEqual(sensor.findtext("imu/orientation_reference_frame/localization"), "CUSTOM")
        custom = sensor.find("imu/orientation_reference_frame/custom_rpy")
        self.assertEqual(custom.attrib["parent_frame"], "world")
        self.assertEqual(custom.text, "0 0 0")
        self.check_reference(
            ET.tostring(sensor.find("imu"), encoding="unicode"),
            [(None, (0.3, 0, 0)), ((0, 0.3, 0), (0, 0.3, 0)),
             ((0, 0, 0.3), (0, 0, 0.3)), ((0.3, 0, 0), (0.3, 0, 0)),
             ((0.3, -0.2, 0.4), (0.3, -0.2, 0.4))],
            bridge=True,
        )

    def check_reference(self, imu, cases, bridge=False):
        topic = "/blucy/sensors/imu" if bridge else "/blucy/test/imu"
        world = f"""
        <sdf version="1.6"><world name="imu_reference_test">
          <gravity>0 0 0</gravity>
          <plugin filename="ignition-gazebo-physics-system"
            name="ignition::gazebo::systems::Physics"/>
          <plugin filename="ignition-gazebo-user-commands-system"
            name="ignition::gazebo::systems::UserCommands"/>
          <plugin filename="ignition-gazebo-imu-system"
            name="ignition::gazebo::systems::Imu"/>
          <model name="rig"><static>true</static><pose>0 0 0 0.3 0 0</pose>
            <link name="base"><sensor name="fog_imu" type="imu">
              <always_on>true</always_on><update_rate>10</update_rate>
              <topic>{topic}</topic>{imu}
            </sensor></link>
          </model>
        </world></sdf>
        """
        env = os.environ.copy()
        env["IGN_PARTITION"] = "blucy_imu_reference_" + uuid.uuid4().hex
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)
            (path / "world.sdf").write_text(world)
            with (path / "gazebo.log").open("w+") as log:
                server = subprocess.Popen(
                    ["ign", "gazebo", "-s", "-r", str(path / "world.sdf")],
                    env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
                )
                try:
                    for pose, expected in cases:
                        if pose is not None:
                            roll, pitch, yaw = pose
                            cr, sr = math.cos(roll / 2), math.sin(roll / 2)
                            cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
                            cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
                            w = cr * cp * cy + sr * sp * sy
                            x = sr * cp * cy - cr * sp * sy
                            y = cr * sp * cy + sr * cp * sy
                            z = cr * cp * sy - sr * sp * cy
                            request = f'name: "rig", orientation: {{w: {w}, x: {x}, y: {y}, z: {z}}}'
                            result = subprocess.run(
                                ["ign", "service", "-s", "/world/imu_reference_test/set_pose",
                                 "--reqtype", "ignition.msgs.Pose", "--reptype", "ignition.msgs.Boolean",
                                 "--timeout", "5000", "--req", request],
                                env=env, capture_output=True, text=True, timeout=8, check=True,
                            )
                            self.assertIn("data: true", result.stdout)
                        self.wait_for_orientation(env, server, topic, expected)
                    if bridge:
                        probe = subprocess.run(
                            ["bash", str(ROOT / "firmware_runtime" / "run_orientation_bridge_probe.sh")],
                            env=env, capture_output=True, text=True, timeout=60,
                        )
                        self.assertEqual(probe.returncode, 0, probe.stdout + probe.stderr)
                        messages = {}
                        for line in probe.stdout.splitlines():
                            if line.startswith("Gazebo bridge: "):
                                topic_name, value, stamp, valid = line.removeprefix("Gazebo bridge: ").split()
                                self.assertEqual(valid, "1")
                                messages[topic_name] = (float(value), stamp)
                        self.assertEqual(set(messages), {"ib_ins/roll", "ib_ins/pitch", "ib_ins/heading"})
                        self.assertAlmostEqual(messages["ib_ins/roll"][0], -math.degrees(0.3), delta=1e-6)
                        self.assertAlmostEqual(messages["ib_ins/pitch"][0], -math.degrees(0.2), delta=1e-6)
                        self.assertAlmostEqual(messages["ib_ins/heading"][0], 360 - math.degrees(0.4), delta=1e-6)
                        self.assertEqual(len({entry[1] for entry in messages.values()}), 1)
                        print("\n" + probe.stdout, end="")
                        missing_altimeter = subprocess.run(
                            ["bash", str(ROOT / "firmware_runtime" / "run_orientation_bridge_probe.sh"),
                             "--with-altimeter"],
                            env=env, capture_output=True, text=True, timeout=70,
                        )
                        self.assertNotEqual(missing_altimeter.returncode, 0)
                        self.assertIn("Gazebo bridge: ib_ins/roll", missing_altimeter.stdout)
                        self.assertNotIn("Combined test passed", missing_altimeter.stdout)
                        self.assertTrue(
                            "No matching altitude" in missing_altimeter.stderr
                            or "No altimeter scan received" in missing_altimeter.stderr
                            or "sensor bridge exited" in missing_altimeter.stderr,
                            missing_altimeter.stdout + missing_altimeter.stderr,
                        )
                finally:
                    if server.poll() is None:
                        os.killpg(server.pid, signal.SIGTERM)
                    try:
                        server.wait(timeout=10)
                    except subprocess.TimeoutExpired:
                        os.killpg(server.pid, signal.SIGKILL)
                        server.wait(timeout=10)

    def wait_for_orientation(self, env, server, topic, expected):
        deadline = time.monotonic() + 30
        last = None
        while time.monotonic() < deadline:
            if server.poll() is not None:
                self.fail(f"Gazebo exited with {server.returncode}")
            try:
                result = subprocess.run(
                    ["ign", "topic", "-e", "-t", topic, "-n", "1", "--json-output"],
                    env=env, capture_output=True, text=True, timeout=5,
                )
            except subprocess.TimeoutExpired:
                continue
            if result.returncode or not result.stdout.startswith("{"):
                continue
            orientation = json.loads(result.stdout.splitlines()[0])["orientation"]
            x = orientation.get("x", 0)
            y = orientation.get("y", 0)
            z = orientation.get("z", 0)
            w = orientation.get("w", 0)
            last = (
                math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
                math.asin(max(-1, min(1, 2 * (w * y - z * x)))),
                math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)),
            )
            if all(abs(actual - target) < 0.01 for actual, target in zip(last, expected)):
                return
        self.fail(f"Expected orientation {expected}; last reading was {last}")


if __name__ == "__main__":
    unittest.main()
