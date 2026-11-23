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


class AltimeterGazeboTests(unittest.TestCase):
    def test_missing_bottom_produces_invalid_message(self):
        robot = ET.parse(ROOT / "gazebo" / "urdf" / "blucy.urdf").getroot()
        sensor = copy.deepcopy(robot.find(".//sensor[@name='altimeter_range']"))
        world = ET.fromstring("""
            <sdf version="1.6"><world name="altimeter_no_bottom">
              <gravity>0 0 0</gravity>
              <plugin filename="ignition-gazebo-physics-system"
                name="ignition::gazebo::systems::Physics"/>
              <plugin filename="ignition-gazebo-scene-broadcaster-system"
                name="ignition::gazebo::systems::SceneBroadcaster"/>
              <plugin filename="ignition-gazebo-sensors-system"
                name="ignition::gazebo::systems::Sensors">
                <render_engine>ogre2</render_engine>
              </plugin>
              <model name="rig"><link name="base"><gravity>false</gravity>
                <inertial><mass>1</mass><inertia><ixx>1</ixx><iyy>1</iyy><izz>1</izz></inertia></inertial>
              </link></model>
            </world></sdf>
        """)
        world.find(".//model/link").append(sensor)
        env = os.environ.copy()
        env["IGN_PARTITION"] = "blucy_alt_no_bottom_" + uuid.uuid4().hex
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)
            ET.ElementTree(world).write(path / "world.sdf", encoding="utf-8", xml_declaration=True)
            with (path / "gazebo.log").open("w+") as log:
                server = subprocess.Popen(
                    ["ign", "gazebo", "-s", "-r", "--headless-rendering", str(path / "world.sdf")],
                    env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
                )
                try:
                    deadline = time.monotonic() + 40
                    while time.monotonic() < deadline:
                        if server.poll() is not None:
                            log.seek(0)
                            self.fail(f"Gazebo exited: {log.read()}")
                        try:
                            result = subprocess.run(
                                ["ign", "topic", "-e", "-t", "/blucy/sensors/altimeter",
                                 "-n", "1", "--json-output"],
                                env=env, capture_output=True, text=True, timeout=5,
                            )
                        except subprocess.TimeoutExpired:
                            continue
                        if result.returncode == 0 and result.stdout.startswith("{"):
                            scan = json.loads(result.stdout)
                            distance = float(scan["ranges"][0])
                            self.assertFalse(
                                math.isfinite(distance)
                                and scan["rangeMin"] <= distance < scan["rangeMax"]
                            )
                            probe = subprocess.run(
                                ["bash", str(ROOT / "firmware_runtime" / "run_altimeter_bridge_probe.sh"),
                                 "--expect-no-return"],
                                env=env, capture_output=True, text=True, timeout=60,
                            )
                            self.assertEqual(probe.returncode, 0, probe.stdout + probe.stderr)
                            self.assertRegex(probe.stdout, r"pa200/range 0 \d+ 0")
                            self.assertRegex(probe.stdout, r"NGC/pose/a/raw 0\.00000000 \d+ 0")
                            return
                    self.fail("No altimeter scan received in the empty world")
                finally:
                    if server.poll() is None:
                        os.killpg(server.pid, signal.SIGTERM)
                    try:
                        server.wait(timeout=10)
                    except subprocess.TimeoutExpired:
                        os.killpg(server.pid, signal.SIGKILL)
                        server.wait(timeout=10)
