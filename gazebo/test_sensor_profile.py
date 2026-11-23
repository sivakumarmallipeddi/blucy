import math
import shutil
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path


GAZEBO = Path(__file__).resolve().parent


class SensorConfigurationTests(unittest.TestCase):
    def test_world_enables_sensors_and_has_seabed(self):
        world = ET.parse(GAZEBO / "worlds" / "underwater.world").getroot().find("world")
        for system in ("Imu", "Sensors"):
            self.assertIsNotNone(world.find(f"./plugin[@name='ignition::gazebo::systems::{system}']"))
        seabed = world.find("./model[@name='profile_seabed']")
        self.assertEqual(seabed.findtext("static"), "true")
        pose = list(map(float, seabed.findtext("pose").split()))
        for kind in ("collision", "visual"):
            size = list(map(float, seabed.findtext(f"./link/{kind}/geometry/box/size").split()))
            self.assertEqual(pose[2] + size[2] / 2, -40)

    def test_plugins_are_on_their_mounted_sensors(self):
        robot = ET.parse(GAZEBO / "urdf" / "blucy.urdf").getroot()
        for mount, sensor, system in (
            ("mini_svs", "mini_svs_depth", "DepthSystem"),
            ("dvl", "dvl", "DvlSystem"),
        ):
            with self.subTest(mount=mount):
                joint = robot.find(f"./joint[@name='{mount}_joint']")
                self.assertEqual(joint.get("type"), "fixed")
                self.assertEqual(joint.find("parent").get("link"), "base_link")
                self.assertEqual(joint.find("child").get("link"), mount)
                element = robot.find(f"./gazebo[@reference='{mount}']/sensor[@name='{sensor}']")
                self.assertEqual(element.get("type"), "custom")
                plugin = element.find(f"./plugin[@name='blucy_plugins::{system}']")
                self.assertIsNotNone(plugin)
                self.assertIsNone(plugin.find("sensor_pose"))
                self.assertIsNone(element.find("pose"))

    @unittest.skipUnless(shutil.which("ign"), "Ignition is not installed")
    def test_urdf_conversion_preserves_sensor_mounts(self):
        result = subprocess.run(
            ["ign", "sdf", "-p", str(GAZEBO / "urdf" / "blucy.urdf")],
            check=True, capture_output=True, text=True, cwd=GAZEBO,
        )
        sdf = ET.fromstring(result.stdout)
        for name, expected in (
            ("fog_imu", (-0.20191, -0.011926, -0.12565, 0, 0, 0)),
            ("microstrain_imu", (0.42359, 0.00057381, 0.47035, 0, 0, 0)),
            ("altimeter_range", (-0.95191, 0.00057254, -0.28565, 0, math.pi / 2, 0)),
            ("dvl_beams", (-0.50942, -0.0059041, -0.29765, 0, math.pi / 2, 0)),
            ("dvl", (-0.50942, -0.0059041, -0.29765, 0, 0, 0)),
            ("mini_svs_depth", (0.69259, 0.10057, -0.28065, 0, 0, 0)),
        ):
            with self.subTest(sensor=name):
                sensors = sdf.findall(f".//link[@name='base_link']/sensor[@name='{name}']")
                self.assertEqual(len(sensors), 1)
                for value, target in zip(map(float, sensors[0].findtext("pose").split()), expected):
                    self.assertAlmostEqual(value, target, places=4)
        sensor = sdf.find(".//sensor[@name='dvl_beams']")
        horizontal = float(sensor.findtext("lidar/scan/horizontal/max_angle"))
        vertical = float(sensor.findtext("lidar/scan/vertical/max_angle"))
        self.assertAlmostEqual(
            math.cos(horizontal) * math.cos(vertical), math.cos(math.radians(25)),
            places=6,
        )
        fog = sdf.find(".//sensor[@name='fog_imu']/imu/orientation_reference_frame")
        self.assertEqual(fog.findtext("localization"), "CUSTOM")
        self.assertEqual(fog.find("custom_rpy").get("parent_frame"), "world")
        self.assertEqual(fog.findtext("custom_rpy"), "0 0 0")

    @unittest.skipUnless(shutil.which("ign"), "Ignition is not installed")
    def test_changing_joint_updates_custom_sensor_pose(self):
        robot = ET.parse(GAZEBO / "urdf" / "blucy.urdf")
        for mount in ("mini_svs", "dvl"):
            origin = robot.find(f"./joint[@name='{mount}_joint']/origin")
            origin.set("xyz", "0.4 -0.2 0.6")
            origin.set("rpy", "0 0 0.3")
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "blucy.urdf"
            robot.write(path)
            result = subprocess.run(
                ["ign", "sdf", "-p", str(path)],
                check=True, capture_output=True, text=True, cwd=GAZEBO,
            )
        sdf = ET.fromstring(result.stdout)
        for name in ("dvl", "mini_svs_depth"):
            with self.subTest(sensor=name):
                pose = list(map(float, sdf.findtext(f".//sensor[@name='{name}']/pose").split()))
                for actual, expected in zip(pose, (0.4, -0.2, 0.6, 0, 0, 0.3)):
                    self.assertAlmostEqual(actual, expected, places=5)


if __name__ == "__main__":
    unittest.main()
