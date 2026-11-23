import tempfile
import unittest
from pathlib import Path

from catalog_topics import HEADER, category, configured_topics, observed_topics


class TopicCatalogTests(unittest.TestCase):
    def test_config_ignores_metadata_and_collects_aliases(self):
        with tempfile.TemporaryDirectory() as directory:
            config = Path(directory) / "topics.cfg"
            config.write_text("# comment\nEnvironment: /\nBroker-port: 1883\n"
                              "FOG-roll: ib_ins/roll\nother: ib_ins/roll\njoypad: joypad\n")
            self.assertEqual(configured_topics([config]),
                             {"ib_ins/roll": {"FOG-roll", "other"}, "joypad": {"joypad"}})

    def test_capture_counts_and_rejects_failure(self):
        capture = f"{HEADER}\n   3 ib_ins/roll 0 0 1\n   1 clock/timestamp 0 0 0\n"
        self.assertEqual(observed_topics(capture), {"ib_ins/roll": 3, "clock/timestamp": 1})
        with self.assertRaises(ValueError):
            observed_topics(f"Clock: exited\n{capture}")
        with self.assertRaises(ValueError):
            observed_topics(capture + "Expected MQTT topic not observed: us_imu/roll\n")
        with self.assertRaises(ValueError):
            observed_topics("not a capture")

    def test_routing_is_not_marked_as_sensor_data(self):
        self.assertEqual(category("sensors/measures/angular/sensor"), "sensor routing")
        self.assertEqual(category("sensors/DVL/surge"), "sensor candidate")
        self.assertEqual(category("thrusters/VelocityReference1"), "thruster reference")


if __name__ == "__main__":
    unittest.main()
