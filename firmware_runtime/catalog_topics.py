#!/usr/bin/env python3
"""Combine configured topic names with an isolated full-stack capture."""

import argparse
import csv
import re
from collections import defaultdict
from pathlib import Path


METADATA_KEYS = {
    "Broker-address", "Ground-Broker-address", "Broker-port", "Keep-alive-time",
    "Environment", "Robot", "Ground",
}
HEADER = "=== MQTT topics observed (count and first payload) ==="


def configured_topics(paths):
    topics = defaultdict(set)
    for path in paths:
        for line in path.read_text().splitlines():
            fields = line.split()
            if len(fields) < 2 or fields[0].startswith("#"):
                continue
            key = fields[0].removesuffix(":")
            if not fields[0].endswith(":") or key in METADATA_KEYS:
                continue
            topics[fields[1]].add(key)
    return topics


def observed_topics(capture):
    lines = capture.splitlines()
    if HEADER not in lines:
        raise ValueError("Capture does not contain the full-stack topic summary")
    if any(line.endswith(": exited") or line.startswith("Expected MQTT topic not observed:")
           for line in lines):
        raise ValueError("Capture contains a failed firmware process or topic check")
    topics = {}
    for line in lines[lines.index(HEADER) + 1:]:
        match = re.fullmatch(r"\s*(\d+)\s+(\S+)(?:\s+.*)?", line)
        if not match:
            raise ValueError(f"Unexpected topic summary line: {line!r}")
        count, topic = match.groups()
        if int(count) <= 0 or topic in topics:
            raise ValueError(f"Invalid or duplicate topic count: {topic}")
        topics[topic] = int(count)
    if not topics:
        raise ValueError("Capture has no observed topics")
    return topics


def category(topic):
    if topic.startswith(("us_imu/", "ib_ins/", "miniSVS/", "miniCT/", "pa200/",
                         "sensors/DVL/", "sensors/CTD/", "sensors/ECHOLOGGER/",
                         "sensors/PINGER/")):
        return "sensor candidate"
    if topic.startswith("sensors/measures/"):
        return "sensor routing"
    if topic.startswith("thrusters/VelocityReference"):
        return "thruster reference"
    if topic.startswith("thrusters/EnableCommand"):
        return "thruster enable command"
    if topic.startswith("thrusters/EnableStatus"):
        return "thruster enable status"
    if topic.startswith("thrusters/"):
        return "thruster other"
    if topic.startswith("ana_dig_io/"):
        return "device I/O"
    if topic.startswith(("NGC/", "controls/", "filters/")):
        return "control and navigation"
    if topic.startswith("clock/"):
        return "clock"
    if topic.startswith("sim/"):
        return "upstream simulator candidate"
    return "other / review"


def main():
    root = Path(__file__).resolve().parent.parent
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path, help="Output of run_full_stack.sh --realtime")
    parser.add_argument("--firmware", type=Path, default=root / "firmware")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()

    pattern = "wsl-drone-home/rob/Roboworld/sushidrop/*/robots/sushidrop/config/topics.cfg"
    paths = sorted(args.firmware.glob(pattern))
    if not paths:
        parser.error(f"No controller topic configurations found in {args.firmware}")
    try:
        configured = configured_topics(paths)
        observed = observed_topics(args.capture.read_text())
    except (OSError, ValueError) as error:
        parser.error(str(error))
    if not configured:
        parser.error("No configured topics found")

    with args.output.open("w", newline="") as output:
        writer = csv.writer(output)
        writer.writerow(["topic", "category", "configured", "observed_count", "configuration_keys"])
        for topic in sorted(configured.keys() | observed.keys()):
            writer.writerow([topic, category(topic), "yes" if topic in configured else "no",
                             observed.get(topic, 0), " | ".join(sorted(configured.get(topic, ())))])
    print(f"Wrote {len(configured.keys() | observed.keys())} topics from {len(paths)} configuration files "
          f"and {len(observed)} observed topics to {args.output}")


if __name__ == "__main__":
    main()
