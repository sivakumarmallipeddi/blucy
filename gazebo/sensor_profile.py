#!/usr/bin/env python3
"""Compatibility launcher for the sensor-enabled underwater world."""

import os
import sys
from pathlib import Path


if __name__ == "__main__":
    launcher = Path(__file__).resolve().parent.parent / "launch_gazebo.sh"
    os.execvp("bash", ["bash", str(launcher), *sys.argv[1:]])
