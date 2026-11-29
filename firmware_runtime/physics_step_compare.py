#!/usr/bin/env python3
"""Compares the pose recordings made by physics_step_compare.sh.

Usage: python3 firmware_runtime/physics_step_compare.py <results dir> <step A> <step B>
Writes comparison.txt and comparison.png into the results directory.
"""
import math
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

PHASE_SECONDS = 10.0
PHASES = 3
PHASE_NAMES = ["surge + heave", "sway + yaw", "coasting"]


def read_poses(path):
    """Yields (sim time, x, y, z, qx, qy, qz, qw) for the vehicle from ign topic -e text."""
    stamp = None
    in_header = in_blucy = False
    block = None  # "position" or "orientation" while inside one
    values = {}
    sec = nsec = 0.0
    with open(path, errors="replace") as f:
        for raw in f:
            line = raw.rstrip("\n")
            if line == "header {":
                in_header, sec, nsec = True, 0.0, 0.0
                continue
            if in_header:
                if line.startswith("    sec:"):
                    sec = float(line.split()[1])
                elif line.startswith("    nsec:"):
                    nsec = float(line.split()[1])
                elif line == "}":
                    in_header = False
                    stamp = sec + nsec / 1e9
                continue
            if line == '  name: "blucy"':
                in_blucy, values = True, {}
                continue
            if not in_blucy:
                continue
            stripped = line.strip()
            if stripped in ("position {", "orientation {"):
                block = stripped.split()[0]
            elif stripped == "}" and line.startswith("  }"):
                block = None
            elif line == "}":  # end of this pose entry
                in_blucy = False
                if stamp is not None:
                    yield (stamp,
                           values.get("position.x", 0.0), values.get("position.y", 0.0),
                           values.get("position.z", 0.0),
                           values.get("orientation.x", 0.0), values.get("orientation.y", 0.0),
                           values.get("orientation.z", 0.0), values.get("orientation.w", 0.0))
            elif block and ":" in stripped:
                key, value = stripped.split(":", 1)
                values[f"{block}.{key}"] = float(value)


def to_euler(qx, qy, qz, qw):
    roll = math.atan2(2 * (qw * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (qw * qy - qz * qx))))
    yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    return roll, pitch, yaw


def load(out, step):
    start = float((out / f"start_{step}.txt").read_text())
    rows = sorted({r[0]: r for r in read_poses(out / f"pose_{step}.txt")}.values())
    t = np.array([r[0] - start for r in rows])
    keep = (t >= 0) & (t <= PHASES * PHASE_SECONDS + 1e-6)
    rows = [r for r, k in zip(rows, keep) if k]
    t = t[keep]
    x, y, z = (np.array([r[i] for r in rows]) for i in (1, 2, 3))
    angles = np.array([to_euler(*r[4:8]) for r in rows])
    roll, pitch, yaw = (np.degrees(np.unwrap(angles[:, i])) for i in range(3))
    return t, {"x [m]": x, "y [m]": y, "z [m]": z,
               "roll [deg]": roll, "pitch [deg]": pitch, "yaw [deg]": yaw}


def body_rates(grid, data):
    """Yaw rate [deg/s] and sideways (body y) speed [m/s] from the resampled poses."""
    dt = grid[1] - grid[0]
    yaw = np.radians(data["yaw [deg]"])
    vx = np.gradient(data["x [m]"], dt)
    vy = np.gradient(data["y [m]"], dt)
    sway = -np.sin(yaw) * vx + np.cos(yaw) * vy
    return np.degrees(np.gradient(yaw, dt)), sway


def jitter(signal, dt, window_s=1.0):
    """RMS of what is left after a 1 s moving average: fast wobble only."""
    n = max(3, int(round(window_s / dt)) | 1)
    smooth = np.convolve(signal, np.ones(n) / n, mode="same")
    inner = slice(n, len(signal) - n)
    return float(np.sqrt(np.mean((signal[inner] - smooth[inner]) ** 2)))


def main():
    out, steps = Path(sys.argv[1]), sys.argv[2:4]
    runs = {step: load(out, step) for step in steps}
    grid = np.arange(0.0, PHASES * PHASE_SECONDS, 0.05)
    lines = []
    for step, (t, _) in runs.items():
        lines.append(f"step {step} s: {len(t)} pose samples, "
                     f"mean spacing {np.mean(np.diff(t)) * 1000:.1f} ms of simulated time")
    resampled = {step: {k: np.interp(grid, t, v) for k, v in data.items()} for step, (t, data) in runs.items()}
    a, b = steps
    lines.append("")
    lines.append(f"{'quantity':<12} {'max |diff|':>10}   " +
                 "   ".join(f"end of {name} ({a} / {b})" for name in PHASE_NAMES))
    for key in resampled[a]:
        diff = np.max(np.abs(resampled[a][key] - resampled[b][key]))
        ends = []
        for phase in range(PHASES):
            i = min(len(grid) - 1, int(round((phase + 1) * PHASE_SECONDS / 0.05)) - 1)
            ends.append(f"{resampled[a][key][i]:+8.3f} / {resampled[b][key][i]:+8.3f}")
        lines.append(f"{key:<12} {diff:10.4f}   " + "   ".join(ends))

    rates = {step: body_rates(grid, resampled[step]) for step in steps}
    lines.append("")
    lines.append("Fast wobble (RMS after removing a 1 s moving average); similar values = no new jitter:")
    for step in steps:
        yaw_rate, sway = rates[step]
        lines.append(f"  step {step} s: yaw rate {jitter(yaw_rate, 0.05):.4f} deg/s, "
                     f"sway speed {jitter(sway, 0.05):.5f} m/s")
    report = "\n".join(lines)
    (out / "comparison.txt").write_text(report + "\n")
    print(report)

    fig, axes = plt.subplots(4, 2, figsize=(13, 13), sharex=True)
    fig.suptitle(f"Physics step {a} s vs {b} s (identical thruster inputs)")
    keys = list(resampled[a])
    for ax, key in zip(axes.flat[:6], keys):
        for step in steps:
            ax.plot(grid, resampled[step][key], label=f"{step} s", linewidth=1)
        ax.set_ylabel(key)
    for ax, (index, label) in zip(axes.flat[6:], ((0, "yaw rate [deg/s]"), (1, "sway speed [m/s]"))):
        for step in steps:
            ax.plot(grid, rates[step][index], label=f"{step} s", linewidth=1)
        ax.set_ylabel(label)
    for ax in axes.flat:
        ax.grid(True, alpha=0.3)
        for boundary in (PHASE_SECONDS, 2 * PHASE_SECONDS):
            ax.axvline(boundary, color="gray", linestyle=":")
        ax.legend(fontsize=8)
    for ax in axes[-1]:
        ax.set_xlabel("simulated time [s]  (phases: surge+heave | sway+yaw | coasting)")
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    fig.savefig(out / "comparison.png", dpi=90)
    print(f"Saved {out / 'comparison.png'}")


if __name__ == "__main__":
    main()
