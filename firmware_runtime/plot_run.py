#!/usr/bin/env python3
"""Plot what the vehicle did in one closed-loop run, after the run.

Reads the MQTT recording that every run writes (logs/closed_loop-*/logs/topics.log)
and saves one picture, run_plot.png, next to it.

Usage:
    python3 firmware_runtime/plot_run.py            # newest run
    python3 firmware_runtime/plot_run.py logs/closed_loop-20261127-160915

How time works: topics.log lists messages in the order they arrived. The
firmware clock (clock/timestamp, in ms) is published every 100 ms, so each
message is placed at the most recent clock value seen before it.
"""
import math
import sys
from collections import defaultdict
from pathlib import Path

import matplotlib
matplotlib.use("Agg")  # write a file; no window needed
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parent.parent

# The topics we plot. Anything else in the log is ignored.
WANTED = {
    "NGC/pose/z/actual", "NGC/pose/z/reference",
    "NGC/pose/psi/actual", "NGC/pose/psi/reference",
    "NGC/pose/phi/actual", "NGC/pose/theta/actual",
    "NGC/pose/a/actual",
    "NGC/force/fu/reference", "NGC/force/fv/reference",
    "NGC/force/fw/reference", "NGC/force/tr/reference",
    "controls/angular/position/execution/status",
    "controls/angular/velocity/execution/status",
    "controls/vertical/position/execution/status",
    "controls/vertical/altitude/execution/status",
} | {f"thrusters/VelocityReference{i}" for i in range(1, 7)}


def find_run(argument):
    if argument:
        run = Path(argument).resolve()
    else:
        runs = sorted((ROOT / "logs").glob("closed_loop-*"))
        if not runs:
            sys.exit("No runs found under logs/.")
        run = runs[-1]
    log = run / "logs" / "topics.log"
    if not log.is_file():
        sys.exit(f"No recording at {log}")
    return run, log


def read_log(log):
    """Returns {topic: ([times in s], [values])}."""
    series = defaultdict(lambda: ([], []))
    clock_ms = None
    with open(log, errors="replace") as f:
        for line in f:
            parts = line.split()
            if len(parts) < 2:
                continue
            topic = parts[0]
            if topic == "clock/timestamp":
                try:
                    clock_ms = float(parts[1])
                except ValueError:
                    pass
                continue
            if clock_ms is None or topic not in WANTED:
                continue
            try:
                value = float(parts[1])
            except ValueError:
                continue
            if not math.isfinite(value):
                continue
            times, values = series[topic]
            times.append(clock_ms / 1000.0)
            values.append(value)
    return series


def samples_per_second(times):
    """How many depth samples arrived in each second (0 = data held back)."""
    if not times:
        return [], []
    counts = defaultdict(int)
    for t in times:
        counts[int(t)] += 1
    seconds = list(range(int(times[0]), int(times[-1]) + 1))
    return seconds, [counts[s] for s in seconds]


def main():
    run, log = find_run(sys.argv[1] if len(sys.argv) > 1 else None)
    s = read_log(log)

    end = max((times[-1] for times, _ in s.values() if times), default=0.0)

    def get(topic, scale=1.0, hold=False):
        times, values = s.get(topic, ([], []))
        times, values = list(times), [v * scale for v in values]
        if hold and times:
            # Targets are sent only when they change: hold the last one to the end.
            times.append(end)
            values.append(values[-1])
        return times, values

    deg = 180.0 / math.pi
    fig, axes = plt.subplots(7, 1, figsize=(13, 20), sharex=True)
    fig.suptitle(f"Blucy closed-loop run: {run.name}", fontsize=14)

    ax = axes[0]
    ax.plot(*get("NGC/pose/z/actual"), label="depth (measured)")
    ax.step(*get("NGC/pose/z/reference", hold=True), where="post", label="depth target", linestyle="--")
    ax.invert_yaxis()  # deeper is lower on the page
    ax.set_ylabel("depth [m]")

    ax = axes[1]
    ax.plot(*get("NGC/pose/psi/actual", deg), label="heading (measured)")
    ax.step(*get("NGC/pose/psi/reference", deg, hold=True), where="post", label="heading target", linestyle="--")
    ax.set_ylabel("heading [deg]")

    ax = axes[2]
    ax.plot(*get("NGC/pose/phi/actual", deg), label="roll")
    ax.plot(*get("NGC/pose/theta/actual", deg), label="pitch")
    ax.set_ylabel("angle [deg]")

    ax = axes[3]
    for name, label in (("fu", "fu surge"), ("fv", "fv sway"), ("fw", "fw heave (+ down)"), ("tr", "tr yaw torque")):
        ax.plot(*get(f"NGC/force/{name}/reference"), label=label)
    ax.set_ylabel("force [N] / torque [N·m]")

    ax = axes[4]
    for i in range(1, 7):
        ax.plot(*get(f"thrusters/VelocityReference{i}"), label=f"thruster {i}", linewidth=0.8)
    ax.set_ylabel("thruster command [rpm]")

    ax = axes[5]
    loops = (("angular/position", "heading"), ("angular/velocity", "yaw rate"),
             ("vertical/position", "depth"), ("vertical/altitude", "altitude"))
    for offset, (path, label) in enumerate(loops):
        times, values = get(f"controls/{path}/execution/status", hold=True)
        # 3 = running. Each controller gets its own lane so they don't overlap.
        ax.step(times, [offset * 1.2 + (1 if v == 3 else 0) for v in values], where="post", label=label)
    ax.set_yticks([offset * 1.2 + 0.5 for offset in range(len(loops))])
    ax.set_yticklabels([label for _, label in loops])
    ax.set_ylabel("controller running")

    ax = axes[6]
    seconds, counts = samples_per_second(s.get("NGC/pose/z/actual", ([], []))[0])
    ax.bar(seconds, counts, width=1.0, color="tab:gray")
    ax.set_ylabel("depth samples / s\n(0 = held back)")
    ax.set_xlabel("firmware time [s]")

    for ax in axes:
        ax.grid(True, alpha=0.3)
        if ax.get_legend_handles_labels()[0] and ax is not axes[5]:
            ax.legend(loc="upper right", fontsize=8)
    axes[5].legend(loc="upper right", fontsize=8)

    out = run / "run_plot.png"
    fig.tight_layout(rect=(0, 0, 1, 0.98))
    fig.savefig(out, dpi=90)
    print(f"Saved {out}")


if __name__ == "__main__":
    main()
