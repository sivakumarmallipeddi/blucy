#!/usr/bin/env python3
"""Empirical thruster direction test for the Blucy Gazebo model.

Launches a headless Gazebo Fortress server (``ign gazebo -s -r``) with the
Blucy model, fires each thruster in turn with a positive motor-rpm command on
``/blucy/thrusterN/rpm`` and measures how the vehicle moves.  A no-thrust
baseline run is subtracted from every thruster run.

Results are reported in the vehicle body frame at the start of each run, both
in Gazebo's FLU convention (x forward, y port, z up) and in the firmware's
FRD/NED convention (x forward, y starboard, z down, +yaw clockwise from above).

By default a stripped copy of gazebo/worlds/underwater.world is used: the
Fuel turbidity generator include and the rendering Sensors system are removed
(they do not affect rigid-body dynamics) and Blucy is spawned level at 10 m
depth.  Use --world to run a different world file unchanged.

The script only kills the process group it started, and runs everything in a
private IGN_PARTITION so it never talks to another Gazebo instance.
"""

import argparse
import math
import os
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
GAZEBO_DIR = os.path.join(ROOT, "gazebo")
PLUGIN_DIR = os.path.join(GAZEBO_DIR, "plugins", "lib")
DEFAULT_WORLD = os.path.join(GAZEBO_DIR, "worlds", "underwater.world")
WORLD_NAME = "underwater_world"
MODEL_NAME = "blucy"
NUM_THRUSTERS = 6


# --------------------------------------------------------------------------
# Small quaternion helpers (w, x, y, z)
# --------------------------------------------------------------------------
def q_conj(q):
    w, x, y, z = q
    return (w, -x, -y, -z)


def q_mul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw)


def q_rotate(q, v):
    p = (0.0, v[0], v[1], v[2])
    r = q_mul(q_mul(q, p), q_conj(q))
    return (r[1], r[2], r[3])


def q_to_rpy(q):
    w, x, y, z = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    s = max(-1.0, min(1.0, 2 * (w * y - z * x)))
    pitch = math.asin(s)
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return (roll, pitch, yaw)


# --------------------------------------------------------------------------
# Pose listener: one long-lived `ign topic -e` process, parsed incrementally
# --------------------------------------------------------------------------
class PoseListener:
    def __init__(self, ign, topic, env):
        self.lock = threading.Lock()
        self.latest = None  # (sim_time, pos, quat)
        self.proc = subprocess.Popen(
            [ign, "topic", "-e", "-t", topic],
            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True,
            env=env, start_new_session=True)
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        # Pose_V text format: header { stamp { sec nsec } } then repeated
        # pose { name id position {x y z} orientation {x y z w} }.  Zero-valued
        # fields are omitted by protobuf, so default everything to 0 (w too,
        # but w is only omitted when exactly 0).
        depth = 0
        path = []
        msg_time = None
        cur = None
        stamp = {}
        for raw in self.proc.stdout:
            line = raw.strip()
            if not line:
                continue
            if line.endswith("{"):
                name = line[:-1].strip()
                path.append(name)
                depth += 1
                if path == ["header"]:
                    stamp = {}
                if path == ["pose"]:
                    cur = {"name": None, "position": {}, "orientation": {}}
                continue
            if line == "}":
                if path == ["pose"] and cur is not None:
                    if cur["name"] == MODEL_NAME and msg_time is not None:
                        p = cur["position"]
                        o = cur["orientation"]
                        pos = (p.get("x", 0.0), p.get("y", 0.0), p.get("z", 0.0))
                        quat = (o.get("w", 0.0), o.get("x", 0.0),
                                o.get("y", 0.0), o.get("z", 0.0))
                        n = math.sqrt(sum(c * c for c in quat))
                        if n > 0.5:
                            quat = tuple(c / n for c in quat)
                            with self.lock:
                                self.latest = (msg_time, pos, quat)
                    cur = None
                if path == ["header", "stamp"]:
                    msg_time = stamp.get("sec", 0) + stamp.get("nsec", 0) * 1e-9
                if path:
                    path.pop()
                depth -= 1
                continue
            m = re.match(r'^(\w+):\s*(.*)$', line)
            if not m:
                continue
            key, val = m.group(1), m.group(2)
            if path == ["header", "stamp"] and key in ("sec", "nsec"):
                stamp[key] = int(val)
            elif cur is not None and path == ["pose"] and key == "name":
                cur["name"] = val.strip('"')
            elif cur is not None and len(path) == 2 and path[0] == "pose" \
                    and path[1] in ("position", "orientation"):
                try:
                    cur[path[1]][key] = float(val)
                except ValueError:
                    pass

    def get(self):
        with self.lock:
            return self.latest

    def wait_for_time_after(self, t, timeout):
        """Block until a sample with sim time >= t arrives."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            s = self.get()
            if s is not None and s[0] >= t:
                return s
            time.sleep(0.02)
        raise TimeoutError("no pose sample with sim time >= %.3f" % t)

    def stop(self):
        try:
            os.killpg(self.proc.pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
        try:
            self.proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(self.proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass


# --------------------------------------------------------------------------
# Gazebo helpers
# --------------------------------------------------------------------------
def make_test_world(src, dst, depth):
    with open(src) as f:
        sdf = f.read()
    # Drop the Fuel include (network resource, not needed for dynamics).
    sdf = re.sub(r'<include>\s*<pose>[^<]*</pose>\s*<uri>https?://[^<]*</uri>\s*</include>',
                 '', sdf)
    # Drop the rendering Sensors system (lidars/camera need GPU rendering).
    sdf = re.sub(r'<plugin filename="ignition-gazebo-sensors-system".*?</plugin>',
                 '', sdf, flags=re.S)
    # Absolute URDF uri and a level start pose well below the origin.
    urdf = os.path.join(GAZEBO_DIR, "urdf", "blucy.urdf")
    sdf = re.sub(r'(<include>\s*<name>blucy</name>\s*)<pose>[^<]*</pose>(\s*)<uri>[^<]*</uri>',
                 r'\1<pose>0 0 %g 0 0 0</pose>\2<uri>%s</uri>' % (-depth, urdf), sdf)
    with open(dst, "w") as f:
        f.write(sdf)


class Sim:
    def __init__(self, args, env, workdir, label="run"):
        self.args = args
        self.env = env
        self.ign = args.ign
        self.proc = None
        self.listener = None
        self.workdir = workdir
        self.log_path = os.path.join(workdir, "gazebo_%s.log" % label)

    def start(self):
        world = self.args.world
        if world is None:
            world = os.path.join(self.workdir, "thruster_test.world")
            if not os.path.exists(world):
                make_test_world(DEFAULT_WORLD, world, self.args.depth)
        self.log = open(self.log_path, "w")
        cmd = [self.ign, "gazebo", "-s", "-r", "-v", "3", world]
        if self.args.world is not None:
            cmd.insert(4, "--headless-rendering")
        print("Launching: %s" % " ".join(cmd), file=sys.stderr, flush=True)
        self.proc = subprocess.Popen(cmd, stdout=self.log, stderr=subprocess.STDOUT,
                                     env=self.env, start_new_session=True,
                                     cwd=GAZEBO_DIR)
        self.listener = PoseListener(
            self.ign, "/world/%s/dynamic_pose/info" % WORLD_NAME, self.env)
        deadline = time.monotonic() + self.args.startup_timeout
        while time.monotonic() < deadline:
            if self.proc.poll() is not None:
                raise RuntimeError("Gazebo exited early (code %s); see %s"
                                   % (self.proc.returncode, self.log_path))
            if self.listener.get() is not None:
                return
            time.sleep(0.2)
        raise TimeoutError("model pose not seen within %.0f s; see %s"
                           % (self.args.startup_timeout, self.log_path))

    def stop(self):
        if self.listener is not None:
            self.listener.stop()
        if self.proc is not None and self.proc.poll() is None:
            for sig, wait in ((signal.SIGINT, 5), (signal.SIGTERM, 5), (signal.SIGKILL, 3)):
                try:
                    os.killpg(self.proc.pid, sig)
                except ProcessLookupError:
                    break
                try:
                    self.proc.wait(timeout=wait)
                    break
                except subprocess.TimeoutExpired:
                    continue
        if self.proc is not None:
            # Also reap anything left in the group (ruby wrapper children).
            try:
                os.killpg(self.proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass

    def run_cmd(self, cmd, timeout=10):
        r = subprocess.run(cmd, env=self.env, capture_output=True, text=True,
                           timeout=timeout)
        return r

    def publish_rpm(self, idx, rpm):
        cmd = [self.ign, "topic", "-t", "/blucy/thruster%d/rpm" % idx,
               "-m", "ignition.msgs.Double", "-p", "data: %r" % float(rpm)]
        self.run_cmd(cmd)

    def zero_all(self, repeats=2):
        for _ in range(repeats):
            for i in range(1, NUM_THRUSTERS + 1):
                self.publish_rpm(i, 0.0)


# --------------------------------------------------------------------------
# Measurement
# --------------------------------------------------------------------------
def measure(sim, idx, rpm, duration):
    """Return body-frame (FLU) displacement and rpy change for one run.

    idx=None is the baseline (no thrust)."""
    lis = sim.listener
    s0 = lis.wait_for_time_after(0.0, 10)
    t0, p0, q0 = s0
    t_end = t0 + duration
    last_pub = -1e9
    while True:
        s = lis.get()
        if s[0] >= t_end:
            break
        if idx is not None and time.monotonic() - last_pub > 0.4:
            sim.publish_rpm(idx, rpm)  # republish: plugin holds last value
            last_pub = time.monotonic()
        time.sleep(0.02)
    t1, p1, q1 = lis.get()
    if idx is not None:
        for _ in range(3):
            sim.publish_rpm(idx, 0.0)
    dw = tuple(b - a for a, b in zip(p0, p1))
    d_body = q_rotate(q_conj(q0), dw)            # displacement in start body frame
    q_rel = q_mul(q_conj(q0), q1)                # rotation in start body frame
    rpy = q_to_rpy(q_rel)
    return {"t": t1 - t0, "d": d_body, "rpy": rpy}


def flu_to_frd(r):
    dx, dy, dz = r["d"]
    rr, pp, yy = r["rpy"]
    return {"t": r["t"], "d": (dx, -dy, -dz), "rpy": (rr, -pp, -yy)}


def sub(a, b):
    return {"t": a["t"],
            "d": tuple(x - y for x, y in zip(a["d"], b["d"])),
            "rpy": tuple(x - y for x, y in zip(a["rpy"], b["rpy"]))}


def dominant(r, lin_thresh=0.01, ang_thresh=math.radians(0.5)):
    """Rank FRD effects; e.g. '+heave(down)' or '-yaw(ccw)'."""
    pos_d = ("+surge(fwd)", "+sway(stbd)", "+heave(down)")
    neg_d = ("-surge(aft)", "-sway(port)", "-heave(up)")
    pos_a = ("+roll(stbd down)", "+pitch(nose up)", "+yaw(nose stbd, cw)")
    neg_a = ("-roll(port down)", "-pitch(nose down)", "-yaw(nose port, ccw)")
    out = []
    for i, v in enumerate(r["d"]):
        if abs(v) >= lin_thresh:
            out.append((abs(v) / lin_thresh, pos_d[i] if v > 0 else neg_d[i]))
    for i, v in enumerate(r["rpy"]):
        if abs(v) >= ang_thresh:
            out.append((abs(v) / ang_thresh, pos_a[i] if v > 0 else neg_a[i]))
    out.sort(reverse=True)
    return ", ".join(n for _, n in out) or "none"


def fmt_row(label, r):
    d = r["d"]
    a = [math.degrees(v) for v in r["rpy"]]
    return ("%-10s %8.4f %8.4f %8.4f | %8.3f %8.3f %8.3f" %
            (label, d[0], d[1], d[2], a[0], a[1], a[2]))


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--rpm", type=float, default=2000.0,
                    help="motor rpm command (plugin limit +/-3000), default 2000")
    ap.add_argument("--duration", type=float, default=3.0,
                    help="sim seconds of thrust per run, default 3")
    ap.add_argument("--settle", type=float, default=1.0,
                    help="sim seconds after spawn before thrust starts, default 1")
    ap.add_argument("--thrusters", default="1,2,3,4,5,6")
    ap.add_argument("--depth", type=float, default=10.0,
                    help="spawn depth for the stripped test world, default 10 m")
    ap.add_argument("--world", default=None,
                    help="use this world file unchanged instead of the stripped copy")
    ap.add_argument("--startup-timeout", type=float, default=120.0)
    ap.add_argument("--ign", default=shutil.which("ign") or "ign")
    ap.add_argument("--keep-log", action="store_true",
                    help="keep the temporary directory with the Gazebo log")
    args = ap.parse_args()

    for lib in ("libApplyBuoyancySystem.so", "libApplyHydrodynamicSystem.so",
                "libApplyThrusterSystem.so"):
        if not os.path.isfile(os.path.join(PLUGIN_DIR, lib)):
            sys.exit("Missing %s; build the plugins first (see README.md)." % lib)

    thrusters = [int(x) for x in args.thrusters.split(",") if x.strip()]
    workdir = tempfile.mkdtemp(prefix="blucy_thruster_test_")
    env = dict(os.environ)
    env["IGN_PARTITION"] = "blucy_thruster_test_%d" % os.getpid()
    env["IGN_GAZEBO_RESOURCE_PATH"] = GAZEBO_DIR + (
        ":" + env["IGN_GAZEBO_RESOURCE_PATH"] if env.get("IGN_GAZEBO_RESOURCE_PATH") else "")
    env["IGN_GAZEBO_SYSTEM_PLUGIN_PATH"] = PLUGIN_DIR + (
        ":" + env["IGN_GAZEBO_SYSTEM_PLUGIN_PATH"] if env.get("IGN_GAZEBO_SYSTEM_PLUGIN_PATH") else "")

    def on_signal(signum, _frame):
        raise KeyboardInterrupt("signal %d" % signum)

    signal.signal(signal.SIGTERM, on_signal)

    results = {}
    rc = 0
    sim = None
    try:
        def one_run(label, idx):
            # Fresh server per run: in Fortress 6 a world reset rewinds poses
            # and time but not the physics engine's velocities, so runs would
            # inherit motion from the previous one.
            nonlocal sim
            run_env = dict(env)
            run_env["IGN_PARTITION"] = "%s_%s" % (env["IGN_PARTITION"], label)
            sim = Sim(args, run_env, workdir, label)
            try:
                sim.start()
                sim.zero_all(repeats=1)
                s = sim.listener.wait_for_time_after(0.0, 10)
                sim.listener.wait_for_time_after(s[0] + args.settle, 60)
                r = measure(sim, idx, args.rpm, args.duration)
            finally:
                sim.stop()
            print(fmt_row(label, r) + "   (raw FLU, %.2f s sim)" % r["t"], flush=True)
            return r

        print("\nRaw runs, body FLU frame: dx dy dz [m] | droll dpitch dyaw [deg]")
        base = one_run("baseline", None)
        for i in thrusters:
            results[i] = one_run("thruster%d" % i, i)
        base2 = one_run("baseline2", None)

        print("\nBaseline-subtracted, rpm=%+g for %.1f s sim" % (args.rpm, args.duration))
        print("\nGazebo FLU (x fwd, y port, z up, roll/pitch/yaw right-handed):")
        print("%-10s %8s %8s %8s | %8s %8s %8s" %
              ("", "dx", "dy", "dz", "droll", "dpitch", "dyaw"))
        net = {i: sub(r, base) for i, r in results.items()}
        for i, r in net.items():
            print(fmt_row("thruster%d" % i, r))
        print("\nFirmware FRD (x fwd, y stbd, z down, +yaw clockwise from above):")
        print("%-10s %8s %8s %8s | %8s %8s %8s  dominant" %
              ("", "dx", "dy", "dz", "droll", "dpitch", "dyaw"))
        for i, r in net.items():
            f = flu_to_frd(r)
            print(fmt_row("thruster%d" % i, f) + "  " + dominant(f))
        drift = sub(base2, base)
        print("\nBaseline repeatability (baseline2 - baseline): " + fmt_row("", drift))
    except KeyboardInterrupt:
        print("Interrupted.", file=sys.stderr)
        rc = 130
    except Exception as e:  # noqa: BLE001
        print("Thruster direction test failed: %s" % e, file=sys.stderr)
        rc = 1
    finally:
        if sim is not None:
            sim.stop()
        if args.keep_log or rc != 0:
            print("Gazebo log kept in %s" % workdir, file=sys.stderr)
        else:
            shutil.rmtree(workdir, ignore_errors=True)
    return rc


if __name__ == "__main__":
    sys.exit(main())
