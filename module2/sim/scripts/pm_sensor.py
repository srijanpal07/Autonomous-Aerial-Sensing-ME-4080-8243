"""Module 2 – simulated PM sensor, Python REFERENCE version (TA checks).

The sensor students use is the C++ Gazebo plugin (plugins/pm_sensor) with ./module2 pm logging
it. This script is the same sensor in Python, kept to check the plugin against: with
--noise 0 both give the same numbers (steady smoke). It logs Gazebo's true position, not PX4's
estimate.

Reads the drone's position from Gazebo and reports how many smoke particles a low-cost
optical particle counter would see there (particles > 0.3 um per 0.1 L of air, once per
second). The smoke concentration comes from scripts/plume_model.py with the smoke settings of
the running simulation, read once at the start (a straight plume: no changing wind).
The values are illustrative, for teaching.

Run it while a world with the plume is open (./module2 start_sim smoke_plume):   ./module2 pm_ref

Output
  terminal  one line per reading
  topic     /module2/pm_sensor/ref  (gz.msgs.Double, counts per 0.1 L)
  file      logs/pm_<world>_<date-time>.csv:  time_s, x_east_m, y_north_m, z_up_m, count_per_0p1L

Options:  --model NAME   drone model in Gazebo (default: the first x500... model)
          --seed N       random seed for the sensor noise (default: different every run)
          --noise N      0 .. 1 (default: the simulation's pm_sensor.noise)
          --truth        also log the noise-free mean count (TA checks)
"""
import argparse
import math
import os
import random
import sys
import threading
import time
from datetime import datetime

from gz.msgs10.double_pb2 import Double
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node

import smoke_settings
from plume_model import PlumeModel

HERE = os.path.dirname(os.path.abspath(__file__))
LOGS = os.path.normpath(os.path.join(HERE, "..", "logs"))


class PMSensor:
    """Lag and noise of the sensor; plume_model gives the mean count.
    Same simple model as the C++ plugin (plugins/pm_sensor/PmSensor.cc):
        reading = lagged mean + Gaussian noise,  sigma = sqrt((0.40 n value)^2 + (70 n)^2)
    with the noise knob n in 0 .. 1."""

    def __init__(self, model, rng, noise=None):
        sen = model.cfg["sensor"]
        self.model, self.rng = model, rng
        self.lag = sen["lag_s"]
        self.sat = sen["saturation"]
        self.noise = sen["noise"] if noise is None else noise
        self.p, self.floor = 0.40 * self.noise, 70.0 * self.noise
        self.filtered = None     # sensor value before noise (first-order lag)

    def update(self, x, y, z, dt):
        """Advance the sensor by dt seconds at position (x, y, z)."""
        c = self.model.mean_count(x, y, z)
        if self.filtered is None:
            self.filtered = c
        else:
            self.filtered += (c - self.filtered) * (1 - math.exp(-dt / max(self.lag, 1e-3)))

    def read(self):
        """One reading: Gaussian noise, whole counts, 0 .. saturation."""
        v = self.filtered
        sigma = math.sqrt((self.p * v) ** 2 + self.floor ** 2)
        return int(min(max(round(v + sigma * self.rng.gauss(0.0, 1.0)), 0), self.sat))


def find_world(node, timeout=20):
    t0 = time.time()
    while time.time() - t0 < timeout:
        for t in node.topic_list():
            if t.startswith("/world/") and t.endswith("/clock"):
                return t.split("/")[2]
        time.sleep(0.5)
    sys.exit("No Gazebo world found. Start one first, e.g.:  ./module2 start_sim smoke_plume")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--model", default=None)
    ap.add_argument("--seed", type=int, default=None)
    ap.add_argument("--noise", type=float, default=None)
    ap.add_argument("--truth", action="store_true")
    a = ap.parse_args()

    cfg, _, live = smoke_settings.live_or_default_cfg()
    if not live:
        print("Note: no smoke settings from the simulation (/module2/smoke/state); using the defaults.")
    model = PlumeModel(cfg)
    sensor = PMSensor(model, random.Random(a.seed), a.noise)
    period = 1.0 / model.cfg["sensor"]["rate_hz"]
    node = Node()
    world = find_world(node)
    if world != model.cfg["world"]:
        print(f"Note: world '{world}' is open; the sensor's plume is the one in "
              f"'{model.cfg['world']}' (fire at {model.cfg['fire_east_m']:.0f} m E, "
              f"{model.cfg['fire_north_m']:.0f} m N).")

    pub = node.advertise("/module2/pm_sensor/ref", Double)
    os.makedirs(LOGS, exist_ok=True)
    path = os.path.join(LOGS, f"pmref_{world}_{datetime.now():%Y%m%d-%H%M%S}.csv")
    log = open(path, "w")
    log.write(f"# Simulated PM sensor (Python reference, noise {sensor.noise:g}), world {world}; counts = particles > 0.3 um per 0.1 L "
              f"(illustrative)\n# rate {model.cfg['sensor']['rate_hz']} Hz; position = Gazebo world "
              f"frame (x east, y north, z up, m; launch pad at 0 0 0)\n")
    log.write("time_s,x_east_m,y_north_m,z_up_m,count_per_0p1L" + (",mean_count" if a.truth else "") + "\n")

    state = dict(name=a.model, t_last=None, t_next=None, n=0)
    lock = threading.Lock()

    def on_poses(msg):
        t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        with lock:
            pose = None
            for p in msg.pose:
                if (state["name"] is None and p.name.startswith(("x500", "class_quad"))) or p.name == state["name"]:
                    state["name"] = p.name
                    pose = p.position
                    break
            if pose is None:
                return
            if state["t_last"] is None:
                state["t_last"], state["t_next"] = t, t
            dt = t - state["t_last"]
            if dt < 0:                                   # simulation was reset
                state["t_last"] = state["t_next"] = t
                return
            state["t_last"] = t
            sensor.update(pose.x, pose.y, pose.z, max(dt, 1e-3))
            if t + 1e-6 < state["t_next"]:
                return
            state["t_next"] += period
            if state["t_next"] < t:
                state["t_next"] = t + period
            n = sensor.read()
            pub.publish(Double(data=float(n)))
            row = f"{t:.2f},{pose.x:.2f},{pose.y:.2f},{pose.z:.2f},{n}"
            if a.truth:
                row += f",{model.mean_count(pose.x, pose.y, pose.z):.1f}"
            log.write(row + "\n")
            log.flush()
            state["n"] += 1
            bar = "#" * min(40, int(40 * n / 20000))
            print(f"t={t:7.1f} s  x={pose.x:7.1f}  y={pose.y:7.1f}  z={pose.z:5.1f}  "
                  f"count={n:6d}  {bar}", flush=True)

    topic = f"/world/{world}/dynamic_pose/info"
    if not node.subscribe(Pose_V, topic, on_poses):
        sys.exit(f"Could not subscribe to {topic}")
    print(f"PM sensor running in world '{world}'. Logging to {os.path.relpath(path)}. Ctrl+C stops.")
    try:
        while True:
            time.sleep(1.0)
            if state["n"] == 0 and state["name"] is None:
                print("  waiting for a drone (x500...) in the world ...", flush=True)
                time.sleep(4.0)
    except KeyboardInterrupt:
        pass
    finally:
        log.close()
        print(f"\nSaved {state['n']} readings to {path}")


if __name__ == "__main__":
    main()
