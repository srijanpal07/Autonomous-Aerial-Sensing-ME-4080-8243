"""Module 2 – log the simulated PM sensor with PX4's estimated position.

The PM sensor itself runs inside Gazebo (model module2_pm_sensor on the drone, plugins/pm_sensor)
and publishes one count per second. This script tags each count with where PX4 THINKS
the drone is (its EKF estimate, MAVLink LOCAL_POSITION_NED), as on a real flight, and
logs both. Map-making then uses the same position a real drone would have.

Run while a world with drone, sensor and PX4 is running:   ./module2 pm
(In class: ./module2 view_pm for the live view and ./module2 record_all GROUP to record.)

Output
  terminal  one line per reading
  file      logs/pm_<world>_<date-time>.csv:
            time_s, x_east_m, y_north_m, z_up_m, count_per_0p1L, smoke_dir_deg
            (time = Gazebo sim time; position = PX4 estimate in the Gazebo frame:
             x east, y north, z up, m, launch pad at --pad; smoke_dir_deg = direction the
             smoke flowed toward at that moment, compass deg)
  file      logs/pm_<world>_<date-time>_settings.json: the smoke and PM sensor settings at
            the start and after every change (./module2 pm_map and pm_live draw that smoke)

Options:  --pad X Y Z     where the drone started in Gazebo (PX4's local origin) [0 0 0]
          --px4-instance  PX4 instance number [from MODULE2_MAVLINK_PORT, else 0]
          --out FILE      log file [logs/pm_<world>_<date-time>.csv]
          --truth         also log Gazebo's true position and the noise-free mean
                          (turns on the setting pm_sensor.publish_truth)

How the PX4 position arrives: scripts/px4_link.py (its own MAVLink link, UDP port 14560 + instance).
"""
import argparse
import os
import sys
import threading
import time
from datetime import datetime

import json

from gz.msgs10.double_pb2 import Double
from gz.msgs10.float_v_pb2 import Float_V
from gz.msgs10.param_pb2 import Param
from gz.transport13 import Node

import smoke_settings as ss
from px4_link import Px4Link

HERE = os.path.dirname(os.path.abspath(__file__))
LOGS = os.path.normpath(os.path.join(HERE, "..", "logs"))
TOPIC = "/module2/pm_sensor/count"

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
    ap.add_argument("--pad", type=float, nargs=3, default=[0.0, 0.0, 0.0], metavar=("X", "Y", "Z"))
    ap.add_argument("--px4-instance", type=int, default=None)
    ap.add_argument("--truth", action="store_true")
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    inst = a.px4_instance
    if inst is None:
        inst = int(os.environ.get("MODULE2_MAVLINK_PORT", "14540")) - 14540

    node = Node()
    world = find_world(node)
    if TOPIC not in node.topic_list():
        print("Note: no PM readings yet. Is the sensor in the world? Model library: module2_pm_sensor")

    link = Px4Link(14560, inst, a.pad)

    # ---- log ----
    os.makedirs(LOGS, exist_ok=True)
    path = a.out or os.path.join(LOGS, f"pm_{world}_{datetime.now():%Y%m%d-%H%M%S}.csv")
    log = open(path, "w")
    log.write(f"# Simulated PM sensor (Gazebo plugin), world {world}; counts = particles > 0.3 um "
              f"per 0.1 L (illustrative)\n# position = PX4 estimate (LOCAL_POSITION_NED) in the "
              f"Gazebo frame (x east, y north, z up, m; launch pad at {a.pad[0]:g} {a.pad[1]:g} "
              f"{a.pad[2]:g}); time = sim time\n")
    log.write("time_s,x_east_m,y_north_m,z_up_m,count_per_0p1L,smoke_dir_deg"
              + (",gt_x_east_m,gt_y_north_m,gt_z_up_m,mean_count" if a.truth else "") + "\n")

    # ---- smoke settings at the start and after every change ----
    spath = path[:-4] + "_settings.json"
    history = []

    def on_state(msg):
        st = ss.param_to_dict(msg)
        flat = ss.current(st)
        if history and history[-1]["settings"] == flat:
            return
        history.append(dict(time_s=round(st.get("now.sim_time_s", 0.0), 2), settings=flat))
        with open(spath, "w") as f:
            json.dump(dict(log=os.path.basename(path), history=history), f, indent=1)
        if len(history) > 1:
            changed = [k for k in flat if flat[k] != history[-2]["settings"].get(k)]
            print(f"  smoke settings changed: {', '.join(changed)}", flush=True)

    node.subscribe(Param, ss.STATE_TOPIC, on_state)
    if a.truth:
        ss.send({"pm_sensor.publish_truth": True}, node=node)
    lock = threading.Lock()
    pending = {}            # sim time -> [row text, truth text]
    state = dict(n=0, warned=False, t_first_count=None, truth_seen=False)

    def write(stamp):
        row, tr = pending.pop(stamp)
        log.write(row + ("," + tr if a.truth else "") + "\n")
        log.flush()

    def on_count(msg):
        t = round(msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9, 3)
        n = int(msg.data)
        sdir = next((d.value[0] for d in msg.header.data if d.key == "smoke_dir_deg" and d.value), "nan")
        with lock:
            if not link.fresh():
                if not state["warned"]:
                    print("  waiting for PX4's position estimate (MAVLink) ...", flush=True)
                    state["warned"] = True
                return
            x, y, z = link.pos
            row = f"{t:.2f},{x:.2f},{y:.2f},{z:.2f},{n},{sdir}"
            pending.setdefault(t, [None, None])[0] = row
            if not a.truth:
                write(t)
            elif pending[t][1] is not None:
                write(t)
            for old in [k for k in pending if k < t - 5]:     # truth never came
                pending.pop(old)
            state["n"] += 1
            if state["t_first_count"] is None:
                state["t_first_count"] = time.time()
        bar = "#" * min(40, int(40 * n / 20000))
        print(f"t={t:7.1f} s  x={x:7.1f}  y={y:7.1f}  z={z:5.1f}  count={n:6d}  {bar}", flush=True)

    def on_truth(msg):
        t = round(msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9, 3)
        gx, gy, gz, mean = msg.data[:4]
        with lock:
            state["truth_seen"] = True
            pending.setdefault(t, [None, None])[1] = f"{gx:.2f},{gy:.2f},{gz:.2f},{mean:.1f}"
            if pending[t][0] is not None:
                write(t)

    node.subscribe(Double, TOPIC, on_count)
    if a.truth:
        node.subscribe(Float_V, TOPIC + "/truth", on_truth)
    print(f"Logging the PM sensor in world '{world}' with PX4 instance {inst}'s position to "
          f"{os.path.relpath(path)}. Ctrl+C stops.")
    try:
        while True:
            time.sleep(1.0)
            if (a.truth and not state["truth_seen"] and state["t_first_count"]
                    and time.time() - state["t_first_count"] > 5):
                print("  --truth: no truth messages, so nothing is logged. Turn on 'Publish ground "
                      "truth' in the Gazebo panel (or ./module2 smoke set pm_sensor.publish_truth=true).",
                      flush=True)
                state["t_first_count"] = None
    except KeyboardInterrupt:
        pass
    finally:
        link.close()
        log.close()
        print(f"\nSaved {state['n']} readings to {path}\n      smoke settings: {spath}")


if __name__ == "__main__":
    main()
