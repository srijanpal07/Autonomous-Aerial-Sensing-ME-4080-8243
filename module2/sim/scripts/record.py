"""Module 2 – record camera pictures and PM readings for one group.

    ./module2 record_camera G2     pictures only          -> images/ and images.csv
    ./module2 record_pm G2         PM readings only       -> pm.csv
    ./module2 record_all G2        everything             -> images/ and data.csv: time, position,
                                   latitude/longitude, altitude, attitude, camera angles, PM reading
    ./module2 stop_record          stop all of it and save

Files go to recordings/<group>/<date-time>_<name>/. The group (G1 ... G4, GTA) is required.
Pictures: from all cameras in the world, one folder for each: images/drone, images/top, ...

Options:  --rate 1          pictures and readings per second (0.1 ... 10)
          --camera top      only this camera: drone, top, side or follow; several: top,side [all]
          --duration 60     stop by itself after this many seconds [until stop_record]
          --size 640x360    size of the saved pictures [as the camera takes them]
          --name steady     name at the end of the folder [camera, pm or all]
"""
import argparse
import json
import os
import re
import shutil
import signal
import sys
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime

from gz.msgs10.double_pb2 import Double
from gz.msgs10.image_pb2 import Image
from gz.msgs10.param_pb2 import Param
from gz.transport13 import Node
from PIL import Image as Picture

import smoke_settings as ss
from px4_link import Px4Link
from recordings import ROOT

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.normpath(os.path.join(HERE, ".."))
CAMERAS = ("drone", "top", "side", "follow")          # in this order; others after them
GROUPS = ("G1", "G2", "G3", "G4", "GTA")
PM_TOPIC = "/module2/pm_sensor/count"
CAMERA_STATE = "/module2/cameras/state"


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9


def options():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("kind", choices=["camera", "pm", "all"])
    ap.add_argument("group", nargs="?", default="")
    ap.add_argument("--rate", type=float, default=1.0)
    ap.add_argument("--camera", default="all")
    ap.add_argument("--duration", type=float, default=None)
    ap.add_argument("--size", default=None)
    ap.add_argument("--name", default=None)
    a = ap.parse_args()
    a.group = a.group.upper()
    if a.group not in GROUPS:
        what = f"'{a.group}' is not a group." if a.group else "Which group?"
        sys.exit(f"{what}  Use {', '.join(GROUPS[:-1])}, for example:  ./module2 record_{a.kind} G2")
    if not 0.1 <= a.rate <= 10:
        sys.exit("--rate must be between 0.1 and 10 per second")
    if a.duration is not None and a.duration <= 0:
        sys.exit("--duration must be more than 0 seconds")
    if a.size:
        m = re.fullmatch(r"(\d+)x(\d+)", a.size)
        if not m or not all(16 <= int(v) <= 4096 for v in m.groups()):
            sys.exit("--size must look like 640x360")
        a.size = tuple(int(v) for v in m.groups())
    a.name = re.sub(r"[^A-Za-z0-9_-]+", "_", a.name or a.kind)
    return a


class Recorder:
    def __init__(self, a):
        self.a, self.node, self.lock = a, Node(), threading.Lock()
        self.cam_state, self.frames, self.rows, self.pictures = {}, {}, 0, {}
        self.t_first, self.t_next, self.last_wall = None, None, time.time()
        self.done, self.why = threading.Event(), ""
        self.with_pm, self.with_cam = a.kind != "camera", a.kind != "pm"
        self.old_rate, self.link, self.history = None, None, []
        self.pool = ThreadPoolExecutor(3)

    # ---- checks before anything is written ----
    def check(self):
        self.node.subscribe(Param, CAMERA_STATE, lambda m: self.cam_state.update(ss.param_to_dict(m)))
        smoke = ss.read_state(5.0)
        if smoke is None:
            sys.exit("No simulation running (or it is paused). Start the world first.")
        if self.with_pm:
            if not smoke.get("now.has_sensor"):
                sys.exit("No PM sensor on the drone. Add module2_pm_sensor from the Model library first.")
            self.old_rate = smoke["pm_sensor.rate_hz"]
        if self.with_cam:
            t0 = time.time()
            while not self.cam_state and time.time() - t0 < 3:
                time.sleep(0.05)
            have = [k[:-6] for k in self.cam_state if k.endswith(".topic")]
            have.sort(key=lambda c: (CAMERAS.index(c) if c in CAMERAS else len(CAMERAS), c))
            want = have if self.a.camera == "all" else [c.strip() for c in self.a.camera.split(",") if c.strip()]
            missing = [c for c in want if c not in have]
            if missing or not want:
                sys.exit(f"No camera '{', '.join(missing) or self.a.camera}' in the world. "
                         f"Cameras: {', '.join(have) or 'none'}")
            self.cams = list(dict.fromkeys(want))
        if self.a.kind == "all":
            self.link = Px4Link(14570)
            if not self.link.wait(6):
                sys.exit("PX4 sends no position. Is it running (./module2 start_px4)?\n" + self.link.error)

    # ---- files ----
    def open_files(self):
        a = self.a
        self.dir = os.path.join(ROOT, a.group, f"{datetime.now():%Y%m%d-%H%M%S}_{a.name}")
        os.makedirs(self.dir)
        if self.with_cam:
            for c in self.cams:
                os.makedirs(os.path.join(self.dir, "images", c))
        name = {"camera": "images.csv", "pm": "pm.csv", "all": "data.csv"}[a.kind]
        self.csv = open(os.path.join(self.dir, name), "w")
        if a.kind == "all":
            self.csv.write(
                f"# Module 2, group {a.group}: position and attitude = PX4's estimate; time = simulation time\n"
                "# x east, y north, z up in m from the launch pad; PM count = particles per 0.1 L; angles in degrees\n"
                "time_s,x_east_m,y_north_m,z_up_m,count_per_0p1L,smoke_dir_deg,latitude_deg,longitude_deg,"
                "altitude_amsl_m,roll_deg,pitch_deg,yaw_deg,camera_tilt_deg,camera_pan_deg,camera_fov_deg"
                + "".join(f",image_{c}" for c in self.cams) + "\n")
        elif a.kind == "pm":
            self.csv.write("time_s,count_per_0p1L\n")
        else:
            self.csv.write("time_s,camera,image\n")

    # ---- one row, and its pictures ----
    def save_pictures(self, t):
        names = []
        for c in self.cams:
            msg = self.frames.get(c)
            if msg is None or abs(t - stamp(msg)) > 0.5:
                names.append("")
                continue
            self.pictures[c] = self.pictures.get(c, 0) + 1
            name = f"images/{c}/{c}_{self.rows + 1:04d}.jpg"
            self.pool.submit(self.write_picture, msg, os.path.join(self.dir, name))
            names.append(name)
        return names

    def write_picture(self, msg, path):
        try:
            pic = Picture.frombytes("RGB", (msg.width, msg.height), msg.data)
            if self.a.size and self.a.size != pic.size:
                pic = pic.resize(self.a.size, Picture.LANCZOS)
            pic.save(path, quality=90)
        except Exception as e:                      # say it, but keep recording
            print(f"Could not save {os.path.basename(path)}: {e}", flush=True)

    def due(self, t):
        """True when the next row is due at simulation time t."""
        self.last_wall = time.time()
        if self.t_first is not None and t < self.t_first:
            self.finish("the simulation was reset")
        if self.done.is_set():
            return False
        if self.t_first is None:
            self.t_first = self.t_next = t
        if self.a.duration is not None and t - self.t_first >= self.a.duration - 1e-6:
            self.finish(f"{self.a.duration:g} s recorded")
            return False
        if t < self.t_next - 0.02:
            return False
        self.t_next = max(self.t_next + 1.0 / self.a.rate, t + 0.5 / self.a.rate)
        return True

    def on_frame(self, cam, msg):
        with self.lock:
            self.frames[cam] = msg
            if self.a.kind != "camera" or cam != self.cams[0]:
                return
            t = stamp(msg)
            if len(self.frames) < len(self.cams) or not self.due(t):
                return
            for c, name in zip(self.cams, self.save_pictures(t)):
                self.csv.write(f"{t:.2f},{c},{name}\n")
            self.rows += 1
            self.csv.flush()

    def on_count(self, msg):
        with self.lock:
            t = stamp(msg)
            if not self.due(t):
                return
            n = int(msg.data)
            if self.a.kind == "pm":
                self.csv.write(f"{t:.2f},{n}\n")
            else:
                sdir = next((d.value[0] for d in msg.header.data if d.key == "smoke_dir_deg" and d.value), "nan")
                pos = self.link.pos if self.link.fresh() else (float("nan"),) * 3
                gps, att = self.link.gps or (float("nan"),) * 3, self.link.att or (float("nan"),) * 3
                look = [self.cam_state.get(f"drone.{k}", float("nan")) for k in ("tilt_deg", "pan_deg", "fov_deg")]
                row = [f"{t:.2f}"] + [f"{v:.2f}" for v in pos] + [str(n), sdir, f"{gps[0]:.7f}", f"{gps[1]:.7f}",
                       f"{gps[2]:.2f}"] + [f"{v:.2f}" for v in att] + [f"{v:.1f}" for v in look]
                self.csv.write(",".join(row + self.save_pictures(t)) + "\n")
            self.rows += 1
            self.csv.flush()

    def on_smoke(self, msg):
        """Keep the smoke and sensor settings with the readings (the map needs them)."""
        st = ss.param_to_dict(msg)
        flat = ss.current(st)
        if not self.history or self.history[-1]["settings"] != flat:
            self.history.append(dict(time_s=round(st.get("now.sim_time_s", 0.0), 2), settings=flat))

    # ---- run ----
    def finish(self, why):
        self.why = self.why or why
        self.done.set()

    def run(self):
        self.check()
        self.open_files()
        began = time.time()
        if self.with_pm:
            if self.old_rate != self.a.rate:
                ss.send({"pm_sensor.rate_hz": self.a.rate})
            self.node.subscribe(Param, ss.STATE_TOPIC, self.on_smoke)
        if self.with_cam:
            for c in self.cams:
                self.node.subscribe(Image, self.cam_state[c + ".topic"], lambda m, c=c: self.on_frame(c, m))
            t0 = time.time()
            while len(self.frames) < len(self.cams) and time.time() - t0 < 5:
                time.sleep(0.05)
        if self.with_pm:
            self.node.subscribe(Double, PM_TOPIC, self.on_count)
        what = {"camera": "pictures", "pm": "PM readings", "all": "pictures, PM readings, position and attitude"}
        cams = f"Cameras: {', '.join(self.cams)}\n" if self.with_cam else ""
        print(f"Recording {what[self.a.kind]}, {self.a.rate:g} per second.\n{cams}"
              f"Folder: {os.path.relpath(self.dir, SIM)}\n"
              + (f"Stops by itself after {self.a.duration:g} s." if self.a.duration else
                 "Stop and save:  ./module2 stop_record"), flush=True)
        for sig in (signal.SIGINT, signal.SIGTERM):
            signal.signal(sig, lambda *_: self.finish("stopped"))
        while not self.done.wait(0.5):
            if time.time() - self.last_wall > 15:
                self.finish("no data for 15 s (simulation paused or closed)")
        with self.lock:
            self.csv.close()
        self.pool.shutdown(wait=True)
        if self.with_pm:
            base = "data" if self.a.kind == "all" else "pm"
            with open(os.path.join(self.dir, base + "_settings.json"), "w") as f:
                json.dump(dict(log=base + ".csv", history=self.history), f, indent=1)
            if self.old_rate != self.a.rate:
                ss.send({"pm_sensor.rate_hz": self.old_rate})
        plan = os.path.join(SIM, "logs", "survey_plan.json")       # a survey flown meanwhile
        if self.a.kind == "all" and os.path.exists(plan) and os.path.getmtime(plan) > began - 300:
            shutil.copy(plan, self.dir)
        lines = [f"Saved in {os.path.relpath(self.dir, SIM)}  ({self.why})"]
        if self.with_pm:
            lines.append(f"  {os.path.basename(self.csv.name):<16}{self.rows} rows")
        if self.with_cam:
            lines += [f"  {'images/' + c:<16}{self.pictures.get(c, 0)} pictures" for c in self.cams]
        print("\n".join(lines), flush=True)
        os._exit(0)


if __name__ == "__main__":
    Recorder(options()).run()
