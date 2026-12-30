"""Module 2 – does everything of the four meetings work on this laptop?

    ./module2 check            all checks, about 6 minutes (longer when the simulation is slow). Windows open and close by themselves:
                               do not use the laptop meanwhile
    ./module2 check --quick    only the installation, a few seconds, opens nothing
    ./module2 check --meeting 1        only this part again, after a repair (1, or 2 = Meetings 2 to 4)

It does what the students do, only shorter: open a world, add the drone, start PX4 and QGroundControl,
fly, look through the cameras, measure the smoke, record, fly one mission with the class quad, stitch
and overlay. It leaves the students' files as they are. Its own go to logs/check/:
report.txt (copy it to notes/course-laptops.md), the pictures it made and the messages of the programs.

ok = works.  LOOK = works, but read the line.  FAILED = fix this first; the line says where to look.
"""
import argparse
import asyncio
import contextlib
import glob
import io
import json
import os
import re
import shutil
import signal
import socket
import subprocess
import sys
import threading
import time
import urllib.request

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.normpath(os.path.join(HERE, ".."))
OUT = os.path.join(SIM, "logs", "check")
PX4 = os.environ.get("PX4_DIR", os.path.expanduser("~/px4-module2/PX4-Autopilot"))
BUILD = os.path.join(PX4, "build", "px4_sitl_default")
QGC = os.path.join(SIM, "qgc", "QGroundControl-x86_64.AppImage")
STUDENT_DRONE = [os.path.join(SIM, "models", "class_quad", "model.sdf"),
                 os.path.join(SIM, "models", "class_quad", "model.config"),
                 os.path.join(SIM, "drones", "22001_gz_class_quad")]
GOOD, SLOW = 0.8, 0.4                         # simulation speed, 1 = real time
SETUP = "setup/LAPTOP_SETUP.md"
ENV = dict(os.environ, MODULE2_NO_OPEN="1", MODULE2_RECORDINGS=os.path.join(OUT, "recordings"), PYTHONUNBUFFERED="1")
for _k in ("__NV_PRIME_RENDER_OFFLOAD", "__GLX_VENDOR_LIBRARY_NAME", "__EGL_VENDOR_LIBRARY_FILENAMES"):
    ENV.pop(_k, None)                         # ./module2 sets these for Gazebo itself, as in class


# ---- the report -------------------------------------------------------------------------------

class Stop(Exception):
    """The rest of this part makes no sense any more."""


class Report:
    def __init__(self):
        self.lines, self.count = [], {"ok": 0, "LOOK": 0, "FAILED": 0}
        self.colour = {"ok": "\033[32m", "LOOK": "\033[33m", "FAILED": "\033[1;31m"} if sys.stdout.isatty() else {}

    def say(self, text=""):
        self.lines.append(text)
        print(text, flush=True)

    def part(self, text):
        self.say(f"\n{text}")

    def _add(self, kind, text, hint=""):
        self.count[kind] += 1
        self.lines.append(f"  {kind:<7}{text}" + (f"\n         -> {hint}" if hint else ""))
        end = "\033[0m" if self.colour else ""
        print(f"  {self.colour.get(kind, '')}{kind:<7}{end}{text}" + (f"\n         -> {hint}" if hint else ""), flush=True)

    def ok(self, text):
        self._add("ok", text)

    def look(self, text, hint=""):
        self._add("LOOK", text, hint)

    def failed(self, text, hint="", stop=False):
        self._add("FAILED", text, hint)
        if stop:
            raise Stop

    def ok_or_look(self, good, text, hint):
        self.ok(text) if good else self.look(text, hint)

    def test(self, good, text, bad=None, hint="", stop=False):
        if good:
            self.ok(text)
        else:
            self.failed(bad or text, hint, stop)
        return bool(good)


R = Report()


def out(*cmd, timeout=20, env=None):
    """What a program prints ('' when it is missing or fails)."""
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout, env=env or ENV)
        return r.stdout.strip() if r.returncode == 0 else ""
    except (OSError, subprocess.TimeoutExpired):
        return ""


def pids(pattern, *how):
    return [int(p) for p in out("pgrep", *(how or ("-f",)), pattern).split()]


def wait_until(test, seconds, step=0.5):
    t0 = time.time()
    while time.time() - t0 < seconds:
        got = test()
        if got:
            return got
        time.sleep(step)
    return test()


# ---- part 1: the laptop and what is installed ---------------------------------------------------

def check_laptop():
    R.part("The laptop")
    release = dict(re.findall(r'^(\w+)="?([^"\n]*)', open("/etc/os-release").read(), re.M))
    if release.get("VERSION_CODENAME") in ("jammy", "noble"):
        R.ok(release["PRETTY_NAME"] + ", kernel " + os.uname().release)
    else:
        R.look(release.get("PRETTY_NAME", "?"), "Tested on Ubuntu 22.04 and 24.04 only.")
    session = os.environ.get("XDG_SESSION_TYPE", "")
    if session == "wayland":
        R.look("Desktop session: Wayland", f"Tested with Xorg. At the login screen: gear icon > Ubuntu on Xorg ({SETUP}, step 1).")
    elif session:
        R.ok(f"Desktop session: {session}")
    memory = int(re.search(r"MemTotal:\s+(\d+)", open("/proc/meminfo").read())[1]) / 1e6
    cores = os.cpu_count()
    R.ok_or_look(memory > 14.5, f"{memory:.0f} GB memory, {cores} processor threads",
                 "16 GB are recommended: close the browser and other programs in class.")
    free = shutil.disk_usage(SIM).free / 1e9
    R.ok_or_look(free > 15, f"{free:.0f} GB free on the disk", "Photos and flight logs need several GB.")
    logs = os.path.join(BUILD, "rootfs", "log")
    size = sum(os.path.getsize(f) for f in glob.glob(logs + "/**/*.ulg", recursive=True)) / 1e9
    if size > 5:
        R.look(f"PX4's flight logs take {size:.0f} GB", f"They can be deleted: rm -r {logs}")

    supplies = glob.glob("/sys/class/power_supply/*/")
    read = lambda d, f: open(d + f).read().strip() if os.path.exists(d + f) else ""     # noqa: E731
    laptop = any(read(d, "type") == "Battery" and read(d, "scope") != "Device" for d in supplies)
    if laptop and any(read(d, "status") == "Discharging" for d in supplies if read(d, "type") == "Battery"):
        R.look("Runs on battery", "Plug it in: on battery the graphics card is much slower.")
    profile = os.environ.get("MODULE2_POWER_MODE") or out("powerprofilesctl", "get")
    modes = out("powerprofilesctl", "list")
    if profile == "performance" or (profile and modes and "performance" not in modes):
        R.ok(f"Power mode: {profile}")
    elif profile:
        R.look(f"Power mode: {profile}", "Faster:  powerprofilesctl set performance   (or battery menu, top right > Power Mode)")

    # graphics: the same settings as ./module2 uses for Gazebo (use_nvidia)
    nvidia = out("nvidia-smi", "--query-gpu=name,driver_version,memory.total", "--format=csv,noheader")
    if nvidia:
        name, driver, mem = nvidia.splitlines()[0].split(", ")
        R.ok(f"Graphics card: {name}, {mem}, driver {driver}")
    elif re.search(r"(VGA|3D|Display).*NVIDIA", out("lspci")):
        R.failed("This laptop has an NVIDIA card, but its driver does not work", f"{SETUP}, step 2.")
    draws = re.search(r"OpenGL renderer string: (.*)", out("glxinfo", "-B", env=os.environ))
    if not draws:
        R.look("Could not ask the graphics card (glxinfo)", "sudo apt install mesa-utils; and run this check on the laptop's own screen.")
    elif re.search("llvmpipe|softpipe|swrast", draws[1]):
        R.failed(f"Windows are drawn by the processor, not by a graphics card ({draws[1]})", f"Much too slow. {SETUP}, step 2.")
    elif nvidia and "NVIDIA" not in draws[1]:
        R.failed(f"Windows are drawn by {draws[1]}, not by the NVIDIA card", f"{SETUP}, step 6, 'If Gazebo crashes'.")
    else:
        R.ok(f"Windows are drawn by: {draws[1]}")
    if not nvidia:
        R.look("No NVIDIA card in use", "It can work with another card; the simulation speed below decides.")


def check_installed():
    R.part("Installed programs")
    again = "bash setup/install_all.sh"
    gz = out("gz", "sim", "--versions")
    R.test(re.search(r"^8\.", gz, re.M), f"Gazebo {gz.splitlines()[0] if gz else ''}", "Gazebo 8 (Harmonic) not found", again)
    version = out("git", "-C", PX4, "describe", "--tags")
    good = os.path.exists(os.path.join(BUILD, "bin", "px4"))
    R.test(good, f"PX4 {version}, built", f"PX4 is not built in {PX4}", again)
    if good and version != "v1.16.2":
        R.look(f"PX4 version is {version or 'unknown'}", "Tested with v1.16.2.")
    plugins = os.path.join(BUILD, "src", "modules", "simulation", "gz_plugins")
    R.test(all(os.path.exists(os.path.join(plugins, f"lib{p}System.so")) for p in ("GstCamera", "OpticalFlow")),
           "PX4's Gazebo plugins, with camera video", "PX4 was built without its camera video plugin",
           f"Run setup/install_system.sh, delete {BUILD}, then {again}")
    R.test(out("gst-inspect-1.0", "x264enc") and out("gst-inspect-1.0", "rtph264pay"), "Video encoder",
           "Video encoder missing (GStreamer)", again)
    ours = glob.glob(os.path.join(SIM, "build", "plugins", "lib", "*.so"))
    R.ok_or_look(len(ours) >= 6, f"Our Gazebo plugins ({len(ours)})", "They are built at the next start (1-2 min).")
    missing = []
    for m in ("mavsdk_grpc", "pymavlink", "numpy", "matplotlib", "PIL", "gz.transport13", "gz.msgs10.image_pb2"):
        try:
            __import__(m)
        except Exception as e:                                       # also a package that is there but broken
            missing.append(f"{m} ({str(e).splitlines()[0]})")
    if not missing:
        from gz.msgs10.param_pb2 import Param
        try:
            Param().params["x"].double_value = 1
        except Exception:
            missing.append("Gazebo's messages do not fit the installed protobuf")
    R.test(not missing, "Python packages", "Python packages: " + ", ".join(missing), again)
    R.test(os.access(QGC, os.X_OK) and os.path.getsize(QGC) == 180816376, "QGroundControl 5.0.8",
           "QGroundControl is missing or not complete", "Delete the folder qgc, then:  ./module2 get_qgc")
    if not os.path.exists("/run/.containerenv"):                     # the TA's container has no terminal of its own
        R.ok_or_look(shutil.which("terminator"), "Terminator (terminal window)", "Not installed:  sudo apt install terminator")

    # everything the meetings use from this folder
    have = {os.path.basename(p) for d in (os.path.join(SIM, "models"), os.path.join(PX4, "Tools", "simulation", "gz", "models"))
            for p in glob.glob(d + "/*")}
    asked = {(os.path.basename(w), m) for w in glob.glob(os.path.join(SIM, "worlds", "*.sdf"))
             for m in re.findall(r"<uri>model://([^/<]+)", open(w).read())}
    asked |= {("Model library", m) for m in ("x500", "x500_gimbal", "gimbal", "module2_pm_sensor", "module2_camera_side")}
    gone = sorted({f"{m} ({w})" for w, m in asked if m not in have})
    R.test(not gone, "Worlds and models", "Models missing: " + ", ".join(gone), "git status  shows files that were deleted; or " + again)
    plans = []
    for p in ("example_waypoints", "low_north_south", "low_east_west", "high_camera_down", "camera_down_50m", "low_out_high_back"):
        try:
            with open(os.path.join(SIM, "missions", p + ".plan")) as f:
                assert len(json.load(f)["mission"]["items"]) > 5
        except (OSError, ValueError, KeyError, AssertionError):
            plans.append(p)
    R.test(not plans, "Supplied missions (6)", "Missions missing or damaged: " + ", ".join(plans), "git checkout module2/sim/missions")
    drone = subprocess.run([sys.executable, os.path.join(HERE, "build_drone.py"), "--check", "--finished"], capture_output=True, text=True)
    R.test(drone.returncode == 0, "Class quad: list of numbers", "Class quad: " + drone.stderr.strip()[-200:])


# ---- a running simulation -----------------------------------------------------------------------

class Load(threading.Thread):
    """Busy graphics card and memory, every 3 s while the simulations run."""

    def __init__(self):
        super().__init__(daemon=True)
        self.gpu, self.gpu_mb, self.free_gb = [], [], []

    def run(self):
        while True:
            q = out("nvidia-smi", "--query-gpu=utilization.gpu,memory.used", "--format=csv,noheader,nounits")
            if q:
                a, b = q.splitlines()[0].split(", ")
                self.gpu.append(int(a))
                self.gpu_mb.append(int(b))
            self.free_gb.append(int(re.search(r"MemAvailable:\s+(\d+)", open("/proc/meminfo").read())[1]) / 1e6)
            time.sleep(3)


class Sim:
    """One Gazebo session, started with ./module2 as the students do."""

    def __init__(self, name, *command):
        from gz.msgs10.world_stats_pb2 import WorldStatistics
        from gz.transport13 import Node
        self.name, self.world, self.speed, self.node = name, None, [], Node()
        self.log = os.path.join(OUT, name + ".log")
        self.start(self.log, *command)
        self.world = wait_until(self.find_world, 90, 1)
        if not self.world:
            R.failed(f"Gazebo did not start (./module2 {' '.join(command)})", self.why(), stop=True)
        self.node.subscribe(WorldStatistics, f"/world/{self.world}/stats", self.on_stats)

    def on_stats(self, m):
        self.speed.append((time.monotonic(), m.sim_time.sec + m.sim_time.nsec * 1e-9))

    @staticmethod
    def start(log, *command):
        with open(log, "w") as f:
            return subprocess.Popen([os.path.join(SIM, "module2"), *command], stdout=f, stderr=subprocess.STDOUT,
                                    stdin=subprocess.DEVNULL, env=ENV, start_new_session=True)

    def find_world(self):
        m = re.search(r"^/world/([^/]+)/clock$", out("gz", "topic", "-l"), re.M)
        return m and m[1]

    def why(self):
        log = os.path.join(SIM, "logs", "gazebo.log") if self.name == "smoke" else self.log
        text = open(log, errors="replace").read().strip().splitlines() if os.path.exists(log) else []
        return f"Messages in {os.path.relpath(log, SIM)}. Last line: {text[-1][:150] if text else 'none'}"

    def add(self, model, x, y, z):
        """The same request as a click in the Model library."""
        r = out("gz", "service", "-s", f"/world/{self.world}/create", "--reqtype", "gz.msgs.EntityFactory", "--reptype",
                "gz.msgs.Boolean", "--timeout", "15000", "--req",
                f'sdf_filename: "model://{model}", name: "{model}", pose: {{position: {{x: {x}, y: {y}, z: {z}}}}}')
        return "true" in r

    def speed_since(self, n):
        """Simulated seconds per real second. (Gazebo's own real_time_factor jumps a lot; its average is wrong.)"""
        s = self.speed[n:]
        return (s[-1][1] - s[0][1]) / (s[-1][0] - s[0][0]) if len(s) > 1 else 0.0

    def graphics(self):
        """Which card do the two halves of Gazebo use? Seen from the driver files they have open."""
        for half, what in (("server", "Cameras in the simulation"), ("gui", "Gazebo window")):
            found = pids(f"^gz sim {half}")
            maps = "".join(open(f"/proc/{p}/maps").read() for p in found if os.path.exists(f"/proc/{p}/maps"))
            if not found:
                R.failed(f"Gazebo's {half} is not running", self.why(), stop=half == "server")
            elif re.search(r"libnvidia-(egl|gl)core", maps):
                R.ok(f"{what}: drawn by the NVIDIA card")
            elif out("nvidia-smi", "-L"):
                R.failed(f"{what}: not drawn by the NVIDIA card", f"{SETUP}, step 6, 'If Gazebo crashes'.")
            else:
                R.look(f"{what}: drawn without an NVIDIA card")

    def missing_models(self):
        log = os.path.join(SIM, "logs", "gazebo.log") if self.name == "smoke" else self.log
        bad = sorted(set(re.findall(r"(?:Unable to find|Could not resolve|Failed to load)[^\n]{0,120}", open(log, errors="replace").read())))
        bad = [b for b in bad if "fuel" not in b.lower()]
        if bad:
            R.look(f"Gazebo could not load something: {bad[0]}", f"All messages: {os.path.relpath(log, SIM)}")

    def stop(self):
        subprocess.run([os.path.join(SIM, "module2"), "stop_all"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, env=ENV)
        wait_until(lambda: not pids("^gz sim"), 15)


def px4_ready(log, seconds=90):
    """PX4 says this once its sensors, position and the ground station are there."""
    return wait_until(lambda: "Ready for takeoff" in open(log, errors="replace").read(), seconds, 1)


def video_packets(seconds=8):
    """The drone's camera video, as QGroundControl gets it."""
    n = 0
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(("127.0.0.1", 5600))
        s.settimeout(1)
        t0 = time.time()
        while time.time() - t0 < seconds and n < 50:
            try:
                n += len(s.recv(65535)) > 100
            except socket.timeout:
                pass
    return n


def command(*a, timeout):
    """Run one ./module2 command to its end: (worked, what it printed)."""
    try:
        r = subprocess.run([os.path.join(SIM, "module2"), *a], capture_output=True, text=True, timeout=timeout, env=ENV)
        text, good = r.stdout + r.stderr, r.returncode == 0
    except subprocess.TimeoutExpired as e:
        text, good = (e.stdout or b"").decode() + f"\nnot finished after {timeout} s", False
    with open(os.path.join(OUT, "commands.log"), "a") as f:
        f.write(f"$ ./module2 {' '.join(a)}\n{text}\n")
    return good, text


def last_line(text):
    lines = [x for x in text.strip().splitlines() if x.strip()]
    return lines[-1][:160] if lines else "no message"


# ---- part 2: Meeting 1 -------------------------------------------------------------------------

def check_meeting1():
    R.part("Meeting 1: open a world, add the drone, fly")
    sim = Sim("forest", "open_world", "forest", "--panels")
    try:
        R.ok("Gazebo opens the forest")
        wait_until(lambda: pids("^gz sim gui"), 20)
        time.sleep(5)
        sim.graphics()
        R.test(sim.add("x500_gimbal", 0, 0, 0.3) and wait_until(
            lambda: "/model/x500_gimbal/" in out("gz", "topic", "-l"), 20), "Drone added from the Model library",
            "The drone could not be added", sim.why(), stop=True)
        px4 = os.path.join(OUT, "forest_px4.log")
        sim.start(px4, "start_px4")
        R.test(wait_until(lambda: "Startup script returned successfully" in open(px4, errors="replace").read(), 60, 1),
               "PX4 starts", "PX4 did not start", f"Messages in {os.path.relpath(px4, SIM)}", stop=True)
        R.test(video_packets() >= 50, "The drone's camera sends video", "No video from the drone's camera",
               "QGroundControl will show no picture. Messages: " + os.path.relpath(sim.log, SIM))
        start_qgc()
        R.test(px4_ready(px4), "PX4 and QGroundControl are connected: ready for takeoff", "PX4 did not become ready for takeoff",
               f"Messages in {os.path.relpath(px4, SIM)}", stop=True)
        command("view_follow", "far", timeout=20)
        n = len(sim.speed)
        good, text = command("fly_square", "--alt", "10", "--side", "20", timeout=300)
        R.test(good and "Landed. Done." in text, "The drone takes off, flies a square and lands", "The flight did not finish: " + last_line(text))
        say_speed("Simulation speed in the forest", sim.speed_since(n))
        sim.missing_models()
    finally:
        sim.stop()


def start_qgc():
    log = os.path.join(OUT, "qgroundcontrol.log")
    Sim.start(log, "start_qgc")
    good = wait_until(lambda: pids("/usr/bin/QGroundControl"), 40, 1)
    time.sleep(4)
    R.test(good and pids("/usr/bin/QGroundControl"), "QGroundControl opens", "QGroundControl does not open",
           f"Messages in {os.path.relpath(log, SIM)}")


def close_qgc():
    """The one this check opened (it does not start when another one is open)."""
    for how, seconds in ((signal.SIGTERM, 4), (signal.SIGKILL, 3)):       # it often ignores the first
        for p in pids("/usr/bin/QGroundControl"):
            os.kill(p, how)
        if wait_until(lambda: not pids("/usr/bin/QGroundControl"), seconds):
            return


def say_speed(what, speed):
    text = f"{what}: {100 * speed:.0f} % of real time"
    if speed >= GOOD:
        R.ok(text)
        return
    tips = ("Plugged in and power mode 'performance'? Other programs closed? Then: smaller Gazebo window; "
            "panel Cameras > picture size smaller; delete the follow, side or top camera.")
    if speed >= SLOW:
        R.look(f"{text} (the 6 min flight of Meeting 4 takes {6 / speed:.0f} min)", tips)
    else:
        R.failed(f"{text}: too slow for class", tips)


# ---- part 3: Meetings 2, 3 and 4 in one flight ---------------------------------------------------

def short_mission():
    """Like missions/low_out_high_back.plan, but a third of its length."""
    sys.path.insert(0, os.path.join(SIM, "tools"))
    import make_missions as mm
    x, y = 90 + 25, 130                                               # the smoke goes east from 90, 130
    low = [(e, n, 25) for e, n in mm.lines((x, x + 40), (y - 35, y + 35), 20, "ns")]
    high = [(e, n, 80) for e, n in mm.lines((x - 5, x + 45), (y - 25, y + 25), 25, "ns")][::-1]
    with contextlib.redirect_stdout(io.StringIO()):
        mm.plan("../logs/check/short_mission", low + [-90] + high, speed=8, camera=0)   # name = place from missions/
    return os.path.join(OUT, "short_mission.plan")


async def fly(plan):
    from module2common import connect_drone
    drone = await connect_drone(60)
    async for h in drone.telemetry.health():
        if h.is_global_position_ok and h.is_home_position_ok and h.is_armable:
            break
    items = (await drone.mission_raw.import_qgroundcontrol_mission(plan)).mission_items
    await drone.mission_raw.upload_mission(items)
    await drone.action.arm()
    await drone.mission_raw.start_mission()

    async def air(wanted):
        async for up in drone.telemetry.in_air():
            if up == wanted:
                return
    try:
        await asyncio.wait_for(air(True), 90)
    except asyncio.TimeoutError:
        raise RuntimeError("the drone did not take off") from None
    await air(False)


def check_cameras(sim):
    from gz.msgs10.image_pb2 import Image
    from gz.msgs10.param_pb2 import Param
    from PIL import Image as Picture
    import smoke_settings as ss
    state, frames = {}, {}
    sim.node.subscribe(Param, "/module2/cameras/state", lambda m: state.update(ss.param_to_dict(m)))
    wait_until(lambda: "side.topic" in state and "top.topic" in state and "drone.topic" in state, 20)
    names = [n for n in ("drone", "top", "side", "follow") if n + ".topic" in state]
    R.test(len(names) == 4, "Cameras: drone, top, side and follow", f"Cameras found: {', '.join(names) or 'none'}; expected drone, top, side and follow",
           sim.why())

    def keep(cam):
        def on(m):
            frames.setdefault(cam, []).append((m.header.stamp.sec + m.header.stamp.nsec * 1e-9,
                                               np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)))
            del frames[cam][1:-1]                                     # the first and the newest
        return on

    on = {c: keep(c) for c in names}
    for c in names:
        sim.node.subscribe(Image, state[c + ".topic"], on[c])
    wait_until(lambda: all(len(frames.get(c, [])) == 2 and frames[c][-1][0] - frames[c][0][0] > 4 for c in names), 40)
    bad = []
    for c in names:
        f = frames.get(c, [])
        if len(f) < 2 or f[-1][1].std() < 5:                          # nothing, or all one colour
            bad.append(c)
        if f:
            Picture.fromarray(f[-1][1]).save(os.path.join(OUT, f"camera_{c}.jpg"))
    R.test(not bad, "All cameras send pictures", "No picture, or an empty one, from: " + ", ".join(bad),
           "The 3D drawing of the simulation does not work; see the graphics card above.")
    # Nothing else moves in the side camera's view: what changed in these seconds is smoke.
    if "side" in names and "side" not in bad:
        (_, a), (_, b) = frames["side"]
        moved = 100 * np.mean(np.abs(a.astype(int) - b).max(2) > 10)
        R.test(moved > 1, f"The smoke is drawn and moves ({moved:.0f} % of the side camera's picture)",
               "No moving smoke in the side camera's picture", "Look at logs/check/camera_side.jpg")
    for c in names:
        sim.node.unsubscribe(state[c + ".topic"])


def check_smoke_and_sensor(sim):
    import smoke_settings as ss
    st = wait_until(lambda: ss.read_state(3), 15)
    R.test(st and st.get("now.has_smoke"), "The smoke answers", "The smoke does not answer", sim.why(), stop=True)
    R.test(wait_until(lambda: ss.read_state(3).get("now.has_sensor"), 15), "PM sensor on the drone", "No PM sensor on the drone", sim.why())
    good, text = command("smoke", "set", "smoke.flow_direction_deg=60", timeout=20)
    turned = good and wait_until(lambda: abs(ss.read_state(3).get("smoke.flow_direction_deg", 0) - 60) < 1, 10)
    good, _ = command("smoke", "reset", timeout=20)
    R.test(turned and good, "Smoke settings can be changed and reset", "Smoke settings do not change: " + last_line(text))
    command("view_pm", timeout=30)

    def page():
        try:
            return urllib.request.urlopen("http://localhost:8765", timeout=2).status == 200
        except OSError:
            return False
    R.test(wait_until(page, 15, 1), "Live PM readings in the browser (view_pm)", "The page with live PM readings does not open",
           "Messages in logs/live_view.log")
    for p in pids(r"/scripts/pm_l(ive|ogger)\.py"):
        os.kill(p, signal.SIGTERM)
    command("view_camera", "top", timeout=30)
    time.sleep(5)
    window = pids("^gz gui")
    R.test(window, "Camera window (view_camera)", "The camera window closes again", "Messages in logs/view_top.log")
    for p in window:
        os.kill(p, signal.SIGTERM)


def check_meetings234(load):
    if not pids("/usr/bin/QGroundControl"):
        start_qgc()                                   # PX4 wants a ground station; normally open from Meeting 1
    R.part("Meetings 2, 3 and 4: cameras, smoke, PM sensor, one mission with the class quad")
    good, text = command("build_drone", "--finished", timeout=30)
    R.test(good, "Class quad made from its list of numbers", "Class quad: " + last_line(text), stop=True)
    sim = Sim("smoke", "start_sim", "smoke_plume", "--panels", "--drone", "class_quad")
    try:
        R.ok("Gazebo opens the smoke scene")
        R.test(px4_ready(sim.log), "PX4 runs with the class quad: ready for takeoff", "PX4 did not become ready for takeoff",
               f"Messages in {os.path.relpath(sim.log, SIM)}", stop=True)
        check_cameras(sim)
        check_smoke_and_sensor(sim)

        good, text = command("record_all", "GTA", "--name", "check", timeout=60)
        R.test(good, "Recording starts", "Recording does not start: " + last_line(text), stop=True)
        plan, n, t0 = short_mission(), len(sim.speed), time.time()
        print("         flying a short mission: low through the smoke, back at 80 m (3-4 min) ...", flush=True)
        try:
            asyncio.run(asyncio.wait_for(fly(plan), 900))
            flown = ""
        except (Exception, SystemExit) as e:
            flown = f"{type(e).__name__} {e}"
        R.test(not flown, f"The class quad flies the mission and lands ({(time.time() - t0) / 60:.1f} min)", f"The mission did not finish: {flown[:150]}")
        say_speed("Simulation speed with smoke, four cameras and recording", sim.speed_since(n))
        good, text = command("stop_record", timeout=60)
        if flown:
            raise Stop
        check_recording(text)
        sim.missing_models()
    finally:
        sim.stop()
    if load.gpu:
        R.say(f"         Graphics card at most {max(load.gpu)} % busy, {max(load.gpu_mb) / 1000:.1f} GB used.")
    R.say(f"         Free memory at least {min(load.free_gb):.1f} GB.")
    if min(load.free_gb) < 1.5:
        R.look("Little free memory", "Close the browser and other programs in class.")


def check_recording(text):
    from recordings import load as rows_of
    folder = max(glob.glob(os.path.join(OUT, "recordings", "GTA", "*_check")), default="")
    if not R.test(folder and os.path.exists(folder + "/data.csv"), "Recording saved", "Nothing was saved: " + last_line(text)):
        return
    d = rows_of(folder)
    t, count = d["time_s"], d["count_per_0p1L"]
    photos = {c: len(glob.glob(f"{folder}/images/{c}/*.jpg")) for c in ("drone", "top", "side", "follow")}
    want = len(d)
    R.test(want > 60 and min(photos.values()) > 0.9 * want, f"{want} rows, and photos from all four cameras",
           f"{want} rows, but photos: {photos}", "The laptop may be too slow; see the simulation speed.")
    gap = float(np.max(np.diff(t))) if len(t) > 1 else 0
    if gap > 3:
        R.look(f"A gap of {gap:.0f} s in the recording")
    low = d["z_up_m"] < 40
    R.test(count[low].max() > 2000 and np.median(count[:10]) < 600,
           f"PM readings: clean air {np.median(count[:10]):.0f}, in the smoke up to {count[low].max():,}",
           f"PM readings do not fit: start {np.median(count[:10]):.0f}, highest {count[low].max():,}")
    R.test(np.sum((d["camera_tilt_deg"] < -75) & (d["z_up_m"] > 70)) > 15, "The gimbal turns the camera down for the way back",
           f"The camera did not look down on the way back (lowest angle {d['camera_tilt_deg'].min():.0f} deg)")
    for cmd, files, what in (("pm_path", ["pm_path.png"], "Flight path coloured by the reading"),
                             ("pm_map", ["pm_map.png"], "Smoke map"),
                             ("stitch", ["stitched.jpg", "how_stitched.jpg"], "Photos stitched to one picture"),
                             ("overlay", ["pm_overlay_out.png", "pm_overlay_back.png"], "PM readings on the picture, way out and way back")):
        t0 = time.time()
        good, text = command(cmd, "GTA", timeout=180)
        there = all(os.path.exists(os.path.join(folder, f)) for f in files)
        R.test(good and there, f"{what} ({cmd}, {time.time() - t0:.0f} s)", f"{cmd}: {last_line(text)}")
        for f in files:
            if os.path.exists(os.path.join(folder, f)):
                shutil.copy(os.path.join(folder, f), OUT)
    m = re.search(r"Middle of the smoke, photos and PM readings: ([\d.]+) m", text)
    if m:
        R.ok_or_look(float(m[1]) < 6, f"Smoke in the photos and in the PM readings: {m[1]} m apart", "Look at logs/check/pm_overlay_out.png")


# ---- all together --------------------------------------------------------------------------------

def attempt(part, *a):
    """One part. A part that fails does not stop the others."""
    try:
        part(*a)
    except Stop:
        R.say("         (the rest of this part was skipped)")
    except Exception as e:
        import traceback
        with open(os.path.join(OUT, "commands.log"), "a") as f:
            traceback.print_exc(file=f)
        R.failed(f"The check itself stopped: {type(e).__name__}: {str(e)[:150]}", "Details in logs/check/commands.log")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("--meeting", type=int, choices=(1, 2, 3, 4), default=0)
    a = ap.parse_args()
    if not a.quick:
        # ./module2 stops every simulation before it starts a new one: never do that to somebody's flight
        running = [n for n, p in (("Gazebo", pids("^gz sim")), ("PX4", pids("px4", "-x")),
                                  ("QGroundControl", pids("/usr/bin/QGroundControl"))) if p]
        if running:
            sys.exit(f"{' and '.join(running)} still running. Close it first, then run the check again.")
        if not os.environ.get("DISPLAY"):
            sys.exit("No screen found. Run this in a terminal on the laptop itself (or use --quick).")
    shutil.rmtree(OUT, ignore_errors=True)
    os.makedirs(OUT)
    began = time.time()
    R.say(f"Module 2 check, {time.strftime('%b %d, %Y, %H:%M')}")
    if not a.quick:
        print(f"Takes about {(6, 2, 4, 4, 4)[a.meeting]} minutes, longer on a slow computer. Please do not use the laptop meanwhile.")
    attempt(check_laptop)
    attempt(check_installed)
    if a.quick:
        R.say("\nNot tested: flying, cameras and smoke. For that:  ./module2 check")
    elif R.count["FAILED"] and not os.path.exists(os.path.join(BUILD, "bin", "px4")):
        R.say("\nThe flights were skipped: something is not installed.")
    else:
        keep = os.path.join(OUT, "students_drone")
        os.makedirs(keep)
        saved = [(f, shutil.copy2(f, keep)) for f in STUDENT_DRONE if os.path.exists(f)]
        load = Load()
        load.start()
        signal.signal(signal.SIGTERM, signal.default_int_handler)         # as Ctrl+C
        try:
            if a.meeting < 2:
                attempt(check_meeting1)
            if a.meeting != 1:
                attempt(check_meetings234, load)
        finally:                                                      # also after Ctrl+C
            close_qgc()
            for f in STUDENT_DRONE:
                if os.path.exists(f):
                    os.remove(f)
            for f, copy in saved:
                shutil.copy2(copy, f)
            shutil.rmtree(keep)
        R.say("\nNot tested: the mouse in the Gazebo window, a transmitter on USB, Isaac Sim.")
    n = R.count
    R.say(f"\n{n['ok']} ok, {n['LOOK']} to look at, {n['FAILED']} failed.  ({(time.time() - began) / 60:.1f} min)")
    if n["FAILED"]:
        R.say("NOT READY: fix the lines marked FAILED, from the top, and run the check again.")
    elif not a.quick and not a.meeting:
        R.say("READY for Module 2, Meetings 1 to 4.")
    with open(os.path.join(OUT, "report.txt"), "w") as f:
        f.write("\n".join(R.lines) + "\n")
    print("Report and pictures: logs/check/", flush=True)
    sys.exit(1 if n["FAILED"] else 0)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        sys.exit("\nStopped. Everything it opened is closed again.")
