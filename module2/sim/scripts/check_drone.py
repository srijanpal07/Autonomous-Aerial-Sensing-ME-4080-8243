"""Module 2 – do PX4 and Gazebo really use the values in the drone's files?

    ./module2 check_drone       while Gazebo and PX4 run

For the course team and ./module2 check. In class the values are checked by hand, in QGroundControl and Gazebo.

Looks which drone is in the world, reads its two files, asks the running PX4 and the running Gazebo
for the same values, and prints both with OK or WRONG:

    PX4      the airframe file: drones/22001_gz_class_quad for the class drone, PX4's own for the x500
             in use: px4-param show          (the same values as QGroundControl > Parameters)
    Gazebo   the model file: models/class_quad/model.sdf, or PX4's own for the x500
             in use: the service /world/NAME/state, as for  gz model

In the air it also compares the motor speed with the speed that carries the drone's weight.
"""
import argparse
import math
import os
import re
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

from gz.msgs10.actuators_pb2 import Actuators
from gz.msgs10.empty_pb2 import Empty
from gz.msgs10.serialized_map_pb2 import SerializedStepMap
from gz.transport13 import Node

SIM = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
PX4 = os.environ.get("PX4_DIR", os.path.expanduser("~/px4-module2/PX4-Autopilot"))
BUILD = os.path.join(PX4, "build", "px4_sitl_default")
AIRFRAMES = os.path.join(BUILD, "etc", "init.d-posix", "airframes")
MODELS = [os.path.join(SIM, "models"), os.path.join(PX4, "Tools", "simulation", "gz", "models")]
OURS = os.path.join(SIM, "drones", "22001_gz_class_quad")

PX4_ROWS = [("CA_ROTOR0_PX", "motor 1, forward (m)"), ("CA_ROTOR0_PY", "motor 1, to the right (m)"),
            ("CA_ROTOR0_KM", "motor 1, torque / thrust"), ("SIM_GZ_EC_MIN1", "motor 1, slowest (rad/s)"),
            ("SIM_GZ_EC_MAX1", "motor 1, fastest (rad/s)"), ("MPC_THR_HOVER", "throttle in hover"),
            ("MC_ROLLRATE_P", "roll rate gain P"), ("MC_ROLLRATE_I", "roll rate gain I"), ("MC_ROLLRATE_D", "roll rate gain D")]
GZ_ROWS = [("mass", "body (kg)"), ("ixx", "inertia, roll (kg m2)"), ("iyy", "inertia, pitch (kg m2)"),
           ("izz", "inertia, yaw (kg m2)"), ("rotor_0 x", "motor 1, forward (m)"), ("rotor_0 y", "motor 1, to the left (m)"),
           ("rotor_0 z", "motor 1, up (m)"), ("rotor_0 turningDirection", "motor 1"), ("rotor_0 maxRotVelocity", "motor 1, fastest (rad/s)"),
           ("rotor_0 motorConstant", "thrust / speed squared"), ("rotor_0 momentConstant", "yaw torque / thrust")]


# ---- the files -----------------------------------------------------------------------------------

def airframe_values(path):
    """All parameters that an airframe file sets, also those of a file it builds on."""
    out = {}
    for line in open(path):
        base = re.match(r"\. \$\{R\}etc/init\.d-posix/airframes/(\S+)", line)
        if base:
            out.update(airframe_values(os.path.join(AIRFRAMES, base[1])))
        one = re.match(r"\s*param set(?:-default)? (\w+) (-?[\d.eE+-]+)", line)
        if one:
            out[one[1]] = float(one[2])
    return out


def model_file(name):
    for folder in MODELS:
        if os.path.exists(os.path.join(folder, name, "model.sdf")):
            return os.path.join(folder, name, "model.sdf")
    sys.exit(f"No model '{name}' in the models folders.")


def model_parts(name):
    """The model in its file, together with the models it is merged from."""
    model = ET.parse(model_file(name)).getroot().find("model")
    parts = [model]
    for i in model.findall("include"):
        if i.get("merge") == "true":
            parts += model_parts(i.findtext("uri").replace("model://", "").split("/")[0])
    return parts


def model_values(parts):
    """Mass, inertia, motor positions and motor values of a drone."""
    out, links = {}, {x.get("name"): x for p in parts for x in p.findall("link")}
    at = {n: [float(c) for c in (x.findtext("pose") or "0 0 0").split()[:3]] for n, x in links.items()}
    body = links["base_link"].find("inertial")
    out["mass"] = float(body.findtext("mass"))
    for k in ("ixx", "iyy", "izz"):
        out[k] = float(body.findtext("inertia/" + k))
    for n in sorted(at):
        if re.fullmatch(r"rotor_\d", n):
            out.update({f"{n} {axis}": a - b for axis, a, b in zip("xyz", at[n], at["base_link"])})      # seen from the body
    for p in (x for m in parts for x in m.findall("plugin") if x.find("motorConstant") is not None):
        for k in ("turningDirection", "maxRotVelocity", "motorConstant", "momentConstant"):
            t = p.findtext(k).strip()
            out[f"{p.findtext('linkName').strip()} {k}"] = t if k == "turningDirection" else float(t)
    return out


# ---- the running programs ------------------------------------------------------------------------

def px4_values(instance):
    r = subprocess.run([os.path.join(BUILD, "bin", "px4-param"), "--instance", str(instance), "show", "-a"], capture_output=True, text=True)
    return {m[1]: float(m[2]) for m in re.finditer(r"(\w+) \[\d+,\d+\] : (-?[\d.]+)", r.stdout)}


def models_in_world(node):
    """All models in the running world, as Gazebo holds them: {name: description}.

    Not with the service generate_world_sdf ("Save world as" uses it): in the air that upsets the drone so much that it crashes."""
    r = subprocess.run(["gz", "topic", "-l"], capture_output=True, text=True).stdout
    world = re.search(r"^/world/([^/]+)/clock$", r, re.M)
    if not world:
        sys.exit("No world open. First start the simulation, for example:  ./module2_drone")
    good, answer = node.request(f"/world/{world[1]}/state", Empty(), Empty, SerializedStepMap, 8000)
    if not good:
        sys.exit("Gazebo does not answer. Try again.")
    found = {}
    for entity in answer.state.entities.values():
        for part in entity.components.values():
            if part.component.startswith(b"<?xml") and b"<model name=" in part.component[:200]:
                model = ET.fromstring(part.component).find("model")
                if model is not None:
                    found[model.get("name")] = model
    return found


def motor_speed(node, drone, seconds=2):
    """Average of the four motors; 0 when they are off."""
    got = []
    node.subscribe(Actuators, f"/{drone}/command/motor_speed", lambda m: got.append(sum(m.velocity) / max(len(m.velocity), 1)))
    time.sleep(seconds)
    return sum(got) / len(got) if got else 0.0


# ---- compare -------------------------------------------------------------------------------------

def show(v):
    return "-" if v is None else v if isinstance(v, str) else f"{v:.0f}" if v == int(v) else f"{v:.4g}"


def same(a, b):
    if None in (a, b) or isinstance(a, str) or isinstance(b, str):
        return a == b
    return abs(a - b) <= 6e-5 if abs(a) > 1e-3 or a == 0 else abs(a - b) <= 1e-3 * abs(a)      # PX4 prints four decimals


def table(title, rows, file, used):
    """Print the main values one by one and count the others. Returns the number of wrong values."""
    def line(key, text):
        print(f"  {key:25s}{text:26s}{show(file.get(key)):>9s}{show(used.get(key)):>10s}   {'OK' if same(file[key], used.get(key)) else 'WRONG'}")

    print(f"\n{title}\n  {'':51s}{'in file':>9s}{'in use':>10s}")
    for key, text in rows:
        if key in file:
            line(key, text)
    others = [k for k in file if k not in dict(rows)]
    bad = [k for k in others if not same(file[k], used.get(k))]
    if len(bad) <= 3:
        for k in bad:
            line(k, "")
    for n, state in ((len(others) - len(bad), "OK"), (len(bad) if len(bad) > 3 else 0, "WRONG")):
        if n:
            print(f"  {f'and {n} more values (motors 2 to 4 and others)':70s}   {state}")
    return sum(not same(file[k], used.get(k)) for k in file)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--instance", type=int, default=0, help="PX4 number, when several run (for testing)")
    a = ap.parse_args()
    node = Node()
    models = models_in_world(node)
    name = next((n for n in sorted(models) if n.startswith(("x500", "class_quad"))), None)
    if not name:
        sys.exit("No drone in the world. Add one from the Model library.")
    drone = models[name]
    kind = next(k for k in ("class_quad_gimbal", "class_quad", "x500_gimbal", "x500") if name.startswith(k))
    number, path = {"x500": (4001, "4001_gz_x500"), "x500_gimbal": (4019, "4019_gz_x500_gimbal")}.get(kind, (22001, ""))
    path = os.path.join(AIRFRAMES, path) if path else OURS
    hints, wrong = [], 0
    print(f"Drone in the world: {name}")

    used = px4_values(a.instance)
    if used:
        now = int(used.get("SYS_AUTOSTART", 0))
        px4_wrong = table(f"PX4, airframe {os.path.basename(path)}", [("SYS_AUTOSTART", "airframe number")] + PX4_ROWS,
                          {"SYS_AUTOSTART": float(number), **airframe_values(path)}, used)
        wrong += px4_wrong
        copy = os.path.join(AIRFRAMES, os.path.basename(path))
        if now != number:
            hints.append(f"PX4 was started with airframe {now}. {name} needs {number}: AIRFRAME={number} in the launch file.")
        elif px4_wrong and (not os.path.exists(copy) or open(copy).read() != open(path).read()):
            hints.append(f"PX4 has an older copy of the file. Copy it again and restart PX4:\n  cp {os.path.relpath(path, SIM)} {AIRFRAMES}/")
        elif px4_wrong:
            hints.append("A value was changed in QGroundControl: PX4 keeps it and uses it instead of the one in the file. Put it back with\n"
                         "  Parameters > Tools > Reset all to firmware's defaults, then start PX4 again.")
    else:
        print("\nPX4 is not running: only Gazebo is checked.")

    gz_file, gz_used = model_values(model_parts(kind)), model_values([drone])
    gz_wrong = table(f"Gazebo, model {kind.replace('_gimbal', '')}", GZ_ROWS, gz_file, gz_used)
    wrong += gz_wrong
    if gz_wrong:
        hints.append("The model file was changed after the drone was added. Close Gazebo and open the world again.")

    # everything that hangs on the drone counts: parts of the model, and gimbal and PM sensor that jumped onto it
    parts = [drone] + [m for n, m in models.items() if n.startswith("gimbal") or (n.startswith("module2_pm_sensor") and not
                                                                                  name.startswith("class_quad_gimbal"))]
    mass = sum(float(x.text) for m in parts for x in m.iter("mass"))
    hover = math.sqrt(mass * 9.8 / 4 / gz_used["rotor_0 motorConstant"])
    speed = motor_speed(node, name)
    print(f"\nFlight\n  Needed to hover: {hover:.0f} rad/s (drone with everything on it: {mass:.2f} kg)")
    if speed > 200:
        good = abs(speed / hover - 1) < 0.06
        wrong += not good
        print(f"  Motors now, average: {speed:.0f} rad/s   {'OK' if good else 'WRONG, or not hovering at the moment'}")
    else:
        print("  The motors are off or idle. Take off, hover, and run this again to compare.")

    print("\n" + (f"{wrong} WRONG" if wrong else "All OK: PX4 and Gazebo use the values in the files."))
    for h in hints:
        print("- " + h)
    sys.exit(1 if wrong else 0)


if __name__ == "__main__":
    main()
