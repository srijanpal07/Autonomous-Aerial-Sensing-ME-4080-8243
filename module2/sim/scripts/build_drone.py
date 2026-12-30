"""Module 2 – make the class quad for Gazebo and PX4 from one settings file.

    ./module2 build_drone       reads drones/class_quad.json, writes
                                  models/class_quad/model.sdf      the drone in Gazebo
                                  drones/22001_gz_class_quad       the drone's settings for PX4
                                and prints what the numbers mean for flying

The same number is often needed in both programs (for example where the motors are). Writing both
files from one list keeps them equal. The 3D model comes from the CAD (tools/read_cad.py).

Options:  --check        only print the numbers, write nothing
          --finished     make the finished class quad (drones/class_quad_finished.json) instead of yours
          --start-again  put the x500's numbers back into drones/class_quad.json
"""
import argparse
import hashlib
import json
import math
import os
import shutil

SIM = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
VALUES = os.path.join(SIM, "drones", "class_quad.json")                 # the students' own list
START = os.path.join(SIM, "drones", "class_quad_start.json")            # what it looks like at the beginning
FINISHED = os.path.join(SIM, "drones", "class_quad_finished.json")
MODEL = os.path.join(SIM, "models", "class_quad")
AIRFRAME = os.path.join(SIM, "drones", "22001_gz_class_quad")
G = 9.81
IDLE = 150                                    # rad/s: PX4 never turns the motors slower than this in flight
PROP_KG = 0.007
DRAG = 0.0806                                  # drag of a propeller at full speed, N per m/s: as the x500
LOAD_KG = 0.4 + 0.05                          # what the drone carries: gimbal camera and PM sensor (from their models)
NOTE = "Written by ./module2 build_drone from drones/{}. Change that file, not this one."

# motor: name of its place, forward, left, turning direction (PX4's order for a quadrotor in X)
MOTORS = [("front right", 1, -1, "ccw"), ("rear left", -1, 1, "ccw"),
          ("front left", 1, 1, "cw"), ("rear right", -1, -1, "cw")]

NEEDED = ("mass_kg inertia_roll_kgm2 inertia_pitch_kgm2 inertia_yaw_kgm2 motor_forward_m motor_sideways_m motor_height_m "
          "propeller_diameter_m landing_gear_m motor_max_speed_rad_s motor_max_thrust_n moment_constant_m motor_spin_up_s "
          "motor_spin_down_s rate_gain_p rate_gain_i rate_gain_d").split()
PLACES = {"gimbal_place": math.pi, "pm_sensor_place": 0.0}      # where parts are fixed; turned by this angle
CAMERA_LOW = 0.21                             # m, the gimbal camera's lowest point below the gimbal's place


def read(values):
    file = "drones/" + os.path.basename(values)
    with open(values) as f:
        try:
            raw = json.load(f)
        except json.JSONDecodeError as e:
            raise SystemExit(f"{file}, line {e.lineno}: {e.msg}. A comma, quote or bracket is missing "
                             f"on this line or the one before.")
    v = {k: x["value"] for k, x in raw.items() if isinstance(x, dict) and "value" in x}
    gone = [k for k in NEEDED if k not in v]
    if gone:
        raise SystemExit(f"{file}: missing " + ", ".join(gone))
    for k, x in v.items():
        if not isinstance(x, (int, float)) or isinstance(x, bool) or (
                k != "motor_height_m" and (x < 0 or (x == 0 and "gain" not in k))):
            raise SystemExit(f"{k}: {x!r} is not a number above 0")
    for k, x in raw.items():
        if isinstance(x, dict) and "value" in x and x.get("status") not in ("measured", "datasheet", "estimate", "x500"):
            raise SystemExit(f"{k}: status must be measured, datasheet or estimate")
    for k in PLACES:
        at = raw.get(k, {}).get("forward_left_up_m")
        if not (isinstance(at, list) and len(at) == 3 and all(isinstance(c, (int, float)) for c in at)):
            raise SystemExit(f"{k}: forward_left_up_m needs three numbers, for example [0, 0, 0.02]")
    v["thrust_constant"] = float(f"{v['motor_max_thrust_n'] / v['motor_max_speed_rad_s'] ** 2:.4g}")   # thrust = this x speed^2
    return raw, v


def stamp(values):
    """Short fingerprint of the settings file: the launcher sees when it was changed but not built."""
    with open(values, "rb") as f:
        return hashlib.md5(f.read()).hexdigest()


def numbers(v):
    """What the values mean for flying, with camera and PM sensor on board."""
    weight = (v["mass_kg"] + LOAD_KG) * G
    most = 4 * v["thrust_constant"] * v["motor_max_speed_rad_s"] ** 2
    hover = math.sqrt(weight / 4 / v["thrust_constant"])
    span = v["motor_max_speed_rad_s"] - IDLE
    return dict(weight=weight, most=most, ratio=most / weight, hover_speed=hover, hover_throttle=(hover - IDLE) / span,
                wheelbase=2 * math.hypot(v["motor_forward_m"], v["motor_sideways_m"]))


def box(name, xyz, size, colour, solid=True):
    shape = f"<geometry><box><size>{size}</size></box></geometry>"
    out = (f'      <visual name="{name}"><pose>{xyz} 0 0 0</pose>{shape}\n        <material><ambient>{colour}</ambient>'
           f"<diffuse>{colour}</diffuse></material></visual>\n")
    if solid:
        out += f'      <collision name="{name}_solid"><pose>{xyz} 0 0 0</pose>{shape}</collision>\n'
    return out


def body_inertia(v):
    """The propellers are links of their own in Gazebo, so their share is taken off the body."""
    x, y, z = (4 * PROP_KG * v[k] ** 2 for k in ("motor_forward_m", "motor_sideways_m", "motor_height_m"))
    out = [v["inertia_roll_kgm2"] - y - z, v["inertia_pitch_kgm2"] - x - z, v["inertia_yaw_kgm2"] - x - y]
    if min(out) <= 0 or 2 * max(out) >= sum(out):
        raise SystemExit("The three inertia values do not fit together: each must be above 0 and smaller than the sum of "
                         "the other two. Check inertia_roll, inertia_pitch and inertia_yaw.")
    return [f"{i:.5f}" for i in out]


def model_sdf(raw, v, values):
    x, y, z, gear = v["motor_forward_m"], v["motor_sideways_m"], v["motor_height_m"], v["landing_gear_m"]
    body, prop = raw["body_mesh"], raw["propeller_mesh"]
    hull, leg, (body_ixx, body_iyy, body_izz) = raw["body_solid"], raw["legs"], body_inertia(v)
    d = v["propeller_diameter_m"]
    scale = d / prop["diameter_at_scale_1_m"]
    with open(os.path.join(SIM, "drones", "sensors.sdf")) as f:
        sensors = f.read()
    grey = "0.12 0.12 0.12 1"
    legs = ""
    foot, top = leg["sideways_m"], leg["top_up_m"]   # skids left and right, outside the camera's view to the front
    for side, s in (("left", 1), ("right", -1)):
        legs += box(f"skid_{side}", f"0 {s * foot:.3f} {-gear + 0.006:.3f}", "0.24 0.012 0.012", grey)
        for place, fx in (("front", 0.05), ("rear", -0.05)):
            legs += box(f"leg_{side}_{place}", f"{fx} {s * foot:.3f} {(top - gear) / 2:.3f}",
                        f"0.010 0.010 {gear + top:.3f}", grey, solid=False)
    # marks (too small to see) where the attach plugin fixes the gimbal and the PM sensor
    for k, yaw in PLACES.items():
        at = " ".join(f"{c:g}" for c in raw[k]["forward_left_up_m"])
        legs += (f'      <visual name="{k}"><pose>{at} 0 0 {yaw:.5f}</pose><geometry><box><size>0.001 0.001 0.001</size></box>'
                 f"</geometry></visual>\n")
    links = plugins = ""
    for i, (place, fx, fy, way) in enumerate(MOTORS):
        colour = "0.85 0.45 0.1 1" if fx > 0 else "0.1 0.1 0.1 1"      # front propellers orange
        izz = PROP_KG * d * d / 12
        links += f"""
    <!-- motor {i + 1}: {place}, turns {'counter-clockwise' if way == 'ccw' else 'clockwise'} seen from above -->
    <link name="rotor_{i}">
      <pose>{fx * x} {fy * y} {z} 0 0 0</pose>
      <inertial><mass>{PROP_KG}</mass><inertia><ixx>1e-06</ixx><iyy>{izz:.3e}</iyy><izz>{izz:.3e}</izz></inertia></inertial>
      <visual name="propeller"><geometry><mesh><scale>{scale:.4f} {scale:.4f} {scale:.4f}</scale>
        <uri>{prop[way]}</uri></mesh></geometry>
        <material><ambient>{colour}</ambient><diffuse>{colour}</diffuse></material></visual>
    </link>
    <joint name="rotor_{i}_joint" type="revolute"><parent>base_link</parent><child>rotor_{i}</child>
      <axis><xyz>0 0 1</xyz><limit><lower>-1e+16</lower><upper>1e+16</upper></limit></axis></joint>
"""
        plugins += f"""
    <plugin filename="gz-sim-multicopter-motor-model-system" name="gz::sim::systems::MulticopterMotorModel">
      <jointName>rotor_{i}_joint</jointName> <linkName>rotor_{i}</linkName> <motorNumber>{i}</motorNumber>
      <turningDirection>{way}</turningDirection> <motorType>velocity</motorType>
      <maxRotVelocity>{v['motor_max_speed_rad_s']}</maxRotVelocity>            <!-- fastest speed, rad/s -->
      <motorConstant>{v['thrust_constant']}</motorConstant>       <!-- thrust = this x speed^2 -->
      <momentConstant>{v['moment_constant_m']}</momentConstant>            <!-- yaw torque = this x thrust -->
      <timeConstantUp>{v['motor_spin_up_s']}</timeConstantUp> <timeConstantDown>{v['motor_spin_down_s']}</timeConstantDown>
      <commandSubTopic>command/motor_speed</commandSubTopic>
      <rotorDragCoefficient>{DRAG / v['motor_max_speed_rad_s']:.3g}</rotorDragCoefficient>
      <rollingMomentCoefficient>1e-06</rollingMomentCoefficient>
      <rotorVelocitySlowdownSim>10</rotorVelocitySlowdownSim>
    </plugin>
"""
    return f"""<?xml version="1.0" encoding="UTF-8"?>
<!-- {NOTE.format(os.path.basename(values))} -->
<!-- made from values {stamp(values)} -->
<sdf version="1.9">
  <model name="class_quad">
    <pose>0 0 {gear} 0 0 0</pose>
    <self_collide>false</self_collide>

    <!-- the body: mass, inertia, 3D model, landing gear and PX4's sensors -->
    <link name="base_link">
      <inertial>
        <mass>{v['mass_kg'] - 4 * PROP_KG:.3f}</mass>
        <inertia><ixx>{body_ixx}</ixx><iyy>{body_iyy}</iyy><izz>{body_izz}</izz>
          <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
      </inertial>
      <visual name="body"><pose>0 0 {body['move_up_m']} 0 0 0</pose>
        <geometry><mesh><uri>{body['file']}</uri></mesh></geometry></visual>
      <collision name="body_solid"><pose>0 0 {hull['up_m']} 0 0 0</pose>
        <geometry><box><size>{' '.join(map(str, hull['size_m']))}</size></box></geometry></collision>
{legs}{sensors}    </link>
{links}{plugins}  </model>
</sdf>
"""


def airframe(raw, v, n, values):
    x, y = v["motor_forward_m"], v["motor_sideways_m"]
    place = ""
    for i, (name, fx, fy, way) in enumerate(MOTORS):
        km = v["moment_constant_m"] * (1 if way == "ccw" else -1)
        place += (f"param set-default CA_ROTOR{i}_PX {fx * x:g}        # motor {i + 1}, {name}\n"
                  f"param set-default CA_ROTOR{i}_PY {-fy * y:g}\nparam set-default CA_ROTOR{i}_KM {km:g}\n")
    out = "".join(f"param set-default SIM_GZ_EC_FUNC{i} {100 + i}\nparam set-default SIM_GZ_EC_MIN{i} {IDLE}\n"
                  f"param set-default SIM_GZ_EC_MAX{i} {v['motor_max_speed_rad_s']:g}\n" for i in range(1, 5))
    return f"""#!/bin/sh
#
# @name {raw.get('name', 'Class quad')}
# @type Quadrotor
#
# {NOTE.format(os.path.basename(values))}

. ${{R}}etc/init.d/rc.mc_defaults

PX4_SIMULATOR=${{PX4_SIMULATOR:=gz}}
PX4_GZ_WORLD=${{PX4_GZ_WORLD:=default}}
PX4_SIM_MODEL=${{PX4_SIM_MODEL:=class_quad}}
param set-default SIM_GZ_EN 1

# where the motors are, m: PX forward, PY to the RIGHT (in Gazebo y is to the LEFT);
# KM: yaw torque per thrust, + for counter-clockwise propellers
param set-default CA_AIRFRAME 0
param set-default CA_ROTOR_COUNT 4
{place}
# outputs 1-4 turn motors 1-4, between these speeds (rad/s)
{out}
# throttle for hovering with camera and PM sensor, 0 to 1 (from mass, thrust constant and motor speed)
param set-default MPC_THR_HOVER {n['hover_throttle']:.2f}

# roll and pitch rate controller
param set-default MC_ROLLRATE_P {v['rate_gain_p']}
param set-default MC_ROLLRATE_I {v['rate_gain_i']}
param set-default MC_ROLLRATE_D {v['rate_gain_d']}
param set-default MC_PITCHRATE_P {v['rate_gain_p']}
param set-default MC_PITCHRATE_I {v['rate_gain_i']}
param set-default MC_PITCHRATE_D {v['rate_gain_d']}

# gimbal camera, as on x500_gimbal
param set-default MNT_MODE_IN 4
param set-default MNT_MODE_OUT 2
param set-default MNT_RC_IN_MODE 1
param set-default MNT_MAN_ROLL 1
param set-default MNT_MAN_PITCH 2
param set-default MNT_MAN_YAW 3
param set-default MNT_RANGE_ROLL 180
param set-default MNT_RANGE_PITCH 180
param set-default MNT_RANGE_YAW 720

param set-default NAV_DLL_ACT 2
"""


CONFIG = """<?xml version="1.0"?>
<model>
  <name>class_quad</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <description>Class quadcopter, made from drones/class_quad.json</description>
</model>
"""


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--check", action="store_true")
    ap.add_argument("--finished", action="store_true")
    ap.add_argument("--start-again", action="store_true")
    a = ap.parse_args()
    if a.start_again and os.path.exists(VALUES):
        shutil.copy(VALUES, VALUES.replace(".json", "_old.json"))
        print("Your old list is kept as drones/class_quad_old.json")
    if a.start_again or not os.path.exists(VALUES):
        shutil.copy(START, VALUES)
    values = FINISHED if a.finished else VALUES
    raw, v = read(values)
    n = numbers(v)
    print(f"{raw.get('name', 'class quad')}\n"
          f"  weight                 {n['weight']:6.1f} N   ({v['mass_kg'] + LOAD_KG:.2f} kg: drone "
          f"{v['mass_kg']:.2f}, camera and PM sensor {LOAD_KG:.2f})\n"
          f"  motor to motor         {n['wheelbase'] * 1000:6.0f} mm  (diagonal)\n"
          f"  most thrust            {n['most']:6.1f} N   (4 x {n['most'] / 4:.1f} N)\n"
          f"  thrust / weight        {n['ratio']:6.2f}\n"
          f"  motor speed in hover   {n['hover_speed']:6.0f} rad/s of {v['motor_max_speed_rad_s']:g}\n"
          f"  throttle in hover      {100 * n['hover_throttle']:6.0f} %")
    if n["ratio"] <= 1.05:
        raise SystemExit("This drone cannot take off: the thrust is not more than the weight. Nothing written.")
    if n["ratio"] < 1.6:
        print("  Warning: little spare thrust (below 1.6 x weight). It may sink or drift in fast flight.")
    room = v["landing_gear_m"] + raw["gimbal_place"]["forward_left_up_m"][2] - CAMERA_LOW
    if room < 0.02:
        print(f"  Warning: the gimbal camera is {100 * room:.0f} cm above the ground. Make landing_gear_m at least "
              f"{v['landing_gear_m'] + 0.02 - room:.2f}.")
    old, todo = ([k for k, x in raw.items() if isinstance(x, dict) and x.get("status") == s] for s in ("x500", "estimate"))
    if old:
        print(f"  still from the x500 ({len(old)}): {', '.join(old)}")
    print(f"  estimates ({len(todo)}): {', '.join(todo) or 'none'}")
    if a.check:
        return
    os.makedirs(MODEL, exist_ok=True)
    for path, text in ((os.path.join(MODEL, "model.sdf"), model_sdf(raw, v, values)),
                       (os.path.join(MODEL, "model.config"), CONFIG), (AIRFRAME, airframe(raw, v, n, values))):
        with open(path, "w") as f:
            f.write(text)
        print("wrote", os.path.relpath(path, SIM))
    print("A drone that is already in the world keeps its old values: close Gazebo and open the world again.")


if __name__ == "__main__":
    main()
