"""Generate the Module 2 PM-sensor plume world (TA tool; students never run this).

Writes
  models/module2_plume/      ground fire + a smoke plume (one particle emitter; overlapping puffs
                        make the centre dense and the edges thin). The plugin that moves it and
                        makes the PM readings (plugins/pm_sensor) is loaded by config/server.config
  worlds/smoke_plume.sdf   forest_fire world with module2_plume in place of module2_fire
  config/smoke_defaults.json   the default settings, in the settings-file format
  config/smoke_examples/       a few example settings files

The default settings are in scripts/smoke_settings.py (DEFAULTS) and in the plugin (kSpecs);
this script checks that the two are the same. While the simulation runs,
every setting can be changed in the Gazebo panel "Smoke and PM sensor" or with ./module2 smoke.
The models/module2_fire plume (Meeting 2) is not changed.

The plume is VISUAL: particles travel in straight lines along the emitter's +x axis and
Gazebo wind does not move them. "Wind" = the emitter direction and its rise angle.

    python3 tools/make_plume.py
"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, ".."))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(ROOT, "scripts"))
from make_fire import FIRE_AREA, blob, embers, make_textures, write_png_rgba  # noqa: E402
from smoke_settings import DEFAULTS, FIXED, write_file, DEFAULT_FLAT  # noqa: E402

NAME = "module2_plume"          # model
WORLD = "smoke_plume"           # world
OUT = os.path.join(ROOT, "models", NAME)
SM = DEFAULTS["smoke"]
FIRE = (SM["source_east_m"], SM["source_north_m"], FIXED["fire_up_m"])
# ONE emitter only: with two particle emitters in a scene, Gazebo Harmonic drew one of them
# as hard-edged square particles (tested Dec 2026).

# Example settings files for students (config/smoke_examples/), on top of the defaults.
EXAMPLES = {
    "swinging_wind": {"wind": {"swing_deg": 30.0, "swing_period_s": 120.0, "wander_deg": 5.0}},
    "noisy_sensor": {"pm_sensor": {"noise": 0.8}},
    "north_wind_low_plume": {"smoke": {"flow_direction_deg": 0.0, "source_east_m": 120.0,
                                       "source_north_m": 40.0, "rise_angle_deg": 8.0}},
}


def color_strip(keys, path):
    """keys: (fraction of lifetime, r, g, b, alpha) -> 256 x 4 RGBA strip."""
    x = np.linspace(0, 1, 256)
    cols = [np.interp(x, [k[0] for k in keys], [k[i] for k in keys]) for i in range(1, 5)]
    rgba = (np.stack(cols, axis=1)[None, :, :] * 255).clip(0, 255).astype(np.uint8)
    write_png_rgba(path, np.repeat(rgba, 4, axis=0))


def color_keys(hexcol):
    """Colour over a particle's life: flame, then the smoke colour, lighter and fading.
    Same keys as the plugin (plugins/pm_sensor, WriteColorStrip)."""
    c = [int(hexcol[i:i + 2], 16) / 255 for i in (1, 3, 5)]
    mix = lambda f: [ci + (1 - ci) * f for ci in c]   # noqa: E731
    return [(0.00, 1.00, 0.85, 0.40, 0.95), (0.03, 1.00, 0.55, 0.12, 0.90),
            (0.07, 0.50, 0.30, 0.16, 0.80), (0.15, *c, 0.70), (0.40, *mix(0.30), 0.45),
            (0.70, *mix(0.58), 0.18), (1.00, *mix(0.75), 0.00)]


def model_yaw():
    """Model yaw so the plume link's +x points along the flow direction (compass)."""
    return math.radians(90.0 - SM["flow_direction_deg"])


def emitter_pose():
    """Plume link: SOURCE_UP above the fire, raised by the rise angle (the model turns it)."""
    return f"0 0 {FIXED['source_up_m']} 0 {-math.radians(SM['rise_angle_deg']):.4f} 0"


def emitter(name, scatter):
    w, d, v = SM["source_width_m"], SM["puff_size_m"], SM["speed_mps"]
    return f"""      <particle_emitter name="{name}" type="box">
        <emitting>{str(SM['on']).lower()}</emitting>
        <size>1 {w:g} {w:g}</size>
        <particle_size>{d:g} {d:g} {d:g}</particle_size>
        <lifetime>{SM['dispersal_time_s']:g}</lifetime>
        <rate>{SM['density_per_s']:g}</rate>
        <min_velocity>{v * 6 / 7:.4f}</min_velocity>
        <max_velocity>{v * 8 / 7:.4f}</max_velocity>
        <scale_rate>{SM['spreading_mps']:g}</scale_rate>
        <color_range_image>@MODULE2_DIR@/models/{NAME}/materials/textures/plume_colors.png</color_range_image>
        <material>
          <diffuse>1 1 1 1</diffuse>
          <pbr><metal><albedo_map>model://{NAME}/materials/textures/smoke.png</albedo_map></metal></pbr>
        </material>
        <particle_scatter_ratio>{scatter}</particle_scatter_ratio>
        <topic>/module2/plume/{name}</topic>
      </particle_emitter>"""


def check_plugin():
    """The plugin (plugins/pm_sensor) has its own table of defaults; it must match DEFAULTS."""
    import re
    src = open(os.path.join(ROOT, "plugins", "pm_sensor", "PmSensor.cc")).read()
    table = {k: float(v) for k, v in re.findall(r'\{"([a-z_.]+)", ([-0-9.e]+),', src)}
    table["smoke.color"] = re.search(r'kDefaultColor = "(#[0-9a-f]+)"', src).group(1)
    want = {k: v if isinstance(v, str) else float(v) for k, v in DEFAULT_FLAT.items()}
    if table != want:
        raise SystemExit("Defaults differ between scripts/smoke_settings.py and PmSensor.cc: "
                         + ", ".join(sorted(k for k in table.keys() | want.keys()
                                            if table.get(k) != want.get(k))))


def write_model():
    tex = os.path.join(OUT, "materials", "textures")
    os.makedirs(tex, exist_ok=True)
    make_textures(tex)                       # smoke.png, flame.png (same look as module2_fire)
    # colour over lifetime: flame at the base -> dark smoke -> lighter, thinner smoke -> gone
    color_strip(color_keys(SM["color"]), os.path.join(tex, "plume_colors.png"))

    with open(os.path.join(OUT, "model.config"), "w") as f:
        f.write(f"""<?xml version="1.0"?>
<model>
  <name>{NAME}</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <description>Module 2: ground fire with a smoke plume (visual model, particles ignore wind).
Settings: panel "Smoke and PM sensor" (plugins/pm_sensor).
Generated by tools/make_plume.py.</description>
</model>
""")
    fx, fy = FIRE_AREA
    body = embers().replace("module2_fire", NAME)
    with open(os.path.join(OUT, "model.sdf.in"), "w") as f:
        f.write(f"""<?xml version="1.0"?>
<!-- TEMPLATE: ./module2 writes model.sdf from this file, replacing @MODULE2_DIR@ with the sim folder
     (Gazebo needs an absolute path for color_range_image). Edit tools/make_plume.py instead. -->
<sdf version="1.9">
  <model name="{NAME}">
    <static>true</static>

    <!-- Burnt ground and glowing embers -->
    <link name="ground">
      <visual name="scorch">
        <pose>0 0 0.03 0 0 0</pose>
        <geometry><cylinder><radius>{max(fx, fy) * 0.75:.1f}</radius><length>0.02</length></cylinder></geometry>
        <material><diffuse>0.08 0.07 0.06 1</diffuse><ambient>0.08 0.07 0.06 1</ambient></material>
      </visual>
{body}
    </link>

    <!-- Smoke plume: +x axis of this link is the plume direction (the model is turned to the
         flow direction; the link is raised by the rise angle). plugins/pm_sensor sets both,
         and the emitter values, while the simulation runs. -->
    <link name="plume">
      <pose>{emitter_pose()}</pose>
{emitter("smoke", 0.5)}
    </link>
  </model>
</sdf>
""")
    with open(os.path.join(OUT, "model.sdf.in")) as f:
        txt = f.read().replace("@MODULE2_DIR@", ROOT)
    with open(os.path.join(OUT, "model.sdf"), "w") as f:
        f.write(txt)


def write_world():
    with open(os.path.join(ROOT, "worlds", "forest_fire.sdf")) as f:
        txt = f.read()
    txt = txt.replace('<world name="forest_fire">', f'<world name="{WORLD}">')
    txt = txt.replace("<uri>model://module2_fire</uri>", f"<uri>model://{NAME}</uri>")
    txt = txt.replace("(same location for every group).", "(same location for every group). PM sensor: ./module2 pm")
    txt = txt.replace("Module 2 Meeting 2 world: base world + fire and smoke plume",
                      "Module 2 PM-sensor prototype world: base world + fire, plume drifting east,")
    txt = txt.replace("Generated by tools/make_world.py", "Generated by tools/make_plume.py")
    txt = txt.replace("<pose>90.0 130.0 -0.02 0 0 0</pose>",
                      f"<pose>{FIRE[0]:g} {FIRE[1]:g} {FIRE[2]:g} 0 0 {model_yaw():.4f}</pose>")
    with open(os.path.join(ROOT, "worlds", f"{WORLD}.sdf"), "w") as f:
        f.write(txt)


def write_config():
    write_file(os.path.join(ROOT, "config", "smoke_defaults.json"), DEFAULT_FLAT)
    ex = os.path.join(ROOT, "config", "smoke_examples")
    os.makedirs(ex, exist_ok=True)
    from smoke_settings import flatten
    for name, settings in EXAMPLES.items():
        write_file(os.path.join(ex, name + ".json"), flatten(settings))


if __name__ == "__main__":
    check_plugin()
    write_model()
    write_world()
    write_config()
    print("wrote", OUT, "worlds/smoke_plume.sdf config/smoke_defaults.json config/smoke_examples/")
