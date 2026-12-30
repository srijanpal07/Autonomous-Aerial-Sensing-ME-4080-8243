"""Generate the Module 2 fire + smoke plume model (TA tool; students never run this).

Writes models/module2_fire/: a ground fire (flame particles + glowing embers) and a smoke plume
(particle emitter visible to camera sensors). Textures are made here (procedural RGBA PNGs).

The plume is a VISUAL model: particles rise and drift along the emitter direction; Gazebo
wind does not move them. "Wind" is represented by tilting the smoke emitter (PLUME_TILT_DEG
toward PLUME_DRIFT_DIR_DEG).

    python3 tools/make_fire.py
"""
import math
import os
import struct
import zlib

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.normpath(os.path.join(HERE, "..", "models", "module2_fire"))

# ---- plume settings (rerun this script after a change) ----
PLUME_TILT_DEG = 40.0        # tilt from vertical = how strongly "wind" bends the plume
PLUME_DRIFT_DIR_DEG = 60.0   # compass direction the smoke drifts TOWARD (0 = north, 90 = east)
SMOKE_RATE = 14.0            # particles per second
SMOKE_LIFETIME = 22.0        # s (shorter = disperses earlier)
SMOKE_SPEED = (2.5, 4.0)     # m/s along the emitter axis
SMOKE_SIZE = 12.0            # initial particle size, m
SMOKE_GROWTH = 3.2           # size growth per second (scale_rate): plume widens as it rises
FIRE_AREA = (12.0, 12.0)     # burning area, m


def write_png_rgba(path, rgba):
    h, w, _ = rgba.shape
    raw = b"".join(b"\x00" + rgba[y].tobytes() for y in range(h))

    def chunk(t, d):
        c = struct.pack(">I", len(d)) + t + d
        return c + struct.pack(">I", zlib.crc32(t + d) & 0xFFFFFFFF)

    png = b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 6, 0, 0, 0))
    png += chunk(b"IDAT", zlib.compress(raw, 9)) + chunk(b"IEND", b"")
    with open(path, "wb") as f:
        f.write(png)


def puff(size, rng, softness=2.0, lumps=7):
    """Soft, slightly lumpy round alpha mask in 0..1."""
    yy, xx = np.mgrid[0:size, 0:size] / (size - 1) * 2 - 1
    a = np.zeros((size, size))
    for _ in range(lumps):
        cx, cy = rng.uniform(-0.35, 0.35, 2)
        r = rng.uniform(0.35, 0.6)
        d = np.sqrt((xx - cx) ** 2 + (yy - cy) ** 2) / r
        a = np.maximum(a, np.clip(1 - d, 0, 1) ** softness)
    edge = np.clip(1 - np.sqrt(xx ** 2 + yy ** 2), 0, 1)
    return a * edge ** 0.5


def blob(size, power=1.6):
    """Single soft round alpha mask (0..1), fully transparent at the edge."""
    yy, xx = np.mgrid[0:size, 0:size] / (size - 1) * 2 - 1
    return np.clip(1 - np.sqrt(xx ** 2 + yy ** 2), 0, 1) ** power


def make_textures(tex_dir):
    rng = np.random.default_rng(42)
    n = 256
    # smoke: soft, slightly irregular grey-white puff
    a = 0.6 * blob(n, 1.8) + 0.4 * puff(n, rng, softness=2.0, lumps=5)
    a *= blob(n, 0.6)                       # force transparent edges (no square outlines)
    rgba = np.dstack([np.full((n, n), 238), np.full((n, n), 236), np.full((n, n), 232),
                      a * 255]).clip(0, 255).astype(np.uint8)
    write_png_rgba(os.path.join(tex_dir, "smoke.png"), rgba)
    # flame: one soft blob, white-yellow core fading to orange (colour comes mostly from
    # the emitter's color_start/color_end)
    a = blob(n, 1.4)
    rgba = np.dstack([np.full((n, n), 255), 200 + 55 * a, 120 + 100 * a, a * 255]).clip(0, 255).astype(np.uint8)
    write_png_rgba(os.path.join(tex_dir, "flame.png"), rgba)
    # colour over particle lifetime (left = birth, right = end): flame -> dark smoke -> light smoke -> gone
    keys = [  # (fraction of lifetime, r, g, b, alpha)
        (0.00, 1.00, 0.85, 0.40, 0.95),
        (0.03, 1.00, 0.55, 0.12, 0.90),
        (0.07, 0.55, 0.30, 0.15, 0.75),
        (0.13, 0.42, 0.40, 0.38, 0.62),
        (0.35, 0.66, 0.65, 0.63, 0.38),
        (0.65, 0.82, 0.82, 0.82, 0.12),
        (1.00, 0.90, 0.90, 0.90, 0.00),
    ]
    x = np.linspace(0, 1, 256)
    cols = [np.interp(x, [k[0] for k in keys], [k[i] for k in keys]) for i in range(1, 5)]
    rgba = (np.stack(cols, axis=1)[None, :, :] * 255).clip(0, 255).astype(np.uint8)
    write_png_rgba(os.path.join(tex_dir, "plume_colors.png"), np.repeat(rgba, 4, axis=0))


def emitter_pose():
    """Point the emitter's +x axis up, tilted toward the drift direction."""
    tilt = math.radians(PLUME_TILT_DEG)
    # compass (0 = north = +y, 90 = east = +x) -> world yaw (from +x, counter-clockwise)
    yaw = math.radians(90.0 - PLUME_DRIFT_DIR_DEG)
    pitch = -(math.pi / 2 - tilt)            # +x rotated up toward +z
    return f"0 0 0.5 0 {pitch:.4f} {yaw:.4f}"


def embers():
    """Many small glowing spots scattered over the burning area."""
    rng = np.random.default_rng(7)
    fx, fy = FIRE_AREA
    out = []
    for i in range(28):
        x, y = rng.uniform(-fx * 0.42, fx * 0.42), rng.uniform(-fy * 0.42, fy * 0.42)
        r = rng.uniform(0.15, 0.5)
        g = rng.uniform(0.12, 0.3)
        out.append(f"""      <visual name="ember_{i}">
        <pose>{x:.2f} {y:.2f} 0.05 0 0 0</pose>
        <geometry><cylinder><radius>{r:.2f}</radius><length>0.03</length></cylinder></geometry>
        <material>
          <diffuse>0.8 {g:.2f} 0.02 1</diffuse><ambient>0.8 {g:.2f} 0.02 1</ambient>
          <emissive>0.6 {g * 0.6:.2f} 0.01 1</emissive>
        </material>
      </visual>""")
    return "\n".join(out)


def write_model():
    tex = os.path.join(OUT, "materials", "textures")
    os.makedirs(tex, exist_ok=True)
    make_textures(tex)
    with open(os.path.join(OUT, "model.config"), "w") as f:
        f.write("""<?xml version="1.0"?>
<model>
  <name>module2_fire</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <description>Module 2 ground fire with a smoke plume (visual model; particles ignore wind).
Generated by tools/make_fire.py.</description>
</model>
""")
    fx, fy = FIRE_AREA
    with open(os.path.join(OUT, "model.sdf.in"), "w") as f:
        f.write(f"""<?xml version="1.0"?>
<!-- TEMPLATE: ./module2 writes model.sdf from this file, replacing @MODULE2_DIR@ with the sim folder
     (Gazebo needs an absolute path for color_range_image). Edit tools/make_fire.py instead. -->
<sdf version="1.9">
  <model name="module2_fire">
    <static>true</static>

    <!-- Burnt ground and glowing embers -->
    <link name="ground">
      <visual name="scorch">
        <pose>0 0 0.03 0 0 0</pose>
        <geometry><cylinder><radius>{max(fx, fy) * 0.75:.1f}</radius><length>0.02</length></cylinder></geometry>
        <material><diffuse>0.08 0.07 0.06 1</diffuse><ambient>0.08 0.07 0.06 1</ambient></material>
      </visual>
{embers()}
    </link>

    <!-- Fire + smoke plume (one particle system: flames at the base turn into smoke).
         +x axis of this link is the plume direction (tilted by "wind"). -->
    <link name="smoke">
      <pose>{emitter_pose()}</pose>
      <particle_emitter name="smoke" type="box">
        <emitting>true</emitting>
        <size>1 {fx * 0.85:.1f} {fy * 0.85:.1f}</size>
        <particle_size>{SMOKE_SIZE} {SMOKE_SIZE} {SMOKE_SIZE}</particle_size>
        <lifetime>{SMOKE_LIFETIME}</lifetime>
        <rate>{SMOKE_RATE}</rate>
        <min_velocity>{SMOKE_SPEED[0]}</min_velocity>
        <max_velocity>{SMOKE_SPEED[1]}</max_velocity>
        <scale_rate>{SMOKE_GROWTH}</scale_rate>
        <!-- colour over lifetime: flame at the base, then smoke (overrides color_start/end) -->
        <color_range_image>@MODULE2_DIR@/models/module2_fire/materials/textures/plume_colors.png</color_range_image>
        <material>
          <diffuse>1 1 1 1</diffuse>
          <pbr><metal><albedo_map>model://module2_fire/materials/textures/smoke.png</albedo_map></metal></pbr>
        </material>
        <particle_scatter_ratio>0.5</particle_scatter_ratio>
        <topic>/module2/fire/smoke</topic>
      </particle_emitter>
    </link>
  </model>
</sdf>
""")
    fill_template(os.path.normpath(os.path.join(HERE, "..")))
    print("wrote", OUT, "| emitter pose:", emitter_pose())


def fill_template(module2_dir):
    """model.sdf.in -> model.sdf with the absolute sim folder path (also done by ./module2)."""
    with open(os.path.join(OUT, "model.sdf.in")) as f:
        txt = f.read().replace("@MODULE2_DIR@", module2_dir)
    with open(os.path.join(OUT, "model.sdf"), "w") as f:
        f.write(txt)


if __name__ == "__main__":
    write_model()
