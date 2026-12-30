"""Build the Module 2 scenery models from Gazebo Fuel downloads (TA tool).

Copies the OpenRobotics "Pine Tree" and "Oak Tree" meshes/textures from the local Fuel
cache into models/, rescaled to forest size, with local (offline) paths, simple cylinder
collisions, and thumbnails for Gazebo's Resource Spawner. Also writes forest-patch models
(many trees as one static model) so students can place a whole stand with one drag.

Before running (inside the module2sim container), download the source models once:
    gz fuel download -u "https://fuel.gazebosim.org/1.0/OpenRobotics/models/Pine Tree"
    gz fuel download -u "https://fuel.gazebosim.org/1.0/OpenRobotics/models/Oak Tree"
Then:
    python3 tools/make_models.py
"""
import glob
import math
import os
import random
import shutil

HERE = os.path.dirname(os.path.abspath(__file__))
MODELS = os.path.normpath(os.path.join(HERE, "..", "models"))
FUEL = os.path.expanduser("~/.gz/fuel/fuel.gazebosim.org/openrobotics/models")

# name, fuel folder, mesh file, (branch submesh, texture), (bark submesh, texture),
# scale, collision radius, height (m, after scaling), description
TREES = [
    ("pine_tree", "pine tree", "pine_tree.dae", ("Branch", "branch_2_diffuse.png"),
     ("Bark", "bark_diffuse.png"), 3.0, 2.5, 15.2, "Pine tree, about 15 m tall"),
    ("oak_tree", "oak tree", "oak_tree.dae", ("Branch", "branch_diffuse.png"),
     ("Bark", "bark_diffuse.png"), 2.0, 4.0, 13.0, "Oak tree, about 13 m tall"),
]

PATCHES = [  # name, size (m), number of trees, mix (pine fraction), seed, description
    ("forest_patch_pine", 50, 30, 1.0, 11, "Pine stand, 50 m x 50 m, 30 trees"),
    ("forest_patch_mixed", 50, 24, 0.6, 12, "Mixed pine/oak stand, 50 m x 50 m, 24 trees"),
    ("forest_patch_large", 100, 90, 0.75, 13, "Large mixed stand, 100 m x 100 m, 90 trees"),
]

CREDIT = ("Mesh and textures: Gazebo Fuel, OpenRobotics '{src}' by Louise Poubel. "
          "Rescaled and simplified for ME 4080 Module 2. Check the Fuel page for the license "
          "before public redistribution.")


def latest_version(folder):
    vers = sorted(glob.glob(os.path.join(FUEL, folder, "*")), key=lambda p: int(os.path.basename(p)))
    if not vers:
        raise SystemExit(f"Fuel model '{folder}' not found in {FUEL}. Download it first (see docstring).")
    return vers[-1]


def config(name, desc, credit=""):
    return f"""<?xml version="1.0"?>
<model>
  <name>{name}</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <description>{desc}. {credit}</description>
</model>
"""


def tree_visuals(name, mesh, branch, bark, scale, pose="0 0 0 0 0 0", prefix=""):
    out = []
    for part, (sub, tex) in (("branch", branch), ("bark", bark)):
        double = "<double_sided>true</double_sided>" if part == "branch" else ""
        out.append(f"""      <visual name="{prefix}{part}">
        <pose>{pose}</pose>
        <geometry><mesh>
          <uri>model://{name}/meshes/{mesh}</uri>
          <submesh><name>{sub}</name></submesh>
          <scale>{scale} {scale} {scale}</scale>
        </mesh></geometry>
        <material>{double}
          <diffuse>1 1 1 1</diffuse>
          <pbr><metal><albedo_map>model://{name}/materials/textures/{tex}</albedo_map></metal></pbr>
        </material>
      </visual>""")
    return "\n".join(out)


def make_tree(t):
    name, folder, mesh, branch, bark, scale, r, h, desc = t
    src = latest_version(folder)
    dst = os.path.join(MODELS, name)
    shutil.rmtree(dst, ignore_errors=True)
    os.makedirs(os.path.join(dst, "meshes"))
    os.makedirs(os.path.join(dst, "materials", "textures"))
    shutil.copy(os.path.join(src, "meshes", mesh), os.path.join(dst, "meshes"))
    for _, tex in (branch, bark):
        shutil.copy(os.path.join(src, "materials", "textures", tex), os.path.join(dst, "materials", "textures"))
    if os.path.isdir(os.path.join(src, "thumbnails")):
        shutil.copytree(os.path.join(src, "thumbnails"), os.path.join(dst, "thumbnails"))
    with open(os.path.join(dst, "model.config"), "w") as f:
        f.write(config(name, desc, CREDIT.format(src=os.path.basename(os.path.dirname(src)).title())))
    with open(os.path.join(dst, "model.sdf"), "w") as f:
        f.write(f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{name}">
    <static>true</static>
    <link name="link">
      <collision name="collision">
        <pose>0 0 {h / 2:.2f} 0 0 0</pose>
        <geometry><cylinder><radius>{r}</radius><length>{h}</length></cylinder></geometry>
      </collision>
{tree_visuals(name, mesh, branch, bark, scale)}
    </link>
  </model>
</sdf>
""")
    print("wrote", name)


def make_patch(p):
    name, size, n, pine_frac, seed, desc = p
    rng = random.Random(seed)
    trees = {t[0]: t for t in TREES}
    placed, visuals, cols = [], [], []
    tries = 0
    while len(placed) < n and tries < 20000:
        tries += 1
        x, y = rng.uniform(-size / 2, size / 2), rng.uniform(-size / 2, size / 2)
        kind = "pine_tree" if rng.random() < pine_frac else "oak_tree"
        min_d = 5.0 if kind == "pine_tree" else 8.0
        if any(math.hypot(x - px, y - py) < min_d for px, py, _ in placed):
            continue
        placed.append((x, y, kind))
    for i, (x, y, kind) in enumerate(placed):
        tname, _, mesh, branch, bark, scale, r, h, _ = trees[kind]
        s = scale * rng.uniform(0.8, 1.15)
        yaw = rng.uniform(0, 2 * math.pi)
        visuals.append(tree_visuals(tname, mesh, branch, bark, round(s, 3),
                                    f"{x:.2f} {y:.2f} 0 0 0 {yaw:.3f}", prefix=f"t{i}_"))
        cols.append(f"""      <collision name="t{i}_collision">
        <pose>{x:.2f} {y:.2f} {h * s / scale / 2:.2f} 0 0 0</pose>
        <geometry><cylinder><radius>{r * s / scale:.2f}</radius><length>{h * s / scale:.2f}</length></cylinder></geometry>
      </collision>""")
    dst = os.path.join(MODELS, name)
    shutil.rmtree(dst, ignore_errors=True)
    os.makedirs(dst)
    with open(os.path.join(dst, "model.config"), "w") as f:
        f.write(config(name, desc, "Uses the pine_tree and oak_tree models."))
    with open(os.path.join(dst, "model.sdf"), "w") as f:
        f.write(f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{name}">
    <static>true</static>
    <link name="link">
{chr(10).join(cols)}
{chr(10).join(visuals)}
    </link>
  </model>
</sdf>
""")
    print(f"wrote {name} ({len(placed)} trees)")


if __name__ == "__main__":
    for t in TREES:
        make_tree(t)
    for p in PATCHES:
        make_patch(p)
