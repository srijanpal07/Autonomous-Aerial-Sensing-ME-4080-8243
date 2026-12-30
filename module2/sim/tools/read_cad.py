#!/usr/bin/env python3
"""Turn the CAD of the class drone into the 3D model for Gazebo, and estimate what the scale cannot tell.

    python3 -m pip install --target /tmp/cad cadquery-ocp fast-simplification "numpy<2.3"     (once)
    PYTHONPATH=/tmp/cad python3 tools/read_cad.py

Reads   drones/cad/CourseDrone_325_Master.step.xz   (as exported from Fusion, only compressed)
Writes  models/class_quad/meshes/body.obj, prop_ccw.obj, prop_cw.obj
Prints  centre of mass and inertia, to be copied to drones/class_quad_finished.json

Only needed again when the CAD changes. Left out: Jetson, ODIN1 and their mounts, because the mass in
7in_Quadrotor_Specifications.xlsx is without them. Added: the flight battery, which is not in the CAD.

Directions. In the CAD the nose points to -x and z is up; in Gazebo the nose points to +x. So everything
is turned by 180 degrees about z. (The names "left" and "right" in the CAD are swapped: seen from above
with the nose forward, its front_left motor is on the right.)
"""
import lzma
import os
import pickle
import sys
import tempfile

import numpy as np

SIM = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
CAD = os.path.join(SIM, "drones", "cad", "CourseDrone_325_Master.step.xz")
OUT = os.path.join(SIM, "models", "class_quad", "meshes")

DRY_KG, BATTERY_KG = 0.948, 0.545                       # from the specification workbook
BATTERY_M, DECK_M = (0.140, 0.050, 0.050), 0.0645       # estimate: size of the 6S 4500 mAh pack; top of the battery deck
CARBON = 1550                                           # kg/m3
LEFT_OUT = ("jetson", "p3768", "odin", "compound", "regulator", "barrel", "usb_")

# Mass of the bought parts, g: (part of the name in the CAD, mass). The motor is from the workbook, the others are
# typical values. What is missing to DRY_KG is spread evenly over the printed parts.
BOUGHT = [("XING 2806.5 motor", 54.3), ("7035", 7), ("Raptor5", 14), ("Pixhawk4", 16), ("Analog PM02", 22),
          ("TRADOCK PDB", 15), ("XT90E-M inner", 12), ("M10 head", 32), ("V2 tube", 14), ("V2 base", 8),
          ("sik_pod body", 26), ("rc_pod body", 17), ("MTF-01P", 5), ("PWM EXT", 10)]
LOOSE = [("screws and spacers", 30, (0, 0, 0.03), (0.15, 0.10, 0.05)),       # g, middle, size of the space they fill
         ("wires and connectors", 70, (0, 0, 0.015), (0.20, 0.20, 0.03))]

COLOURS = {"print": (0.16, 0.17, 0.19), "guard": (0.30, 0.33, 0.38), "carbon": (0.05, 0.05, 0.06), "motor": (0.55, 0.12, 0.10),
           "metal": (0.60, 0.60, 0.62), "part": (0.10, 0.10, 0.12), "board": (0.05, 0.22, 0.16), "battery": (0.10, 0.18, 0.42),
           "strap": (0.75, 0.45, 0.05)}


def read_step(path):
    """[(name, corner points in mm, triangles)] of every part."""
    from OCP.BRep import BRep_Tool
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.STEPCAFControl import STEPCAFControl_Reader
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDataStd import TDataStd_Name
    from OCP.TDF import TDF_Label, TDF_LabelSequence
    from OCP.TDocStd import TDocStd_Document
    from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopLoc import TopLoc_Location
    from OCP.TopoDS import TopoDS
    from OCP.XCAFDoc import XCAFDoc_DocumentTool

    doc = TDocStd_Document(TCollection_ExtendedString("cad"))
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    reader.ReadFile(path)
    reader.Transfer(doc)
    tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    parts = []

    def triangles(shape):
        BRepMesh_IncrementalMesh(shape, 0.4, False, 0.5, True)
        points, tris, n = [], [], 0
        faces = TopExp_Explorer(shape, TopAbs_FACE)
        while faces.More():
            face, place = TopoDS.Face_s(faces.Current()), TopLoc_Location()
            t = BRep_Tool.Triangulation_s(face, place)
            if t is not None:
                move = place.Transformation()
                for i in range(1, t.NbNodes() + 1):
                    p = t.Node(i).Transformed(move)
                    points.append((p.X(), p.Y(), p.Z()))
                for i in range(1, t.NbTriangles() + 1):
                    a, b, c = (k + n - 1 for k in t.Triangle(i).Get())
                    tris.append((a, c, b) if face.Orientation() == TopAbs_REVERSED else (a, b, c))
                n = len(points)
            faces.Next()
        return np.array(points, np.float32).reshape(-1, 3), np.array(tris, np.int32).reshape(-1, 3)

    def walk(label, place):
        ref, used = TDF_Label(), label
        if tool.IsReference_s(label):
            tool.GetReferredShape_s(label, ref)
            used, place = ref, place.Multiplied(tool.GetShape_s(label).Location())
        if tool.IsAssembly_s(used):
            children = TDF_LabelSequence()
            tool.GetComponents_s(used, children)
            for i in range(1, children.Length() + 1):
                walk(children.Value(i), place)
            return
        text = TDataStd_Name()
        name = text.Get().ToExtString() if used.FindAttribute(TDataStd_Name.GetID_s(), text) else ""
        parts.append((name, *triangles(tool.GetShape_s(used).Moved(place))))

    free = TDF_LabelSequence()
    tool.GetFreeShapes(free)
    for i in range(1, free.Length() + 1):
        walk(free.Value(i), TopLoc_Location())
    return parts


def solid(v, f):
    """Volume, middle and second moments (per volume) of a closed surface."""
    t = v[f].astype(float)
    d = np.einsum("ij,ij->i", t[:, 0], np.cross(t[:, 1], t[:, 2]))
    s, vol = t.sum(1), d.sum() / 6
    second = np.einsum("i,ij,ik->jk", d, s, s) + sum(np.einsum("i,ij,ik->jk", d, t[:, k], t[:, k]) for k in range(3))
    return vol, (d[:, None] * s).sum(0) / 24 / vol, second / 120 / vol


def block(middle, size):
    middle, size = np.array(middle, float), np.array(size, float)
    return middle, np.outer(middle, middle) + np.diag(size ** 2 / 12)


def total(items):
    m = sum(i[0] for i in items)
    c = sum(i[0] * i[1] for i in items) / m
    s = sum(i[0] * i[2] for i in items) - m * np.outer(c, c)
    return m, c, np.eye(3) * np.trace(s) - s


def weigh(parts):
    """Prints the mass budget; returns (where the battery sits along the nose, height of the centre of mass)."""
    items, prints = [], []
    for name, v, f in parts:
        grams = next((g for key, g in BOUGHT if key in name), None)
        if name.startswith("PRINT"):
            prints.append(solid(v, f))
        elif name.startswith(("CF", "CUT CF")):
            vol, c, s = solid(v, f)
            items.append((vol * CARBON, c, s))
        elif grams:
            items.append((grams / 1000, *block((v.min(0) + v.max(0)) / 2, v.max(0) - v.min(0))))
    items += [(g / 1000, *block(at, size)) for _, g, at, size in LOOSE]
    known, volume = sum(i[0] for i in items), sum(p[0] for p in prints)
    left = DRY_KG - known
    print(f"dry mass {DRY_KG * 1000:.0f} g = bought parts, carbon, wires {known * 1000:.0f} g + printed parts {left * 1000:.0f} g "
          f"({left / volume / 1000:.2f} g/cm3)")
    items += [(vol * left / volume, c, s) for vol, c, s in prints]
    m, c, _ = total(items)
    slide = -m * c[0] / BATTERY_KG                              # the battery is moved until the drone balances
    items.append((BATTERY_KG, *block((slide, 0, DECK_M + BATTERY_M[2] / 2), BATTERY_M)))
    m, c, inertia = total(items)
    print(f"with battery: {m:.3f} kg, battery {slide * 1000:+.0f} mm along the nose, centre of mass {c[2] * 1000:.0f} mm above "
          f"the zero of the CAD\ninertia: roll {inertia[0, 0]:.4f}  pitch {inertia[1, 1]:.4f}  yaw {inertia[2, 2]:.4f} kg m2")
    return slide, c[2]


def simpler(v, f, share):
    import fast_simplification
    if len(f) < 400:
        return v, f
    _, first, back = np.unique(np.round(v, 5), axis=0, return_index=True, return_inverse=True)     # join the faces first
    v, f = v[first], back.reshape(-1)[f]
    f = f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2])]
    return fast_simplification.simplify(v.astype(np.float32), f.astype(np.int32), target_reduction=1 - share)


def write_obj(name, groups):
    """groups: [(colour name, points, triangles)]; flat shading, so edges stay sharp."""
    n = k = 0
    with open(os.path.join(OUT, name + ".obj"), "w") as o:
        o.write(f"# made by tools/read_cad.py\nmtllib {name}.mtl\n")
        for colour, v, f in groups:
            normal = np.cross(v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]])
            size = np.linalg.norm(normal, axis=1)
            f, normal = f[size > 1e-14], normal[size > 1e-14] / size[size > 1e-14][:, None]
            o.write(f"usemtl {colour}\n")
            o.writelines("v %.5f %.5f %.5f\n" % tuple(p) for p in v)
            o.writelines("vn %.3f %.3f %.3f\n" % tuple(p) for p in normal)
            o.writelines("f %d//%d %d//%d %d//%d\n" % (a + n, i, b + n, i, c + n, i)
                         for i, (a, b, c) in enumerate(f + 1, k + 1))
            n, k = n + len(v), k + len(f)
    with open(os.path.join(OUT, name + ".mtl"), "w") as o:
        for c in sorted({g[0] for g in groups}):
            rgb = "%g %g %g" % COLOURS[c]
            o.write(f"newmtl {c}\nKa {rgb}\nKd {rgb}\nKs 0.2 0.2 0.2\nNs 30\nd 1\n")
    print(f"wrote models/class_quad/meshes/{name}.obj: {k} triangles")


def cuboid(middle, size):
    m, s = np.array(middle, float), np.array(size, float) / 2
    v = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]) * s + m
    f = [(0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5), (0, 4, 5), (0, 5, 1), (2, 3, 7), (2, 7, 6), (0, 2, 6), (0, 6, 4), (1, 5, 7), (1, 7, 3)]
    return v, np.array(f)


def colour_of(name):
    for key, colour in (("guard", "guard"), ("PRINT", "print"), ("CF", "carbon"), ("motor", "motor"), ("Raptor5", "board"),
                        ("PDB", "board"), ("PWM EXT", "board"), ("spacer", "metal"), ("hardware", "metal"), ("Holybro 32005", "carbon")):
        if key in name:
            return colour
    return "part"


def main():
    if len(sys.argv) > 1:                                         # meshes read before (saves half a minute)
        with open(sys.argv[1], "rb") as f:
            parts = pickle.load(f)
    else:
        with tempfile.NamedTemporaryFile(suffix=".step") as f:
            f.write(lzma.open(CAD).read())
            f.flush()
            parts = read_step(f.name)
    seen, use = set(), []
    for name, v, f in parts:                                      # some parts are in the CAD twice
        if len(f) and name not in seen and not any(k in name.lower() for k in LEFT_OUT):
            seen.add(name)
            use.append((name, v / 1000 * [-1, -1, 1], f))         # mm -> m, nose to +x
    slide, height = weigh(use)

    os.makedirs(OUT, exist_ok=True)
    body = []
    for name, v, f in use:
        if "7035" in name or "routes" in name or "centerlines" in name:
            continue
        share = 0.5 if "PRINT" in name else 0.12
        body.append((colour_of(name), *simpler(v, f, share)))
    body.append(("battery", *cuboid((slide, 0, DECK_M + BATTERY_M[2] / 2), BATTERY_M)))
    for x in (-0.035, 0.035):
        body.append(("strap", *cuboid((slide + x, 0, DECK_M + BATTERY_M[2] / 2), (0.018, BATTERY_M[1] + 0.003, BATTERY_M[2] + 0.003))))
    write_obj("body", body)
    for way in ("CCW", "CW"):
        name, v, f = next(p for p in use if f"7035 {way} prop" in p[0])
        motor = next(p for p in use if name.split(" 7035")[0] + " XING" in p[0])[1]
        middle = (motor.min(0) + motor.max(0)) / 2
        middle[2] = (v[:, 2].min() + v[:, 2].max()) / 2
        write_obj("prop_" + way.lower(), [("part", *simpler(v - middle, f, 0.06))])
        print(f"   axis {abs(middle[0]) * 1000:.0f} mm forward and {abs(middle[1]) * 1000:.0f} mm sideways of the middle, "
              f"{(middle[2] - height) * 1000:+.0f} mm from the centre of mass; diameter {2 * np.hypot(*(v - middle)[:, :2].T).max() * 1000:.0f} mm")


if __name__ == "__main__":
    main()
