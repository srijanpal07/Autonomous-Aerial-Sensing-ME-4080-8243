"""Module 2 – the flight path seen from above, coloured by the PM reading.

    ./module2 pm_path G2       newest record_all recording of group G2 -> pm_path.png in its folder

Options:  --recording NAME   another recording of the group (folder name, or its end: steady)
          --photos           also mark where pictures were taken, with their numbers
"""
import argparse
import json
import os

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.collections import LineCollection  # noqa: E402
from matplotlib.colors import Normalize  # noqa: E402

import smoke_settings as ss  # noqa: E402
from recordings import find_recording, open_picture  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("group", nargs="?", default=None)
    ap.add_argument("--recording", default=None)
    ap.add_argument("--photos", action="store_true")
    a = ap.parse_args()
    if not a.group:
        raise SystemExit("Which group?  For example:  ./module2 pm_path G2")
    folder = find_recording(a.group, a.recording)
    d = np.atleast_1d(np.genfromtxt(os.path.join(folder, "data.csv"), delimiter=",", names=True, skip_header=2))
    d = d[np.isfinite(d["x_east_m"])]
    if len(d) < 2:
        raise SystemExit("Fewer than 2 rows with a position in this recording.")
    x, y, z, c = d["x_east_m"], d["y_north_m"], d["z_up_m"], d["count_per_0p1L"]

    fig, ax = plt.subplots(figsize=(10, 8.5), layout="constrained")
    norm = Normalize(0, max(1000, c.max()))
    pts = np.c_[x, y]
    line = LineCollection(np.stack([pts[:-1], pts[1:]], axis=1), cmap="magma_r", norm=norm, lw=3, zorder=2)
    line.set_array((c[:-1] + c[1:]) / 2)
    ax.plot(x, y, color="#999", lw=5, zorder=1, solid_capstyle="round")     # grey rim: clean air stays visible
    ax.add_collection(line)
    ax.scatter(x, y, c=c, cmap="magma_r", norm=norm, s=16, edgecolors="#666", linewidths=0.3, zorder=3)
    ax.plot(0, 0, "s", color="#1f5f8b", ms=10, zorder=4)
    ax.annotate("launch pad", (0, 0), xytext=(8, -12), textcoords="offset points", color="#1f5f8b")
    with open(os.path.join(folder, "data_settings.json")) as f:
        history = json.load(f)["history"]
    s = ss.complete(history[-1]["settings"] if history else {})
    if s["smoke.on"]:
        fx, fy = s["smoke.source_east_m"], s["smoke.source_north_m"]
        ax.plot(fx, fy, "^", color="#c0392b", ms=12, zorder=4)
        ax.annotate("fire", (fx, fy), xytext=(-30, -4), textcoords="offset points", color="#c0392b")
    k = int(np.argmax(c))
    ax.annotate(f"highest: {int(c[k]):,}", (x[k], y[k]), xytext=(14, 14), textcoords="offset points",
                arrowprops=dict(arrowstyle="->"), bbox=dict(boxstyle="round", fc="white", ec="#999"), zorder=5)
    if a.photos:
        for i in range(0, len(d), max(1, len(d) // 25)):
            ax.annotate(str(i + 1), (x[i], y[i]), xytext=(4, 4), textcoords="offset points", fontsize=7)
    ax.set_aspect("equal")
    ax.margins(0.08)
    ax.grid(alpha=0.3)
    ax.set_xlabel("x east (m)")
    ax.set_ylabel("y north (m)")
    ax.set_title(f"Group {a.group.upper()}: flight path and PM reading\n{os.path.basename(folder)}  ·  "
                 f"{len(d)} readings in {d['time_s'][-1] - d['time_s'][0]:.0f} s  ·  highest point {z.max():.0f} m")
    fig.colorbar(line, ax=ax, label="PM count per 0.1 L", shrink=0.8)
    out = os.path.join(folder, "pm_path.png")
    fig.savefig(out, dpi=110)
    print("saved", os.path.relpath(out))
    open_picture(out)


if __name__ == "__main__":
    main()
