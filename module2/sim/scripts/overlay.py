"""Module 2 – PM readings of the low flights on top of the stitched photos of the high flight.

    ./module2 overlay G2       -> pm_overlay.png in the folder of the high flight

Uses the group's newest recordings: the high flight with the camera pointing down, and the low
flight with north-south lines inside the smoke.

One flight can be both: low through the smoke on the way out, high above it on the way back
(low_out_high_back.plan). Then there are two pictures on the same photos: pm_overlay_out.png with
the readings of the way out, pm_overlay_back.png with those of the way back.

Options:  --lines ns         which low flight: ns (north-south lines), ew (east-west lines) or
                             both (the readings of the two flights in one map)
          --high NAME        another recording of the high flight (folder name, or its end)
          --low NAME         another recording of the low flight
          --lag 1            the sensor's delay, s: each reading is drawn where the drone was this much
                             earlier [the sensor's response time]; 0 = where it was reported
          --kernel 5         how far one reading spreads in the map, m
"""
import argparse
import os

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.colors import Normalize  # noqa: E402

from pm_map import interpolate, smoke_for_log, survey_rows  # noqa: E402
from recordings import find_recording, load, open_picture, recordings_of  # noqa: E402
from stitch import find_high, stitch  # noqa: E402
from survey_track import describe, part_of, smoke_turned, survey_of  # noqa: E402

CMAP = "magma_r"
RES = 0.25                    # one pixel of the stitched photos, m


def low_rows(folder):
    return part_of(load(folder), camera_down=False)


def low_flights(group, which, names):
    """[(folder, rows on the survey lines, plan)]: the newest low flight of each line direction."""
    if names:
        found = [find_recording(group, n, low_rows, lambda f, d: survey_of(f, d) is not None, "of a survey") for n in names]
        return [(f, d, survey_of(f, d)) for f, d in found]
    newest = {}
    for f in recordings_of(group):
        d = low_rows(f)
        if len(d) < 10 or smoke_turned(d):                         # steady smoke only
            continue
        plan = survey_of(f, d)
        if plan and plan["lines"] not in newest and d["count_per_0p1L"].max() > 1000:
            newest[plan["lines"]] = (f, d, plan)
    wanted = ("ns", "ew") if which == "both" else (which,)
    missing = [w for w in wanted if w not in newest]
    if len(missing) == len(wanted):
        text = {"ns": " with north-south lines", "ew": " with east-west lines", "both": ""}[which]
        other = {"ns": "ew", "ew": "ns"}.get(which)
        raise SystemExit(f"No recording of a low flight{text} through steady smoke for group {group.upper()} yet."
                         + (f"\nThere is one with the other lines: ./module2 overlay {group.upper()} --lines {other}"
                            if other in newest else ""))
    for w in missing:
        print(f"Note: no low flight with {'north-south' if w == 'ns' else 'east-west'} lines yet; using the other one.")
    return [newest[w] for w in wanted if w in newest]


def centre_line(value, x, y, floor):
    """Weighted middle (north) of each column of a map, NaN where the column stays below floor."""
    w = np.nan_to_num(value)
    w = np.where(w > floor, w, 0.0)
    s = w.sum(0)
    return np.where(s > 0, (w * y).sum(0) / np.maximum(s, 1e-9), np.nan)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("group", nargs="?", default=None)
    ap.add_argument("--lines", choices=["ns", "ew", "both"], default="ns")
    ap.add_argument("--high", default=None)
    ap.add_argument("--low", nargs="+", default=None)
    ap.add_argument("--lag", type=float, default=None)
    ap.add_argument("--kernel", type=float, default=5.0)
    a = ap.parse_args()
    if not a.group:
        raise SystemExit("Which group?  For example:  ./module2 overlay G2")
    folder, high = find_high(a.group, a.high)
    low = low_flights(a.group, a.lines, a.low)
    plan = survey_of(folder, high)
    photos = stitch(folder, high, plan, 0.0, RES)
    if any(f == folder for f, _, _ in low):                        # one flight with two parts
        norm = overlay(a, folder, plan, photos, low, "pm_overlay_out.png", "way out")
        overlay(a, folder, plan, photos, [(folder, high, plan)], "pm_overlay_back.png", "way back", norm)
    else:
        overlay(a, folder, plan, photos, low, "pm_overlay.png")


def overlay(a, folder, high_plan, photos, low, name, part="", norm=None):
    """One figure: the photos, the PM readings of the flights in `low`, both together. -> its colour scale"""
    picture, (x0, x1, y0, y1), used = photos
    f0, d0, _ = low[0]
    model, wind, settings = smoke_for_log(os.path.join(f0, "data.csv"), d0, d0["time_s"][0], d0["time_s"][-1])
    lag = settings["pm_sensor.response_time_s"] if a.lag is None else a.lag
    rows = []
    for f, d, plan in low:
        s = d[survey_rows(d, plan)].copy()
        for k in ("x_east_m", "y_north_m"):             # where the drone was when it met this air
            s[k] = np.interp(s["time_s"] - lag, d["time_s"], d[k])
        rows.append(s)
        print(f"PM readings{', ' + part if part else ''}: {os.path.basename(f)}: {len(s)} on {describe(plan)}, highest {s['count_per_0p1L'].max():,}")
    xs, ys, cs = (np.concatenate([np.asarray(s[k], float) for s in rows])
                  for k in ("x_east_m", "y_north_m", "count_per_0p1L"))
    alt = float(np.mean([p["alt"] for _, _, p in low]))
    gx, gy = np.meshgrid(np.arange(xs.min(), xs.max() + 0.5), np.arange(ys.min(), ys.max() + 0.5))
    wide = max(p["spacing"] for _, _, p in low) / 2               # half the distance of the lines
    pm = interpolate(xs, ys, cs, gx, gy, max(a.kernel, wide), reach=max(10.0, wide + 1))
    norm = norm or Normalize(0, np.nanmax(pm))
    smoke = np.nanmax(pm) > 1000

    # How well do the two agree? Middle of the smoke, west to east, in the photo and in the PM map.
    # In the photo smoke is light and has no colour; more of it = lighter.
    p = picture[::4, ::4].astype(float)
    px = np.arange(p.shape[1]) * RES * 4 + x0
    py = (y1 - np.arange(p.shape[0]) * RES * 4)[:, None]
    light = np.where((p.max(2) - p.min(2) < 25) & (p.min(2) > 110), p.min(2) - 110, 0)
    near = np.abs(py - model.cfg["fire_north_m"]) < 40
    cp = centre_line(light * near, px, py, 5)
    cm = centre_line(pm, gx[0], gy[:, :1], 0.25 * np.nanmax(pm))
    good = np.isfinite(cm)
    both = np.interp(gx[0][good], px[np.isfinite(cp)], cp[np.isfinite(cp)]) - cm[good] if np.isfinite(cp).any() else []
    fit = f"Middle of the smoke, photos and PM readings: {np.mean(np.abs(both)):.1f} m apart on average" if len(both) and smoke else ""
    if not smoke:
        fit = f"No smoke at the sensor: highest reading {cs.max():,.0f}, clean air is about {model.background:,.0f}"
    if lag:
        print(f"Sensor delay: {lag:g} s, so readings are drawn {lag * low[0][2]['speed']:.0f} m back along the line (--lag 0: not)")
    if fit:
        print(fit)

    fig, axs = plt.subplots(1, 3, figsize=(17.5, 6.6), layout="constrained")
    names = " + ".join("north-south" if q["lines"] == "ns" else "east-west" for _, _, q in low)
    for ax in (axs[0], axs[2]):
        ax.imshow(picture, extent=(x0, x1, y0, y1), interpolation="bilinear")
    axs[0].set_title(f"a) {used} photos from {high_plan['alt']:.0f} m, stitched")
    mesh = axs[1].pcolormesh(gx, gy, pm, cmap=CMAP, norm=norm, shading="auto")
    for s, colour in zip(rows, ("#1f5f8b", "#2e8b57")):
        axs[1].plot(s["x_east_m"], s["y_north_m"], ".", color=colour, ms=2.5, alpha=0.6)
    axs[1].set_title(f"b) PM readings at {alt:.0f} m\n({names} lines)")
    shown = np.ma.masked_less(np.nan_to_num(pm), 0.08 * norm.vmax)
    axs[2].pcolormesh(gx, gy, shown, cmap=CMAP, norm=norm, shading="auto", alpha=0.45)
    levels = [v for v in (500, 1000, 2000, 4000, 8000, 16000) if v < np.nanmax(pm)]
    if smoke:
        lines = axs[2].contour(gx, gy, np.nan_to_num(pm), levels=levels, colors="#5b1a8b", linewidths=1.4)
        axs[2].clabel(lines, fmt=lambda v: f"{v:,.0f}", fontsize=8, colors="#2b0b45")
    axs[2].set_title("c) PM readings on the photos" + ("" if smoke else "\n(clean air everywhere, so no colour)"))
    for ax in axs:
        ax.set_xlim(x0, x1); ax.set_ylim(y0, y1); ax.set_aspect("equal")
        ax.set_xlabel("x east (m)")
        ax.plot(model.cfg["fire_east_m"], model.cfg["fire_north_m"], "^", color="#c0392b", ms=9, mec="white")
    axs[0].set_ylabel("y north (m)")
    fig.colorbar(mesh, ax=axs, label="PM count per 0.1 L", shrink=0.75, pad=0.01)
    fig.suptitle("   ·   ".join(x for x in (f"Group {a.group.upper()}", part, fit) if x), fontsize=12)
    out = os.path.join(folder, name)
    fig.savefig(out, dpi=100)
    print("saved", os.path.relpath(out))
    open_picture(out)
    return norm


if __name__ == "__main__":
    main()
