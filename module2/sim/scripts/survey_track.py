"""What was flown in a recording: the survey lines, found from the flight path itself.

A mission flown from QGroundControl leaves no plan file with the recording, so the maps look at the
path: level flight along straight lines that run north-south or east-west.
"""
import json
import os

import numpy as np


def survey_from_track(d, min_line=30.0):
    """The survey as a plan (area, height, spacing, speed, direction of the lines), or None."""
    t, x, y, z = (np.asarray(d[k], float) for k in ("time_s", "x_east_m", "y_north_m", "z_up_m"))
    if len(t) < 10:
        return None
    dt = np.maximum(np.diff(t), 1e-3)
    vx, vy, vz = np.diff(x) / dt, np.diff(y) / dt, np.diff(z) / dt
    v = np.hypot(vx, vy)
    level = (v > 1.0) & (np.abs(vz) < 0.5) & (z[1:] > 5)
    if level.sum() < 10:
        return None
    alt = float(np.median(z[1:][level]))
    level &= np.abs(z[1:] - alt) < 2.0
    best = None
    for name, along, across, pos, side in (("ns", vy, vx, y, x), ("ew", vx, vy, x, y)):
        on = level & (np.abs(across) < 0.15 * np.abs(along))       # within about 9 deg of the axis
        runs, i = [], 0                                            # rows of each straight line
        while i < len(on):
            if not on[i]:
                i += 1
                continue
            j = i
            while j + 1 < len(on) and on[j + 1] and along[j + 1] * along[i] > 0:
                j += 1
            if abs(pos[j + 1] - pos[i]) >= min_line:
                runs.append((i, j + 1))
            i = j + 1
        length = sum(abs(pos[j] - pos[i]) for i, j in runs)
        if len(runs) >= 3 and (best is None or length > best[0]):
            best = (length, name, runs, pos, side, np.median([v[i:j].max() for i, j in runs]))
    if best is None:
        return None
    _, name, runs, pos, side, speed = best
    at = np.array([np.median(side[i:j + 1]) for i, j in runs])
    ends = [round(min(pos[i:j + 1].min() for i, j in runs)), round(max(pos[i:j + 1].max() for i, j in runs))]
    # the drone starts a line at the corner before the first full second: allow the missing metres
    rows = [round(float(at.min())), round(float(at.max()))]
    gaps = np.abs(np.diff(at))
    spacing = float(np.median(gaps[gaps > 1])) if (gaps > 1).any() else 10.0
    ax, ay = (rows, ends) if name == "ns" else (ends, rows)
    return dict(x=ax, y=ay, alt=round(alt, 1), spacing=round(spacing), speed=float(round(speed, 1)), lines=name,
                time_s=[float(t[runs[0][0]]), float(t[runs[-1][1]])])


def saved_plan(folder, d):
    """The plan of ./module2 survey saved with the recording - only if it was flown in it."""
    path = os.path.join(folder, "survey_plan.json")
    if not os.path.exists(path):
        return None
    with open(path) as f:
        plan = json.load(f)
    near = [np.min(np.hypot(d["x_east_m"] - x, d["y_north_m"] - y) + np.abs(d["z_up_m"] - plan["alt"])) < 12
            for x, y in plan.get("waypoints", [])]
    return plan if near and np.mean(near) > 0.6 else None


def survey_of(folder, d):
    return saved_plan(folder, d) or survey_from_track(d)


def part_of(d, camera_down):
    """The rows of a flight with the drone's camera looking straight down, or all the others.
    A flight can have both: low through the smoke first, then high above it."""
    down = np.asarray(d["camera_tilt_deg"], float) < -75
    return d[down if camera_down else ~down]


def smoke_turned(d, limit=5.0):
    """True when the smoke changed its direction (degrees) during the flight."""
    if "smoke_dir_deg" not in d.dtype.names:
        return False
    way = np.asarray(d["smoke_dir_deg"], float)
    way = way[np.isfinite(way) & (np.asarray(d["z_up_m"], float) > 10)]
    return bool(len(way) and np.ptp(np.degrees(np.unwrap(np.radians(way)))) > limit)


def describe(p):
    way = "north-south" if p["lines"] == "ns" else "east-west"
    return f"{way} lines {p['spacing']:.0f} m apart, {p['alt']:.0f} m up"


