"""Module 2 – smoke map from a PM-sensor survey, compared with the ground truth.

    ./module2 pm_map G2        newest record_all recording of group G2 -> pm_map.png in its folder

Reads the recording (data.csv) of a survey, flown by ./module2 survey or as a QGroundControl
mission with straight lines, and draws one figure:
  a) flight track with every reading
  b) measured map: readings interpolated onto a 1 m grid (Gaussian-weighted average of
     nearby readings), with the edge of the visible smoke (dashed)
  c) ground truth: the plume model's mean count at the survey altitude, for the smoke settings
     saved with the readings (_settings.json). When the smoke direction
     changed during the survey (smoke_dir_deg column): averaged over the survey, panel a shows
     the ground truth WHEN THE DRONE PASSED each point, and the comparison uses the true value
     at each reading's own time
  d) reading over time (shaded: drone inside the visible smoke)
and prints a few numbers that compare the measured map with the ground truth.

Options:  --recording NAME   another recording of the group (folder name, or its end: steady)
          --csv FILE     a sensor log of ./module2 pm instead (without a group: the newest logs/pm_*.csv)
          --gif          also write a replay of the survey (logs/pm_replay_<log name>.gif)
          --kernel 5     interpolation width, m (default: half the line spacing)
"""
import argparse
import glob
import json
import os

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.colors import Normalize  # noqa: E402

from plume_model import (PlumeModel, WindHistory, gt_when_passed, mean_count_curved,  # noqa: E402
                         visible_curved)
import smoke_settings as ss  # noqa: E402
from recordings import find_recording, open_picture  # noqa: E402
from survey_track import survey_of  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
LOGS = os.path.normpath(os.path.join(HERE, "..", "logs"))
CMAP = "magma_r"


def load(csv):
    d = np.genfromtxt(csv, delimiter=",", names=True, skip_header=2)
    return d


def smoke_for_log(csv, d, t0, t1):
    """(plume model, wind history or None, settings) for a sensor log: the settings saved with
    it at the survey start (defaults for an older log without them), the smoke direction from
    the log's smoke_dir_deg column (older logs: wind_dir_deg from --truth)."""
    settings = dict(ss.DEFAULT_FLAT)
    side = csv[:-4] + "_settings.json"
    if os.path.exists(side):
        with open(side) as f:
            hist = json.load(f)["history"]
        now = [h for h in hist if h["time_s"] <= t0] or hist[:1]
        settings = ss.complete(now[-1]["settings"])
        moved = sorted({k for h in hist if t0 < h["time_s"] <= t1 for k, v in h["settings"].items()
                        if v != settings.get(k) and not k.startswith(("wind.", "pm_sensor."))
                        and k != "smoke.flow_direction_deg"})
        if moved:
            print(f"Note: smoke settings changed during the survey ({', '.join(moved)}); "
                  f"the ground truth uses the settings at the survey start.")
    else:
        print(f"Note: no {os.path.basename(side)}; the ground truth uses the default smoke settings.")
    col = next((c for c in ("smoke_dir_deg", "wind_dir_deg")
                if c in d.dtype.names and np.isfinite(d[c]).any()), None)
    wind = None
    if col:
        ok = np.isfinite(d[col])
        dirs = np.degrees(np.unwrap(np.radians(d[col][ok])))
        if dirs.max() - dirs.min() > 0.5:
            wind = WindHistory(d["time_s"][ok], d[col][ok])
        else:
            settings["smoke.flow_direction_deg"] = float(np.median(d[col][ok]))
    return PlumeModel.load(settings), wind, settings


def survey_rows(d, plan):
    """Readings taken on the survey lines: inside the area and at the survey altitude."""
    x, y, z = d["x_east_m"], d["y_north_m"], d["z_up_m"]
    m = 1.0
    return ((x >= plan["x"][0] - m) & (x <= plan["x"][1] + m) & (y >= plan["y"][0] - m)
            & (y <= plan["y"][1] + m) & (np.abs(z - plan["alt"]) < 2.0))


def interpolate(xs, ys, cs, gx, gy, kernel, reach):
    """Gaussian-weighted average of the readings; NaN farther than `reach` from any reading."""
    out = np.full(gx.shape, np.nan)
    px, py = gx.ravel(), gy.ravel()
    res = np.empty(px.size)
    for k in range(0, px.size, 4000):
        dx = px[k:k + 4000, None] - xs[None, :]
        dy = py[k:k + 4000, None] - ys[None, :]
        d2 = dx * dx + dy * dy
        w = np.exp(-d2 / (2 * kernel * kernel))
        v = (w * cs[None, :]).sum(1) / np.maximum(w.sum(1), 1e-12)
        v[np.sqrt(d2.min(1)) > reach] = np.nan
        res[k:k + 4000] = v
    out.ravel()[:] = res
    return out


def outline(ax, model, gx, gy, z, vis=None, **kw):
    """Dashed edge of the visible smoke; with a changing wind (vis = fraction of the survey time
    each point was inside), the edge of the area the visible smoke swept."""
    level = 0.5
    if vis is None:
        vis = np.vectorize(lambda x, y: model.visible(x, y, z))(gx, gy).astype(float)
    else:
        level = 0.02
    ax.contour(gx, gy, vis, levels=[level], colors="#1f5f8b", linestyles="--", linewidths=1.4, **kw)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("group", nargs="?", default=None)
    ap.add_argument("--recording", default=None)
    ap.add_argument("--csv", default=None)
    ap.add_argument("--gif", action="store_true")
    ap.add_argument("--kernel", type=float, default=None)
    a = ap.parse_args()

    if a.group:
        folder = find_recording(a.group, a.recording)
        csv = os.path.join(folder, "data.csv")
        plan = survey_of(folder, np.atleast_1d(load(csv)))      # ./module2 survey, or a mission with straight lines
        if not plan:
            raise SystemExit(f"No straight survey lines in {os.path.basename(folder)}, so there is no map. "
                             f"The flight path works for every flight:  ./module2 pm_path {a.group}")
    else:
        logs = [a.csv] if a.csv else glob.glob(os.path.join(LOGS, "pm_*.csv"))
        if not logs:
            raise SystemExit("Which group?  For example:  ./module2 pm_map G2")
        csv, plan_file = max(logs, key=os.path.getmtime), os.path.join(LOGS, "survey_plan.json")
        with open(plan_file) as f:
            plan = json.load(f)
    if a.kernel is None:
        a.kernel = max(3.0, plan["spacing"] / 2)
    d = load(csv)
    sv = survey_rows(d, plan)
    s = d[sv]
    if len(s) < 10:
        raise SystemExit(f"Only {len(s)} readings on the survey lines in {csv}")
    model, wind, settings = smoke_for_log(csv, d, s["time_s"][0], s["time_s"][-1])
    xs, ys, cs = s["x_east_m"], s["y_north_m"], s["count_per_0p1L"].astype(float)
    z = plan["alt"]
    (x0, x1), (y0, y1) = plan["x"], plan["y"]
    gx, gy = np.meshgrid(np.arange(x0, x1 + 0.5, 1.0), np.arange(y0, y1 + 0.5, 1.0))
    meas = interpolate(xs, ys, cs, gx, gy, a.kernel, reach=plan["spacing"])
    if wind is not None:
        gz_ = np.full_like(gx, z, dtype=float)
        ts = np.arange(s["time_s"][0], s["time_s"][-1], 2.0)
        true = np.mean([mean_count_curved(model, gx, gy, gz_, t, wind) for t in ts], axis=0)
        vis_grid = np.mean([visible_curved(model, gx, gy, gz_, t, wind) for t in ts], axis=0)
        passed = gt_when_passed(model, gx, gy, z, s["time_s"], s["x_east_m"], s["y_north_m"], wind)
    else:
        true = np.vectorize(lambda x, y: model.mean_count(x, y, z))(gx, gy)
        vis_grid = None
    vmax = max(np.nanmax(meas), true.max(), passed.max() if wind is not None else 0)
    norm = Normalize(0, vmax)

    # ---- comparison numbers ----
    if "mean_count" in d.dtype.names:      # logged with --truth: true position, noise-free
        true_at = s["mean_count"]
    elif wind is not None:                 # true value at the drone at the time of each reading
        true_at = np.array([mean_count_curved(model, np.array([x]), np.array([y]), np.array([zz]), tt, wind)[0]
                            for x, y, zz, tt in zip(xs, ys, s["z_up_m"], s["time_s"])])
    else:
        true_at = np.array([model.mean_count(x, y, z) for x, y in zip(xs, ys)])
    r = np.corrcoef(cs, true_at)[0, 1]
    ip = np.nanargmax(meas)
    it = np.argmax(true)
    pk_err = np.hypot(gx.ravel()[ip] - gx.ravel()[it], gy.ravel()[ip] - gy.ravel()[it])
    thr = model.background + 0.135 * (true.max() - model.background)   # "edge" level
    a_true = (true > thr).sum()
    a_meas = (np.nan_to_num(meas) > thr).sum()
    overlap = ((true > thr) & (np.nan_to_num(meas) > thr)).sum()
    iou = overlap / max(a_true + a_meas - overlap, 1)
    extra = []
    if wind is not None:
        thr_p = model.background + 0.135 * (passed.max() - model.background)
        mp, tp = np.nan_to_num(meas) > thr_p, passed > thr_p
        iou_p = (mp & tp).sum() / max((mp | tp).sum(), 1)
        ipp = np.argmax(passed)
        pk_p = np.hypot(gx.ravel()[ip] - gx.ravel()[ipp], gy.ravel()[ip] - gy.ravel()[ipp])
        extra = [f"vs ground truth WHEN THE DRONE PASSED (fair for a one-pass map): peaks {pk_p:.1f} m apart, "
                 f"IoU {iou_p:.2f} (edge level {thr_p:,.0f})",
                 "vs ground truth AVERAGED over the survey (the smoke moved during the survey):"]
    stats = [
        f"readings on the survey lines: {len(s)}",
        f"correlation, reading vs true mean at the drone{' (at that time)' if wind is not None else ''}: {r:.2f}",
        f"highest reading: {int(cs.max()):,} (true mean max at {z:.0f} m{', averaged' if wind is not None else ''}: {true.max():,.0f})",
    ] + extra + [
        f"peak of measured map vs true peak: {pk_err:.1f} m apart",
        f"area above the edge level ({thr:,.0f}): measured {a_meas} m², true {a_true} m², "
        f"overlap (IoU) {iou:.2f}",
    ]
    print("\n".join(stats))

    # ---- figure ----
    fig = plt.figure(figsize=(15, 9.5), layout="constrained")
    gs = fig.add_gridspec(2, 3, height_ratios=[1, 0.62], width_ratios=[1, 1, 1])
    axs = [fig.add_subplot(gs[0, i]) for i in range(3)]
    tsx = fig.add_subplot(gs[1, :2])
    txt = fig.add_subplot(gs[1, 2])
    fx, fy = model.cfg["fire_east_m"], model.cfg["fire_north_m"]

    ax = axs[0]
    if wind is None:
        ax.plot(d["x_east_m"][sv], d["y_north_m"][sv], color="#bbb", lw=0.7, zorder=1)
        sc = ax.scatter(xs, ys, c=cs, cmap=CMAP, norm=norm, s=14, zorder=2)
        ax.set_title("a) Flight track and readings")
    else:
        sc = ax.pcolormesh(gx, gy, passed, cmap=CMAP, norm=norm, shading="auto")
        ax.plot(d["x_east_m"][sv], d["y_north_m"][sv], color="#0003", lw=0.6)
        ax.set_title("a) Ground truth when the drone passed\n(changing wind; fair reference for b)", fontsize=10.5)
    ax = axs[1]
    ax.pcolormesh(gx, gy, meas, cmap=CMAP, norm=norm, shading="auto")
    outline(ax, model, gx, gy, z, vis_grid)
    ax.set_title(f"b) Measured map (kernel {a.kernel:.0f} m)\n-- " +
                 ("edge of the visible smoke" if wind is None else "area the visible smoke swept"))
    ax = axs[2]
    ax.pcolormesh(gx, gy, true, cmap=CMAP, norm=norm, shading="auto")
    outline(ax, model, gx, gy, z, vis_grid)
    ax.plot(xs, ys, ".", color="#0003", ms=2)
    if wind is None:
        ax.set_title(f"c) Ground truth at {z:.0f} m (plume model)\n-- edge of the visible smoke")
    else:
        ax.set_title(f"c) Ground truth at {z:.0f} m, averaged over the\nsurvey; -- area the visible smoke swept",
                     fontsize=10.5)
    for ax in axs:
        ax.set_xlim(x0, x1); ax.set_ylim(y0, y1); ax.set_aspect("equal")
        ax.set_xlabel("x east (m)")
        if x0 <= fx <= x1 and y0 <= fy <= y1:
            ax.plot(fx, fy, "^", color="#c0392b", ms=9)
        elif y0 <= fy <= y1 and fx < x0:
            ax.annotate(f"◄ fire (x = {fx:.0f} m)", (x0 + 1, fy), color="#c0392b", fontsize=9, va="center")
    axs[0].set_ylabel("y north (m)")
    cax = axs[2].inset_axes([1.04, 0.0, 0.05, 1.0])
    fig.colorbar(sc, cax=cax, label="count per 0.1 L")

    t = d["time_s"]
    if wind is not None:
        px, py, pz = ((d["gt_x_east_m"], d["gt_y_north_m"], d["gt_z_up_m"]) if "gt_x_east_m" in d.dtype.names
                      else (d["x_east_m"], d["y_north_m"], d["z_up_m"]))
        vis = np.array([bool(visible_curved(model, np.array([x]), np.array([y]), np.array([zz]), tt, wind)[0])
                        for x, y, zz, tt in zip(px, py, pz, t)])
    else:
        vis = np.array([model.visible(x, y, zz) for x, y, zz in zip(d["x_east_m"], d["y_north_m"], d["z_up_m"])])
    tsx.fill_between(t, 0, vmax * 1.05, where=vis, color="#e3eef7", step="mid", label="inside the visible smoke")
    if "mean_count" in d.dtype.names:
        tsx.plot(t, d["mean_count"], color="k", lw=0.8, alpha=0.6, label="true mean at the drone (no noise)")
    tsx.plot(t, d["count_per_0p1L"], color="#c2410c", lw=1, label="sensor reading")
    tsx.set_xlim(t[0], t[-1]); tsx.set_ylim(0, vmax * 1.05)
    tsx.set_xlabel("sim time (s)"); tsx.set_ylabel("count per 0.1 L"); tsx.set_title("d) Reading over the whole flight")
    tsx.legend(loc="upper right", fontsize=9); tsx.grid(alpha=0.3)
    txt.axis("off")
    txt.text(0, 1, "Measured vs ground truth\n\n" + "\n".join("• " + x for x in stats) +
             f"\n\nSurvey: {x1 - x0:.0f} x {y1 - y0:.0f} m, lines {plan['spacing']:.0f} m apart,\n"
             f"{z:.0f} m up, {plan['speed']:.0f} m/s; sensor {settings['pm_sensor.rate_hz']:g} Hz, "
             f"{settings['pm_sensor.response_time_s']:g} s lag,\nnoise {settings['pm_sensor.noise']:g} (0..1); "
             f"smoke toward {settings['smoke.flow_direction_deg']:.0f}°"
             + (f", swinging ±{settings['wind.swing_deg']:g}°" if settings['wind.swing_deg'] else "") + ".",
             va="top", fontsize=10, wrap=True)
    name = os.path.splitext(os.path.basename(csv))[0]
    out = os.path.join(folder, "pm_map.png") if a.group else os.path.join(LOGS, f"pm_map_{name}.png")
    fig.savefig(out, dpi=90)
    print("saved", os.path.relpath(out))
    if a.group:
        open_picture(out)

    if a.gif:
        replay(d, sv, model, plan, gx, gy, true, norm, os.path.join(LOGS, f"pm_replay_{name}.gif"))


def replay(d, sv, model, plan, gx, gy, true, norm, out, step=3):
    from matplotlib.animation import FuncAnimation, PillowWriter
    z = plan["alt"]
    idx = np.flatnonzero(sv)
    i0, i1 = idx[0], idx[-1]
    fig, (ax, tx) = plt.subplots(1, 2, figsize=(12, 5), gridspec_kw={"width_ratios": [1, 1.3]})
    ax.pcolormesh(gx, gy, true, cmap="Blues", shading="auto", alpha=0.35)
    outline(ax, model, gx, gy, z)
    ax.set_xlim(*plan["x"]); ax.set_ylim(*plan["y"]); ax.set_aspect("equal")
    ax.set_xlabel("x east (m)"); ax.set_ylabel("y north (m)")
    ax.set_title(f"Readings over the true smoke at {z:.0f} m")
    sc = ax.scatter([], [], c=[], cmap=CMAP, norm=norm, s=16)
    (dr,) = ax.plot([], [], "k+", ms=12, mew=2)
    t, c = d["time_s"], d["count_per_0p1L"]
    (ln,) = tx.plot([], [], color="#c2410c", lw=1.2)
    tx.set_xlim(t[i0], t[i1]); tx.set_ylim(0, norm.vmax * 1.05); tx.grid(alpha=0.3)
    tx.set_xlabel("sim time (s)"); tx.set_ylabel("count per 0.1 L"); tx.set_title("Sensor reading (live)")
    lab = tx.text(0.02, 0.92, "", transform=tx.transAxes, fontsize=12)
    fig.tight_layout()

    def frame(k):
        j = idx[idx <= i0 + k]
        sc.set_offsets(np.c_[d["x_east_m"][j], d["y_north_m"][j]]); sc.set_array(c[j])
        dr.set_data([d["x_east_m"][j[-1]]], [d["y_north_m"][j[-1]]])
        ln.set_data(t[i0:i0 + k + 1], c[i0:i0 + k + 1])
        lab.set_text(f"count = {int(c[i0 + k]):,}")
        return sc, dr, ln, lab

    anim = FuncAnimation(fig, frame, frames=range(0, i1 - i0 + 1, step), blit=False)
    anim.save(out, writer=PillowWriter(fps=12))
    print("saved", out)


if __name__ == "__main__":
    main()
