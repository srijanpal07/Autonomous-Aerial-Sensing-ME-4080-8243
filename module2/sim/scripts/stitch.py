"""Module 2 – one large picture from the photos of a high flight with the camera pointing down.

    ./module2 stitch G2        newest recording of group G2 with the camera down
                               -> stitched.jpg      the large picture
                               -> how_stitched.jpg  single photos, where all photos belong, the result
                               -> stitching.webm    video: photo after photo goes to its place

Every photo is placed by its recorded position, height, heading, pitch and roll; nothing is matched
by looking for the same objects in two photos (moving smoke and similar trees would confuse that).
Where photos overlap, the one taken from straight above counts most.

Options:  --recording NAME   another recording of the group (folder name, or its end)
          --height 0         height that lines up exactly, m: 0 = the ground; 25 = smoke at 25 m
          --resolution 0.2   size of one pixel on the ground, m (larger = faster, less detail)
"""
import argparse
import json
import os
import time

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from recordings import find_recording, load, open_picture
from survey_track import part_of, survey_of

BLEND_M = 7.0                 # a photo's weight falls off over about this distance from the drone


def photo_size(plan, fov, shape):
    """Ground that one photo covers: left-right, front-back, in m."""
    width = 2 * plan["alt"] * np.tan(np.radians(fov) / 2)
    return width, width * shape[0] / shape[1]


def world_grid(plan, margins, res):
    x0, x1 = plan["x"][0] - margins[0], plan["x"][1] + margins[0]
    y0, y1 = plan["y"][0] - margins[1], plan["y"][1] + margins[1]
    gx, gy = np.meshgrid(np.arange(x0, x1, res) + res / 2, np.arange(y1, y0, -res) - res / 2)
    return gx.astype(np.float32), gy.astype(np.float32), (x0, x1, y0, y1)


def pixel_of(row, gx, gy, height, w, h):
    """Where the points (gx, gy, height) appear in the photo of this row: column, line."""
    yaw, p, q = (np.radians(row[k]) for k in ("yaw_deg", "pitch_deg", "roll_deg"))
    dx, dy, down = gx - row["x_east_m"], gy - row["y_north_m"], row["z_up_m"] - height
    fwd, right = dx * np.sin(yaw) + dy * np.cos(yaw), dx * np.cos(yaw) - dy * np.sin(yaw)
    # The camera is fixed to the drone, so it tilts with it: undo pitch, then roll.
    front, below = fwd * np.cos(p) - down * np.sin(p), fwd * np.sin(p) + down * np.cos(p)
    side, depth = right * np.cos(q) + below * np.sin(q), -right * np.sin(q) + below * np.cos(q)
    f = w / 2 / np.tan(np.radians(row["camera_fov_deg"]) / 2)
    return w / 2 + f * side / depth, h / 2 - f * front / depth


def sample(img, u, v):
    """Picture values between the pixels (bilinear)."""
    iu, iv = u.astype(np.int32), v.astype(np.int32)
    a, b = (u - iu)[:, None], (v - iv)[:, None]
    p = img[iv, iu] * (1 - a) + img[iv, iu + 1] * a
    q = img[iv + 1, iu] * (1 - a) + img[iv + 1, iu + 1] * a
    return p * (1 - b) + q * b


def photos_of(folder, d, plan, min_step=4.0):
    """[(row, file)] of the photos taken straight down during the survey."""
    out, last = [], None
    for row in d:
        name = row["image_drone"]
        if (not name or row["z_up_m"] < 0.9 * plan["alt"] or abs(row["camera_tilt_deg"] + 90) > 3
                or max(abs(row["pitch_deg"]), abs(row["roll_deg"])) > 12):       # turning or braking hard
            continue
        here = np.array([row["x_east_m"], row["y_north_m"]])
        if last is not None and np.hypot(*(here - last)) < min_step:             # same place: skip
            continue
        path = os.path.join(folder, name)
        if os.path.exists(path):
            out.append((row, path))
            last = here
    return out


def stitch(folder, d, plan, height=0.0, res=0.2, soft=True):
    """(picture, its edges x0 x1 y0 y1 in m, number of photos used)
    soft: blend the photos. Not soft: every place comes from one photo only, the nearest."""
    photos = photos_of(folder, d, plan)
    if not photos:
        raise SystemExit("No photos taken straight down during the survey.")
    across, along = photo_size(plan, photos[0][0]["camera_fov_deg"], Image.open(photos[0][1]).size[::-1])
    margins = [min(35.0, round(m / 2)) for m in ((across, along) if plan["lines"] == "ns" else (along, across))]
    gx, gy, edges = world_grid(plan, margins, res)
    total = np.zeros(gx.shape + (3,), np.float32)
    weight = np.zeros(gx.shape, np.float32)
    for row, path in photos:
        here = np.array([row["x_east_m"], row["y_north_m"]])
        img = np.asarray(Image.open(path).convert("RGB"), np.float32)
        h, w = img.shape[:2]
        u, v = pixel_of(row, gx, gy, height, w, h)
        ok = (u > 1) & (u < w - 2) & (v > 1) & (v < h - 2)
        far2 = (gx - here[0]) ** 2 + (gy - here[1]) ** 2
        if soft:
            k = np.exp(-far2[ok] / (2 * BLEND_M ** 2)) + 1e-12 / (1 + far2[ok])
            total[ok] += sample(img, u[ok], v[ok]) * k[:, None]
            weight[ok] += k
        else:
            ok &= 1 / (1 + far2) > weight                    # nearer than every photo before
            weight[ok] = 1 / (1 + far2[ok])
            total[ok] = sample(img, u[ok], v[ok]) * weight[ok][:, None]
    out = np.full(total.shape, 255, np.uint8)
    seen = weight > 0
    out[seen] = np.clip(total[seen] / weight[seen][:, None], 0, 255)
    return out, edges, len(photos)


def find_high(group, name=None):
    """(folder, rows) of the newest recording with the camera pointing down; only the rows where it did."""
    return find_recording(group, name, lambda f: part_of(load(f), camera_down=True),
                          lambda f, d: "image_drone" in d.dtype.names and survey_of(f, d) is not None,
                          "of the drone camera pointing down")


def label(picture, edges, res):
    """Scale bar and north arrow."""
    im = Image.fromarray(picture)
    g = ImageDraw.Draw(im)
    try:
        font = ImageFont.truetype("DejaVuSans.ttf", 22)
    except OSError:
        font = ImageFont.load_default()
    x, y, n = 24, im.height - 30, int(20 / res)
    g.rectangle([x - 12, y - 44, x + n + 62, y + 18], fill=(255, 255, 255))
    g.rectangle([x, y, x + n, y + 6], fill=(20, 20, 20))
    g.text((x, y - 32), "20 m", fill=(20, 20, 20), font=font)
    g.polygon([(x + n + 34, y - 34), (x + n + 22, y + 4), (x + n + 46, y + 4)], fill=(20, 20, 20))
    g.text((x + n + 27, y - 22), "N", fill=(255, 255, 255), font=font)
    return im


def how_stitched(folder, d, plan, picture, edges, out):
    """Picture that explains the stitching: three single photos | where all photos belong | the result."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    photos = photos_of(folder, d, plan)
    hard, _, _ = stitch(folder, d, plan, res=0.4, soft=False)
    level = [p for p in photos if max(abs(p[0]["pitch_deg"]), abs(p[0]["roll_deg"])) < 7
             and abs((p[0]["yaw_deg"] + 45) % 90 - 45) < 10            # not while turning
             and plan["y"][0] - 3 < p[0]["y_north_m"] < plan["y"][1] + 3] or photos
    (xa, xb), (ya, yb) = plan["x"], plan["y"]
    three = [min(level, key=lambda p: np.hypot(p[0]["x_east_m"] - xa - fx * (xb - xa), p[0]["y_north_m"] - ya - fy * (yb - ya)))
             for fx, fy in ((0.25, 0.5), (0.5, 0.6), (0.75, 0.4))]

    def outline(row):
        a, b = (v / 2 for v in photo_size(plan, row["camera_fov_deg"], size[::-1]))
        right, front = np.array([-a, a, a, -a, -a]), np.array([-b, -b, b, b, -b])
        yaw = np.radians(row["yaw_deg"])
        return (row["x_east_m"] + right * np.cos(yaw) + front * np.sin(yaw),
                row["y_north_m"] - right * np.sin(yaw) + front * np.cos(yaw))

    size = Image.open(three[0][1]).size
    fig = plt.figure(figsize=(17, 6.3), layout="constrained")
    grid = fig.add_gridspec(3, 3, width_ratios=[0.6, 1, 1])
    placed, result = fig.add_subplot(grid[:, 1]), fig.add_subplot(grid[:, 2])
    placed.imshow(hard, extent=edges)
    result.imshow(picture, extent=edges, interpolation="bilinear")
    for row, _ in level:
        placed.plot(*outline(row), color="white", lw=0.5, alpha=0.5)
    for i, ((row, path), colour) in enumerate(zip(three, ("#ffd400", "#00c8ff", "#ff6ad5"))):
        turn = -90 * round(row["yaw_deg"] / 90)               # north up, like the large picture
        ax = fig.add_subplot(grid[i, 0])
        ax.imshow(Image.open(path).rotate(turn, expand=True))
        for side in ax.spines.values():
            side.set(color=colour, linewidth=4)
        ax.set(xticks=[], yticks=[])
        if i == 0:
            ax.set_title("Three single photos")
        placed.plot(*outline(row), color=colour, lw=2.5)
    for ax, title in ((placed, f"Where the {len(photos)} photos belong, joins visible"), (result, "Stitched: joins blended")):
        ax.set(xlim=edges[:2], ylim=edges[2:], xticks=[], yticks=[], title=title)
    a, b = photo_size(plan, three[0][0]["camera_fov_deg"], size[::-1])
    fig.suptitle(f"Flown at {plan['alt']:.0f} m, field of view {three[0][0]['camera_fov_deg']:.0f}°: "
                 f"one photo covers {a:.0f} m x {b:.0f} m of the ground", fontsize=13)
    fig.savefig(out, dpi=100)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("group", nargs="?", default=None)
    ap.add_argument("--recording", default=None)
    ap.add_argument("--height", type=float, default=0.0)
    ap.add_argument("--resolution", type=float, default=0.2)
    a = ap.parse_args()
    if not a.group:
        raise SystemExit("Which group?  For example:  ./module2 stitch G2")
    t0 = time.time()
    folder, d = find_high(a.group, a.recording)
    plan = survey_of(folder, d)
    picture, edges, used = stitch(folder, d, plan, a.height, a.resolution)
    out = os.path.join(folder, "stitched.jpg")
    label(picture, edges, a.resolution).save(out, quality=92)
    with open(os.path.join(folder, "stitched.json"), "w") as f:
        json.dump(dict(edges_m=dict(zip(("west", "east", "south", "north"), edges)), metres_per_pixel=a.resolution,
                       lined_up_at_height_m=a.height, photos=used), f, indent=1)
    print(f"Stitched {used} photos in {time.time() - t0:.0f} s: {edges[1] - edges[0]:.0f} m x "
          f"{edges[3] - edges[2]:.0f} m, {a.resolution:g} m per pixel")
    how = os.path.join(folder, "how_stitched.jpg")
    how_stitched(folder, d, plan, picture, edges, how)
    from stitch_video import stitch_video                    # here, because it uses the functions above
    video = os.path.join(folder, "stitching.webm")
    problem = stitch_video(folder, d, plan, picture, video)
    for f in (out, how) if problem else (out, how, video):
        print("saved", os.path.relpath(f))
        open_picture(f)
    if problem:
        print("No video of the stitching:", problem)


if __name__ == "__main__":
    main()
