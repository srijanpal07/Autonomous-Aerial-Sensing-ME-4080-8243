"""Module 2 – short video of the stitching: photo after photo goes to its place on the ground.

Called by stitch.py (./module2 stitch G2) -> stitching.webm
Left: the photo and what data.csv says about it. Right: the picture as it grows. It ends with the finished,
blended picture. GStreamer writes the video; Ubuntu's own video player opens it.
"""
import os
import shutil
import subprocess

import numpy as np
from PIL import Image, ImageDraw, ImageFont, ImageOps

from stitch import photos_of, pixel_of, sample

HEIGHT, LEFT, GAP = 720, 640, 20          # picture height, width of the left part, space between, pixels
FPS = 10
SECONDS = 18                              # about this long until all photos are in place
YELLOW, DARK, TITLE = (255, 218, 82), (21, 21, 21), (106, 23, 23)


def text_font(size, bold=False):
    try:
        return ImageFont.truetype("DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf", size)
    except OSError:
        return ImageFont.load_default()


def corners(row, w, h):
    """The four corners of a photo on the ground, east and north in m (pixel_of the other way round)."""
    yaw, p, q = (np.radians(row[k]) for k in ("yaw_deg", "pitch_deg", "roll_deg"))
    f = w / 2 / np.tan(np.radians(row["camera_fov_deg"]) / 2)
    out = []
    for u, v in ((0, 0), (w, 0), (w, h), (0, h)):
        side, front = (u - w / 2) / f, (h / 2 - v) / f
        right, below = side * np.cos(q) - np.sin(q), side * np.sin(q) + np.cos(q)
        fwd, down = front * np.cos(p) + below * np.sin(p), below * np.cos(p) - front * np.sin(p)
        far = row["z_up_m"] / max(down, 0.05)
        right, fwd = right * far, fwd * far
        out.append((row["x_east_m"] + right * np.cos(yaw) + fwd * np.sin(yaw),
                    row["y_north_m"] - right * np.sin(yaw) + fwd * np.cos(yaw)))
    return out


def facts(row, i, n):
    """The lines of text below the photo."""
    yaw = row["yaw_deg"] % 360
    straight = abs((yaw + 45) % 90 - 45) < 12
    heading = ("north", "east", "south", "west")[round(yaw / 90) % 4] if straight else f"{yaw:.0f}°, turning"
    pitch = row["pitch_deg"]
    return (("Photo", f"{i + 1} of {n}"),
            ("Position", f"{row['x_east_m']:.0f} m east, {row['y_north_m']:.0f} m north"),
            ("Height", f"{row['z_up_m']:.0f} m"),
            ("Heading", heading),
            ("Tilt", f"nose {abs(pitch):.1f}° {'down' if pitch < 0 else 'up'}"))


def area(photos):
    """Piece of ground with room for the whole of every photo: west, east, south, north, m."""
    w, h = Image.open(photos[0][1]).size
    level = [row for row, _ in photos if max(abs(row["pitch_deg"]), abs(row["roll_deg"])) < 7] or [photos[0][0]]
    points = np.array([c for row in level for c in corners(row, w, h)])
    (x0, y0), (x1, y1) = points.min(axis=0) - 3, points.max(axis=0) + 3
    return x0, x1, y0, y1


def write_facts(page, lines):
    g = ImageDraw.Draw(page)
    for k, (name, value) in enumerate(lines):
        g.text((10, 478 + 46 * k), name, font=text_font(26, True), fill=TITLE)
        g.text((180, 478 + 46 * k), value, font=text_font(26), fill=DARK)


def frames(folder, d, plan, picture):
    """(one picture of the video, how many times it is shown)"""
    photos = photos_of(folder, d, plan)
    x0, x1, y0, y1 = area(photos)
    wide = round(HEIGHT * (x1 - x0) / (y1 - y0) / 4) * 4
    gx, gy = np.meshgrid(x0 + (np.arange(wide) + 0.5) * (x1 - x0) / wide,
                         y1 - (np.arange(HEIGHT) + 0.5) * (y1 - y0) / HEIGHT)
    gx, gy = gx.astype(np.float32), gy.astype(np.float32)
    ground = np.full(gx.shape + (3,), 235, np.uint8)
    nearest = np.full(gx.shape, np.inf, np.float32)
    times = max(1, round(SECONDS * FPS / len(photos)))
    page = None
    for i, (row, path) in enumerate(photos):
        photo = Image.open(path).convert("RGB")
        w, h = photo.size
        u, v = pixel_of(row, gx, gy, 0.0, w, h)
        far2 = (gx - row["x_east_m"]) ** 2 + (gy - row["y_north_m"]) ** 2
        ok = (u > 1) & (u < w - 2) & (v > 1) & (v < h - 2) & (far2 < nearest)      # nearer than every photo before
        nearest[ok] = far2[ok]
        ground[ok] = sample(np.asarray(photo, np.float32), u[ok], v[ok])

        page = Image.new("RGB", (LEFT + GAP + wide, HEIGHT), "white")
        turned = ImageOps.contain(photo.rotate(-90 * round(row["yaw_deg"] / 90), expand=True), (LEFT, 440))   # north up
        x = (LEFT - turned.width) // 2
        page.paste(turned, (x, 0))
        g = ImageDraw.Draw(page)
        g.rectangle([x, 0, x + turned.width - 1, turned.height - 1], outline=YELLOW, width=6)
        write_facts(page, facts(row, i, len(photos)))
        right = Image.fromarray(ground)
        edge = [((x - x0) / (x1 - x0) * wide, (y1 - y) / (y1 - y0) * HEIGHT) for x, y in corners(row, w, h)]
        ImageDraw.Draw(right).line(edge + edge[:1], fill=YELLOW, width=4)
        page.paste(right, (LEFT + GAP, 0))
        yield page, 2 * FPS if i == 0 else times
    page.paste(Image.fromarray(ground), (LEFT + GAP, 0))
    yield page, FPS
    page = Image.new("RGB", page.size, "white")
    done = ImageOps.contain(Image.fromarray(picture), (wide, HEIGHT))
    page.paste(done, (LEFT + GAP + (wide - done.width) // 2, 0))
    write_facts(page, (("Result", "stitched.jpg"), ("Photos", str(len(photos))), ("Joins", "blended")))
    yield page, 3 * FPS


def stitch_video(folder, d, plan, picture, out):
    """Write the video. Returns None, or what went wrong (the stitched picture does not depend on it)."""
    if not shutil.which("gst-launch-1.0"):
        return "GStreamer is not installed"
    writer = None
    try:
        for page, times in frames(folder, d, plan, picture):
            if writer is None:
                writer = subprocess.Popen(
                    ["gst-launch-1.0", "-q", "fdsrc", "fd=0", "!", "rawvideoparse", "format=rgb", f"width={page.width}",
                     f"height={page.height}", f"framerate={FPS}/1", "!", "videoconvert", "!", "vp8enc", "deadline=1",
                     "cpu-used=4", "threads=4", "target-bitrate=4000000", "keyframe-max-dist=20", "!", "webmmux", "!",
                     "filesink", f"location={out}"],
                    stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
            for _ in range(times):
                writer.stdin.write(page.tobytes())
        _, err = writer.communicate(timeout=60)
        problem = None if writer.returncode == 0 else (err.decode(errors="replace").strip().splitlines() or ["GStreamer failed"])[0]
    except (OSError, subprocess.TimeoutExpired) as e:
        writer.kill() if writer else None
        problem = str(e)
    if problem and os.path.exists(out):
        os.remove(out)
    return problem
