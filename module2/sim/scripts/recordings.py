"""Find a group's recordings (recordings/<group>/<date-time>_<name>/, written by record.py)."""
import glob
import os
import shutil
import subprocess

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.environ.get("MODULE2_RECORDINGS") or os.path.join(HERE, "..", "recordings"))


def load(folder):
    """The rows of data.csv, with file names as text."""
    d = np.atleast_1d(np.genfromtxt(os.path.join(folder, "data.csv"), delimiter=",", names=True, skip_header=2,
                                    dtype=None, encoding="utf-8"))
    return d[np.isfinite(d["x_east_m"])]


def recordings_of(group, name=None):
    """Folders of a group's record_all recordings, newest first (or only those called `name`)."""
    folders = sorted((os.path.dirname(p) for p in glob.glob(os.path.join(ROOT, group.upper(), "*", "data.csv"))),
                     reverse=True)
    if name:
        folders = [f for f in folders if os.path.basename(f) == name or f.endswith("_" + name)]
    return folders


def find_recording(group, name=None, read=None, fits=None, which=""):
    """Folder of the newest record_all recording of a group (or the newest one called `name`).

    With `read` and `fits`: the newest recording for which fits(folder, rows) is true -> (folder, rows).
    """
    group = group.upper()
    folders = recordings_of(group, name)
    if fits is None:
        found = folders[0] if folders else None
    else:
        found = next(((f, d) for f in folders for d in [read(f)] if len(d) and fits(f, d)), None)
    if not found:
        what = f" called '{name}'" if name else ""
        raise SystemExit(f"No recording{what}{' ' + which if which else ''} for group {group}. "
                         f"Record first:  ./module2 record_all {group}")
    print("Recording:", os.path.relpath(found if fits is None else found[0], os.path.join(ROOT, "..")))
    return found


def open_picture(path):
    """Show the picture in the desktop's own viewer, if there is one."""
    if os.environ.get("MODULE2_OPEN_LIST") and not os.environ.get("MODULE2_NO_OPEN"):      # in a container: ./module2 opens it
        with open(os.environ["MODULE2_OPEN_LIST"], "a") as f:
            f.write(os.path.abspath(path) + "\n")
        return
    if os.environ.get("DISPLAY") and not os.environ.get("MODULE2_NO_OPEN") and shutil.which("xdg-open"):
        subprocess.Popen(["xdg-open", path], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                         start_new_session=True)
