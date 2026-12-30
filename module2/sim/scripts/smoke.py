"""Module 2 – smoke and PM sensor settings from the terminal (same as the Gazebo panel
"Smoke and PM sensor"). Needs a running world with the smoke plume (module2_plume).

    ./module2 smoke show                 all current settings and what the smoke is doing now
    ./module2 smoke load FILE.json       defaults + the settings in the file
    ./module2 smoke save FILE.json       write all current settings to a file
    ./module2 smoke set NAME=VALUE ...   change single settings, e.g.
                                    ./module2 smoke set smoke.flow_direction_deg=60 wind.swing_deg=30
    ./module2 smoke reset                all settings back to the defaults
    ./module2 smoke defaults FILE.json   write the default settings to a file (no simulation needed)

Settings names and defaults: config/smoke_defaults.json.
"""
import argparse
import json
import os
import sys

import smoke_settings as ss


def show(st):
    for g, grp in ss.DEFAULTS.items():
        print(f"{g}:")
        for k, d in grp.items():
            v = st.get(f"{g}.{k}")
            mark = "" if v == d else f"   (default {d})"
            print(f"  {k:22s} {v}{mark}")
    r = st.get("now.reading", -1)
    if not st.get("now.has_smoke", True):
        print("now: no smoke plume in the world (Model library: module2_plume)")
    if not st.get("now.has_sensor", True):
        print("now: no PM sensor in the world (Model library: module2_pm_sensor)")
    print(f"now: smoke toward {st.get('now.direction_deg', 0):.0f} deg, trail about "
          f"{st.get('now.trail_length_m', 0):.0f} m, PM reading "
          f"{'-' if r is None or r < 0 else f'{r:.0f}'}, sim time {st.get('now.sim_time_s', 0):.0f} s")


def parse_value(text):
    t = text.strip()
    if t.lower() in ("true", "on", "yes"):
        return True
    if t.lower() in ("false", "off", "no"):
        return False
    try:
        return float(t)
    except ValueError:
        return t


def need_state():
    st = ss.read_state()
    if st is None:
        sys.exit("No simulation running (nothing on /module2/smoke/state). "
                 "First: ./module2 start_sim")
    return st


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("action", choices=["show", "load", "save", "set", "reset", "defaults"])
    ap.add_argument("args", nargs="*")
    a = ap.parse_args()

    if a.action == "defaults":
        if len(a.args) != 1:
            sys.exit("Usage: ./module2 smoke defaults FILE.json")
        ss.write_file(a.args[0], ss.DEFAULT_FLAT)
        print(f"Wrote the default settings to {a.args[0]}")
        return
    if a.action == "show":
        show(need_state())
        return
    if a.action == "save":
        if len(a.args) != 1:
            sys.exit("Usage: ./module2 smoke save FILE.json")
        ss.write_file(a.args[0], need_state())
        print(f"Saved the current settings to {a.args[0]}")
        return

    if a.action == "load":
        if len(a.args) != 1:
            sys.exit("Usage: ./module2 smoke load FILE.json")
        try:
            flat = ss.read_file(a.args[0])
        except (OSError, json.JSONDecodeError) as e:
            sys.exit(f"Could not read {a.args[0]}: {e}")
        known, unknown = ss.check(flat)
        if unknown:
            print(f"Not recognised (ignored): {', '.join(unknown)}")
        ok = ss.send(known, reset=True)
        what = f"Loaded {os.path.basename(a.args[0])}: {len(known)} settings, the rest defaults"
    elif a.action == "set":
        if not a.args:
            sys.exit("Usage: ./module2 smoke set NAME=VALUE ...   (names: ./module2 smoke show)")
        flat = {}
        for kv in a.args:
            k, sep, v = kv.partition("=")
            if not sep:
                sys.exit(f"'{kv}': write NAME=VALUE, e.g. smoke.flow_direction_deg=60")
            flat[k.strip()] = parse_value(v)
        known, unknown = ss.check(flat)
        if unknown:
            sys.exit(f"Unknown setting(s): {', '.join(unknown)}  (names: ./module2 smoke show)")
        ok = ss.send(known)
        what = "Changed " + ", ".join(f"{k}={v}" for k, v in known.items())
    else:
        ok = ss.send({}, reset=True)
        what = "All settings back to the defaults"
    if not ok:
        sys.exit("No simulation running (nobody on /module2/smoke/settings). "
                 "First: ./module2 start_sim")
    print(what)


if __name__ == "__main__":
    main()
