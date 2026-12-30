"""Module 2 – fly a survey across the smoke (straight lines, one after the other).

    ./module2 survey

Set the smoke before the flight, in the Smoke and PM sensor panel. The script changes only one thing:
a fire that was moved goes back to its place (90 m east, 130 m north). It prints the smoke settings.
The area is a 100 m x 100 m square centred 70 m downwind of the fire, and the lines run across the
flow. With smoke flowing east: x 110-210, y 80-180, north-south lines.
Record it: ./module2 record_all GROUP in another terminal, before the survey.

Options:  --speed 8        speed along the lines, m/s (1 ... 12)
          --spacing 10     distance between lines, m
          --alt 25         height above the pad, m (trees are up to about 17.5 m)
          --x X0 X1        east edges of the area, m (launch pad at 0 0)
          --y Y0 Y1        north edges of the area, m   (give both --x and --y to set the area)
          --lines ns|ew    line direction (default: across the smoke flow)

While it flies the lines the script lets PX4 accelerate and brake harder than normal (AGILE), so
the short corners cost less time; the normal values are put back before the return.

Writes logs/survey_plan.json (area, height, lines) for the map and the live view.
"""
import argparse
import asyncio
import json
import math
import os
import time

from hover_fire import offset, wait_until_near
from module2common import connect_drone
import smoke_settings as ss

HERE = os.path.dirname(os.path.abspath(__file__))
LOGS = os.path.normpath(os.path.join(HERE, "..", "logs"))


# PX4 limits during the survey (PX4's normal values: 3, 4, 0.5)
AGILE = {"MPC_ACC_HOR": 6.0, "MPC_JERK_AUTO": 20.0, "MPC_XY_TRAJ_P": 1.0}


async def swap_params(drone, values):
    """Set these PX4 parameters and return the values they had before."""
    before = {}
    for name, value in values.items():
        before[name] = await drone.param.get_param_float(name)
        await drone.param.set_param_float(name, value)
    return before


def check_smoke():
    """(smoke settings, True if the fire had to be moved back). Prints the settings."""
    st = ss.read_state(5.0)
    if st is None:
        raise SystemExit("No simulation running (or it is paused). Start the world first.")
    if not st.get("now.has_smoke"):
        raise SystemExit("No smoke plume in the world. Add module2_plume from the Model library first.")
    if not st["smoke.on"]:
        raise SystemExit("The smoke is off. Switch it on in the Smoke and PM sensor panel first.")
    if not st.get("now.has_sensor"):
        print("Note: no PM sensor on the drone (Model library: module2_pm_sensor).")
    place = {k: ss.DEFAULT_FLAT[k] for k in ("smoke.source_east_m", "smoke.source_north_m")}
    moved = any(abs(st[k] - v) > 0.1 for k, v in place.items())
    if moved:
        ss.send(place)
        st.update(place)
        print("The fire was moved. It is back at 90 m east, 130 m north.")
    print(f"Your smoke settings:\n"
          f"  Flow direction  {st['smoke.flow_direction_deg']:g} deg\n"
          f"  Rise angle      {st['smoke.rise_angle_deg']:g} deg\n"
          f"  Smoke speed     {st['smoke.speed_mps']:g} m/s\n"
          f"  Dispersal time  {st['smoke.dispersal_time_s']:g} s\n"
          f"  Swing           {st['wind.swing_deg']:g} deg"
          + (f", period {st['wind.swing_period_s']:g} s" if st["wind.swing_deg"] else " (steady)")
          + (f"\n  Wander          {st['wind.wander_deg']:g} deg" if st["wind.wander_deg"] else ""))
    return st, moved


def lawnmower(x0, x1, y0, y1, spacing, lines="ns"):
    """Waypoints: N-S lines stepping east ("ns") or E-W lines stepping north ("ew")."""
    if lines == "ew":
        pts, n = lawnmower(y0, y1, x0, x1, spacing)
        return [(x, y) for y, x in pts], n
    n = int(round((x1 - x0) / spacing)) + 1
    pts = []
    for i in range(n):
        x = min(x0 + i * spacing, x1)
        ys = (y0, y1) if i % 2 == 0 else (y1, y0)
        pts += [(x, ys[0]), (x, ys[1])]
    return pts, n


def default_area(smoke):
    """100 m square 70 m downwind of the fire; lines across the flow."""
    az = math.radians(smoke["smoke.flow_direction_deg"])
    cx = smoke["smoke.source_east_m"] + 70 * math.sin(az)
    cy = smoke["smoke.source_north_m"] + 70 * math.cos(az)
    lines = "ns" if abs(math.sin(az)) >= abs(math.cos(az)) else "ew"
    return [round(cx - 50), round(cx + 50)], [round(cy - 50), round(cy + 50)], lines


async def main(a):
    smoke, moved = check_smoke()
    smoke_since = time.time()
    if a.x and a.y:
        lines = a.lines or "ns"
    else:
        a.x, a.y, lines = default_area(smoke)
        lines = a.lines or lines
    (x0, x1), (y0, y1) = sorted(a.x), sorted(a.y)
    pts, n = lawnmower(x0, x1, y0, y1, a.spacing, lines)
    length = n * ((y1 - y0) if lines == "ns" else (x1 - x0)) + ((x1 - x0) if lines == "ns" else (y1 - y0))
    print(f"Survey: x {x0:.0f}..{x1:.0f} m, y {y0:.0f}..{y1:.0f} m, {n} "
          f"{'north-south' if lines == 'ns' else 'east-west'} lines {a.spacing:.0f} m apart, "
          f"{a.alt:.0f} m up, {a.speed:.1f} m/s -> about {(length / a.speed + 2.5 * n) / 60:.1f} min on the lines")
    os.makedirs(LOGS, exist_ok=True)
    with open(os.path.join(LOGS, "survey_plan.json"), "w") as f:
        json.dump(dict(x=[x0, x1], y=[y0, y1], alt=a.alt, spacing=a.spacing, speed=a.speed,
                       lines=lines, waypoints=pts), f, indent=1)

    drone = await connect_drone()
    print("Waiting for GPS and home position ...")
    async for h in drone.telemetry.health():
        if h.is_global_position_ok and h.is_home_position_ok:
            break
    home = await anext(drone.telemetry.home())
    lat0, lon0, amsl0 = home.latitude_deg, home.longitude_deg, home.absolute_altitude_m

    if not await anext(drone.telemetry.in_air()):
        print("Take-off in 10 s. Is a smoke setting wrong? Press Ctrl+C now.")
        await asyncio.sleep(10)
        await drone.action.set_takeoff_altitude(min(a.alt, 20.0))
        print("Arming and taking off")
        await drone.action.arm()
        await drone.action.takeoff()
        await asyncio.sleep(8)

    normal = None
    try:
        for k, (x, y) in enumerate(pts):
            lat, lon = offset(lat0, lon0, y, x)           # world east/north = offsets from home
            if k == 0:
                print(f"To the start corner: {x:.0f} m E, {y:.0f} m N, {a.alt:.0f} m up")
            elif k % 2 == 1 and lines == "ns":
                print(f"Line {k // 2 + 1}/{n} at {x:.0f} m E, flying {'north' if y > pts[k - 1][1] else 'south'}")
            elif k % 2 == 1:
                print(f"Line {k // 2 + 1}/{n} at {y:.0f} m N, flying {'east' if x > pts[k - 1][0] else 'west'}")
            await drone.action.set_current_speed(a.speed if k > 0 else 12.0)
            await drone.action.goto_location(lat, lon, amsl0 + a.alt, 0.0)   # keep facing north
            # turn just before the corner, without stopping there
            await wait_until_near(drone, lat, lon, amsl0 + a.alt, tol=1.5 if k == 0 else max(1.5, 0.5 * a.speed))
            if k == 0:
                wait = 36 - (time.time() - smoke_since) if moved else 0    # the plume needs 32 s to form
                if wait > 3:
                    print(f"Waiting {wait:.0f} s for the smoke to spread out")
                await asyncio.sleep(max(3, wait))
                t0 = time.time()
                normal = await swap_params(drone, AGILE)
    finally:
        if normal:
            await swap_params(drone, normal)

    print(f"Survey done in {(time.time() - t0) / 60:.1f} min. Returning to the pad and landing.")
    await drone.action.set_current_speed(12.0)
    for up, near in ((a.alt, 8.0), (min(a.alt, 6.0), 1.5)):     # above the pad, then down (no trees near it)
        await drone.action.goto_location(lat0, lon0, amsl0 + up, 0.0)
        await wait_until_near(drone, lat0, lon0, amsl0 + up, tol=near)
    await drone.action.land()
    async for armed in drone.telemetry.armed():
        if not armed:
            break
    print("Landed.  Stop the recording: ./module2 stop_record")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--x", type=float, nargs=2, default=None)
    ap.add_argument("--y", type=float, nargs=2, default=None)
    ap.add_argument("--lines", choices=["ns", "ew"], default=None)
    ap.add_argument("--alt", type=float, default=25.0)
    ap.add_argument("--spacing", type=float, default=10.0)
    ap.add_argument("--speed", type=float, default=8.0)
    args = ap.parse_args()
    if not 1 <= args.speed <= 12:
        ap.error("--speed must be between 1 and 12 m/s")
    if args.spacing <= 0 or not 5 <= args.alt <= 100:
        ap.error("--spacing must be more than 0 m and --alt between 5 and 100 m")
    try:
        asyncio.run(main(args))
    except KeyboardInterrupt:
        print("\nStopped. A drone in the air stays there: bring it back in QGroundControl (Return).")
