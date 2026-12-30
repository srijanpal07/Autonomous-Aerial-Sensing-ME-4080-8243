"""Module 2 prototype – fly one straight pass north across the smoke plume.

It reads where the smoke is from the running simulation (source, flow direction, rise angle;
the defaults if it cannot), flies to a point beside the plume, a set distance downwind of the
fire, at the plume's centreline height there, then flies straight across the plume at a slow
steady speed and returns to the pad. (Default smoke: flows east, so the pass is south -> north.)
Run ./module2 pm in another terminal to record the PM sensor during the pass.

Run it after "./module2 start_sim smoke_plume":   ./module2 plume_pass

Options:  --downwind 60   horizontal distance downwind of the fire where the pass crosses, m
          --alt A         pass altitude above the pad, m (default: plume centreline height)
          --half 70       the pass starts and ends this far south / north of the plume, m
          --speed 3       pass speed, m/s
"""
import argparse
import asyncio
import math

from module2common import connect_drone
from hover_fire import offset, wait_until_near
from plume_model import PlumeModel
from smoke_settings import live_or_default_cfg


async def main(a):
    cfg, _, live = live_or_default_cfg()
    pm = PlumeModel(cfg)
    print(f"Smoke {'from the simulation' if live else '(defaults; simulation settings not found)'}: "
          f"source {cfg['fire_east_m']:.0f} m E {cfg['fire_north_m']:.0f} m N, flowing toward "
          f"{cfg['drift_dir_deg']:.0f} deg, rising {cfg['elevation_deg']:.0f} deg")
    ax, ay, az = pm.point_at_downwind(a.downwind)
    alt = a.alt if a.alt is not None else az
    # the pass runs across the drift direction; for an eastward plume that is south -> north
    drift = math.radians(pm.cfg["drift_dir_deg"])
    cross = (-math.cos(drift), math.sin(drift))          # (east, north), 90 deg left of the drift
    start = (ax - a.half * cross[0], ay - a.half * cross[1])
    end = (ax + a.half * cross[0], ay + a.half * cross[1])
    heading = math.degrees(math.atan2(cross[0], cross[1])) % 360

    drone = await connect_drone()
    print("Waiting for GPS and home position ...")
    async for h in drone.telemetry.health():
        if h.is_global_position_ok and h.is_home_position_ok:
            break
    home = await anext(drone.telemetry.home())
    lat0, lon0, amsl0 = home.latitude_deg, home.longitude_deg, home.absolute_altitude_m

    if not await anext(drone.telemetry.in_air()):
        await drone.action.set_takeoff_altitude(min(alt, 20.0))
        print("Arming and taking off")
        await drone.action.arm()
        await drone.action.takeoff()
        await asyncio.sleep(8)

    # the pad is the world origin, so world east/north = offsets from home
    lat, lon = offset(lat0, lon0, start[1], start[0])
    print(f"To the start: {start[0]:.0f} m E, {start[1]:.0f} m N, {alt:.0f} m up")
    await drone.action.goto_location(lat, lon, amsl0 + alt, heading)
    await wait_until_near(drone, lat, lon, amsl0 + alt)
    await asyncio.sleep(3)

    print(f"Pass across the plume at {a.speed:.1f} m/s, to {end[0]:.0f} m E, {end[1]:.0f} m N")
    await drone.action.set_current_speed(a.speed)
    lat, lon = offset(lat0, lon0, end[1], end[0])
    await drone.action.goto_location(lat, lon, amsl0 + alt, heading)
    await wait_until_near(drone, lat, lon, amsl0 + alt, tol=2.0)

    print("Pass done. Returning to the pad and landing.")
    await drone.action.return_to_launch()


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--downwind", type=float, default=60.0)
    ap.add_argument("--alt", type=float, default=None)
    ap.add_argument("--half", type=float, default=70.0)
    ap.add_argument("--speed", type=float, default=3.0)
    asyncio.run(main(ap.parse_args()))
