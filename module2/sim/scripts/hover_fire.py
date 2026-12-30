"""Module 2, Meeting 2 – fly to the fire and hover.

Takes off, flies to a viewpoint on the upwind side of the fire, turns to face it, tilts the
camera down at the fire, then HOLDS there. The script then exits and the drone keeps
hovering: change the altitude and the camera (gimbal tilt, settings) in QGroundControl.

Run it after "./module2 start_sim forest_fire":   .venv/bin/python scripts/hover_fire.py

Options:  --alt 40     hover altitude above the launch pad, m
          --dist 50    horizontal distance from the fire, m (0 = directly above the fire)
          --bearing B  compass bearing from the fire to the viewpoint, deg
                       (default: upwind, i.e. opposite to where the smoke drifts)
"""
import argparse
import asyncio
import json
import math
import os

from module2common import connect_drone
from mavsdk_grpc.gimbal import ControlMode, GimbalMode, SendMode

EARTH_R = 6378137.0
HERE = os.path.dirname(os.path.abspath(__file__))
SCENARIO = os.path.join(HERE, "..", "config", "scenario.json")


def offset(lat, lon, north_m, east_m):
    dlat = math.degrees(north_m / EARTH_R)
    dlon = math.degrees(east_m / (EARTH_R * math.cos(math.radians(lat))))
    return lat + dlat, lon + dlon


async def wait_until_near(drone, lat, lon, alt_amsl, tol=1.5):
    async for p in drone.telemetry.position():
        dn = math.radians(p.latitude_deg - lat) * EARTH_R
        de = math.radians(p.longitude_deg - lon) * EARTH_R * math.cos(math.radians(lat))
        if math.sqrt(dn * dn + de * de + (p.absolute_altitude_m - alt_amsl) ** 2) < tol:
            return


async def main(alt, dist, bearing=None):
    sc = json.load(open(SCENARIO))
    fire_n, fire_e = sc["fire_north_m"], sc["fire_east_m"]
    if bearing is None:
        bearing = sc["plume_drift_dir_deg"] + 180.0           # upwind side of the fire
    b = math.radians(bearing)
    view_n = fire_n + dist * math.cos(b)
    view_e = fire_e + dist * math.sin(b)
    heading = math.degrees(math.atan2(fire_e - view_e, fire_n - view_n)) % 360 if dist > 0 else 0.0
    tilt = -math.degrees(math.atan2(alt, dist)) if dist > 0 else -90.0

    drone = await connect_drone()
    print("Waiting for GPS and home position ...")
    async for h in drone.telemetry.health():
        if h.is_global_position_ok and h.is_home_position_ok:
            break
    home = await anext(drone.telemetry.home())
    lat0, lon0, amsl0 = home.latitude_deg, home.longitude_deg, home.absolute_altitude_m

    in_air = await anext(drone.telemetry.in_air())
    if not in_air:
        await drone.action.set_takeoff_altitude(min(alt, 20.0))
        print("Arming and taking off")
        await drone.action.arm()
        await drone.action.takeoff()
        await asyncio.sleep(8)

    lat, lon = offset(lat0, lon0, view_n, view_e)
    print(f"Flying to the viewpoint: {view_n:+.0f} m north, {view_e:+.0f} m east of the pad, "
          f"{alt:.0f} m up ({dist:.0f} m from the fire)")
    await drone.action.goto_location(lat, lon, amsl0 + alt, heading)
    await wait_until_near(drone, lat, lon, amsl0 + alt)
    await asyncio.sleep(3)   # let it settle and turn

    print(f"Tilting the camera to {tilt:.0f} deg (looking at the fire)")
    try:
        await drone.gimbal.take_control(0, ControlMode.PRIMARY)
        await drone.gimbal.set_angles(0, 0.0, tilt, 0.0, GimbalMode.YAW_FOLLOW, SendMode.ONCE)
        await asyncio.sleep(2)
        await drone.gimbal.release_control(0)   # hand the gimbal to QGroundControl
    except Exception as e:  # gimbal is optional; the hover still works without it
        print("  (gimbal not available:", e, ")")

    print("Hovering. Change altitude and camera in QGroundControl. Land from QGC when done.")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--alt", type=float, default=40.0)
    ap.add_argument("--dist", type=float, default=50.0)
    ap.add_argument("--bearing", type=float, default=None)
    a = ap.parse_args()
    asyncio.run(main(a.alt, a.dist, a.bearing))
