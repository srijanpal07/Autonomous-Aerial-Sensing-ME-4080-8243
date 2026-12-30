"""Module 2, Meeting 1 – demo flight.

Takes off, flies a square around the launch pad, returns and lands.
Run it after "./module2 start_sim":   ./module2 fly_square
Watch the drone in Gazebo and in QGroundControl while it flies.

Options:  --alt 15   (flight altitude above the pad, m)
          --side 40  (side length of the square, m)
"""
import argparse
import asyncio
import math
import os

from module2common import connect_drone

EARTH_R = 6378137.0  # m


def offset(lat, lon, north_m, east_m):
    """Latitude/longitude of a point north_m / east_m from (lat, lon)."""
    dlat = math.degrees(north_m / EARTH_R)
    dlon = math.degrees(east_m / (EARTH_R * math.cos(math.radians(lat))))
    return lat + dlat, lon + dlon


async def wait_until_near(drone, lat, lon, alt_amsl, tol=1.5):
    async for p in drone.telemetry.position():
        dn = math.radians(p.latitude_deg - lat) * EARTH_R
        de = math.radians(p.longitude_deg - lon) * EARTH_R * math.cos(math.radians(lat))
        dz = p.absolute_altitude_m - alt_amsl
        if math.sqrt(dn * dn + de * de + dz * dz) < tol:
            return


async def main(alt, side):
    drone = await connect_drone()

    print("Waiting for GPS and home position ...")
    async for h in drone.telemetry.health():
        if h.is_global_position_ok and h.is_home_position_ok:
            break
    home = await anext(drone.telemetry.home())
    lat0, lon0, amsl0 = home.latitude_deg, home.longitude_deg, home.absolute_altitude_m

    await drone.action.set_takeoff_altitude(alt)
    print(f"Arming and taking off to {alt:.0f} m")
    await drone.action.arm()
    await drone.action.takeoff()
    await asyncio.sleep(8)

    half = side / 2
    corners = [(half, half), (half, -half), (-half, -half), (-half, half), (0, 0)]
    for i, (n, e) in enumerate(corners, 1):
        lat, lon = offset(lat0, lon0, n, e)
        label = "back over the pad" if (n, e) == (0, 0) else f"corner {i}: {n:+.0f} m north, {e:+.0f} m east"
        print(f"Flying to {label}")
        await drone.action.goto_location(lat, lon, amsl0 + alt, 0)
        await wait_until_near(drone, lat, lon, amsl0 + alt)

    print("Landing")
    await drone.action.land()
    async for in_air in drone.telemetry.in_air():
        if not in_air:
            break
    print("Landed. Done.")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--alt", type=float, default=15.0)
    ap.add_argument("--side", type=float, default=40.0)
    a = ap.parse_args()
    asyncio.run(main(a.alt, a.side))
