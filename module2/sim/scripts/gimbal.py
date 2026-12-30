"""Point the drone's camera gimbal.

Examples (run while "./module2 start_sim ..." is running and the drone is up):
    .venv/bin/python scripts/gimbal.py --pitch -45          tilt the camera 45 deg down
    .venv/bin/python scripts/gimbal.py --pitch -90          look straight down
    .venv/bin/python scripts/gimbal.py --pitch 0            look at the horizon
    .venv/bin/python scripts/gimbal.py --pitch -30 --yaw 40 tilt down 30 deg and pan 40 deg to the right
    .venv/bin/python scripts/gimbal.py --fire               point the camera at the fire once (Module 2 Meeting 2 world)
    .venv/bin/python scripts/gimbal.py --track              keep the camera on the fire while flying (Ctrl+C to stop)

Angles in degrees. Pitch: negative = down (range -90..+45 here).
Yaw: relative to the drone's nose, positive = right.
"""
import argparse
import asyncio
import json
import math
import os

from module2common import connect_drone
from mavsdk_grpc.gimbal import ControlMode, GimbalMode, SendMode

HERE = os.path.dirname(os.path.abspath(__file__))
SCENARIO = os.path.join(HERE, "..", "config", "scenario.json")
EARTH_R = 6378137.0


async def main(a):
    drone = await connect_drone()

    await drone.gimbal.take_control(0, ControlMode.PRIMARY)
    try:
        if a.fire or a.track:
            sc = json.load(open(SCENARIO))
            home = await anext(drone.telemetry.home())
            while True:
                try:
                    pitch, yaw, dist = await asyncio.wait_for(angles_to_fire(drone, home, sc), 5)
                except asyncio.TimeoutError:
                    raise SystemExit("\nLost the drone (simulation stopped?). Exiting.")
                await drone.gimbal.set_angles(0, 0.0, pitch, yaw, GimbalMode.YAW_FOLLOW, SendMode.ONCE)
                if not a.track:
                    print(f"Camera pointed at the fire: pitch {pitch:.0f} deg, yaw {yaw:+.0f} deg "
                          f"from the nose, {dist:.0f} m away (horizontal).")
                    print("Keep it on the fire while flying:  .venv/bin/python scripts/gimbal.py --track   (Ctrl+C to stop)")
                    break
                print(f"\rTracking the fire: pitch {pitch:5.0f} deg, yaw {yaw:+5.0f} deg, {dist:5.0f} m   ",
                      end="", flush=True)
                await asyncio.sleep(0.5)
        else:
            pitch = max(-90.0, min(45.0, a.pitch))
            await drone.gimbal.set_angles(0, 0.0, pitch, a.yaw, GimbalMode.YAW_FOLLOW, SendMode.ONCE)
            print(f"Gimbal set: pitch {pitch:.0f} deg, yaw {a.yaw:+.0f} deg (relative to the nose).")
        await asyncio.sleep(1.5)
    finally:
        await drone.gimbal.release_control(0)   # let QGroundControl take over again


async def angles_to_fire(drone, home, sc):
    """Gimbal pitch/yaw (deg, yaw relative to the nose) that point the camera at the fire."""
    p = await anext(drone.telemetry.position())
    heading = (await anext(drone.telemetry.heading())).heading_deg
    n = math.radians(p.latitude_deg - home.latitude_deg) * EARTH_R
    e = math.radians(p.longitude_deg - home.longitude_deg) * EARTH_R * math.cos(math.radians(home.latitude_deg))
    dn, de = sc["fire_north_m"] - n, sc["fire_east_m"] - e
    dist = math.hypot(dn, de)
    dz = p.relative_altitude_m - sc.get("fire_up_m", 0.0)
    pitch = max(-90.0, -math.degrees(math.atan2(dz, max(dist, 0.1))))
    bearing = math.degrees(math.atan2(de, dn))
    yaw = (bearing - heading + 180.0) % 360.0 - 180.0
    return pitch, yaw, dist


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--pitch", type=float, default=-45.0, help="tilt, deg (negative = down)")
    ap.add_argument("--yaw", type=float, default=0.0, help="pan relative to the nose, deg (positive = right)")
    ap.add_argument("--fire", action="store_true", help="point at the fire once")
    ap.add_argument("--track", action="store_true", help="keep pointing at the fire until Ctrl+C")
    try:
        asyncio.run(main(ap.parse_args()))
    except KeyboardInterrupt:
        print("\nStopped tracking.")
