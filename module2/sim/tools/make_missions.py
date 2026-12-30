#!/usr/bin/env python3
"""Write the QGroundControl plans of Module 2 Meetings 3 and 4 (missions/*.plan).

    python3 tools/make_missions.py

The files are already in missions/. Run this only after changing a route below, or after moving
the launch pad or the fire (config/scenario.json). Positions are metres east and north of the pad.
"""
import json
import math
import os

SIM = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
EARTH_R = 6371000.0                                  # the radius PX4 uses
CAMERA_ANGLE, TAKEOFF, SPEED, WAYPOINT, RETURN = 205, 22, 178, 16, 20      # MAVLink command numbers

with open(os.path.join(SIM, "config", "scenario.json")) as f:
    SC = json.load(f)
LAT, LON, ELEV = SC["origin_lat"], SC["origin_lon"], SC["origin_elev_m"]


def latlon(east, north):
    return (LAT + math.degrees(north / EARTH_R),
            LON + math.degrees(east / (EARTH_R * math.cos(math.radians(LAT)))))


def lines(x, y, spacing, along):
    """Back and forth over the area; along = "ns" (north-south lines) or "ew" (east-west lines)."""
    if along == "ew":
        return [(e, n) for n, e in lines(y, x, spacing, "ns")]
    points = []
    for k in range(int(round((x[1] - x[0]) / spacing)) + 1):
        ends = y if k % 2 == 0 else y[::-1]
        points += [(x[0] + k * spacing, ends[0]), (x[0] + k * spacing, ends[1])]
    return points


def plan(name, points, speed, camera, takeoff=20, radius=2.0):
    """points: (east, north, height above the pad); camera: 0 = forward, -90 = straight down.
    A single number between the points turns the camera there."""
    items = []

    def add(command, params, height=None):
        item = {"type": "SimpleItem", "autoContinue": True, "command": command, "doJumpId": len(items) + 1,
                "frame": 2 if height is None else 3, "params": params}
        if height is not None:
            item.update(Altitude=height, AltitudeMode=1, AMSLAltAboveTerrain=None)
        items.append(item)

    add(CAMERA_ANGLE, [camera, 0, 0, 0, 0, 0, 2])
    add(SPEED, [1, speed, -1, 0, 0, 0, 0])
    add(TAKEOFF, [0, 0, 0, None, *latlon(0, 0), takeoff], takeoff)
    for p in points:
        if isinstance(p, (int, float)):
            add(CAMERA_ANGLE, [p, 0, 0, 0, 0, 0, 2])
        else:
            add(WAYPOINT, [0, radius, 0, None, *latlon(p[0], p[1]), p[2]], p[2])
    points = [p for p in points if not isinstance(p, (int, float))]
    add(RETURN, [0] * 7)
    data = {"fileType": "Plan", "version": 1, "groundStation": "QGroundControl",
            "geoFence": {"circles": [], "polygons": [], "version": 2}, "rallyPoints": {"points": [], "version": 2},
            "mission": {"version": 2, "firmwareType": 12, "vehicleType": 2, "globalPlanAltitudeMode": 1,
                        "cruiseSpeed": 15, "hoverSpeed": speed, "plannedHomePosition": [LAT, LON, ELEV],
                        "items": items}}
    out = os.path.join(SIM, "missions", name + ".plan")
    if os.path.exists(out):
        os.remove(out)                 # start_qgc makes the plans read-only
    with open(out, "w") as f:
        json.dump(data, f, indent=2)
    flat = [(0, 0)] + [(p[0], p[1]) for p in points] + [(0, 0)]
    print(f"{name}: {len(points)} waypoints, {sum(map(math.dist, flat, flat[1:])):.0f} m")


def main():
    # the area of the Meeting 2 survey: 100 m x 100 m, centred 70 m east of the fire
    cx, cy = SC["fire_east_m"] + 70, SC["fire_north_m"]
    x, y = (cx - 50, cx + 50), (cy - 50, cy + 50)
    plan("example_waypoints", [(60, 60, 30), (110, 105, 25), (165, 130, 25), (200, 170, 35), (120, 190, 45), (40, 120, 30)],
         speed=6, camera=0)
    plan("low_north_south", [(e, n, 25) for e, n in lines(x, y, 10, "ns")], speed=8, camera=0)
    plan("low_east_west", [(e, n, 25) for e, n in lines(x, y, 10, "ew")], speed=8, camera=0)
    plan("high_camera_down", [(e, n, 80) for e, n in lines(x, y, 25, "ns")], speed=8, camera=-90)
    plan("camera_down_50m", [(e, n, 50) for e, n in lines(x, y, 25, "ns")], speed=8, camera=-90)    # field of view 60 deg
    # Meeting 4: the way out low through the smoke (PM sensor), the way back high above it (camera)
    out = [(e, n, 25) for e, n in lines(x, y, 10, "ns")]
    back = [(e, n, 80) for e, n in lines(x, y, 25, "ns")][::-1]
    plan("low_out_high_back", out + [-90] + back, speed=8, camera=0)


if __name__ == "__main__":
    os.makedirs(os.path.join(SIM, "missions"), exist_ok=True)
    main()
