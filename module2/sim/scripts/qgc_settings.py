"""Module 2 – QGroundControl's settings for the class: flight view, units, camera video and map position.

./module2 start_qgc runs this before every start, so QGroundControl looks the same on every laptop.
Only the settings below are changed. Everything else stays, e.g. the calibration of the transmitter.
"""
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
with open(os.path.join(HERE, "..", "config", "scenario.json")) as _f:
    SCENARIO = json.load(_f)

CONFIG = os.environ.get("XDG_CONFIG_HOME") or os.path.expanduser("~/.config")
SETTINGS = os.path.join(CONFIG, "QGroundControl", "QGroundControl.ini")

# The values at the bottom of the flight view, column by column: (label, group, name in QGroundControl).
# Motors: as on the drone seen from above, left column = left motors. PX4's simulation sends their
# speed in rad/s, although QGroundControl calls it rpm (1 rad/s = 9.55 rpm).
FLIGHT_VIEW = [
    [("Altitude", "Vehicle", "AltitudeRelative"),
     ("To home", "Vehicle", "DistanceToHome"),
     ("Flight time", "Vehicle", "FlightTime")],
    [("Speed", "Vehicle", "GroundSpeed"),
     ("Climb", "Vehicle", "ClimbRate"),
     ("Wind", "Wind", "Speed")],
    [("Roll", "Vehicle", "Roll"),
     ("Pitch", "Vehicle", "Pitch"),
     ("Heading", "Vehicle", "Heading")],
    [("M3 rad/s", "EscStatus", "Rpm3"),
     ("M2 rad/s", "EscStatus", "Rpm2"),
     ("Next point", "Vehicle", "DistanceToNextWP")],
    [("M1 rad/s", "EscStatus", "Rpm1"),
     ("M4 rad/s", "EscStatus", "Rpm4"),
     ("Throttle", "Vehicle", "ThrottlePct")],
]
FONT_SIZE = 2                # 0 default, 1 small, 2 medium, 3 large

CLASS_SETTINGS = {
    "General": {"SettingsVersion": 9,                       # without it QGroundControl deletes all settings
                "firstRunPromptIdsShown": '"1,2"'},         # no questions at the first start
    "Units": {"horizontalDistanceUnits": 1, "verticalDistanceUnits": 1, "areaUnits": 1,   # metres,
              "speedUnits": 1, "temperatureUnits": 0},                                    # m/s, deg C
    "Video": {"videoSource": "UDP h.264 Video Stream", "udpUrl": "0.0.0.0:5600"},   # the drone's camera
    "FlightMapPosition": {"Latitude": SCENARIO["origin_lat"], "Longitude": SCENARIO["origin_lon"],   # the map opens at
                          "FlightMapZoom": 18},                                                       # the launch pad
}


def flight_view():
    out = {"version": 1, "fontSize": FONT_SIZE, "rowCount": len(FLIGHT_VIEW[0]), "columns\\size": len(FLIGHT_VIEW)}
    for c, column in enumerate(FLIGHT_VIEW, 1):
        out[f"columns\\{c}\\rows\\size"] = len(column)
        for r, (label, group, name) in enumerate(column, 1):
            for key, value in dict(text=label, factGroupName=group, factName=name, showUnits="true",
                                   icon="", rangeType=0).items():
                out[f"columns\\{c}\\rows\\{r}\\{key}"] = value
    return out


def read(path):
    """{section: {key: value}}, all as text and in the order of the file."""
    out, section = {}, "General"
    if os.path.exists(path):
        with open(path, encoding="utf-8") as f:
            for line in f.read().splitlines():
                if line.startswith("[") and line.endswith("]"):
                    section = line[1:-1]
                    out.setdefault(section, {})
                elif "=" in line:
                    key, _, value = line.partition("=")
                    out.setdefault(section, {})[key] = value
    return out


def main():
    ini = read(SETTINGS)
    for section, values in CLASS_SETTINGS.items():
        ini.setdefault(section, {}).update(values)
    ini["TelemetryBarUserSettings-2"] = flight_view()       # 2 = multicopters
    os.makedirs(os.path.dirname(SETTINGS), exist_ok=True)
    with open(SETTINGS + ".new", "w", encoding="utf-8") as f:
        for section, values in ini.items():
            f.write(f"[{section}]\n" + "".join(f"{k}={v}\n" for k, v in values.items()) + "\n")
    os.replace(SETTINGS + ".new", SETTINGS)


if __name__ == "__main__":
    main()
