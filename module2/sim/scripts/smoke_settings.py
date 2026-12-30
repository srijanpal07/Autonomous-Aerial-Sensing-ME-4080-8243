"""Smoke and PM-sensor settings: names, defaults, the settings file,
and talking to the running simulation.

The smoke plugin in Gazebo (plugins/pm_sensor) owns the settings while the simulation runs.
It publishes them on /module2/smoke/state and takes changes on /module2/smoke/settings; the Gazebo panel
"Smoke and PM sensor" and ./module2 smoke use these two topics.

Settings file (JSON): three groups; any subset; anything left out = its default:

    {"smoke": {"flow_direction_deg": 60, "color": "#d8d8d8"},
     "wind": {"swing_deg": 30},
     "pm_sensor": {"noise": 0.8}}

Inside the plugin and on the topics each setting is one flat name "group.name"
(smoke.flow_direction_deg). DEFAULTS below and the table in plugins/pm_sensor/PmSensor.cc hold the
defaults; tools/make_plume.py checks that they agree and writes config/smoke_defaults.json.
"""
import json
import time

DEFAULTS = {
    "smoke": {
        "on": True,
        "source_east_m": 90.0,          # fire and smoke source (launch pad at 0, 0)
        "source_north_m": 130.0,
        "flow_direction_deg": 90.0,     # compass direction the smoke flows TOWARD (90 = east)
        "rise_angle_deg": 15.0,         # plume above the ground
        "dispersal_time_s": 32.0,       # puff lifetime; trail ~ speed * 8/7 * time
        "speed_mps": 3.5,               # puffs 3.0 .. 4.0 m/s (+-1/7)
        "spreading_mps": 0.9,           # puff growth
        "source_width_m": 8.0,
        "puff_size_m": 9.0,
        "density_per_s": 14.0,          # puffs per second (look only)
        "color": "#66615c",
    },
    "wind": {
        "swing_deg": 0.0,               # 0 = steady
        "swing_period_s": 120.0,
        "wander_deg": 0.0,
        "wander_time_s": 10.0,
        "turn_rate_dps": 3.0,
    },
    "pm_sensor": {
        "noise": 0.4,                   # 0 .. 1
        "rate_hz": 1.0,
        "response_time_s": 1.0,
        "background_count": 150.0,
        "peak_count": 60000.0,
        "saturation_count": 65535.0,
        "seed": 0,
        "publish_truth": False,
    },
}

# Fixed (not settings): world, fire height, emitter above the fire, calibrated puff edge.
FIXED = dict(world="smoke_plume", fire_up_m=-0.02, source_up_m=0.5, visible_edge_frac=0.25)

STATE_TOPIC = "/module2/smoke/state"
SETTINGS_TOPIC = "/module2/smoke/settings"


def flatten(nested):
    """{"smoke": {"on": true}} -> {"smoke.on": true}; keys starting with _ are comments."""
    out = {}
    for g, grp in nested.items():
        if g.startswith("_"):
            continue
        if not isinstance(grp, dict):
            out[g] = grp
            continue
        for k, v in grp.items():
            if not k.startswith("_"):
                out[f"{g}.{k}"] = v
    return out


def nest(flat):
    out = {}
    for key, v in flat.items():
        g, _, k = key.partition(".")
        if g == "now" or not k:
            continue
        out.setdefault(g, {})[k] = v
    return out


DEFAULT_FLAT = flatten(DEFAULTS)


def check(flat):
    """(known settings, unknown names)."""
    known = {k: v for k, v in flat.items() if k in DEFAULT_FLAT}
    return known, sorted(set(flat) - set(known))


def complete(flat):
    """Defaults + the given settings (only known names)."""
    out = dict(DEFAULT_FLAT)
    out.update(check(flat)[0])
    return out


def current(state):
    """The settings in a state message; "smoke.on" is False while no plume is in the world."""
    flat = {k: v for k, v in state.items() if k in DEFAULT_FLAT}
    if not state.get("now.has_smoke", True):
        flat["smoke.on"] = False
    return flat


def read_file(path):
    with open(path) as f:
        return flatten(json.load(f))


def write_file(path, flat):
    data = {"_comment": "Module 2 smoke and PM sensor settings. Load in Gazebo (panel Smoke and "
                        "PM sensor > Load) or with ./module2 smoke load FILE. Settings left out = defaults."}
    data.update(nest({k: v for k, v in flat.items() if k in DEFAULT_FLAT}))
    with open(path, "w") as f:
        json.dump(data, f, indent=2)
        f.write("\n")


def noise_sigma(noise, value):
    """1-sigma sensor noise for the 0..1 knob: sqrt((0.40 n value)^2 + (70 n)^2)."""
    return ((0.40 * noise * value) ** 2 + (70.0 * noise) ** 2) ** 0.5


def model_cfg(flat=None):
    """Plume-model settings (scripts/plume_model.PlumeModel) for these smoke settings."""
    s = complete(flat or {})
    v = s["smoke.speed_mps"]
    return dict(
        world=FIXED["world"],
        fire_east_m=s["smoke.source_east_m"], fire_north_m=s["smoke.source_north_m"],
        fire_up_m=FIXED["fire_up_m"], source_up_m=FIXED["source_up_m"],
        drift_dir_deg=s["smoke.flow_direction_deg"] % 360.0, elevation_deg=s["smoke.rise_angle_deg"],
        speed_mps=[v * 6 / 7, v * 8 / 7], lifetime_s=s["smoke.dispersal_time_s"],
        half_width_m=s["smoke.source_width_m"] / 2, size_m=s["smoke.puff_size_m"],
        growth_mps=s["smoke.spreading_mps"], visible_edge_frac=FIXED["visible_edge_frac"],
        on=bool(s["smoke.on"]),
        sensor=dict(peak_count=s["pm_sensor.peak_count"], background=s["pm_sensor.background_count"],
                    saturation=s["pm_sensor.saturation_count"], rate_hz=s["pm_sensor.rate_hz"],
                    lag_s=s["pm_sensor.response_time_s"], noise=s["pm_sensor.noise"]),
        wind=dict(swing_deg=s["wind.swing_deg"], period_s=s["wind.swing_period_s"],
                  wander_deg=s["wind.wander_deg"], wander_time_s=s["wind.wander_time_s"],
                  turn_rate_dps=s["wind.turn_rate_dps"]),
    )


# ---- the running simulation (gz transport; only imported when used) ----

def _any_value(a):
    from gz.msgs10.any_pb2 import Any
    return {Any.DOUBLE: lambda: a.double_value, Any.INT32: lambda: a.int_value,
            Any.BOOLEAN: lambda: a.bool_value, Any.STRING: lambda: a.string_value
            }.get(a.type, lambda: None)()


def param_to_dict(msg):
    return {k: _any_value(a) for k, a in msg.params.items()}


def read_state(timeout=3.0, node=None):
    """Current settings + now.* values from the running smoke plugin, or None."""
    from gz.msgs10.param_pb2 import Param
    from gz.transport13 import Node
    node = node or Node()
    got = {}
    node.subscribe(Param, STATE_TOPIC, lambda m: got.setdefault("s", param_to_dict(m)))
    t0 = time.time()
    while "s" not in got and time.time() - t0 < timeout:
        time.sleep(0.05)
    node.unsubscribe(STATE_TOPIC)
    return got.get("s")


def send(flat, reset=False, node=None):
    """Send settings to the running smoke plugin. Returns False if nobody is listening."""
    from gz.msgs10.any_pb2 import Any
    from gz.msgs10.param_pb2 import Param
    from gz.transport13 import Node
    node = node or Node()
    msg = Param()
    if reset:
        msg.params["reset"].type = Any.BOOLEAN
        msg.params["reset"].bool_value = True
    for k, v in flat.items():
        a = msg.params[k]
        if isinstance(v, bool):
            a.type, a.bool_value = Any.BOOLEAN, v
        elif isinstance(v, str):
            a.type, a.string_value = Any.STRING, v
        else:
            a.type, a.double_value = Any.DOUBLE, float(v)
    pub = node.advertise(SETTINGS_TOPIC, Param)
    t0 = time.time()
    while not pub.has_connections() and time.time() - t0 < 3.0:
        time.sleep(0.05)
    if not pub.has_connections():
        return False
    # gz-transport can drop the first message of a new publisher; settings are idempotent
    # (reset, then the values), so send twice
    for _ in range(2):
        pub.publish(msg)
        time.sleep(0.3)
    return True


def live_or_default_cfg(timeout=2.0):
    """(model cfg, settings, from_sim): the running simulation's smoke, else the defaults."""
    st = None
    try:
        st = read_state(timeout)
    except Exception:          # no gz python bindings / transport
        st = None
    flat = current(st) if st else {}
    return model_cfg(flat), complete(flat), st is not None
