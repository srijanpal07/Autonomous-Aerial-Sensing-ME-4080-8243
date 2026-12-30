"""Smoke plume concentration model for the simulated PM sensor (Module 2 prototype).

Plain maths, no Gazebo calls; the C++ plugin (plugins/pm_sensor) does the same. The settings
come from scripts/smoke_settings.py: the defaults, a settings file, the running simulation
(smoke_settings.live_or_default_cfg) or the settings saved next to a sensor log.

Geometry (world frame: x east, y north, z up, metres)
  The plume is a straight axis from the source S along unit vector u (drift direction,
  raised `elevation_deg` above the horizontal). For a point p:
      s = (p - S) . u            distance along the axis (downwind)
      r = |(p - S) - s u|        distance from the axis
  The visible smoke at distance s is drawn by particles of age t = s / v (v = mean
  particle speed). The particles start anywhere in a square of half-width b
  and have size d(t) = d0 + g t. The soft puff texture fades out inside each particle, so
  the visible plume edge is at about b + k d(t), k = visible_edge_frac (about 0.25, measured
  in Gazebo).
  The model puts that edge at 2 sigma:
      sigma(s) = (b + k d(t)) / 2
  Mean count (a Gaussian cross-section; the total amount of smoke is conserved, so the
  centreline value falls as the plume widens):
      C = background + peak * (sigma(0) / sigma(s))^2 * taper(s) * exp(-r^2 / (2 sigma^2))
  taper(s) fades the plume to zero over its last part, where the particles fade out.
  Behind the source (s < 0) the distance to the source point is used instead of r.
"""
import math

import smoke_settings


class PlumeModel:
    def __init__(self, cfg):
        self.cfg = cfg
        az = math.radians(cfg["drift_dir_deg"])        # compass: 0 = north, 90 = east
        el = math.radians(cfg["elevation_deg"])
        self.u = (math.cos(el) * math.sin(az), math.cos(el) * math.cos(az), math.sin(el))
        self.src = (cfg["fire_east_m"], cfg["fire_north_m"], cfg["fire_up_m"] + cfg["source_up_m"])
        v0, v1 = cfg["speed_mps"]
        self.v_mean = 0.5 * (v0 + v1)
        self.length = v1 * cfg["lifetime_s"]           # farthest any particle reaches
        self.b = cfg["half_width_m"]
        self.d0 = cfg["size_m"]
        self.g = cfg["growth_mps"]
        self.k = cfg["visible_edge_frac"]
        self.sigma0 = self.sigma(0.0)
        sen = cfg["sensor"]
        self.peak = sen["peak_count"] if cfg.get("on", True) else 0.0
        self.background = sen["background"]

    @classmethod
    def load(cls, settings=None):
        """Plume for these settings (flat names, see smoke_settings); None = the defaults."""
        return cls(smoke_settings.model_cfg(settings))

    def sigma(self, s):
        t = max(s, 0.0) / self.v_mean
        return 0.5 * (self.b + self.k * (self.d0 + self.g * t))

    def taper(self, s):
        """1 up to 40% of the plume length, then a cosine fade to 0 at its end."""
        f = (s - 0.4 * self.length) / (0.6 * self.length)
        f = min(max(f, 0.0), 1.0)
        return 0.5 * (1.0 + math.cos(math.pi * f))

    def axis_coords(self, x, y, z):
        """(s, r): distance along the axis and distance from it."""
        dx, dy, dz = x - self.src[0], y - self.src[1], z - self.src[2]
        s = dx * self.u[0] + dy * self.u[1] + dz * self.u[2]
        d2 = dx * dx + dy * dy + dz * dz
        if s <= 0.0:
            return s, math.sqrt(d2)
        return s, math.sqrt(max(d2 - s * s, 0.0))

    def plume_count(self, x, y, z):
        """Mean count from the plume only (no background), per 0.1 L."""
        s, r = self.axis_coords(x, y, z)
        if s >= self.length:
            return 0.0
        sig = self.sigma(s)
        return (self.peak * (self.sigma0 / sig) ** 2 * self.taper(s)
                * math.exp(-r * r / (2.0 * sig * sig)))

    def mean_count(self, x, y, z):
        return self.background + self.plume_count(x, y, z)

    def visible(self, x, y, z):
        """True inside the smoke students can see. The visible edge is at 2 sigma from the axis
        (calibrated in screenshots); near the far end, where the particles fade out, it closes
        in with the same fade as the concentration: inside when
            exp(-r^2 / (2 sigma^2)) * taper(s) >= exp(-2),
        i.e. r^2 <= 2 sigma^2 (2 + ln taper). The plume end is then at taper = e^-2
        (about 86% of the plume length), matching the faint tail seen from above."""
        s, r = self.axis_coords(x, y, z)
        if s < 0.0:
            return False
        tp = self.taper(s)
        if tp <= math.exp(-2.0):
            return False
        sig = self.sigma(s)
        return r * r <= 2.0 * sig * sig * (2.0 + math.log(tp))

    def axis_point(self, s):
        return tuple(self.src[i] + s * self.u[i] for i in range(3))

    def point_at_downwind(self, horiz):
        """Axis point a horizontal distance `horiz` downwind of the source."""
        return self.axis_point(horiz / math.hypot(self.u[0], self.u[1]))


class WindHistory:
    """Smoke direction over time (compass deg, 0 = north, 90 = east), e.g. from a sensor log's
    wind_dir_deg column (./module2 pm --truth). Linear in time; before the first sample the first
    value is used."""

    def __init__(self, times, compass_deg):
        import numpy as np
        self.t = np.asarray(times, float)
        # unwrap so that 359 -> 1 interpolates through 0
        self.d = np.degrees(np.unwrap(np.radians(np.asarray(compass_deg, float))))

    def at(self, t):
        import numpy as np
        return np.interp(t, self.t, self.d)


def _curve_coords(model, px, py, pz, t, wind, age_step=0.5):
    """(s, r) of points against the curved plume at time t: the axis is the curve through the
    puff centres, a puff released at time tau = t - age being v*age along the direction the
    emitter had at tau (Gazebo particles keep their direction). Same maths as the C++ plugin."""
    import numpy as np
    el = math.radians(model.cfg["elevation_deg"])
    max_age = model.length / model.v_mean
    ages = np.append(np.arange(0.0, max_age, age_step), max_age)
    az = np.radians(wind.at(t - ages))
    u = np.stack([np.cos(el) * np.sin(az), np.cos(el) * np.cos(az), np.full_like(az, np.sin(el))], 1)
    c = np.asarray(model.src)[None, :] + u * (model.v_mean * ages)[:, None]        # (K, 3)
    p = np.stack([np.ravel(px), np.ravel(py), np.ravel(pz)], 1)                     # (N, 3)
    a, seg = c[:-1], c[1:] - c[:-1]                                                  # (K-1, 3)
    l2 = np.maximum((seg * seg).sum(1), 1e-12)
    rel = p[:, None, :] - a[None, :, :]                                              # (N, K-1, 3)
    f = np.clip((rel * seg[None]).sum(2) / l2[None], 0.0, 1.0)
    d = rel - f[..., None] * seg[None]
    d2 = (d * d).sum(2)
    k = d2.argmin(1)
    n = np.arange(len(p))
    age = ages[k] + f[n, k] * (ages[k + 1] - ages[k])
    shape = np.shape(px)
    return (model.v_mean * age).reshape(shape), np.sqrt(d2[n, k]).reshape(shape)


def mean_count_curved(model, px, py, pz, t, wind):
    """Noise-free mean count (numpy arrays) at time t with a changing smoke direction."""
    import numpy as np
    s, r = _curve_coords(model, px, py, pz, t, wind)
    b, k, d0, g, v = model.b, model.k, model.d0, model.g, model.v_mean
    sig = 0.5 * (b + k * (d0 + g * s / v))
    f = np.clip((s - 0.4 * model.length) / (0.6 * model.length), 0.0, 1.0)
    taper = 0.5 * (1.0 + np.cos(np.pi * f))
    c = model.peak * (model.sigma0 / sig) ** 2 * taper * np.exp(-r * r / (2 * sig * sig))
    return model.background + np.where(s < model.length, c, 0.0)


def visible_curved(model, px, py, pz, t, wind):
    """Inside the visible smoke at time t (same rule as PlumeModel.visible, curved axis)."""
    import numpy as np
    s, r = _curve_coords(model, px, py, pz, t, wind)
    b, k, d0, g, v = model.b, model.k, model.d0, model.g, model.v_mean
    sig = 0.5 * (b + k * (d0 + g * s / v))
    f = np.clip((s - 0.4 * model.length) / (0.6 * model.length), 0.0, 1.0)
    taper = 0.5 * (1.0 + np.cos(np.pi * f))
    with np.errstate(divide="ignore"):
        lim = 2 * sig * sig * (2 + np.log(np.maximum(taper, 1e-12)))
    return (taper > math.exp(-2.0)) & (r * r <= lim)


def gt_when_passed(model, gx, gy, z, rt, rx, ry, wind):
    """Ground truth 'as the drone saw it': at each grid point, the mean count at the time the
    drone was nearest (rt, rx, ry: time and position of the survey readings). This is the fair
    reference for a map made from one pass under a changing wind."""
    import numpy as np
    px, py = np.ravel(gx), np.ravel(gy)
    near = np.empty(px.size, int)
    for k in range(0, px.size, 4000):
        d2 = (px[k:k + 4000, None] - rx[None]) ** 2 + (py[k:k + 4000, None] - ry[None]) ** 2
        near[k:k + 4000] = d2.argmin(1)
    out = np.empty(px.size)
    for j in np.unique(near):
        m = near == j
        out[m] = mean_count_curved(model, px[m], py[m], np.full(m.sum(), z), rt[j], wind)
    return out.reshape(np.shape(gx))
