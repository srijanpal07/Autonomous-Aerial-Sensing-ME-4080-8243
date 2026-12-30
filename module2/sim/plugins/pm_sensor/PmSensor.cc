/*
 * Module 2 – smoke plume settings and simulated onboard PM (smoke particle) sensor,
 * as one Gazebo Harmonic system.
 *
 * Loaded for every world by config/server.config. It does nothing until one of these is in the
 * world; both can be added (Model library) and deleted while the simulation runs:
 *   models/module2_plume      fire and smoke plume (written by tools/make_plume.py)
 *   models/module2_pm_sensor  the sensor; plugins/cameras/Attach.cc fixes it to the drone
 *
 * 1. SMOKE. The plugin owns every smoke setting (source location, flow direction, rise
 *    angle, dispersal time, speed, spreading, source width, puff size, density, colour,
 *    on/off) and the changing wind (swing, random wander). It moves/turns the plume model
 *    (so a new plume jumps to the source location, the same for every group)
 *    and sends the particle emitter its new values, while the simulation runs.
 * 2. PM SENSOR. Every reading it takes the sensor's TRUE position (a real sensor samples the
 *    air where it is), works out the mean smoke concentration there (the same maths
 *    as scripts/plume_model.py), adds the sensor's response lag and noise, and publishes the
 *    count. scripts/pm_logger.py tags each reading with PX4's ESTIMATED position.
 *
 * Settings: one flat name per setting, "group.name", the same names as the settings file
 * (JSON, groups smoke / wind / pm_sensor; see config/smoke_defaults.json):
 *   in   /module2/smoke/settings  gz.msgs.Param: any subset of the settings; "reset": true goes
 *                            back to the defaults first. Sent by the Gazebo panel
 *                            "Smoke and PM sensor" and by ./module2 smoke load|set|reset.
 *   out  /module2/smoke/state     gz.msgs.Param, twice a second and after every change: all
 *                            settings plus now.direction_deg (smoke direction at this
 *                            moment, compass), now.reading, now.trail_length_m,
 *                            now.sim_time_s, now.has_smoke, now.has_sensor
 * Defaults: the table kSpecs below (tools/make_plume.py checks it against smoke_settings.py).
 *
 * Sensor output
 *   <topic>          gz.msgs.Double: count per 0.1 L; header stamp = sim time; header data
 *                    smoke_dir_deg = smoke direction at that moment (compass deg; nan: no smoke)
 *   <topic>/truth    gz.msgs.Float_V [x, y, z, mean count, smoke direction]: true position
 *                    and noise-free mean (only while pm_sensor.publish_truth is on)
 *
 * Topics: /module2/pm_sensor/count (<topic>), /module2/plume/smoke (the emitter's own topic).
 *
 * Changing wind: smoke direction(t) = flow direction - swing sin(2 pi t / period) - wander(t),
 * t counted from the last reset or start of the swing, so every group gets the same wind
 * (compass deg; the swing and wander are counter-clockwise positive seen from above, so an
 * eastward plume first turns north). Wander = smooth random (Ornstein-Uhlenbeck). A new flow
 * direction is reached at turn_rate_dps. Gazebo particles keep the direction they were
 * released with, so a turning emitter bends the plume; the sensor follows this: it keeps
 * the last ~40 s of source positions and directions and takes each puff where it is now.
 *
 * Noise model (kept simple on purpose), one knob n = pm_sensor.noise in 0 .. 1
 *   reading = lagged mean + Gaussian noise,  sigma = sqrt((0.40 n value)^2 + (70 n)^2)
 *   (n = 0.4: 16 % of the reading + 28 counts), rounded, clipped to 0 .. saturation.
 */
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <deque>
#include <filesystem>
#include <map>
#include <mutex>
#include <optional>
#include <random>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/common/Image.hh>
#include <gz/math/Pose3.hh>
#include <gz/msgs/double.pb.h>
#include <gz/msgs/float_v.pb.h>
#include <gz/msgs/param.pb.h>
#include <gz/msgs/particle_emitter.pb.h>
#include <gz/msgs/Utility.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/ParticleEmitter.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/transport/Node.hh>

namespace module2
{
using namespace gz;
using namespace gz::sim;

// ---------------------------------------------------------------------------------------
// Settings: every name, its fallback default and allowed range. Booleans use 0/1, the
// colour is a string "#rrggbb".
struct Spec
{
  const char *key;
  double def, lo, hi;
  enum Kind { kNum, kBool, kInt } kind = kNum;
};
const std::vector<Spec> kSpecs = {
  {"smoke.on", 1, 0, 1, Spec::kBool},
  {"smoke.source_east_m", 90, -165, 165},
  {"smoke.source_north_m", 130, -165, 165},
  {"smoke.flow_direction_deg", 90, -720, 720},
  {"smoke.rise_angle_deg", 15, 0, 80},
  {"smoke.dispersal_time_s", 32, 2, 300},
  {"smoke.speed_mps", 3.5, 0.2, 30},
  {"smoke.spreading_mps", 0.9, 0, 10},
  {"smoke.source_width_m", 8, 0.5, 60},
  {"smoke.puff_size_m", 9, 0.5, 40},
  {"smoke.density_per_s", 14, 0.5, 100},
  {"wind.swing_deg", 0, 0, 90},
  {"wind.swing_period_s", 120, 5, 3600},
  {"wind.wander_deg", 0, 0, 45},
  {"wind.wander_time_s", 10, 0.5, 600},
  {"wind.turn_rate_dps", 3, 0.1, 180},
  {"pm_sensor.noise", 0.4, 0, 1},
  {"pm_sensor.rate_hz", 1, 0.1, 20},
  {"pm_sensor.response_time_s", 1, 0, 30},
  {"pm_sensor.background_count", 150, 0, 1e5},
  {"pm_sensor.peak_count", 60000, 1, 1e7},
  {"pm_sensor.saturation_count", 65535, 1, 1e9},
  {"pm_sensor.seed", 0, 0, 4294967295.0, Spec::kInt},
  {"pm_sensor.publish_truth", 0, 0, 1, Spec::kBool},
};
const char *kColorKey = "smoke.color";
const char *kDefaultColor = "#66615c";

struct Settings
{
  std::map<std::string, double> v;
  std::string color = kDefaultColor;
  double operator[](const std::string &k) const { return v.at(k); }
};

bool ParseColor(const std::string &s, double rgb[3])
{
  unsigned r, g, b;
  if (s.size() != 7 || s[0] != '#' || std::sscanf(s.c_str() + 1, "%2x%2x%2x", &r, &g, &b) != 3)
    return false;
  rgb[0] = r / 255.0;
  rgb[1] = g / 255.0;
  rgb[2] = b / 255.0;
  return true;
}

/// Colour over a particle's life: flame at the base, then the chosen smoke colour, lighter
/// and fading out. Same keys as tools/make_plume.py (the default colour gives its PNG).
bool WriteColorStrip(const std::string &hex, const std::string &path)
{
  double c[3];
  if (!ParseColor(hex, c))
    return false;
  auto mix = [&](double f, int i) { return c[i] + (1.0 - c[i]) * f; };
  const std::vector<std::array<double, 5>> keys = {
    {0.00, 1.00, 0.85, 0.40, 0.95}, {0.03, 1.00, 0.55, 0.12, 0.90},
    {0.07, 0.50, 0.30, 0.16, 0.80}, {0.15, c[0], c[1], c[2], 0.70},
    {0.40, mix(0.30, 0), mix(0.30, 1), mix(0.30, 2), 0.45},
    {0.70, mix(0.58, 0), mix(0.58, 1), mix(0.58, 2), 0.18},
    {1.00, mix(0.75, 0), mix(0.75, 1), mix(0.75, 2), 0.00}};
  const int w = 256, h = 4;
  std::vector<unsigned char> px(w * h * 4);
  for (int x = 0; x < w; ++x)
  {
    const double f = x / double(w - 1);
    size_t k = 1;
    while (k < keys.size() - 1 && keys[k][0] < f)
      ++k;
    const auto &a = keys[k - 1], &b = keys[k];
    const double s = std::clamp((f - a[0]) / (b[0] - a[0]), 0.0, 1.0);
    for (int ch = 0; ch < 4; ++ch)
    {
      const double val = a[ch + 1] + s * (b[ch + 1] - a[ch + 1]);
      const auto byte = static_cast<unsigned char>(std::clamp(val * 255.0, 0.0, 255.0));
      for (int y = 0; y < h; ++y)
        px[(y * w + x) * 4 + ch] = byte;
    }
  }
  std::error_code ec;
  std::filesystem::create_directories(std::filesystem::path(path).parent_path(), ec);
  common::Image img;
  img.SetFromData(px.data(), w, h, common::Image::RGBA_INT8);
  img.SavePNG(path);
  return std::filesystem::exists(path);
}

// ---------------------------------------------------------------------------------------
/// Plume concentration around the curve of puff centres, Gaussian cross-section.
/// With a steady direction this is exactly scripts/plume_model.py's straight plume.
struct Plume
{
  double vMean = 3.5, length = 128, b = 4, d0 = 9, g = 0.9, k = 0.25;
  double peak = 60000, background = 150;
  bool on = true;
  static constexpr double kHistStep = 0.1;    // s between stored source/direction samples
  static constexpr double kAgeStep = 0.5;     // s between puff centres on the curve
  struct Sample { double t; math::Vector3d src, u; };
  std::deque<Sample> hist;                    // oldest first

  double Sigma(double s) const
  {
    const double t = std::max(s, 0.0) / vMean;
    return 0.5 * (b + k * (d0 + g * t));
  }

  double Taper(double s) const   // 1 up to 40 % of the length, cosine fade to 0 at the end
  {
    const double f = std::clamp((s - 0.4 * length) / (0.6 * length), 0.0, 1.0);
    return 0.5 * (1.0 + std::cos(GZ_PI * f));
  }

  double MaxAge() const { return length / vMean; }

  void Record(double t, const math::Vector3d &src, const math::Vector3d &u)
  {
    if (!hist.empty() && t < hist.back().t + kHistStep)
    {
      if (t < hist.back().t)
        hist.clear();
      else
        return;
    }
    hist.push_back({t, src, u});
    while (hist.size() > 2 && hist[1].t < t - MaxAge() - 1.0)
      hist.pop_front();
  }

  const Sample &At(double tau) const   // emitter state at time tau (piecewise constant)
  {
    if (tau <= hist.front().t)
      return hist.front();
    auto it = std::upper_bound(hist.begin(), hist.end(), tau,
                               [](double v, const Sample &e) { return v < e.t; });
    return *std::prev(it);
  }

  /// Mean count at p, time t.
  double Mean(const math::Vector3d &p, double t) const
  {
    if (!on || hist.empty())
      return background;
    const int n = static_cast<int>(std::ceil(MaxAge() / kAgeStep));
    double best = 1e300, bestAge = 0, prevAge = 0;
    math::Vector3d prev = At(t).src;
    for (int i = 1; i <= n; ++i)
    {
      const double age = std::min(i * kAgeStep, MaxAge());
      const Sample &e = At(t - age);
      const math::Vector3d c = e.src + e.u * (vMean * age);
      const math::Vector3d seg = c - prev;
      const double l2 = seg.SquaredLength();
      const double f = l2 > 0 ? std::clamp((p - prev).Dot(seg) / l2, 0.0, 1.0) : 0.0;
      const double d2 = (p - (prev + seg * f)).SquaredLength();
      if (d2 < best)
      {
        best = d2;
        bestAge = prevAge + f * (age - prevAge);
      }
      prev = c;
      prevAge = age;
    }
    const double s = vMean * bestAge;
    if (s >= length)
      return background;
    const double sig = Sigma(s), sig0 = Sigma(0.0);
    return background + peak * (sig0 / sig) * (sig0 / sig) * Taper(s) *
           std::exp(-best / (2.0 * sig * sig));
  }
};

// ---------------------------------------------------------------------------------------
class PmSensor : public System, public ISystemConfigure, public ISystemPreUpdate,
                 public ISystemPostUpdate
{
public:
  void Configure(const Entity &, const std::shared_ptr<const sdf::Element> &,
                 EntityComponentManager &, EventManager &) override
  {
    for (const auto &s : kSpecs)
      this->defaults.v[s.key] = s.def;
    this->cur = this->defaults;
    this->appliedColor = this->defaults.color;   // the model's own colour strip
    this->Reseed();
    this->ApplySensorSettings();

    this->settingsSub = this->node.Subscribe("/module2/smoke/settings", &PmSensor::OnSettings, this);
    this->statePub = this->node.Advertise<msgs::Param>("/module2/smoke/state");
    this->emitterPub = this->node.Advertise<msgs::ParticleEmitter>(this->emitterTopic);
    this->pub = this->node.Advertise<msgs::Double>(this->topic);
    this->truthPub = this->node.Advertise<msgs::Float_V>(this->topic + "/truth");

  }

  void OnSettings(const msgs::Param &_msg)
  {
    std::lock_guard<std::mutex> lk(this->pendingMutex);
    this->pending.push_back(_msg);
  }

  void PreUpdate(const UpdateInfo &_info, EntityComponentManager &_ecm) override
  {
    const double t = std::chrono::duration<double>(_info.simTime).count();
    const bool smoke = this->FindEmitter(_ecm);
    if (t < this->tWind)                         // simulation reset
    {
      this->tWind = this->tSwing = 0;
      this->wander = 0;
      this->dirNow = this->cur["smoke.flow_direction_deg"];
    }
    if (smoke && !this->started)                 // a plume was added to the world
    {
      this->dirNow = this->cur["smoke.flow_direction_deg"];
      this->compassSet = this->dirNow;
      this->tWind = this->tSwing = t;
      this->started = true;
      this->poseDirty = true;
      this->tEmitter = t + 1.0;                  // its emitter needs a moment before it listens
    }

    // 1. settings changes (also while paused)
    std::vector<msgs::Param> msgs;
    {
      std::lock_guard<std::mutex> lk(this->pendingMutex);
      msgs.swap(this->pending);
    }
    for (const auto &m : msgs)
      this->Apply(m);
    if (!msgs.empty())
      this->stateDue = true;

    if (this->swingRestart)
    {
      this->tSwing = t;
      this->swingRestart = false;
    }

    // 2. wind: where the smoke points now
    if (smoke && !_info.paused && t - this->tWind >= 0.1)   // 10 Hz is smooth enough for the emitter
    {
      const double dt = t - this->tWind;
      this->tWind = t;
      double diff = std::remainder(this->cur["smoke.flow_direction_deg"] - this->dirNow, 360.0);
      const double step = this->cur["wind.turn_rate_dps"] * dt;
      this->dirNow += std::clamp(diff, -step, step);
      const double wsd = this->cur["wind.wander_deg"];
      if (wsd > 0)
      {
        const double a = std::exp(-dt / this->cur["wind.wander_time_s"]);
        this->wander = a * this->wander + std::sqrt(1 - a * a) * wsd * this->windGauss(this->windRng);
      }
      else
        this->wander = 0;
      const double swing = this->cur["wind.swing_deg"] *
                           std::sin(2 * GZ_PI * (t - this->tSwing) / this->cur["wind.swing_period_s"]);
      const double compass = this->dirNow - swing - this->wander;
      if (std::abs(std::remainder(compass - this->compassSet, 360.0)) > 0.02)
      {
        this->compassSet = compass;
        this->poseDirty = true;
      }
    }
    if (smoke && this->poseDirty)
      this->WritePoses(_ecm);

    // 3. emitter values
    if (smoke && this->tEmitter > 0 && t >= this->tEmitter)
    {
      this->tEmitter = 0;
      this->emitterDirty = true;
    }
    if (smoke && this->emitterDirty && this->tEmitter <= 0)
      this->SendEmitter();

    // 4. state, twice a second (wall clock, so it also runs while paused)
    const auto now = std::chrono::steady_clock::now();
    if (this->stateDue || now - this->lastState > std::chrono::milliseconds(500))
    {
      this->PublishState(t);
      this->lastState = now;
      this->stateDue = false;
    }
  }

  void PostUpdate(const UpdateInfo &_info, const EntityComponentManager &_ecm) override
  {
    if (_info.paused)
      return;
    const double t = std::chrono::duration<double>(_info.simTime).count();
    if (this->tLast && t < *this->tLast)       // simulation was reset
    {
      this->tLast.reset();
      this->plume.hist.clear();
    }
    if (this->emitter != kNullEntity && _ecm.HasEntity(this->emitter))
      this->UpdatePlume(_ecm, t);
    else
      this->plume.hist.clear();                // no smoke: clean air everywhere
    if (!this->FindSensor(_ecm))
      return;

    const math::Vector3d p = worldPose(this->sensor, _ecm).Pos();
    const double mean = this->plume.Mean(p, t);

    // first-order lag (continuous, every physics step)
    const double lag = this->cur["pm_sensor.response_time_s"];
    if (!this->tLast)
    {
      this->filtered = mean;
      this->tNext = t;
    }
    else
    {
      const double dt = t - *this->tLast;
      this->filtered = lag < 1e-3 ? mean
                                  : this->filtered + (mean - this->filtered) * (1.0 - std::exp(-dt / lag));
    }
    this->tLast = t;

    if (t + 1e-9 < this->tNext)
      return;
    this->tNext += this->period;
    if (this->tNext < t)
      this->tNext = t + this->period;

    const double v = this->filtered;
    const double sigma = std::sqrt(this->noisePct * this->noisePct * v * v +
                                   this->noiseFloor * this->noiseFloor);
    const double reading = std::clamp(std::round(v + sigma * this->gauss(this->rng)), 0.0,
                                      this->cur["pm_sensor.saturation_count"]);
    this->lastReading = reading;

    const double compass = this->plume.hist.empty() ? std::nan("") : CompassOf(this->plume.At(t).u);
    msgs::Double msg;
    msg.mutable_header()->mutable_stamp()->CopyFrom(msgs::Convert(_info.simTime));
    auto *hd = msg.mutable_header()->add_data();
    hd->set_key("smoke_dir_deg");
    char dirText[16];
    std::snprintf(dirText, sizeof(dirText), "%.2f", compass);
    hd->add_value(dirText);
    msg.set_data(reading);
    this->pub.Publish(msg);

    if (this->cur["pm_sensor.publish_truth"] > 0.5)
    {
      msgs::Float_V tm;
      tm.mutable_header()->mutable_stamp()->CopyFrom(msgs::Convert(_info.simTime));
      for (double x : {p.X(), p.Y(), p.Z(), mean, compass})
        tm.add_data(static_cast<float>(x));
      this->truthPub.Publish(tm);
    }
  }

private:
  static double Wrap360(double d)
  {
    d = std::fmod(d, 360.0);
    return d < 0 ? d + 360.0 : d;
  }

  static double CompassOf(const math::Vector3d &u)
  {
    return Wrap360(GZ_RTOD(std::atan2(u.X(), u.Y())));
  }

  /// Apply one settings message: "reset" first, then every known name; others are reported.
  void Apply(const msgs::Param &_msg)
  {
    const Settings before = this->cur;
    const auto &p = _msg.params();
    bool snap = false;                          // after a reset, turn at once, not at turn_rate
    auto it = p.find("reset");
    if (it != p.end() && it->second.bool_value())
    {
      this->cur = this->defaults;
      this->swingRestart = true;
      this->wander = 0;
      snap = true;
      gzmsg << "[module2 smoke] settings reset to the defaults\n";
    }
    std::vector<std::string> unknown;
    for (const auto &[key, val] : p)
    {
      if (key == "reset")
        continue;
      if (key == kColorKey)
      {
        double rgb[3];
        if (val.type() == msgs::Any::STRING && ParseColor(val.string_value(), rgb))
          this->cur.color = val.string_value();
        else
          gzwarn << "[module2 smoke] smoke.color must be \"#rrggbb\"\n";
        continue;
      }
      const auto spec = std::find_if(kSpecs.begin(), kSpecs.end(),
                                     [&](const Spec &s) { return key == s.key; });
      if (spec == kSpecs.end())
      {
        unknown.push_back(key);
        continue;
      }
      double x;
      switch (val.type())
      {
        case msgs::Any::DOUBLE: x = val.double_value(); break;
        case msgs::Any::INT32: x = val.int_value(); break;
        case msgs::Any::BOOLEAN: x = val.bool_value() ? 1 : 0; break;
        default:
          gzwarn << "[module2 smoke] " << key << ": expected a number\n";
          continue;
      }
      if (!std::isfinite(x))
        continue;
      if (spec->kind == Spec::kBool)
        x = x > 0.5 ? 1 : 0;
      else if (spec->kind == Spec::kInt)
        x = std::round(x);
      this->cur.v[key] = std::clamp(x, spec->lo, spec->hi);
    }
    this->cur.v["smoke.flow_direction_deg"] = Wrap360(this->cur["smoke.flow_direction_deg"]);
    for (const auto &u : unknown)
      gzwarn << "[module2 smoke] unknown setting '" << u << "' ignored\n";

    auto changed = [&](std::initializer_list<const char *> keys) {
      for (auto k : keys)
        if (before[k] != this->cur[k])
          return true;
      return false;
    };
    if (snap)
      this->dirNow = this->cur["smoke.flow_direction_deg"];
    if (before["wind.swing_deg"] == 0 && this->cur["wind.swing_deg"] != 0)
      this->swingRestart = true;
    if (changed({"smoke.source_east_m", "smoke.source_north_m", "smoke.rise_angle_deg"}))
      this->poseDirty = true;
    if (changed({"smoke.on", "smoke.dispersal_time_s", "smoke.speed_mps", "smoke.spreading_mps",
                 "smoke.source_width_m", "smoke.puff_size_m", "smoke.density_per_s"}) ||
        before.color != this->cur.color)
      this->emitterDirty = true;
    if (changed({"pm_sensor.seed"}))
      this->Reseed();
    this->ApplySensorSettings();
  }

  void Reseed()
  {
    const auto seed = static_cast<unsigned>(this->cur["pm_sensor.seed"]);
    this->rng.seed(seed ? seed : std::random_device{}());
    this->windRng.seed(seed ? seed + 1 : std::random_device{}());
  }

  /// Sensor and plume-model values that follow directly from the settings.
  void ApplySensorSettings()
  {
    const Settings &s = this->cur;
    const double n = s["pm_sensor.noise"];
    this->noisePct = 0.40 * n;
    this->noiseFloor = 70.0 * n;
    const double newPeriod = 1.0 / s["pm_sensor.rate_hz"];
    if (newPeriod != this->period && this->tLast)
      this->tNext = std::min(this->tNext, *this->tLast + newPeriod);
    this->period = newPeriod;
    Plume &pl = this->plume;
    pl.on = s["smoke.on"] > 0.5;
    pl.vMean = s["smoke.speed_mps"];
    pl.length = this->VMax() * s["smoke.dispersal_time_s"];
    pl.b = 0.5 * s["smoke.source_width_m"];
    pl.d0 = s["smoke.puff_size_m"];
    pl.g = s["smoke.spreading_mps"];
    pl.peak = s["pm_sensor.peak_count"];
    pl.background = s["pm_sensor.background_count"];
  }

  double VMin() const { return this->cur["smoke.speed_mps"] * 6.0 / 7.0; }   // 3.5 -> 3 .. 4
  double VMax() const { return this->cur["smoke.speed_mps"] * 8.0 / 7.0; }

  /// Model at the source, turned to the smoke direction; emitter link raised by the rise angle.
  void WritePoses(EntityComponentManager &_ecm)
  {
    this->poseDirty = false;
    const double yaw = GZ_DTOR(90.0 - this->compassSet);
    const math::Pose3d mp(this->cur["smoke.source_east_m"], this->cur["smoke.source_north_m"],
                kFireZ, 0, 0, yaw);
    if (auto *pc = _ecm.Component<components::Pose>(this->model.Entity()))
    {
      pc->Data() = mp;
      _ecm.SetChanged(this->model.Entity(), components::Pose::typeId, ComponentState::OneTimeChange);
    }
    const math::Pose3d lp(0, 0, kSourceUp, 0, -GZ_DTOR(this->cur["smoke.rise_angle_deg"]), 0);
    if (auto *lc = _ecm.Component<components::Pose>(this->link))
    {
      if (lc->Data() != lp)
      {
        lc->Data() = lp;
        _ecm.SetChanged(this->link, components::Pose::typeId, ComponentState::OneTimeChange);
      }
    }
  }

  /// Send the particle emitter its values over its own topic (the ParticleEmitter system
  /// applies them live, in the server and in every Gazebo window).
  void SendEmitter()
  {
    this->emitterDirty = false;
    const Settings &s = this->cur;
    msgs::ParticleEmitter m;
    m.set_type(msgs::ParticleEmitter::BOX);       // needed for a size change to apply
    m.mutable_emitting()->set_data(s["smoke.on"] > 0.5);
    const double w = s["smoke.source_width_m"], d = s["smoke.puff_size_m"];
    m.mutable_size()->set_x(1);
    m.mutable_size()->set_y(w);
    m.mutable_size()->set_z(w);
    m.mutable_particle_size()->set_x(d);
    m.mutable_particle_size()->set_y(d);
    m.mutable_particle_size()->set_z(d);
    m.mutable_lifetime()->set_data(s["smoke.dispersal_time_s"]);
    m.mutable_rate()->set_data(s["smoke.density_per_s"]);
    m.mutable_min_velocity()->set_data(this->VMin());
    m.mutable_max_velocity()->set_data(this->VMax());
    m.mutable_scale_rate()->set_data(s["smoke.spreading_mps"]);
    if (s.color != this->appliedColor)
    {
      std::string hex = s.color.substr(1);
      std::transform(hex.begin(), hex.end(), hex.begin(), ::tolower);
      const std::string path = (std::filesystem::temp_directory_path() / "module2_smoke" /
                                ("plume_colors_" + hex + ".png")).string();
      if (std::filesystem::exists(path) || WriteColorStrip(s.color, path))
      {
        m.mutable_color_range_image()->set_data(path);
        this->appliedColor = s.color;
      }
      else
        gzerr << "[module2 smoke] could not write the colour image " << path << "\n";
    }
    this->emitterPub.Publish(m);
  }

  void PublishState(double t)
  {
    msgs::Param msg;
    auto &p = *msg.mutable_params();
    auto num = [&](const std::string &k, double x) {
      p[k].set_type(msgs::Any::DOUBLE);
      p[k].set_double_value(x);
    };
    for (const auto &s : kSpecs)
    {
      if (s.kind == Spec::kBool)
      {
        p[s.key].set_type(msgs::Any::BOOLEAN);
        p[s.key].set_bool_value(this->cur[s.key] > 0.5);
      }
      else if (s.kind == Spec::kInt)
      {
        p[s.key].set_type(msgs::Any::INT32);
        p[s.key].set_int_value(static_cast<int32_t>(static_cast<int64_t>(this->cur[s.key])));
      }
      else
        num(s.key, this->cur[s.key]);
    }
    p[kColorKey].set_type(msgs::Any::STRING);
    p[kColorKey].set_string_value(this->cur.color);
    num("now.direction_deg", Wrap360(this->compassSet));
    num("now.reading", this->lastReading);
    num("now.trail_length_m", this->VMax() * this->cur["smoke.dispersal_time_s"]);
    num("now.sim_time_s", t);
    for (const auto &[k, v] : {std::pair{"now.has_smoke", this->emitter != kNullEntity},
                               std::pair{"now.has_sensor", this->sensor != kNullEntity}})
    {
      p[k].set_type(msgs::Any::BOOLEAN);
      p[k].set_bool_value(v);
    }
    this->statePub.Publish(msg);
  }

  /// The smoke emitter of a module2_plume model, recognised by its topic.
  bool FindEmitter(const EntityComponentManager &_ecm)
  {
    if (this->emitter != kNullEntity && !_ecm.HasEntity(this->emitter))
    {
      this->emitter = this->link = kNullEntity;                 // deleted
      this->started = false;
      this->appliedColor = this->defaults.color;
    }
    if (this->emitter == kNullEntity)
      _ecm.Each<components::ParticleEmitter, components::ParentEntity>(
        [&](const Entity &_e, const components::ParticleEmitter *_em,
            const components::ParentEntity *_parent) {
          if (_em->Data().topic().data() != this->emitterTopic)
            return true;
          this->emitter = _e;
          this->link = _parent->Data();
          this->model = Model(_ecm.Component<components::ParentEntity>(this->link)->Data());
          return false;
        });
    return this->emitter != kNullEntity;
  }

  /// The sensor: a model whose name starts with module2_pm_sensor.
  bool FindSensor(const EntityComponentManager &_ecm)
  {
    if (this->sensor != kNullEntity && !_ecm.HasEntity(this->sensor))
    {
      this->sensor = kNullEntity;
      this->lastReading = -1;
    }
    if (this->sensor == kNullEntity)
    {
      _ecm.Each<components::Model, components::Name>(
        [&](const Entity &_e, const components::Model *, const components::Name *_name) {
          if (_name->Data().rfind("module2_pm_sensor", 0) != 0)
            return true;
          this->sensor = Model(_e).LinkByName(_ecm, "link");    // the link moves with the drone
          return false;
        });
      this->tLast.reset();
    }
    return this->sensor != kNullEntity;
  }

  /// Record where the emitter is and where it points (world frame), for the curved plume.
  void UpdatePlume(const EntityComponentManager &_ecm, double t)
  {
    const math::Pose3d ep = worldPose(this->emitter, _ecm);
    this->plume.Record(t, ep.Pos(), ep.Rot().RotateVector(math::Vector3d::UnitX));
  }

  Model model{kNullEntity};
  Entity sensor{kNullEntity}, emitter{kNullEntity}, link{kNullEntity};
  const std::string emitterTopic = "/module2/plume/smoke", topic = "/module2/pm_sensor/count";
  static constexpr double kFireZ = -0.02;      // plume model on the terrain, m
  static constexpr double kSourceUp = 0.5;     // emitter above the model origin, m
  bool started = false;
  Settings defaults, cur;
  std::string appliedColor;
  std::vector<msgs::Param> pending;
  std::mutex pendingMutex;
  bool poseDirty = false, emitterDirty = false, stateDue = true;
  std::chrono::steady_clock::time_point lastState;
  // wind
  double tWind = 0, tSwing = 0, tEmitter = 0;   // sim times: last wind step, swing start, first emitter message
  bool swingRestart = false;
  double wander = 0, dirNow = 90, compassSet = 90;
  // sensor
  Plume plume;
  double period = 1, noisePct = 0.16, noiseFloor = 28, filtered = 0, tNext = 0, lastReading = -1;
  std::optional<double> tLast;
  std::mt19937 rng, windRng;
  std::normal_distribution<double> gauss{0.0, 1.0}, windGauss{0.0, 1.0};
  transport::Node node;
  transport::Node::Publisher pub, truthPub, statePub, emitterPub;
  bool settingsSub = false;
};
}  // namespace module2

GZ_ADD_PLUGIN(module2::PmSensor, gz::sim::System, gz::sim::ISystemConfigure,
              gz::sim::ISystemPreUpdate, gz::sim::ISystemPostUpdate)
GZ_ADD_PLUGIN_ALIAS(module2::PmSensor, "module2::PmSensor")
