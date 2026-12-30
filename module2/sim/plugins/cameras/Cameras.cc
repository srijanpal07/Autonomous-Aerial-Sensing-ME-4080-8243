/*
 * Module 2 – cameras: change their settings while the simulation runs, and mark the drone.
 *
 * Finds every camera in the world and gives it a short name: "drone" (on the x500 or class_quad), "top" and
 * "side" (models module2_camera_top / _side), otherwise the name of its model.
 * Adds one more camera to every drone: "follow" flies behind it and always looks at it.
 * Loaded for every world by config/server.config.
 *
 *   /module2/cameras/state     (out) gz.msgs.Param, twice a second. For each camera NAME:
 *       NAME.fov_deg    horizontal field of view
 *       NAME.tilt_deg   0 = level, -90 = straight down (on the drone: relative to its body)
 *       NAME.pan_deg    fixed camera: compass direction it looks at (0 north, 90 east)
 *                       drone: from the nose, positive = right
 *       NAME.size       picture size, "1280x720"
 *       NAME.topic      Gazebo topic with the pictures
 *       NAME.fov_deg_default, .tilt_deg_default, .pan_deg_default, .size_default   how the model came
 *       follow.view     where the follow camera flies: near, far or top (as ./module2 view_follow)
 *                       (it has no tilt and pan)
 *       marker.on       the bright ball above the drone (comes on with the first fixed camera)
 *   /module2/cameras/settings  (in)  gz.msgs.Param with the values to change (same names)
 *
 * The gimbal belongs to PX4 while PX4 runs, so the drone's tilt and pan are sent to PX4 as MAVLink
 * gimbal commands (as QGroundControl does), and also straight to the motors for when PX4 is off.
 *
 * FOV, tilt and pan change at once. A new size replaces the camera by one with that size (the
 * picture stops for a moment; the simulation keeps running).
 */
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/msgs/double.pb.h>
#include <gz/msgs/param.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/rendering/Camera.hh>
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/Scene.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/SdfEntityCreator.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Camera.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Static.hh>
#include <gz/sim/rendering/Events.hh>
#include <gz/transport/Node.hh>
#include <sdf/Camera.hh>
#include <sdf/Geometry.hh>
#include <sdf/Material.hh>
#include <sdf/Sensor.hh>
#include <sdf/Sphere.hh>
#include <sdf/Visual.hh>

namespace module2
{
using namespace gz;
using namespace gz::sim;

/// Only the marker has this visibility bit. The drone's own camera does not show it, the follow
/// camera only from far away.
static constexpr uint32_t kMarkerBit = 0x08000000;

static bool isDrone(const std::string &_name)
{
  return _name.rfind("x500", 0) == 0 || _name.rfind("class_quad", 0) == 0;
}

struct Cam
{
  Entity sensor{kNullEntity}, model{kNullEntity}, link{kNullEntity};
  bool onDrone{false}, isStatic{false}, follow{false};
  sdf::Sensor sdf;               ///< its description, with the current FOV and size
  std::string scene, topic;      ///< name in the 3D engine; topic with the pictures
};

/// Places of the follow camera: metres behind and above the drone. The launcher's view_follow has the same.
struct FollowView
{
  double back, up;
};
static const std::map<std::string, FollowView> kFollowViews{{"near", {6, 3}}, {"far", {30, 15}}, {"top", {0, 40}}};
static const char *kFollowSensor = "module2_follow";

/// How a camera was when it came into the world: what the panel's reset buttons go back to.
struct Start
{
  double fov{0}, tilt{0}, pan{0};
  unsigned int width{0}, height{0};
};

/// Where the drone's gimbal was last told to look. It needs about 3 s to get there.
struct GimbalOrder
{
  double tilt{0}, pan{0};
  std::chrono::steady_clock::time_point time;
};

class Cameras : public System, public ISystemConfigure, public ISystemPreUpdate,
                public ISystemPostUpdate
{
  std::map<std::string, Cam> cams;
  std::map<std::string, sdf::Sensor> toCreate;     ///< cameras coming back with a new size
  std::map<std::string, Entity> createIn;          ///< ... and the link they belong to
  std::map<std::pair<Entity, std::string>, Start> starts;   ///< by link and sensor name
  std::map<Entity, GimbalOrder> orders;            ///< by link
  Entity drone{kNullEntity}, marker{kNullEntity};
  bool markerOn{false}, markerSet{false};          ///< shown; chosen by hand
  Entity followed{kNullEntity};                    ///< drone that already has its follow camera
  std::string followView{"near"};
  double followYaw{0};                             ///< direction it looks (rad), a little behind the drone's
  EventManager *events{nullptr};

  std::mutex mutex;                                ///< protects the ones below
  std::map<std::string, msgs::Any> changes;        ///< settings received, not yet used
  std::map<std::string, double> sceneFov;          ///< scene camera name -> FOV (rad) to set
  std::map<std::string, bool> sceneNew;            ///< scene camera name -> on the drone?
  std::string sceneFollow;                         ///< scene name of the follow camera ...
  math::Pose3d followPose;                         ///< ... and its place, seen from the drone's body
  bool followMarker{false};                        ///< ... and whether it shows the marker

  transport::Node node;
  transport::Node::Publisher statePub;
  std::map<std::string, transport::Node::Publisher> jointPub;
  common::ConnectionPtr preRender;
  std::chrono::steady_clock::time_point nextState;  ///< real time, so that it also works while paused

  public: void Configure(const Entity &, const std::shared_ptr<const sdf::Element> &,
                         EntityComponentManager &, EventManager &_ev) override
  {
    this->events = &_ev;
    this->statePub = this->node.Advertise<msgs::Param>("/module2/cameras/state");
    this->node.Subscribe("/module2/cameras/settings", &Cameras::OnSettings, this);
    this->preRender = _ev.Connect<events::PreRender>([this] { this->OnPreRender(); });
  }

  void OnSettings(const msgs::Param &_msg)
  {
    std::lock_guard<std::mutex> lock(this->mutex);
    for (const auto &[k, v] : _msg.params())
      this->changes[k] = v;
  }

  /// Runs in the thread that draws the pictures: the only place where the 3D cameras may change.
  void OnPreRender()
  {
    std::lock_guard<std::mutex> lock(this->mutex);
    if (this->sceneFov.empty() && this->sceneNew.empty() && this->sceneFollow.empty())
      return;
    auto scene = rendering::sceneFromFirstRenderEngine();
    if (!scene)
      return;
    for (unsigned int i = 0; i < scene->SensorCount(); ++i)
    {
      auto cam = std::dynamic_pointer_cast<rendering::Camera>(scene->SensorByIndex(i));
      if (!cam)
        continue;
      if (auto f = this->sceneFov.find(cam->Name()); f != this->sceneFov.end())
      {
        cam->SetHFOV(f->second);
        this->sceneFov.erase(f);
      }
      if (auto n = this->sceneNew.find(cam->Name()); n != this->sceneNew.end())
      {
        if (n->second)
          cam->SetVisibilityMask(cam->VisibilityMask() & ~kMarkerBit);
        this->sceneNew.erase(n);
      }
      if (cam->Name() == this->sceneFollow)
      {
        cam->SetLocalPose(this->followPose);
        const uint32_t mask = cam->VisibilityMask();
        cam->SetVisibilityMask(this->followMarker ? mask | kMarkerBit : mask & ~kMarkerBit);
      }
    }
  }

  public: void PreUpdate(const UpdateInfo &_info, EntityComponentManager &_ecm) override
  {
    this->FindCameras(_ecm);
    this->UpdateMarker(_ecm);
    this->UpdateFollow(_info, _ecm);

    // A camera with a new size comes back once the old one is really gone.
    for (auto it = this->toCreate.begin(); it != this->toCreate.end();)
    {
      const Entity link = this->createIn[it->first];
      if (this->cams.count(it->first) || !_ecm.HasEntity(link))
      {
        ++it;
        continue;
      }
      SdfEntityCreator creator(_ecm, *this->events);
      creator.SetParent(creator.CreateEntities(&it->second), link);
      it = this->toCreate.erase(it);
    }

    std::map<std::string, msgs::Any> todo;
    {
      std::lock_guard<std::mutex> lock(this->mutex);
      todo.swap(this->changes);
    }
    std::map<std::string, std::map<std::string, msgs::Any>> perCam;
    for (const auto &[k, v] : todo)
    {
      const auto dot = k.rfind('.');
      if (k == "marker.on")
      {
        this->markerOn = v.type() == msgs::Any::BOOLEAN ? v.bool_value() : v.double_value() != 0;
        this->markerSet = true;
      }
      else if (dot != std::string::npos && this->cams.count(k.substr(0, dot)))
        perCam[k.substr(0, dot)][k.substr(dot + 1)] = v;
      else
        gzwarn << "[module2 cameras] unknown setting " << k << "\n";
    }
    for (const auto &[name, set] : perCam)
      this->Apply(name, set, _ecm);
    if (!todo.empty())                                 // show the new values soon
      this->nextState = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
  }

  public: void PostUpdate(const UpdateInfo &, const EntityComponentManager &_ecm) override
  {
    const auto now = std::chrono::steady_clock::now();
    if (now < this->nextState)
      return;
    this->nextState = now + std::chrono::milliseconds(500);
    msgs::Param msg;
    auto &p = *msg.mutable_params();
    auto num = [&p](const std::string &_k, double _v)
    { p[_k].set_type(msgs::Any::DOUBLE); p[_k].set_double_value(_v); };
    auto str = [&p](const std::string &_k, const std::string &_v)
    { p[_k].set_type(msgs::Any::STRING); p[_k].set_string_value(_v); };
    auto size = [](unsigned int _w, unsigned int _h)
    { return std::to_string(_w) + "x" + std::to_string(_h); };
    for (const auto &[name, c] : this->cams)
    {
      double tilt, pan;
      this->Angles(c, _ecm, tilt, pan);
      const sdf::Camera *s = c.sdf.CameraSensor();
      num(name + ".fov_deg", s->HorizontalFov().Degree());
      if (!c.follow)
      {
        num(name + ".tilt_deg", tilt);
        num(name + ".pan_deg", pan);
      }
      str(name + ".size", size(s->ImageWidth(), s->ImageHeight()));
      str(name + ".topic", c.topic);
      const Start &start = this->starts.at({c.link, c.sdf.Name()});
      num(name + ".fov_deg_default", start.fov);
      str(name + ".size_default", size(start.width, start.height));
      if (!c.follow)
      {
        num(name + ".tilt_deg_default", start.tilt);
        num(name + ".pan_deg_default", start.pan);
      }
      else
      {
        str(name + ".view", this->followView);
        str(name + ".view_default", "near");
      }
    }
    p["marker.on"].set_type(msgs::Any::BOOLEAN);
    p["marker.on"].set_bool_value(this->markerOn);
    this->statePub.Publish(msg);
  }

  private: void FindCameras(EntityComponentManager &_ecm)
  {
    for (auto it = this->cams.begin(); it != this->cams.end();)       // deleted cameras
      it = _ecm.HasEntity(it->second.sensor) ? std::next(it) : this->cams.erase(it);

    _ecm.Each<components::Camera, components::ParentEntity>(
      [&](const Entity &_e, const components::Camera *_c, const components::ParentEntity *_p)
      {
        for (const auto &known : this->cams)
          if (known.second.sensor == _e)
            return true;
        Cam c;
        c.sensor = _e;
        c.link = _p->Data();
        c.model = topLevelModel(_e, _ecm);
        c.sdf = _c->Data();
        // The 3D engine's name for it: without the world's name in front.
        c.scene = removeParentScope(scopedName(_e, _ecm, "::", false), "::");
        c.topic = c.sdf.Topic().empty() ? topicFromScopedName(_e, _ecm, false) + "/image" : c.sdf.Topic();
        const auto *nm = _ecm.Component<components::Name>(c.model);
        std::string name = nm ? nm->Data() : "camera";
        if (auto *s = _ecm.Component<components::Static>(c.model))
          c.isStatic = s->Data();
        c.follow = c.sdf.Name() == kFollowSensor;
        c.onDrone = !c.follow && (isDrone(name) || name.rfind("gimbal", 0) == 0);
        if (c.follow)
          name = "follow";
        else if (c.onDrone)
          name = "drone";
        else if (name.rfind("module2_camera_", 0) == 0)
        {
          name = name.substr(15);
          if (!this->markerSet)
            this->markerOn = true;
        }
        // Only the first time: a camera that comes back with a new size keeps its old start values.
        if (const auto key = std::make_pair(c.link, c.sdf.Name()); !this->starts.count(key))
        {
          const sdf::Camera *s = c.sdf.CameraSensor();
          Start start{s->HorizontalFov().Degree(), 0, 0, s->ImageWidth(), s->ImageHeight()};
          if (!c.onDrone)                              // as if its model was not turned
            Look(worldPose(c.model, _ecm).Rot().Inverse() * worldPose(_e, _ecm).Rot(), false,
                 start.tilt, start.pan);
          this->starts[key] = start;
        }
        while (this->cams.count(name))
          name += "_2";
        this->cams[name] = c;
        std::lock_guard<std::mutex> lock(this->mutex);
        this->sceneNew[c.scene] = c.onDrone;
        gzmsg << "[module2 cameras] camera '" << name << "': " << c.topic << "\n";
        return true;
      });
  }

  /// Where a camera looks now, from its real pose.
  private: void Angles(const Cam &_c, const EntityComponentManager &_ecm, double &_tilt,
                       double &_pan) const
  {
    math::Quaterniond q = worldPose(_c.sensor, _ecm).Rot();
    if (_c.onDrone && this->drone != kNullEntity)
      q = worldPose(this->drone, _ecm).Rot().Inverse() * q;
    Look(q, _c.onDrone, _tilt, _pan);
  }

  /// Tilt and pan (degrees) of a camera that is turned by _q.
  private: static void Look(const math::Quaterniond &_q, bool _onDrone, double &_tilt, double &_pan)
  {
    const math::Vector3d f = _q * math::Vector3d::UnitX, up = _q * math::Vector3d::UnitZ;
    _tilt = std::asin(math::clamp(f.Z(), -1.0, 1.0)) * 180 / GZ_PI;
    // Looking straight down there is no "ahead": use where the top of the picture points.
    const math::Vector3d h = std::abs(_tilt) < 89 ? f : (f.Z() < 0 ? up : -up);
    const double az = std::atan2(h.Y(), h.X()) * 180 / GZ_PI;      // from x, counter-clockwise
    _pan = std::round((_onDrone ? -az : 450 - az) * 100) / 100;
    if (!_onDrone)
      _pan = std::fmod(_pan, 360);
  }

  private: void Apply(const std::string &_name, const std::map<std::string, msgs::Any> &_set,
                      EntityComponentManager &_ecm)
  {
    Cam &c = this->cams[_name];
    double tilt, pan;
    this->Angles(c, _ecm, tilt, pan);
    // A gimbal that is still turning: keep its goal, not the angle it has just now.
    if (auto o = this->orders.find(c.link); o != this->orders.end() &&
        std::chrono::steady_clock::now() - o->second.time < std::chrono::seconds(5))
    {
      tilt = o->second.tilt;
      pan = o->second.pan;
    }
    bool turn = false;
    for (const auto &[k, v] : _set)
    {
      const double x = v.type() == msgs::Any::INT32 ? v.int_value() : v.double_value();
      if (k == "fov_deg")
      {
        const double rad = math::clamp(x, 5.0, 150.0) * GZ_PI / 180;
        sdf::Camera cam = *c.sdf.CameraSensor();
        cam.SetHorizontalFov(rad);
        c.sdf.SetCameraSensor(cam);
        std::lock_guard<std::mutex> lock(this->mutex);
        this->sceneFov[c.scene] = rad;
      }
      else if (k == "view" && c.follow)
      {
        if (kFollowViews.count(v.string_value()))
          this->followView = v.string_value();
        else
          gzwarn << "[module2 cameras] follow.view is near, far or top\n";
      }
      else if (c.follow && k != "size")
        gzwarn << "[module2 cameras] the follow camera always looks at the drone; no " << k << "\n";
      else if (k == "tilt_deg") { tilt = math::clamp(x, -90.0, c.onDrone ? 45.0 : 90.0); turn = true; }
      else if (k == "pan_deg") { pan = x; turn = true; }
      else if (k == "size")
      {
        unsigned int w = 0, h = 0;
        if (std::sscanf(v.string_value().c_str(), "%ux%u", &w, &h) != 2 ||
            w < 64 || h < 64 || w > 3840 || h > 2160)
        {
          gzwarn << "[module2 cameras] size must look like 1280x720\n";
          continue;
        }
        sdf::Camera cam = *c.sdf.CameraSensor();
        const auto was = std::make_pair(cam.ImageWidth(), cam.ImageHeight());
        if (was == std::make_pair(w, h))
          continue;
        cam.SetImageWidth(w);
        cam.SetImageHeight(h);
        c.sdf.SetCameraSensor(cam);
        if (c.onDrone)
        {
          // PX4's video plugin (the picture in QGroundControl) reads past the end of an image that is
          // smaller than its first one. So another size goes to a topic it does not read: that
          // video pauses, and continues when the first size is back.
          const Start &start = this->starts.at({c.link, c.sdf.Name()});
          c.sdf.SetTopic(start.width == w && start.height == h ? "" : "/module2/camera/drone");
        }
        this->toCreate[_name] = c.sdf;
        this->createIn[_name] = c.link;
        _ecm.RequestRemoveEntity(c.sensor);
      }
    }
    if (!turn)
      return;
    if (c.onDrone)                       // the gimbal's motors
    {
      this->orders[c.link] = {tilt, pan, std::chrono::steady_clock::now()};
      this->Joint(c, "gimbal_pitch", tilt * GZ_PI / 180, _ecm);
      this->Joint(c, "gimbal_yaw", pan * GZ_PI / 180, _ecm);
      this->AskPx4(tilt, pan);
      return;
    }
    const math::Quaterniond want(0, -tilt * GZ_PI / 180, (90 - pan) * GZ_PI / 180);
    const math::Pose3d sensor = worldPose(c.sensor, _ecm), model = worldPose(c.model, _ecm);
    const math::Pose3d inModel = model.Inverse() * sensor;
    Model(c.model).SetWorldPoseCmd(_ecm, math::Pose3d(sensor.Pos(), want) * inModel.Inverse());
  }

  private: void Joint(const Cam &_c, const std::string &_axis, double _rad,
                      EntityComponentManager &_ecm)
  {
    const std::string t = "/model/" + _ecm.Component<components::Name>(_c.model)->Data() +
                          "/command/" + _axis;
    if (!this->jointPub.count(t))
      this->jointPub[t] = this->node.Advertise<msgs::Double>(t);
    msgs::Double m;
    m.set_data(_rad);
    this->jointPub[t].Publish(m);
  }

  /// Ask PX4 to point the gimbal: take control, point it, give control back (so QGroundControl and
  /// the scripts can use it too). Goes to PX4's MAVLink port for an onboard camera, which nothing else uses in
  /// simulation: 14280 + PX4 instance number (MODULE2_PX4_INSTANCE, normally 0).
  private: void AskPx4(double _tilt, double _pan) const
  {
    const char *inst = std::getenv("MODULE2_PX4_INSTANCE");
    const int number = inst ? std::atoi(inst) : 0;
    const int port = 14280 + number;
    const uint8_t target = static_cast<uint8_t>(number + 1);  // PX4's MAVLink system id
    std::thread([=]
    {
      const int fd = socket(AF_INET, SOCK_DGRAM, 0);
      if (fd < 0)
        return;
      sockaddr_in to{};
      to.sin_family = AF_INET;
      to.sin_port = htons(port);
      to.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
      auto send = [&](uint16_t _cmd, const std::array<float, 7> &_p)
      {
        const auto m = CommandLong(target, _cmd, _p);
        sendto(fd, m.data(), m.size(), 0, reinterpret_cast<sockaddr *>(&to), sizeof(to));
        std::this_thread::sleep_for(std::chrono::milliseconds(150));
      };
      const float nan = std::nanf("");
      const float tilt = static_cast<float>(_tilt), pan = static_cast<float>(_pan);
      send(1001, {kSys, kComp, -1, -1, 0, 0, 0});            // DO_GIMBAL_MANAGER_CONFIGURE: take control
      send(1000, {tilt, pan, nan, nan, 0, 0, 0});            // DO_GIMBAL_MANAGER_PITCHYAW
      send(1001, {-3, -3, -1, -1, 0, 0, 0});                 // release control
      close(fd);
    }).detach();
  }

  /// Who we are on MAVLink: a ground-station computer
  static constexpr uint8_t kSys = 254, kComp = 190;

  /// One MAVLink 2 COMMAND_LONG message.
  private: static std::vector<uint8_t> CommandLong(uint8_t _target, uint16_t _cmd,
                                                   const std::array<float, 7> &_p)
  {
    static std::atomic<uint8_t> seq{0};
    std::vector<uint8_t> m = {0xFD, 33, 0, 0, seq++, kSys, kComp, 76, 0, 0};
    m.resize(10 + 33);
    std::memcpy(&m[10], _p.data(), 28);
    std::memcpy(&m[38], &_cmd, 2);
    m[40] = _target;                                         // component 0 = any
    uint16_t crc = 0xFFFF;                                   // MAVLink checksum (X.25)
    auto add = [&crc](uint8_t _b)
    {
      uint8_t x = _b ^ static_cast<uint8_t>(crc & 0xFF);
      x ^= static_cast<uint8_t>(x << 4);
      crc = static_cast<uint16_t>((crc >> 8) ^ (x << 8) ^ (x << 3) ^ (x >> 4));
    };
    for (size_t i = 1; i < m.size(); ++i)
      add(m[i]);
    add(152);                                                // COMMAND_LONG's extra checksum byte
    m.push_back(crc & 0xFF);
    m.push_back(crc >> 8);
    return m;
  }

  /// The follow camera: a sensor on the drone's body that is moved so that it stays level behind the drone.
  private: void UpdateFollow(const UpdateInfo &_info, EntityComponentManager &_ecm)
  {
    if (this->drone == kNullEntity)
      return;
    const Entity base = Model(this->drone).LinkByName(_ecm, "base_link");
    if (base == kNullEntity)
      return;
    const math::Pose3d body = worldPose(base, _ecm);
    if (this->followed != this->drone)
    {
      this->followed = this->drone;
      this->followYaw = body.Rot().Yaw();
      // A world saved with "Expand include tags" already has it.
      if (_ecm.EntityByComponents(components::ParentEntity(base), components::Name(kFollowSensor)) != kNullEntity)
        return;
      sdf::Camera cam;
      cam.SetHorizontalFov(1.2);
      cam.SetImageWidth(1280);
      cam.SetImageHeight(720);
      cam.SetNearClip(0.1);
      cam.SetFarClip(2000);
      sdf::Sensor sensor;
      sensor.SetName(kFollowSensor);
      sensor.SetType(sdf::SensorType::CAMERA);
      sensor.SetTopic("/module2/camera/follow");
      sensor.SetUpdateRate(15);
      sensor.SetCameraSensor(cam);
      SdfEntityCreator creator(_ecm, *this->events);
      creator.SetParent(creator.CreateEntities(&sensor), base);
      return;
    }
    // Turn with the drone, but softly (about half a second behind).
    const double dt = std::min(std::chrono::duration<double>(_info.dt).count(), 0.1);
    math::Angle turn(body.Rot().Yaw() - this->followYaw);
    turn.Normalize();
    if (!_info.paused)
      this->followYaw += turn.Radian() * dt / 0.5;

    const FollowView &v = kFollowViews.at(this->followView);
    const math::Quaterniond heading(0, 0, this->followYaw);
    const math::Pose3d want(body.Pos() + heading * math::Vector3d(-v.back, 0, v.up),
                            math::Quaterniond(0, std::atan2(v.up, v.back), this->followYaw));
    // The 3D engine does not look at the position of a sensor again, so OnPreRender moves the camera.
    const auto cam = this->cams.find("follow");
    std::lock_guard<std::mutex> lock(this->mutex);
    this->sceneFollow = cam == this->cams.end() ? "" : cam->second.scene;
    this->followPose = body.Inverse() * want;
    this->followMarker = this->followView != "near";   // near: the ball would hide the drone
  }

  /// The bright ball above the drone, to find it in the pictures of the fixed cameras.
  private: void UpdateMarker(EntityComponentManager &_ecm)
  {
    if (this->drone != kNullEntity && !_ecm.HasEntity(this->drone))
      this->drone = this->marker = kNullEntity;
    if (this->drone == kNullEntity)
      _ecm.Each<components::Model, components::Name>(
        [&](const Entity &_e, const components::Model *, const components::Name *_n)
        {
          if (!isDrone(_n->Data()))
            return true;
          this->drone = _e;
          return false;
        });
    if (this->drone == kNullEntity || this->markerOn == (this->marker != kNullEntity))
      return;
    if (!this->markerOn)
    {
      _ecm.RequestRemoveEntity(this->marker);
      this->marker = kNullEntity;
      return;
    }
    const Entity base = Model(this->drone).LinkByName(_ecm, "base_link");
    if (base == kNullEntity)
      return;
    sdf::Sphere ball;
    ball.SetRadius(1.0);
    sdf::Geometry geom;
    geom.SetType(sdf::GeometryType::SPHERE);
    geom.SetSphereShape(ball);
    sdf::Material mat;
    const math::Color pink(1.0f, 0.0f, 0.6f);
    mat.SetAmbient(pink);
    mat.SetDiffuse(pink);
    mat.SetEmissive(pink);
    sdf::Visual vis;
    vis.SetName("module2_marker");
    vis.SetRawPose(math::Pose3d(0, 0, 2.5, 0, 0, 0));
    vis.SetGeom(geom);
    vis.SetMaterial(mat);
    vis.SetCastShadows(false);
    vis.SetVisibilityFlags(kMarkerBit);
    SdfEntityCreator creator(_ecm, *this->events);
    this->marker = creator.CreateEntities(&vis);
    creator.SetParent(this->marker, base);
  }
};
}  // namespace module2

GZ_ADD_PLUGIN(module2::Cameras, gz::sim::System, module2::Cameras::ISystemConfigure,
              module2::Cameras::ISystemPreUpdate, module2::Cameras::ISystemPostUpdate)
