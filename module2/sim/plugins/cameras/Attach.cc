/*
 * Module 2 – attach a part to the drone.
 *
 * Put a part from the Model library anywhere in the scene: this plugin moves it to its place on
 * the drone (first model whose name starts with x500 or class_quad) and fixes it there with a rigid joint.
 * PX4 sends the camera angles to the drone's own name; for a gimbal that was attached they are passed on to it.
 * Loaded for every world by config/server.config.
 */
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/msgs/double.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/DetachableJoint.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/transport/Node.hh>

namespace module2
{
using namespace gz;
using namespace gz::sim;

/// A part we know: model name (or its start), the link that is fixed to the drone, the position of
/// the model on an x500 (x forward, y left, z up, m; then roll, pitch, yaw), and the name of the
/// mark that gives the position on other drones (models/class_quad has these marks).
struct Part
{
  std::string model, link;
  math::Pose3d onX500;
  std::string mark;
};

static bool isDrone(const std::string &_name)
{
  return _name.rfind("x500", 0) == 0 || _name.rfind("class_quad", 0) == 0;
}

static const std::vector<Part> kParts = {
  // the PM sensor; PX4's gimbal with camera, at the place it has on x500_gimbal
  {"module2_pm_sensor", "link", math::Pose3d(-0.02, 0, 0.115, 0, 0, 0), "pm_sensor_place"},    // under the body, behind the gimbal
  {"gimbal", "cgo3_mount_link", math::Pose3d(0, 0, 0.26, 0, 0, GZ_PI), "gimbal_place"},
};

/// Where the part belongs, in the world
static math::Pose3d place(const Part &_part, Entity _drone, const EntityComponentManager &_ecm)
{
  const Entity base = Model(_drone).LinkByName(_ecm, "base_link");
  const Entity mark = _ecm.EntityByComponents(components::Name(_part.mark), components::ParentEntity(base));
  if (mark != kNullEntity)
    return worldPose(mark, _ecm);
  return worldPose(_drone, _ecm) * _part.onX500;
}

class Attach : public System, public ISystemPreUpdate
{
  /// Parts being attached: 1 = moved to the drone, 2 = fixed
  std::map<Entity, int> state;

  /// The joint of each fixed part, and the drone it is fixed to
  struct Fixed { Entity joint, drone; };
  std::map<Entity, Fixed> fixed;

  /// Topics with PX4's camera angles that are passed on to an attached gimbal
  transport::Node node;
  std::map<Entity, std::vector<std::string>> passedOn;

  void PassOnAngles(Entity _gimbal, Entity _drone, const EntityComponentManager &_ecm)
  {
    const auto topic = [&](Entity _model, const std::string &_axis)
    {
      return "/model/" + _ecm.Component<components::Name>(_model)->Data() + "/command/gimbal_" + _axis;
    };
    for (const std::string axis : {"roll", "pitch", "yaw"})
    {
      auto pub = this->node.Advertise<msgs::Double>(topic(_gimbal, axis));
      const std::string from = topic(_drone, axis);
      std::function<void(const msgs::Double &)> send = [pub](const msgs::Double &_m) mutable { pub.Publish(_m); };
      this->node.Subscribe(from, send);
      this->passedOn[_gimbal].push_back(from);
    }
  }

  /// Part deleted: its joint goes too. Drone deleted: its parts go with it (Gazebo's physics
  /// crashes when a part that lost its drone is fixed to another one).
  void OnDeleted(Entity _e, EntityComponentManager &_ecm)
  {
    for (auto it = this->fixed.begin(); it != this->fixed.end();)
    {
      if (it->first == _e || it->second.drone == _e)
      {
        _ecm.RequestRemoveEntity(it->second.joint);
        if (it->first != _e)
          _ecm.RequestRemoveEntity(it->first);
        for (const std::string &topic : this->passedOn[it->first])
          this->node.Unsubscribe(topic);
        this->passedOn.erase(it->first);
        it = this->fixed.erase(it);
      }
      else
        ++it;
    }
    this->state.erase(_e);
  }

  public: void PreUpdate(const UpdateInfo &, EntityComponentManager &_ecm) override
  {
    std::vector<Entity> deleted;
    _ecm.EachRemoved<components::Model>([&](const Entity &_e, const components::Model *)
      { deleted.push_back(_e); return true; });
    for (const Entity e : deleted)
      this->OnDeleted(e, _ecm);

    Entity drone = kNullEntity;
    std::vector<std::pair<Entity, const Part *>> todo;
    _ecm.Each<components::Model, components::Name, components::ParentEntity>(
      [&](const Entity &_e, const components::Model *, const components::Name *_n,
          const components::ParentEntity *_p)
      {
        if (_p->Data() != worldEntity(_ecm))
          return true;                                       // part of another model
        for (const Entity d : deleted)
          if (d == _e)
            return true;                                     // being deleted right now
        const std::string &n = _n->Data();
        if (drone == kNullEntity && isDrone(n))
          drone = _e;
        for (const auto &part : kParts)
          if (n.rfind(part.model, 0) == 0 && this->state[_e] < 2)
            todo.emplace_back(_e, &part);
        return true;
      });
    if (drone == kNullEntity)
      return;
    for (auto &[e, part] : todo)
    {
      Model m(e);
      int &s = this->state[e];
      if (s == 0)                                            // first move it into place ...
      {
        m.SetWorldPoseCmd(_ecm, place(*part, drone, _ecm));
        s = 1;
        continue;
      }
      const Entity base = Model(drone).LinkByName(_ecm, "base_link");
      const Entity link = m.LinkByName(_ecm, part->link);
      if (base == kNullEntity || link == kNullEntity)
        continue;
      const Entity joint = _ecm.CreateEntity();              // ... then fix it there
      _ecm.CreateComponent(joint, components::DetachableJoint({base, link, "fixed"}));
      this->fixed[e] = {joint, drone};
      if (part->model == "gimbal")
        this->PassOnAngles(e, drone, _ecm);
      s = 2;
      gzmsg << "[module2 attach] '" << part->model << "' fixed to the drone\n";
    }
  }
};
}  // namespace module2

GZ_ADD_PLUGIN(module2::Attach, gz::sim::System, module2::Attach::ISystemPreUpdate)
