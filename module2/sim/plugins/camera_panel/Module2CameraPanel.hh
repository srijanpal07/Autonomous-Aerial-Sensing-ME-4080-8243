/*
 * Module 2 – "Cameras" panel for the Gazebo window: field of view, tilt, pan and picture size of
 * every camera in the world, and the drone marker. It only talks to plugins/cameras (Cameras.cc)
 * over /module2/cameras/state (in) and /module2/cameras/settings (out).
 */
#ifndef MODULE2_CAMERA_PANEL_HH_
#define MODULE2_CAMERA_PANEL_HH_

#include <gz/gui/Plugin.hh>
#include <gz/msgs/param.pb.h>
#include <gz/transport/Node.hh>

#include <QStringList>
#include <QVariantMap>

namespace module2
{
class CameraPanel : public gz::gui::Plugin
{
  Q_OBJECT
  /// Current settings by name ("top.fov_deg", ...)
  Q_PROPERTY(QVariantMap st READ St NOTIFY StChanged)
  /// Names of the cameras in the world ("drone", "side", "top")
  Q_PROPERTY(QStringList cameras READ Cameras NOTIFY CamerasChanged)

public:
  CameraPanel();
  ~CameraPanel() override;
  void LoadConfig(const tinyxml2::XMLElement *_pluginElem) override;
  QVariantMap St() const { return this->st; }
  QStringList Cameras() const { return this->cameras; }

  /// Change one setting.
  Q_INVOKABLE void set(const QString &_key, const QVariant &_value);

signals:
  void StChanged();
  void CamerasChanged();

private:
  void OnState(const gz::msgs::Param &_msg);

  gz::transport::Node node;
  gz::transport::Node::Publisher pub;
  QVariantMap st;
  QStringList cameras;
};
}  // namespace module2

#endif
