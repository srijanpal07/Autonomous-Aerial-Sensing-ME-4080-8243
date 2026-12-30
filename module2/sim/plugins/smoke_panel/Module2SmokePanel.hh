/*
 * Module 2 – "Smoke and PM sensor" panel for the Gazebo window.
 *
 * Shows every smoke / wind / PM-sensor setting of the smoke_plume world and changes them while
 * the simulation runs. It only talks to the smoke plugin (plugins/pm_sensor) over two topics:
 *   /module2/smoke/state     (in)  gz.msgs.Param: current settings + now.* values, twice a second
 *   /module2/smoke/settings  (out) gz.msgs.Param: the settings to change
 * Load / Save use the settings file (JSON, groups smoke / wind / pm_sensor), the same format
 * as config/smoke_defaults.json and ./module2 smoke load|save.
 */
#ifndef MODULE2_SMOKE_PANEL_HH_
#define MODULE2_SMOKE_PANEL_HH_

#include <gz/gui/Plugin.hh>
#include <gz/msgs/param.pb.h>
#include <gz/transport/Node.hh>

#include <QUrl>
#include <QVariantMap>

namespace module2
{
class SmokePanel : public gz::gui::Plugin
{
  Q_OBJECT
  /// Current settings and now.* values, by name ("smoke.flow_direction_deg", ...)
  Q_PROPERTY(QVariantMap st READ St NOTIFY StChanged)
  /// Number of state messages received (the panel shows "not connected" when it stops)
  Q_PROPERTY(int count READ Count NOTIFY StChanged)
  Q_PROPERTY(QString status READ Status NOTIFY StatusChanged)

public:
  SmokePanel();
  ~SmokePanel() override;
  void LoadConfig(const tinyxml2::XMLElement *_pluginElem) override;

  QVariantMap St() const { return this->st; }
  int Count() const { return this->count; }
  QString Status() const { return this->status; }

  /// Change one setting.
  Q_INVOKABLE void set(const QString &_key, const QVariant &_value);
  /// All settings back to the world's defaults.
  Q_INVOKABLE void reset();
  /// Defaults, then every setting in the file. Unknown names are listed in the status.
  Q_INVOKABLE void loadFile(const QUrl &_url);
  /// Write all current settings to a file.
  Q_INVOKABLE void saveFile(const QUrl &_url);
  /// Open a file dialog in the settings folder, then load the chosen file.
  Q_INVOKABLE void pickLoad();
  /// Open a save dialog in the settings folder, then save to the chosen file.
  Q_INVOKABLE void pickSave();

private:
  /// Folder the dialogs open in (module2/sim/config when started by ./module2).
  QString Folder() const;

signals:
  void StChanged();
  void StatusChanged();

private:
  void OnState(const gz::msgs::Param &_msg);
  void Send(const QVariantMap &_values, bool _reset);
  void SetStatus(const QString &_s);

  gz::transport::Node node;
  gz::transport::Node::Publisher pub;
  QVariantMap st;
  int count = 0;
  QString status;
};
}  // namespace module2

#endif
