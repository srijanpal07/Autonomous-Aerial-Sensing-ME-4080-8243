#include "Module2SmokePanel.hh"

#include <QDir>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QJsonDocument>
#include <QJsonObject>
#include <QMetaObject>

#include <gz/common/Console.hh>
#include <gz/plugin/Register.hh>

namespace module2
{
SmokePanel::SmokePanel() = default;
SmokePanel::~SmokePanel() = default;

void SmokePanel::LoadConfig(const tinyxml2::XMLElement *)
{
  if (this->title.empty())
    this->title = "Smoke and PM sensor";
  this->pub = this->node.Advertise<gz::msgs::Param>("/module2/smoke/settings");
  this->node.Subscribe("/module2/smoke/state", &SmokePanel::OnState, this);
}

void SmokePanel::OnState(const gz::msgs::Param &_msg)
{
  QVariantMap m;
  for (const auto &[key, a] : _msg.params())
  {
    const QString k = QString::fromStdString(key);
    switch (a.type())
    {
      case gz::msgs::Any::DOUBLE: m[k] = a.double_value(); break;
      case gz::msgs::Any::INT32: m[k] = a.int_value(); break;
      case gz::msgs::Any::BOOLEAN: m[k] = a.bool_value(); break;
      case gz::msgs::Any::STRING: m[k] = QString::fromStdString(a.string_value()); break;
      default: break;
    }
  }
  // transport thread -> GUI thread
  QMetaObject::invokeMethod(this, [this, m]() {
    this->st = m;
    ++this->count;
    emit this->StChanged();
  }, Qt::QueuedConnection);
}

void SmokePanel::Send(const QVariantMap &_values, bool _reset)
{
  gz::msgs::Param msg;
  auto &p = *msg.mutable_params();
  if (_reset)
  {
    p["reset"].set_type(gz::msgs::Any::BOOLEAN);
    p["reset"].set_bool_value(true);
  }
  for (auto it = _values.begin(); it != _values.end(); ++it)
  {
    const std::string k = it.key().toStdString();
    const QVariant &v = it.value();
    if (v.userType() == QMetaType::Bool)
    {
      p[k].set_type(gz::msgs::Any::BOOLEAN);
      p[k].set_bool_value(v.toBool());
    }
    else if (v.userType() == QMetaType::QString)
    {
      p[k].set_type(gz::msgs::Any::STRING);
      p[k].set_string_value(v.toString().toStdString());
    }
    else
    {
      bool ok = false;
      const double d = v.toDouble(&ok);
      if (!ok)
        continue;
      p[k].set_type(gz::msgs::Any::DOUBLE);
      p[k].set_double_value(d);
    }
  }
  this->pub.Publish(msg);
}

void SmokePanel::set(const QString &_key, const QVariant &_value)
{
  QVariantMap m;
  m[_key] = _value;
  this->Send(m, false);
}

void SmokePanel::reset()
{
  this->Send({}, true);
  this->SetStatus("All settings back to the defaults.");
}

void SmokePanel::loadFile(const QUrl &_url)
{
  const QString path = _url.isLocalFile() ? _url.toLocalFile() : _url.toString();
  QFile f(path);
  if (!f.open(QIODevice::ReadOnly))
  {
    this->SetStatus("Could not open " + path);
    return;
  }
  QJsonParseError err;
  const QJsonDocument doc = QJsonDocument::fromJson(f.readAll(), &err);
  if (!doc.isObject())
  {
    this->SetStatus(QFileInfo(path).fileName() + " is not a settings file: " + err.errorString());
    return;
  }
  QVariantMap values;
  QStringList unknown;
  const QJsonObject root = doc.object();
  for (auto g = root.begin(); g != root.end(); ++g)
  {
    if (g.key().startsWith('_'))
      continue;                                   // "_comment" etc.
    if (!g.value().isObject())
    {
      unknown << g.key();
      continue;
    }
    const QJsonObject grp = g.value().toObject();
    for (auto s = grp.begin(); s != grp.end(); ++s)
    {
      if (s.key().startsWith('_'))
        continue;
      const QString key = g.key() + "." + s.key();
      if (!this->st.isEmpty() && (!this->st.contains(key) || key.startsWith("now.")))
      {
        unknown << key;
        continue;
      }
      values[key] = s.value().toVariant();
    }
  }
  this->Send(values, true);
  QString msg = "Loaded " + QFileInfo(path).fileName() + " (" + QString::number(values.size()) +
                " settings; the rest are defaults).";
  if (!unknown.isEmpty())
    msg += " Not recognised: " + unknown.join(", ") + ".";
  this->SetStatus(msg);
}

void SmokePanel::saveFile(const QUrl &_url)
{
  QString path = _url.isLocalFile() ? _url.toLocalFile() : _url.toString();
  if (!path.endsWith(".json"))
    path += ".json";
  if (this->st.isEmpty())
  {
    this->SetStatus("Nothing to save: no smoke plume is running.");
    return;
  }
  QJsonObject root;
  root["_comment"] = "Module 2 smoke and PM sensor settings. Load in Gazebo (panel Smoke and PM "
                     "sensor > Load) or with ./module2 smoke load FILE. Settings left out = defaults.";
  QMap<QString, QJsonObject> groups;
  for (auto it = this->st.begin(); it != this->st.end(); ++it)
  {
    const int dot = it.key().indexOf('.');
    const QString g = it.key().left(dot), name = it.key().mid(dot + 1);
    if (g == "now")
      continue;
    groups[g][name] = QJsonValue::fromVariant(it.value());
  }
  for (const QString g : {"smoke", "wind", "pm_sensor"})
    if (groups.contains(g))
      root[g] = groups[g];
  QFile f(path);
  if (!f.open(QIODevice::WriteOnly | QIODevice::Truncate))
  {
    this->SetStatus("Could not write " + path);
    return;
  }
  f.write(QJsonDocument(root).toJson(QJsonDocument::Indented));
  this->SetStatus("Saved " + QFileInfo(path).fileName());
}

QString SmokePanel::Folder() const
{
  const QByteArray sim = qgetenv("MODULE2_SIM");
  const QString dir = QString::fromUtf8(sim) + "/config";
  return (!sim.isEmpty() && QDir(dir).exists()) ? dir : QDir::homePath();
}

// QtQuick FileDialog ignores its start folder inside Gazebo (it opens the
// working directory), so the dialogs are opened from C++ instead.
void SmokePanel::pickLoad()
{
  const QString path = QFileDialog::getOpenFileName(nullptr,
      "Load smoke and PM sensor settings", this->Folder(),
      "Settings (*.json);;All files (*)");
  if (!path.isEmpty())
    this->loadFile(QUrl::fromLocalFile(path));
}

void SmokePanel::pickSave()
{
  const QString path = QFileDialog::getSaveFileName(nullptr,
      "Save smoke and PM sensor settings", this->Folder() + "/my_settings.json",
      "Settings (*.json)");
  if (!path.isEmpty())
    this->saveFile(QUrl::fromLocalFile(path));
}

void SmokePanel::SetStatus(const QString &_s)
{
  this->status = _s;
  emit this->StatusChanged();
}
}  // namespace module2

GZ_ADD_PLUGIN(module2::SmokePanel, gz::gui::Plugin)
