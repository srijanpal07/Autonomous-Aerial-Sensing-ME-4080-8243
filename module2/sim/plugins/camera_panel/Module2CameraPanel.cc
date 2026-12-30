#include "Module2CameraPanel.hh"

#include <QMetaObject>

#include <gz/plugin/Register.hh>

namespace module2
{
CameraPanel::CameraPanel() = default;
CameraPanel::~CameraPanel() = default;

void CameraPanel::LoadConfig(const tinyxml2::XMLElement *)
{
  if (this->title.empty())
    this->title = "Cameras";
  this->pub = this->node.Advertise<gz::msgs::Param>("/module2/cameras/settings");
  this->node.Subscribe("/module2/cameras/state", &CameraPanel::OnState, this);
}

void CameraPanel::OnState(const gz::msgs::Param &_msg)
{
  QVariantMap m;
  QStringList names;
  for (const auto &[key, a] : _msg.params())
  {
    const QString k = QString::fromStdString(key);
    if (a.type() == gz::msgs::Any::DOUBLE)
      m[k] = a.double_value();
    else if (a.type() == gz::msgs::Any::BOOLEAN)
      m[k] = a.bool_value();
    else if (a.type() == gz::msgs::Any::STRING)
      m[k] = QString::fromStdString(a.string_value());
    if (k.endsWith(".topic"))
      names << k.left(k.size() - 6);
  }
  names.sort();
  // transport thread -> GUI thread
  QMetaObject::invokeMethod(this, [this, m, names]() {
    this->st = m;
    if (names != this->cameras)
    {
      this->cameras = names;
      emit this->CamerasChanged();
    }
    emit this->StChanged();
  }, Qt::QueuedConnection);
}

void CameraPanel::set(const QString &_key, const QVariant &_value)
{
  gz::msgs::Param msg;
  auto &v = (*msg.mutable_params())[_key.toStdString()];
  if (_value.userType() == QMetaType::Bool)
  {
    v.set_type(gz::msgs::Any::BOOLEAN);
    v.set_bool_value(_value.toBool());
  }
  else if (_value.userType() == QMetaType::QString)
  {
    v.set_type(gz::msgs::Any::STRING);
    v.set_string_value(_value.toString().toStdString());
  }
  else
  {
    v.set_type(gz::msgs::Any::DOUBLE);
    v.set_double_value(_value.toDouble());
  }
  this->pub.Publish(msg);
}
}  // namespace module2

GZ_ADD_PLUGIN(module2::CameraPanel, gz::gui::Plugin)
