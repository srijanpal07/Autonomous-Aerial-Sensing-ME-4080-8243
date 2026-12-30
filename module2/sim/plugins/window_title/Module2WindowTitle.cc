#include "Module2WindowTitle.hh"

#include <QQuickWindow>

#include <gz/gui/Application.hh>
#include <gz/gui/MainWindow.hh>
#include <gz/plugin/Register.hh>

namespace module2
{
void WindowTitle::LoadConfig(const tinyxml2::XMLElement *_pluginElem)
{
  const auto *elem = _pluginElem ? _pluginElem->FirstChildElement("window_title") : nullptr;
  auto *win = gz::gui::App()->findChild<gz::gui::MainWindow *>();
  if (elem && elem->GetText() && win && win->QuickWindow())
    win->QuickWindow()->setTitle(QString::fromUtf8(elem->GetText()));
}
}  // namespace module2

GZ_ADD_PLUGIN(module2::WindowTitle, gz::gui::Plugin)
