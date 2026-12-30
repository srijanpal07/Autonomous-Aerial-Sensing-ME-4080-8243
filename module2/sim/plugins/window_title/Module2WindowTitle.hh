/*
 * Module 2 – title of a Gazebo window. Gazebo calls every "gz gui" window "Gazebo GUI" and has no setting
 * for it. This plugin shows nothing; it only sets the title from <window_title> in the window's config
 * file (gui/camera_view.config).
 */
#ifndef MODULE2_WINDOW_TITLE_HH_
#define MODULE2_WINDOW_TITLE_HH_

#include <gz/gui/Plugin.hh>

namespace module2
{
class WindowTitle : public gz::gui::Plugin
{
  Q_OBJECT
public:
  void LoadConfig(const tinyxml2::XMLElement *_pluginElem) override;
};
}  // namespace module2

#endif
