# "Smoke and PM sensor" panel for the Gazebo window (gz-gui 8, Qt 5).
# Part of plugins/CMakeLists.txt (build from there).
find_package(gz-gui8 REQUIRED)
find_package(gz-transport13 REQUIRED)
find_package(Qt5 COMPONENTS Core Quick QuickControls2 Widgets REQUIRED)
qt5_wrap_cpp(panel_moc Module2SmokePanel.hh)
qt5_add_resources(panel_rcc Module2SmokePanel.qrc)

add_library(Module2SmokePanel SHARED Module2SmokePanel.cc ${panel_moc} ${panel_rcc})
target_compile_options(Module2SmokePanel PRIVATE -Wall -Wextra)
target_link_libraries(Module2SmokePanel PRIVATE
  gz-gui8::gz-gui8 gz-transport13::gz-transport13 Qt5::Core Qt5::Quick Qt5::QuickControls2 Qt5::Widgets)
