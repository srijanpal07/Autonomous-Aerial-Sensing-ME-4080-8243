# "Cameras" panel for the Gazebo window (gz-gui 8, Qt 5).
# Part of plugins/CMakeLists.txt (build from there).
find_package(gz-gui8 REQUIRED)
find_package(gz-transport13 REQUIRED)
find_package(Qt5 COMPONENTS Core Quick QuickControls2 REQUIRED)
qt5_wrap_cpp(camera_moc Module2CameraPanel.hh)
qt5_add_resources(camera_rcc Module2CameraPanel.qrc)

add_library(Module2CameraPanel SHARED Module2CameraPanel.cc ${camera_moc} ${camera_rcc})
target_compile_options(Module2CameraPanel PRIVATE -Wall -Wextra)
target_link_libraries(Module2CameraPanel PRIVATE
  gz-gui8::gz-gui8 gz-transport13::gz-transport13 Qt5::Core Qt5::Quick Qt5::QuickControls2)
