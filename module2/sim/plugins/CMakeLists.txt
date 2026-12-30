# Module 2 Gazebo plugins (Gazebo Harmonic). Built by ./module2 (or by hand, in module2/sim):
#   cmake -S plugins -B build/plugins && cmake --build build/plugins
# Output in build/plugins/lib (./module2 adds it to GZ_SIM_SYSTEM_PLUGIN_PATH and GZ_GUI_PLUGIN_PATH):
#   libmodule2_pm_sensor.so   system on the smoke plume model: smoke settings + PM sensor
#   libModule2SmokePanel.so   Gazebo window panel "Smoke and PM sensor"
#   libmodule2_cameras.so     system for every world: live camera settings, drone marker
#   libModule2CameraPanel.so  Gazebo window panel "Cameras"
#   libModule2WindowTitle.so  gives the window of ./module2 view_camera its own title
#   libmodule2_attach.so      system for every world: fixes parts from the Model library to the drone
cmake_minimum_required(VERSION 3.16)
project(module2_plugins LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)

add_subdirectory(pm_sensor)
add_subdirectory(smoke_panel)
add_subdirectory(cameras)
add_subdirectory(camera_panel)
add_subdirectory(window_title)
