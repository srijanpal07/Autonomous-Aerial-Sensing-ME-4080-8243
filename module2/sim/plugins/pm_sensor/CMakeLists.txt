# Smoke settings + simulated PM sensor: Gazebo Harmonic (gz-sim 8) system plugin.
# Part of plugins/CMakeLists.txt (build from there).
find_package(gz-sim8 REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)
find_package(gz-transport13 REQUIRED)
find_package(gz-common5 REQUIRED COMPONENTS graphics)

add_library(module2_pm_sensor SHARED PmSensor.cc)
target_compile_options(module2_pm_sensor PRIVATE -Wall -Wextra)
target_link_libraries(module2_pm_sensor PRIVATE
  gz-sim8::gz-sim8 gz-plugin2::register gz-transport13::gz-transport13 gz-common5::graphics)
