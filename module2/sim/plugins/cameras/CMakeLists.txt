# Cameras (live settings, drone marker) and parts that attach to the drone:
# two Gazebo Harmonic (gz-sim 8) system plugins. Part of plugins/CMakeLists.txt (build from there).
find_package(gz-sim8 REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)
find_package(gz-transport13 REQUIRED)
find_package(gz-rendering8 REQUIRED)

add_library(module2_cameras SHARED Cameras.cc)
target_compile_options(module2_cameras PRIVATE -Wall -Wextra)
target_link_libraries(module2_cameras PRIVATE
  gz-sim8::gz-sim8 gz-plugin2::register gz-transport13::gz-transport13 gz-rendering8::gz-rendering8)

add_library(module2_attach SHARED Attach.cc)
target_compile_options(module2_attach PRIVATE -Wall -Wextra)
target_link_libraries(module2_attach PRIVATE gz-sim8::gz-sim8 gz-plugin2::register)
