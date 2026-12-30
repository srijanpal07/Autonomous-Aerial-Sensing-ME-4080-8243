# Title of the live camera windows (gz-gui 8, Qt 5).
# Part of plugins/CMakeLists.txt (build from there).
find_package(gz-gui8 REQUIRED)
find_package(Qt5 COMPONENTS Core Quick QuickControls2 REQUIRED)
qt5_wrap_cpp(title_moc Module2WindowTitle.hh)
qt5_add_resources(title_rcc Module2WindowTitle.qrc)

add_library(Module2WindowTitle SHARED Module2WindowTitle.cc ${title_moc} ${title_rcc})
target_compile_options(Module2WindowTitle PRIVATE -Wall -Wextra)
target_link_libraries(Module2WindowTitle PRIVATE
  gz-gui8::gz-gui8 Qt5::Core Qt5::Quick Qt5::QuickControls2)
