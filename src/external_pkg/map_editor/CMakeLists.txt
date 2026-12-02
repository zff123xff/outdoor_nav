cmake_minimum_required(VERSION 3.16)
project(map_editor LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)

find_package(QT NAMES Qt6 Qt5 REQUIRED COMPONENTS Widgets)
find_package(Qt${QT_VERSION_MAJOR} REQUIRED COMPONENTS Widgets)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Threads REQUIRED)

add_executable(map_edit
  src/main.cpp
  src/MainWindow.cpp
  src/MapEditorView.cpp
  src/pgm_io.cpp
  src/map_yaml.cpp
  src/ros_map_bridge.cpp
  include/MainWindow.hpp
  include/MapEditorView.hpp
  include/ros_map_bridge.hpp
)

target_include_directories(map_edit PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_link_libraries(map_edit
  Qt${QT_VERSION_MAJOR}::Widgets
  Threads::Threads
)
ament_target_dependencies(map_edit rclcpp nav_msgs geometry_msgs rcl_interfaces tf2_ros)
install(TARGETS map_edit DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
ament_package()
