cmake_minimum_required(VERSION 3.5)
project(nav2_road_network_planner)

find_package(ament_cmake REQUIRED)
find_package(nav2_common REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_core REQUIRED)
find_package(pluginlib REQUIRED)
find_package(nav2_omni_astar_planner REQUIRED)

nav2_package()

include_directories(include)
set(library_name ${PROJECT_NAME})
set(dependencies
  rclcpp
  rclcpp_lifecycle
  nav2_util
  nav_msgs
  geometry_msgs
  tf2_ros
  nav2_costmap_2d
  nav2_core
  pluginlib
  nav2_omni_astar_planner
)

add_library(${library_name} SHARED
  src/road_network_planner.cpp
)
ament_target_dependencies(${library_name} ${dependencies})
pluginlib_export_plugin_description_file(nav2_core global_planner_plugin.xml)

install(TARGETS ${library_name}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)
install(FILES global_planner_plugin.xml DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
  add_executable(test_road_network test/test_road_network.cpp)
  ament_target_dependencies(test_road_network nav2_omni_astar_planner nav2_util)
  add_test(NAME test_road_network COMMAND test_road_network)
endif()

ament_export_include_directories(include)
ament_export_libraries(${library_name})
ament_export_dependencies(${dependencies})
ament_package()
