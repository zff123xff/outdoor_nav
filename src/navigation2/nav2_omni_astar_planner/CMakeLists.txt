cmake_minimum_required(VERSION 3.5)
project(nav2_omni_astar_planner)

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

nav2_package()

include_directories(include)
set(library_name ${PROJECT_NAME})
set(core_library ${PROJECT_NAME}_core)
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
)

# Export the implementation library, not the plugin registration library.
# RoadNetworkPlanner links the core without loading a second plugin through
# its ELF dependencies (pluginlib owns the plugin library lifetimes).
add_library(${core_library} SHARED src/se2_planner.cpp)
ament_target_dependencies(${core_library} ${dependencies})

add_library(${library_name} SHARED src/omni_astar_planner.cpp)
ament_target_dependencies(${library_name} ${dependencies})
target_link_libraries(${library_name} ${core_library})
pluginlib_export_plugin_description_file(nav2_core global_planner_plugin.xml)

install(TARGETS ${library_name} ${core_library}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)
install(FILES global_planner_plugin.xml DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_omni_astar test/test_omni_astar.cpp)
  ament_target_dependencies(test_omni_astar nav2_util)
endif()

ament_export_include_directories(include)
ament_export_libraries(${core_library})
ament_export_dependencies(${dependencies})
ament_package()
