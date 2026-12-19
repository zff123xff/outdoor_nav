cmake_minimum_required(VERSION 3.5)
project(teb_local_planner)

# Set to Release in order to speed up the program significantly
set(CMAKE_BUILD_TYPE Release) #None, Debug, Release, RelWithDebInfo, MinSizeRel

# Shared project planar frame utility requires C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

#if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
#  add_compile_options(-Wall -Wextra -Wpedantic)
#endif()

## Find catkin macros and libraries
find_package(ament_cmake REQUIRED)
find_package(costmap_converter_msgs REQUIRED)
find_package(nav_2d_utils REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)
#find_package(interactive_markers REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(std_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(teb_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

message(STATUS "System: ${CMAKE_SYSTEM}")
## System dependencies are found with CMake's conventions
SET(CMAKE_MODULE_PATH ${CMAKE_MODULE_PATH} ${PROJECT_SOURCE_DIR}/cmake_modules)
message(STATUS "${CMAKE_MODULE_PATH}")
find_package(SUITESPARSE REQUIRED)
find_package(G2O REQUIRED)
find_package(Boost REQUIRED)
find_package(Threads REQUIRED)

find_package(Eigen3 REQUIRED)
set(EXTERNAL_INCLUDE_DIRS ${SUITESPARSE_INCLUDE_DIRS} ${G2O_INCLUDE_DIR})
set(EXTERNAL_LIBS ${Boost_LIBRARIES} ${SUITESPARSE_LIBRARIES} ${G2O_LIBRARIES})

###########
## Build ##
###########

include_directories(
  include
  ${Boost_INCLUDE_DIRS}
  ${EXTERNAL_INCLUDE_DIRS}
)

## Build the teb_local_planner library

add_library(teb_local_planner SHARED
   src/timed_elastic_band.cpp
   src/optimal_planner.cpp
   src/obstacles.cpp
   src/visualization.cpp
   src/recovery_behaviors.cpp
   src/teb_config.cpp
   src/homotopy_class_planner.cpp
   src/teb_local_planner_ros.cpp
   src/graph_search.cpp
)

set(ament_dependencies
    costmap_converter_msgs
    nav_2d_utils
    nav2_core
    nav2_costmap_2d
    nav2_util
    geometry_msgs
    nav_msgs
    rclcpp
    rclcpp_action
    rclcpp_lifecycle
    std_msgs
    pluginlib
    teb_msgs
    tf2
    tf2_eigen
    tf2_geometry_msgs
    tf2_ros
    visualization_msgs
    builtin_interfaces
)
ament_target_dependencies(teb_local_planner
   ${ament_dependencies}
)
target_link_libraries(teb_local_planner
   ${EXTERNAL_LIBS} Eigen3::Eigen Threads::Threads
)

target_compile_definitions(teb_local_planner PUBLIC "PLUGINLIB__DISABLE_BOOST_FUNCTIONS")


#############
## Install ##
#############

## Mark executables and/or libraries for installation
install(TARGETS teb_local_planner
   DESTINATION lib
)

## Mark cpp header files for installation
install(DIRECTORY include/
   DESTINATION include/
)

## Mark other files for installation (e.g. launch and bag files, etc.)
install(FILES
  teb_local_planner_plugin.xml
  DESTINATION share
  )

install(FILES LICENSE DESTINATION share/${PROJECT_NAME})

ament_export_include_directories(include)
ament_export_libraries(teb_local_planner)
ament_export_dependencies(${ament_dependencies})
pluginlib_export_plugin_description_file(nav2_core teb_local_planner_plugin.xml)

#############
## Testing ##
#############

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_latest_visual_batch test/test_latest_visual_batch.cpp)
  target_include_directories(test_latest_visual_batch PRIVATE include)
  target_link_libraries(test_latest_visual_batch Threads::Threads)
  ament_add_gtest(test_collision_feedback test/test_collision_feedback.cpp)
  target_include_directories(test_collision_feedback PRIVATE include)
  ament_add_gtest(test_collision_horizon test/test_collision_horizon.cpp)
  target_include_directories(test_collision_horizon PRIVATE include)
  ament_add_gtest(test_omni_teb_seed test/test_omni_teb_seed.cpp)
  ament_target_dependencies(test_omni_teb_seed ${ament_dependencies})
  target_link_libraries(test_omni_teb_seed teb_local_planner ${EXTERNAL_LIBS} Eigen3::Eigen)
  ament_add_gtest(test_rotation_window test/test_rotation_window.cpp)
  target_include_directories(test_rotation_window PRIVATE include)
  ament_add_gtest(test_heading_alignment test/test_heading_alignment.cpp)
  target_include_directories(test_heading_alignment PRIVATE include)
  ament_add_gtest(test_segment_obstacle_edge test/test_segment_obstacle_edge.cpp)
  ament_target_dependencies(test_segment_obstacle_edge ${ament_dependencies})
  target_link_libraries(test_segment_obstacle_edge teb_local_planner ${EXTERNAL_LIBS} Eigen3::Eigen)
  ament_add_gtest(test_segment_association test/test_segment_association.cpp)
  target_include_directories(test_segment_association PRIVATE include)
  ament_add_gtest(test_winding_signature test/test_winding_signature.cpp)
  target_include_directories(test_winding_signature PRIVATE include)
  ament_add_gtest(test_segment_sampling test/test_segment_sampling.cpp)
  target_include_directories(test_segment_sampling PRIVATE include)
  ament_add_gtest(test_lethal_geometry test/test_lethal_geometry.cpp)
  target_include_directories(test_lethal_geometry PRIVATE include)
  ament_add_gtest(test_lethal_footprint test/test_lethal_footprint.cpp)
  target_include_directories(test_lethal_footprint PRIVATE include)
  ament_target_dependencies(test_lethal_footprint nav2_costmap_2d geometry_msgs)
endif()

ament_package()

