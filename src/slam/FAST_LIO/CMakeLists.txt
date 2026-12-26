cmake_minimum_required(VERSION 3.8)
project(fast_lio)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(CMAKE_CXX_FLAGS "-O3")

add_definitions(-DROOT_DIR=\"${CMAKE_CURRENT_SOURCE_DIR}/\")

set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -fexceptions")
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -pthread -fexceptions")
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

message("Current CPU archtecture: ${CMAKE_SYSTEM_PROCESSOR}")

if(CMAKE_SYSTEM_PROCESSOR MATCHES "(x86)|(X86)|(amd64)|(AMD64)")
  include(ProcessorCount)
  ProcessorCount(N)
  message("Processer number:  ${N}")

  if(N GREATER 4)
    add_definitions(-DMP_EN)
    add_definitions(-DMP_PROC_NUM=3)
    message("core for MP: 3")
  elseif(N GREATER 3)
    add_definitions(-DMP_EN)
    add_definitions(-DMP_PROC_NUM=2)
    message("core for MP: 2")
  else()
    add_definitions(-DMP_PROC_NUM=1)
  endif()
else()
  add_definitions(-DMP_PROC_NUM=1)
endif()

find_package(OpenMP QUIET)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS}   ${OpenMP_C_FLAGS}")

find_package(PythonLibs REQUIRED)
find_path(MATPLOTLIB_CPP_INCLUDE_DIRS "matplotlibcpp.h")

# ROS dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(livox_ros_driver2 REQUIRED)
find_package(rosidl_default_generators REQUIRED)

set(dependencies
  rclcpp
  rclcpp_components
  geometry_msgs
  nav_msgs
  sensor_msgs
  std_msgs
  std_srvs
  visualization_msgs
  pcl_ros
  pcl_conversions
  livox_ros_driver2
)

# Thirdparty libraries
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io)

message(Eigen: ${EIGEN3_INCLUDE_DIR})
message(STATUS "PCL: ${PCL_INCLUDE_DIRS}")

set(msg_files
  "msg/Pose6D.msg"
  "msg/ImuPropagationSeed.msg"
)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${msg_files}
  DEPENDENCIES nav_msgs geometry_msgs
)
ament_export_dependencies(rosidl_default_runtime)

add_executable(fastlio_mapping src/laserMapping.cpp include/ikd-Tree/ikd_Tree.cpp src/preprocess.cpp)
target_include_directories(fastlio_mapping PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PCL_INCLUDE_DIRS}
)
target_link_libraries(fastlio_mapping ${PCL_LIBRARIES} ${PYTHON_LIBRARIES} Eigen3::Eigen)
target_include_directories(fastlio_mapping PRIVATE ${PYTHON_INCLUDE_DIRS})

list(APPEND EOL_LIST "foxy" "galactic" "eloquent" "dashing" "crystal")

# All consumers of Pose6D must depend on the generated C++ interfaces,
# not just add the generated include directory. Otherwise clean parallel
# builds can compile a test before pose6_d.hpp exists.
function(fast_lio_use_generated_interfaces target)
  add_dependencies(${target} ${PROJECT_NAME}__rosidl_generator_cpp)
  if("$ENV{ROS_DISTRO}" IN_LIST EOL_LIST)
    # Compatibility with older ROS 2 distributions.
    rosidl_target_interfaces(${target}
      ${PROJECT_NAME} "rosidl_typesupport_cpp")
  else()
    rosidl_get_typesupport_target(cpp_typesupport_target
      ${PROJECT_NAME} "rosidl_typesupport_cpp")
    target_link_libraries(${target} ${cpp_typesupport_target})
  endif()
endfunction()

fast_lio_use_generated_interfaces(fastlio_mapping)

ament_target_dependencies(fastlio_mapping ${dependencies})

# ---------------- Install --------------- #
install(TARGETS fastlio_mapping
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY config launch rviz
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  add_executable(geometry_observability test/geometry_observability.cpp)
  target_include_directories(geometry_observability PRIVATE include)
  target_link_libraries(geometry_observability Eigen3::Eigen)
  target_compile_options(geometry_observability PRIVATE -UNDEBUG)
  add_test(NAME geometry_observability COMMAND geometry_observability)

  enable_testing()
  add_executable(initial_odom_frame_test test/initial_odom_frame.cpp)
  target_include_directories(initial_odom_frame_test PRIVATE include)
  target_link_libraries(initial_odom_frame_test Eigen3::Eigen)
  target_compile_options(initial_odom_frame_test PRIVATE -UNDEBUG)
  add_test(NAME initial_odom_frame COMMAND initial_odom_frame_test)
  find_package(Threads REQUIRED)
  add_executable(scheduler_mailbox_test test/scheduler_mailbox.cpp)
  target_include_directories(scheduler_mailbox_test PRIVATE include)
  target_link_libraries(scheduler_mailbox_test Threads::Threads)
  target_compile_options(scheduler_mailbox_test PRIVATE -UNDEBUG)
  add_test(NAME scheduler_mailbox COMMAND scheduler_mailbox_test)
  add_executable(latest_worker_test test/latest_worker.cpp)
  target_include_directories(latest_worker_test PRIVATE include)
  target_link_libraries(latest_worker_test Threads::Threads)
  target_compile_options(latest_worker_test PRIVATE -UNDEBUG)
  add_test(NAME latest_worker COMMAND latest_worker_test)
  add_executable(lidar_backlog_test test/lidar_backlog.cpp)
  target_include_directories(lidar_backlog_test PRIVATE include)
  target_compile_options(lidar_backlog_test PRIVATE -UNDEBUG)
  add_test(NAME lidar_backlog COMMAND lidar_backlog_test)
  add_executable(fast_lio_state_validation_test test/fast_lio_state_validation.cpp)
  target_include_directories(fast_lio_state_validation_test PRIVATE include ${EIGEN3_INCLUDE_DIR})
  target_link_libraries(fast_lio_state_validation_test Eigen3::Eigen)
  add_test(NAME fast_lio_state_validation COMMAND fast_lio_state_validation_test)
  add_executable(imu_trajectory_history_test test/imu_trajectory_history.cpp)
  target_include_directories(imu_trajectory_history_test PRIVATE include ${EIGEN3_INCLUDE_DIR})
  target_link_libraries(imu_trajectory_history_test Eigen3::Eigen)
  add_test(NAME imu_trajectory_history COMMAND imu_trajectory_history_test)
  add_executable(mid360_timing_test test/mid360_timing.cpp src/preprocess.cpp)
  target_include_directories(mid360_timing_test PRIVATE src include
    ${PCL_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIR})
  target_link_libraries(mid360_timing_test ${PCL_LIBRARIES})
  fast_lio_use_generated_interfaces(mid360_timing_test)
  ament_target_dependencies(mid360_timing_test ${dependencies})
  add_test(NAME mid360_timing COMMAND mid360_timing_test)
  add_executable(recovery_watchdog_test test/recovery_watchdog.cpp)
  target_include_directories(recovery_watchdog_test PRIVATE include)
  add_test(NAME recovery_watchdog COMMAND recovery_watchdog_test)
  add_executable(recovery_data_test test/recovery_data.cpp)
  target_include_directories(recovery_data_test PRIVATE include)
  ament_target_dependencies(recovery_data_test ${dependencies})
  add_test(NAME recovery_data COMMAND recovery_data_test)
  add_executable(recovery_estimator_test test/recovery_estimator.cpp
    include/ikd-Tree/ikd_Tree.cpp)
  target_include_directories(recovery_estimator_test PRIVATE src include
    ${PCL_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIR})
  target_link_libraries(recovery_estimator_test ${PCL_LIBRARIES} Eigen3::Eigen)
  fast_lio_use_generated_interfaces(recovery_estimator_test)
  ament_target_dependencies(recovery_estimator_test ${dependencies})
  add_test(NAME recovery_estimator COMMAND recovery_estimator_test)
  add_executable(local_map_matcher_test test/local_map_matcher.cpp
    include/ikd-Tree/ikd_Tree.cpp)
  target_include_directories(local_map_matcher_test PRIVATE include
    ${PCL_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIR})
  target_link_libraries(local_map_matcher_test ${PCL_LIBRARIES} Eigen3::Eigen)
  target_compile_options(local_map_matcher_test PRIVATE -O0 -g -UNDEBUG)
  fast_lio_use_generated_interfaces(local_map_matcher_test)
  ament_target_dependencies(local_map_matcher_test ${dependencies})
  add_test(NAME local_map_matcher COMMAND local_map_matcher_test)
endif()

ament_package()
