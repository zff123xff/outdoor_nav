cmake_minimum_required(VERSION 3.8)
project(outdoor_operator)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/CancelTask.srv"
  "srv/ListMaps.srv"
  "srv/LoadEditableMap.srv"
  "srv/LoadRoadNetwork.srv"
  "srv/EditRoadNetwork.srv"
  "srv/ManagerStatus.srv"
  "srv/SaveEditableMap.srv"
  "srv/SaveMap.srv"
  "srv/SaveRoadNetwork.srv"
  "srv/SendGoal.srv"
  "srv/SendGpsGoal.srv"
  "srv/SendGpsTask.srv"
  "srv/GpsPoints.srv"
  "srv/SetInitialPose.srv"
  "srv/StartAreaSearch.srv"
  "srv/StartMode.srv"
  "srv/StopMode.srv"
  "srv/PreviewMap.srv"
  DEPENDENCIES nav_msgs geometry_msgs)
install(PROGRAMS scripts/telemetry_bridge.py scripts/robot_manager.py scripts/static_tf_cache.py scripts/external_navigation_cleanup.py DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/map_store.py scripts/cloud_utils.py scripts/contracts.py scripts/typed_api.py scripts/map_preview.py scripts/owned_launch.py scripts/road_network_io.py scripts/road_network_editor.py scripts/road_network_viz.py scripts/gps_points_store.py scripts/gps_points_viz.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
ament_export_dependencies(rosidl_default_runtime)
ament_package()
