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
  "srv/ManagerStatus.srv"
  "srv/SaveEditableMap.srv"
  "srv/SaveMap.srv"
  "srv/SaveRoadNetwork.srv"
  "srv/SendGoal.srv"
  "srv/SendGpsGoal.srv"
  "srv/SetInitialPose.srv"
  "srv/StartAreaSearch.srv"
  "srv/StartMode.srv"
  "srv/StopMode.srv"
  "srv/PreviewMap.srv"
  "srv/UpdateKeepoutMask.srv"
  DEPENDENCIES nav_msgs geometry_msgs)
install(PROGRAMS scripts/telemetry_bridge.py scripts/robot_manager.py
        scripts/runtime_keepout_manager.py DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/map_store.py scripts/cloud_utils.py scripts/contracts.py scripts/typed_api.py scripts/map_preview.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
ament_export_dependencies(rosidl_default_runtime)
ament_package()
