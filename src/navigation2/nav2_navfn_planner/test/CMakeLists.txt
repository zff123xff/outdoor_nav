# Test dynamic parameters
ament_add_gtest(test_dynamic_parameters
  test_dynamic_parameters.cpp
)
ament_target_dependencies(test_dynamic_parameters
  ${dependencies}
)
target_link_libraries(test_dynamic_parameters
  ${library_name}
)

ament_add_gtest(test_rectangle_sweep test_rectangle_sweep.cpp)
target_include_directories(test_rectangle_sweep PRIVATE ../include)

ament_add_gtest(test_temporary_block test_temporary_block.cpp)
target_include_directories(test_temporary_block PRIVATE ../include)


ament_add_gtest(test_omni_astar test_omni_astar.cpp)
target_include_directories(test_omni_astar PRIVATE ../include)

add_executable(test_road_network test_road_network.cpp)
target_include_directories(test_road_network PRIVATE ../include)
add_test(NAME test_road_network COMMAND test_road_network)
