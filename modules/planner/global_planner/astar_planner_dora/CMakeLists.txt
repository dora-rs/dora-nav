project(astar_planner_dora)
# Global planner: A* with Nav2 NavFn costs on nav_costmap (footprint inflation, unknown blocked, scan obstacle layer),
# replanning, cancel; parameters from JSON (config/astar_planner_config.json = the original node's behaviour; a
# robot's file is rendered over it by tools/profile; tests/golden/ holds the rendered files of the robots in the tree).
find_package(yaml-cpp REQUIRED)
add_library(astar_planner_lib STATIC src/pose_guard.cpp src/planning_session.cpp src/map_set.cpp src/planner_config.cpp src/global_planner.cpp src/planner_core.cpp src/costmap_throttle.cpp)
set_target_properties(astar_planner_lib PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
target_include_directories(astar_planner_lib PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(astar_planner_lib PUBLIC yaml-cpp nav_costmap nlohmann_json::nlohmann_json)

add_executable(astar_planner_dora_node src/astar_planner_dora_node.cpp)
set_target_properties(astar_planner_dora_node PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
target_include_directories(astar_planner_dora_node PRIVATE ${DORA_INCLUDE_DIR})
target_compile_definitions(astar_planner_dora_node PRIVATE ASTAR_PLANNER_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(astar_planner_dora_node astar_planner_lib Threads::Threads ${DORA_NODE_API_LIB} dl rt)

enable_testing()
add_test(NAME no_ros_in_astar_planner_dora
    COMMAND sh -c "! grep -rnE '#include *[<\"](rclcpp|ros/|sensor_msgs|nav_msgs|geometry_msgs|tf2|nav2_)' ${CMAKE_CURRENT_SOURCE_DIR}/src")

find_package(GTest)
if(GTest_FOUND)
  include(GoogleTest)
  add_executable(test_astar_planner_dora test/test_planner.cpp)
  set_target_properties(test_astar_planner_dora PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
  target_compile_definitions(test_astar_planner_dora PRIVATE ASTAR_PLANNER_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
  target_link_libraries(test_astar_planner_dora astar_planner_lib GTest::gtest_main)
  gtest_discover_tests(test_astar_planner_dora)
endif()

add_executable(astar_demo EXCLUDE_FROM_ALL ../../../../apps/astar_global_planning/demo.cpp)
target_compile_features(astar_demo PRIVATE cxx_std_17)
target_include_directories(astar_demo PRIVATE ${DORA_INCLUDE_DIR})
target_link_libraries(astar_demo PRIVATE nlohmann_json::nlohmann_json Threads::Threads ${DORA_NODE_API_LIB} dl rt)
