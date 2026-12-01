project(hybrid_astar_dora)
# Global planner: hybrid A* for Ackermann vehicles (Reeds-Shepp from OMPL 1.7.0, hybrid-a-star from bmegli; see
# core/PROVENANCE.md). No ROS, no OMPL.
add_library(hybrid_astar_core STATIC core/reeds_shepp.cpp core/node_se2.cpp)
set_target_properties(hybrid_astar_core PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
target_include_directories(hybrid_astar_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/core)

# The planner on nav_costmap (src/hybrid_planner.h), when to plan (src/hybrid_core.h), JSON parameters
# (config/hybrid_astar_default.json); the costmap output's throttle is astar_planner's CostmapThrottle.
add_library(hybrid_astar_lib STATIC src/hybrid_config.cpp src/hybrid_planner.cpp src/hybrid_core.cpp)
set_target_properties(hybrid_astar_lib PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
target_include_directories(hybrid_astar_lib PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(hybrid_astar_lib PUBLIC hybrid_astar_core nav_costmap astar_planner_lib nlohmann_json::nlohmann_json)

# Same inputs / outputs as astar_planner_dora_node (the dataflow's global planner slot), poses with yaw and dir.
add_executable(hybrid_astar_dora_node src/hybrid_astar_dora_node.cpp)
set_target_properties(hybrid_astar_dora_node PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
target_include_directories(hybrid_astar_dora_node PRIVATE ${DORA_INCLUDE_DIR})
target_compile_definitions(hybrid_astar_dora_node PRIVATE HYBRID_ASTAR_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(hybrid_astar_dora_node hybrid_astar_lib Threads::Threads ${DORA_NODE_API_LIB} dl rt)

enable_testing()
# grep exits 1 on "no match", 0 on a match, 2 on an error (e.g. a missing dir): only 1 passes.
add_test(NAME no_ros_in_hybrid_astar_dora
    COMMAND sh -c "grep -rnE --include=*.cpp --include=*.h --include=*.hpp --include=*.tpp --include=*.cc --include=*.cxx '#include *[<\"](rclcpp|ros/|ompl|nav2_|tf2|sensor_msgs|nav_msgs|geometry_msgs)' ${CMAKE_CURRENT_SOURCE_DIR}/core ${CMAKE_CURRENT_SOURCE_DIR}/src; test \$? -eq 1")

find_package(GTest)
if(GTest_FOUND)
  include(GoogleTest)
  add_executable(test_hybrid_astar_dora test/test_reeds_shepp.cpp test/test_core.cpp test/test_hybrid_planner.cpp
                                        test/test_start_escape.cpp test/test_final_approach.cpp)
  set_target_properties(test_hybrid_astar_dora PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
  target_compile_definitions(test_hybrid_astar_dora PRIVATE HYBRID_ASTAR_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
  target_link_libraries(test_hybrid_astar_dora hybrid_astar_lib GTest::gtest_main)
  gtest_discover_tests(test_hybrid_astar_dora)
endif()
