project(pure_pursuit_dora)
# Local controller: Regulated Pure Pursuit behaviour with a stateful goal checker, collision stop zone / collision-ahead
# checks on the scan and the goal lifecycle (goal_status). Parameters from JSON (config/pure_pursuit_default.json = the
# original node's numbers; a robot's file is rendered over it by tools/profile; tests/golden/ holds the rendered
# files of the robots in the tree).
add_library(pure_pursuit_lib STATIC src/controller_params.cpp src/rpp_controller.cpp src/execution_pose.cpp src/plan_inbox.cpp)
set_target_properties(pure_pursuit_lib PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
target_include_directories(pure_pursuit_lib PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src ${CMAKE_CURRENT_SOURCE_DIR}/../../../../contracts/cpp/include)
target_link_libraries(pure_pursuit_lib PUBLIC nav_costmap nlohmann_json::nlohmann_json)

add_executable(pure_pursuit_dora_node src/pure_pursuit_dora_node.cpp)
set_target_properties(pure_pursuit_dora_node PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
target_include_directories(pure_pursuit_dora_node PRIVATE ${DORA_INCLUDE_DIR})
target_compile_definitions(pure_pursuit_dora_node PRIVATE PURE_PURSUIT_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(pure_pursuit_dora_node pure_pursuit_lib ${DORA_NODE_API_LIB} Threads::Threads dl rt)

enable_testing()
add_test(NAME no_ros_in_pure_pursuit_dora
    COMMAND sh -c "! grep -rnE '#include *[<\"](rclcpp|ros/|sensor_msgs|nav_msgs|geometry_msgs|tf2|nav2_)' ${CMAKE_CURRENT_SOURCE_DIR}/src")

find_package(GTest)
if(GTest_FOUND)
  include(GoogleTest)
  add_executable(test_pure_pursuit_dora test/test_rpp.cpp)
  set_target_properties(test_pure_pursuit_dora PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
  target_compile_definitions(test_pure_pursuit_dora PRIVATE PURE_PURSUIT_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
  target_link_libraries(test_pure_pursuit_dora pure_pursuit_lib GTest::gtest_main)
  gtest_discover_tests(test_pure_pursuit_dora)
endif()
