project(cmd_gate_dora)
# Plan 7 M4: velocity safety gate. GateLogic is superlio_nav/gate.py (Apache-2.0) ported line by line with its pytest
# cases; GateNodeCore adds what only the Dora node has: arm / disarm, the e-stop also disarming, cancel as a message.
find_package(nlohmann_json REQUIRED)
find_package(Threads REQUIRED)
add_library(cmd_gate_lib STATIC src/gate_logic.cpp src/gate_node_core.cpp src/execution_gate.cpp src/stop_window.cpp src/execution_v2.cpp)
set_target_properties(cmd_gate_lib PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
target_include_directories(cmd_gate_lib PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(cmd_gate_lib PUBLIC velocity_smoother_lib collision_monitor_lib nlohmann_json::nlohmann_json)

add_executable(cmd_gate_dora_node src/cmd_gate_node.cpp)
set_target_properties(cmd_gate_dora_node PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
target_include_directories(cmd_gate_dora_node PRIVATE ${DORA_INCLUDE_DIR})
target_compile_definitions(cmd_gate_dora_node PRIVATE CMD_GATE_DORA_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(cmd_gate_dora_node cmd_gate_lib nlohmann_json::nlohmann_json ${DORA_NODE_API_LIB} Threads::Threads dl rt)

enable_testing()
add_test(NAME no_ros_in_cmd_gate_dora
    COMMAND sh -c "! grep -rnE '#include *[<\"](rclcpp|ros/|sensor_msgs|nav_msgs|geometry_msgs|tf2|mcl_3dl_msgs)' ${CMAKE_CURRENT_SOURCE_DIR}/src")

find_package(GTest)
if(GTest_FOUND)
  include(GoogleTest)
  set(_gate_tests test/test_gate_logic.cpp test/test_gate_node_core.cpp test/test_execution_lease.cpp test/test_gate_safety_pipeline.cpp)
  if(TARGET loc_trust_lib)  # the two pair tests need the M3 LocTrust / LioHealth ports
    list(APPEND _gate_tests test/test_gate_cross.cpp)
  endif()
  add_executable(test_cmd_gate_dora ${_gate_tests})
  set_target_properties(test_cmd_gate_dora PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
  target_link_libraries(test_cmd_gate_dora cmd_gate_lib GTest::gtest_main)
  if(TARGET loc_trust_lib)
    target_link_libraries(test_cmd_gate_dora loc_trust_lib)
  endif()
  gtest_discover_tests(test_cmd_gate_dora)
endif()
