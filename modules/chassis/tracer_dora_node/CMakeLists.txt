project(tracer_dora_node)
# Plan 7 M5: AgileX Tracer (Mini) chassis node. TracerCore holds the arming logic and talks to the base only through
# CanBus (tests fake it); UgvCanBus wraps the vendored ugv_sdk TracerRobot plus a raw SocketCAN frame for standby.
add_library(tracer_core_lib STATIC src/tracer_core.cpp)
set_target_properties(tracer_core_lib PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
target_include_directories(tracer_core_lib PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)

enable_testing()
add_test(NAME no_ros_in_tracer_dora_node
    COMMAND sh -c "! grep -rnE '#include *[<\"](rclcpp|ros/|sensor_msgs|nav_msgs|geometry_msgs|tf2)' ${CMAKE_CURRENT_SOURCE_DIR}/src")

find_package(GTest)
if(GTest_FOUND)
  include(GoogleTest)
  add_executable(test_tracer_dora_node test/test_tracer_core.cpp)
  set_target_properties(test_tracer_dora_node PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
  target_link_libraries(test_tracer_dora_node tracer_core_lib GTest::gtest_main)
  gtest_discover_tests(test_tracer_dora_node)
endif()
