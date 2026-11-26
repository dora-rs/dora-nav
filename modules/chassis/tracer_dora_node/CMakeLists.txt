project(tracer_dora_node)
# Plan 7 M5: AgileX Tracer (Mini) chassis node. TracerCore holds the arming logic and talks to the base only through
# CanBus (tests fake it); UgvCanBus wraps the vendored ugv_sdk TracerRobot plus a raw SocketCAN frame for standby.
add_library(tracer_core_lib STATIC src/tracer_core.cpp)
set_target_properties(tracer_core_lib PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
target_include_directories(tracer_core_lib PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)

find_package(nlohmann_json REQUIRED)
find_package(Threads REQUIRED)
if(NOT TARGET ugv_sdk)  # normally added by ranger_dora_node; build it here if that module is left out
  add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../ranger_dora_node/ugv_sdk ${CMAKE_CURRENT_BINARY_DIR}/ugv_sdk)
endif()
add_executable(tracer_dora_node src/tracer_dora_node.cpp src/ugv_can_bus.cpp)
set_target_properties(tracer_dora_node PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
target_include_directories(tracer_dora_node PRIVATE ${DORA_INCLUDE_DIR})
target_compile_definitions(tracer_dora_node PRIVATE TRACER_DORA_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(tracer_dora_node tracer_core_lib ugv_sdk nlohmann_json::nlohmann_json ${DORA_NODE_API_LIB} Threads::Threads dl rt)

enable_testing()
add_test(NAME no_ros_in_tracer_dora_node
    COMMAND sh -c "! grep -rnE '#include *[<\"](rclcpp|ros/|sensor_msgs|nav_msgs|geometry_msgs|tf2)' ${CMAKE_CURRENT_SOURCE_DIR}/src")

find_package(GTest)
if(GTest_FOUND)
  include(GoogleTest)
  add_executable(test_tracer_dora_node test/test_tracer_core.cpp)
  set_target_properties(test_tracer_dora_node PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
  target_link_libraries(test_tracer_dora_node tracer_core_lib nlohmann_json::nlohmann_json GTest::gtest_main)
  gtest_discover_tests(test_tracer_dora_node)
endif()
