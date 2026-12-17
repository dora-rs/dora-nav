project(collision_monitor)

add_library(collision_monitor_lib STATIC src/collision_monitor.cpp)
set_target_properties(collision_monitor_lib PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
target_include_directories(collision_monitor_lib PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(collision_monitor_lib PUBLIC nav_costmap)

enable_testing()
add_test(NAME no_ros_in_collision_monitor
    COMMAND sh -c "! grep -rnE '#include *[<\"](rclcpp|ros/|sensor_msgs|nav_msgs|geometry_msgs|tf2|mcl_3dl_msgs)' ${CMAKE_CURRENT_SOURCE_DIR}/src")

find_package(GTest)
if(GTest_FOUND)
  include(GoogleTest)
  add_executable(test_collision_monitor test/test_collision_monitor.cpp)
  set_target_properties(test_collision_monitor PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
  target_link_libraries(test_collision_monitor collision_monitor_lib GTest::gtest_main)
  gtest_discover_tests(test_collision_monitor)
endif()
