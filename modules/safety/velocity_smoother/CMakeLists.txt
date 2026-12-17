project(velocity_smoother)

add_library(velocity_smoother_lib STATIC src/velocity_smoother.cpp)
set_target_properties(velocity_smoother_lib PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
target_include_directories(velocity_smoother_lib PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)

enable_testing()
add_test(NAME no_ros_in_velocity_smoother
    COMMAND sh -c "! grep -rnE '#include *[<\"](rclcpp|ros/|sensor_msgs|nav_msgs|geometry_msgs|tf2|mcl_3dl_msgs)' ${CMAKE_CURRENT_SOURCE_DIR}/src")

find_package(GTest)
if(GTest_FOUND)
  include(GoogleTest)
  add_executable(test_velocity_smoother test/test_velocity_smoother.cpp)
  set_target_properties(test_velocity_smoother PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
  target_link_libraries(test_velocity_smoother velocity_smoother_lib GTest::gtest_main)
  gtest_discover_tests(test_velocity_smoother)
endif()
