project(loc_trust_dora)
# Plan 7 M3: localization trust (LocTrust) and Super-LIO health (LioHealth), ported line by line from superlio_stack
# superlio_nav (Apache-2.0) with their pytest cases ported to GoogleTest; the dora node maps hdl_localization's
# status / fitness / UKF std onto LocTrust's inputs.
add_library(loc_trust_lib STATIC src/loc_trust.cpp src/lio_health.cpp)
set_target_properties(loc_trust_lib PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
target_include_directories(loc_trust_lib PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)

enable_testing()
add_test(NAME no_ros_in_loc_trust_dora
    COMMAND sh -c "! grep -rnE '#include *[<\"](rclcpp|ros/|sensor_msgs|nav_msgs|geometry_msgs|tf2|mcl_3dl_msgs)' ${CMAKE_CURRENT_SOURCE_DIR}/src")

find_package(GTest)
if(GTest_FOUND)
  include(GoogleTest)
  add_executable(test_loc_trust_dora test/test_loc_trust.cpp test/test_lio_health.cpp)
  set_target_properties(test_loc_trust_dora PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
  target_link_libraries(test_loc_trust_dora loc_trust_lib GTest::gtest_main)
  gtest_discover_tests(test_loc_trust_dora)
endif()
