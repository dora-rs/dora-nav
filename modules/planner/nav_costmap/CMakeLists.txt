project(nav_costmap)
# Plan 7 M4: shared planning/control pieces -- occupancy grid (map_server trinary semantics), robot footprint polygon,
# a Nav2-style costmap (static + scan obstacle layer + inflation), the binary LaserScan wire format, and the point
# cloud -> scan conversion (pointcloud_to_laserscan semantics) with its cloud_to_scan_dora node.
add_library(nav_costmap STATIC src/occupancy_grid.cpp src/footprint.cpp src/costmap2d.cpp src/laser_scan.cpp
            src/cloud_to_scan.cpp src/costmap_wire.cpp)
set_target_properties(nav_costmap PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON POSITION_INDEPENDENT_CODE ON)
target_include_directories(nav_costmap PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)

find_package(nlohmann_json REQUIRED)
find_package(Threads REQUIRED)
add_executable(cloud_to_scan_dora_node src/cloud_to_scan_node.cpp)
set_target_properties(cloud_to_scan_dora_node PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
target_include_directories(cloud_to_scan_dora_node PRIVATE ${DORA_INCLUDE_DIR})
target_link_libraries(cloud_to_scan_dora_node nav_costmap nlohmann_json::nlohmann_json ${DORA_NODE_API_LIB} Threads::Threads dl rt)

enable_testing()
add_test(NAME no_ros_in_nav_costmap
    COMMAND sh -c "! grep -rnE '#include *[<\"](rclcpp|ros/|sensor_msgs|nav_msgs|geometry_msgs|tf2|nav2_)' ${CMAKE_CURRENT_SOURCE_DIR}/src")

find_package(GTest)
if(GTest_FOUND)
  include(GoogleTest)
  add_executable(test_nav_costmap test/test_map_footprint.cpp test/test_costmap.cpp test/test_scan.cpp test/test_costmap_wire.cpp)
  set_target_properties(test_nav_costmap PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
  target_link_libraries(test_nav_costmap nav_costmap GTest::gtest_main)
  gtest_discover_tests(test_nav_costmap)
endif()
