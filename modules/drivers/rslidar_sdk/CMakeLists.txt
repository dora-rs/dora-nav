project(rslidar_dora_node)

#========================
# Point Type - retain ring and per-point timestamp for optional XYZITRR output
#========================
add_definitions(-DPOINT_TYPE_XYZIRT)

#========================
# Driver Options
#========================
option(ENABLE_DIFOP_PARSE "Enable parsing DIFOP Packet" ON)
if(ENABLE_DIFOP_PARSE)
  add_definitions(-DENABLE_DIFOP_PARSE)
endif()

option(ENABLE_MODIFY_RECVBUF "Enable modify size of RECVBUF" ON)
if(ENABLE_MODIFY_RECVBUF)
  add_definitions(-DENABLE_MODIFY_RECVBUF)
endif()

option(ENABLE_IMU_DATA_PARSE "Enable IMU data parse (only for RSAIRY, RSE1)" ON)
if(ENABLE_IMU_DATA_PARSE)
  add_definitions(-DENABLE_IMU_DATA_PARSE)
endif()

#========================
# Include Directories
#========================
include_directories(
    src
    ${CMAKE_CURRENT_SOURCE_DIR}/../../../contracts/cpp/include
    ${DORA_INCLUDE_DIR}
)

#========================
# rs_driver Submodule
#========================
add_subdirectory(src/rs_driver)
find_package(rs_driver REQUIRED)
include_directories(${rs_driver_INCLUDE_DIRS})

#========================
# Build Executable
#========================
add_executable(${PROJECT_NAME}
    node/rslidar_dora_node.cpp
    src/manager/node_manager.cpp
)

set_target_properties(${PROJECT_NAME} PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)

target_link_libraries(${PROJECT_NAME}
    ${rs_driver_LIBRARIES}
    nlohmann_json::nlohmann_json
    yaml-cpp
    ${DORA_NODE_API_LIB}
)

message(STATUS "rslidar_dora_node: Point type XYZIRT, output selected by POINT_CLOUD_FORMAT, IMU parsing ${ENABLE_IMU_DATA_PARSE}")

#========================
# Tests (Hunter SE plan 1): the config path from argv[1]; no ROS in the node's own sources
#========================
enable_testing()
add_test(NAME no_ros_rslidar_sdk
    COMMAND sh -c "! grep -rnE '#include *[<\"](rclcpp|ros/|sensor_msgs|nav_msgs|geometry_msgs|tf2|pcl_conversions)' ${CMAKE_CURRENT_SOURCE_DIR}/node ${CMAKE_CURRENT_SOURCE_DIR}/src/manager ${CMAKE_CURRENT_SOURCE_DIR}/src/source ${CMAKE_CURRENT_SOURCE_DIR}/src/utility ${CMAKE_CURRENT_SOURCE_DIR}/src/point_cloud_format.hpp")
find_package(GTest)
if(GTest_FOUND)
  include(GoogleTest)
  add_executable(test_rslidar_dora_node test/test_config_path.cpp)
  set_target_properties(test_rslidar_dora_node PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
  target_include_directories(test_rslidar_dora_node PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/node)
  target_link_libraries(test_rslidar_dora_node yaml-cpp GTest::gtest_main)
  gtest_discover_tests(test_rslidar_dora_node)
endif()
