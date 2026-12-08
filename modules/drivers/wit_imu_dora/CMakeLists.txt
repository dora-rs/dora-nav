project(wit_imu_dora)
# Hunter SE plan 1: WitMotion HWT9073-485 IMU over Modbus RTU (USB-RS485, termios). No ROS.
find_package(nlohmann_json REQUIRED)
add_library(wit_imu_lib STATIC src/modbus_rtu.cpp src/wit_hwt9073.cpp src/serial_port.cpp src/poller.cpp src/execution_source.cpp)
set_target_properties(wit_imu_lib PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
target_include_directories(wit_imu_lib PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_include_directories(wit_imu_lib PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/../../../contracts/cpp/include)
target_link_libraries(wit_imu_lib PUBLIC nlohmann_json::nlohmann_json)

add_executable(wit_imu_dora_node src/wit_imu_dora_node.cpp)
set_target_properties(wit_imu_dora_node PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
target_include_directories(wit_imu_dora_node PRIVATE ${DORA_INCLUDE_DIR})
target_link_libraries(wit_imu_dora_node wit_imu_lib ${DORA_NODE_API_LIB} pthread dl rt)

enable_testing()
add_test(NAME no_ros_wit_imu_dora
    COMMAND sh -c "! grep -rnE '#include *[<\"](rclcpp|ros/|sensor_msgs|nav_msgs|geometry_msgs|tf2)' ${CMAKE_CURRENT_SOURCE_DIR}/src")

find_package(GTest)
if(GTest_FOUND)
  include(GoogleTest)
  add_executable(test_wit_imu_dora test/test_modbus_rtu.cpp test/test_wit_hwt9073.cpp test/test_poller_pty.cpp)
  set_target_properties(test_wit_imu_dora PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
  target_link_libraries(test_wit_imu_dora wit_imu_lib GTest::gtest_main pthread)
  gtest_discover_tests(test_wit_imu_dora)
endif()
