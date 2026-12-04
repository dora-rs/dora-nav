project(loc_trust_dora)
# Plan 7 M3: localization trust (LocTrust) and Super-LIO health (LioHealth), ported line by line from superlio_stack
# superlio_nav (Apache-2.0) with their pytest cases ported to GoogleTest; the dora node maps hdl_localization's
# status / fitness / UKF std onto LocTrust's inputs.
add_library(loc_trust_lib STATIC src/loc_trust.cpp src/lio_health.cpp src/hdl_signals.cpp src/trust_node_core.cpp)
set_target_properties(loc_trust_lib PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
target_include_directories(loc_trust_lib PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src ${CMAKE_CURRENT_SOURCE_DIR}/../../../contracts/cpp/include)

find_package(nlohmann_json REQUIRED)
target_link_libraries(loc_trust_lib PUBLIC nlohmann_json::nlohmann_json)
find_package(Threads REQUIRED)
add_executable(loc_trust_dora_node src/loc_trust_node.cpp)
set_target_properties(loc_trust_dora_node PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
target_include_directories(loc_trust_dora_node PRIVATE ${DORA_INCLUDE_DIR})
target_compile_definitions(loc_trust_dora_node PRIVATE LOC_TRUST_DORA_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(loc_trust_dora_node loc_trust_lib nlohmann_json::nlohmann_json ${DORA_NODE_API_LIB} Threads::Threads dl rt)

enable_testing()
add_test(NAME no_ros_in_loc_trust_dora
    COMMAND sh -c "! grep -rnE '#include *[<\"](rclcpp|ros/|sensor_msgs|nav_msgs|geometry_msgs|tf2|mcl_3dl_msgs)' ${CMAKE_CURRENT_SOURCE_DIR}/src")

find_package(GTest)
if(GTest_FOUND)
  include(GoogleTest)
  add_executable(test_loc_trust_dora test/test_loc_trust.cpp test/test_lio_health.cpp test/test_hdl_signals.cpp
                 test/test_trust_node_core.cpp)
  set_target_properties(test_loc_trust_dora PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
  target_link_libraries(test_loc_trust_dora loc_trust_lib GTest::gtest_main)
  gtest_discover_tests(test_loc_trust_dora)
endif()
