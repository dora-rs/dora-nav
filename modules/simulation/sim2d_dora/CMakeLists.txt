project(sim2d_dora)
# Plan 7 M4: 2D kinematic simulator for closed-loop navigation tests (unicycle, grid ray-cast scan, collision count).
add_library(sim2d_lib STATIC src/sim2d.cpp)
set_target_properties(sim2d_lib PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
target_include_directories(sim2d_lib PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
find_package(nlohmann_json REQUIRED)
target_link_libraries(sim2d_lib PUBLIC nav_costmap nlohmann_json::nlohmann_json)

find_package(Threads REQUIRED)
add_executable(sim2d_dora_node src/sim2d_node.cpp)
set_target_properties(sim2d_dora_node PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
target_include_directories(sim2d_dora_node PRIVATE ${DORA_INCLUDE_DIR})
target_compile_definitions(sim2d_dora_node PRIVATE SIM2D_DORA_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(sim2d_dora_node sim2d_lib ${DORA_NODE_API_LIB} Threads::Threads dl rt)

enable_testing()
add_test(NAME no_ros_in_sim2d_dora
    COMMAND sh -c "! grep -rnE '#include *[<\"](rclcpp|ros/|sensor_msgs|nav_msgs|geometry_msgs|tf2)' ${CMAKE_CURRENT_SOURCE_DIR}/src")

find_package(GTest)
if(GTest_FOUND)
  include(GoogleTest)
  add_executable(test_sim2d_dora test/test_sim2d.cpp)
  set_target_properties(test_sim2d_dora PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
  target_link_libraries(test_sim2d_dora sim2d_lib GTest::gtest_main)
  target_compile_definitions(test_sim2d_dora PRIVATE SIM2D_DORA_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
  gtest_discover_tests(test_sim2d_dora)
endif()
