project(pose_fuser)

# map->odom from map-localization poses + odometry at the same instant, map->base_footprint at the odometry rate
find_package(Eigen3 REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(Threads REQUIRED)

add_library(pose_fuser_lib STATIC src/pose_fuser.cpp src/pose_json.cpp)
set_target_properties(pose_fuser_lib PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
target_include_directories(pose_fuser_lib PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src ${CMAKE_CURRENT_SOURCE_DIR}/../../../contracts/cpp/include)
target_link_libraries(pose_fuser_lib PUBLIC Eigen3::Eigen nlohmann_json::nlohmann_json)

add_executable(pose_fuser_node src/pose_fuser_node.cpp)
set_target_properties(pose_fuser_node PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
target_include_directories(pose_fuser_node PRIVATE ${DORA_INCLUDE_DIR})
target_link_libraries(pose_fuser_node pose_fuser_lib ${DORA_NODE_API_LIB} Threads::Threads dl rt)

# unit tests only where GoogleTest is installed (libgtest-dev); the node builds without it
find_package(GTest)
if(GTest_FOUND)
  enable_testing()
  add_executable(test_pose_fuser test/test_pose_fuser.cpp)
  set_target_properties(test_pose_fuser PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
  target_link_libraries(test_pose_fuser pose_fuser_lib GTest::gtest_main)
  include(GoogleTest)
  gtest_discover_tests(test_pose_fuser)
endif()
